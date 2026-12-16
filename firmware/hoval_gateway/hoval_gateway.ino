/* v19 = v18 + (1) echo suppression: the Zigbee callbacks fired by our OWN publishes (setLight / setAnalogOutput) are ignored (flag while publishing + same-value-within-500-ms), so they can no longer cause a spurious party tap or a setpoint drift; (2) humidity -> bb mapping rounds UP (bb = ceil((h-35)/0.3)) so the HomeVent reads back the exact integer whether it rounds or truncates (v18: 48 % -> bb 43 -> 47.9 % -> 47 and the echo made 47 the new target). Real writes are still printed as #ZBCB. */
/* v18 = v17 + DIAGNOSTICS for the 'Zigbee writes fail when the BG02 is absent' report (boot reset reason, loop stall detector, heap, CAN error flags, every Zigbee write printed on arrival) + safety: resume from stored targets never below fan 15 %. */
/* v17 = v16 + fixes: (1) BG02 header is now really stored to NVS (v16 never saved it), (2) the Zigbee echo of our own esp_control publish no longer cancels the fallback-return memory, (3) BG02 absent (no BG02 frame for 10 s): NOTHING is forwarded to the BG02 bus any more (the ESP isolates two separate CAN buses; the HomeVent bus is ACKed by the ESP itself), replaces the v16 "one try every 2 s" throttle. Everything else: see v16 comment below. */
/*
  HVAC CAN gateway + Zigbee router - STEP 3 - v16   (Hoval HomeVent <-> BG02, 50 kbps, 8 MHz MCP2515)
  Board: XIAO_ESP32C6, CDC On Boot = enabled, Zigbee Mode = ZCZR (router), Partition = zigbee_zczr.
  arduino-cli FQBN: esp32:esp32:XIAO_ESP32C6:CDCOnBoot=cdc,ZigbeeMode=zczr,PartitionScheme=zigbee_zczr

  v16 = v15 (option B: ESP emulates the BG02 with its own 1 Hz control message, no SET writes) +
   1. NVS (flash) storage of the ESP-control targets (fan %, humidity %) and of the BG02 header bytes. Written ONLY on change, 10 s
      after the last change (flash wear), never cyclic.
   2. Boot logic: no BG02 frames within ~12 s after boot -> ESP control resumes by itself from the stored targets (the HomeVent only
      needs our 1 Hz stream). BG02 present -> boots as repeater (ESP control is only entered through the Zigbee switch).
   3. HA heartbeat: Zigbee analog output endpoint 10 ("heartbeat"), written by an HA automation every 30 min. Armed by the first
      heartbeat after boot. ESP control + no heartbeat for 3 h (HB_TIMEOUT_S): BG02 present -> fall back to repeater (remember that ESP
      control was active); BG02 absent -> keep ESP control (keep enforcing the last targets). When heartbeats return after a fallback
      -> ESP control again with the targets it had. A manual switch change on Zigbee cancels the "return" memory.
   4. BG02-absent hardening: with nothing on the BG02 bus, forwarded frames get no ACK and the MCP2515 driver can block the loop.
      When no BG02 frame was seen for 10 s the HomeVent->BG02 forwarding is cut to one single try every 2 s (it still wakes a BG02 that
      is plugged in later), and only the CAN controller that reports bus-off is re-initialised (not both).

  MODES (Zigbee switch "esp_control", not stored): BG02 control = transparent repeater; ESP control = BG02 blocked, own stream:
       fan % = aa (0..100, 0 = standby!)   humidity % = bb (35..65 %, hum = 35 + 0.3*bb)   party = injected button tap, verified via mirror.

  ZIGBEE ENDPOINTS (Z2M converter: z2m/hoval_homevent_esp32c6_v4.mjs)
    1 Analog OUT fan %   2 Analog OUT humidity %   3 OnOff party   4 OnOff esp_control   5 Temp+RH extract   6 Temp outdoor
    7 Analog IN actual fan %   8 Analog IN ventilation status   9 Analog IN operating mode   10 Analog OUT heartbeat (0..100, any change counts)

  SERIAL (115200, bench):  mode esp | mode bg02 | party on|off | fan N | hum N | st | hb (simulate heartbeat) | hbto <s> (timeout, default 10800)
                           nv (show stored values) | nvclear | zb reset
*/

#include <SPI.h>
#include <mcp_can.h>
#include <Preferences.h>
#include "Zigbee.h"

#ifndef ZIGBEE_MODE_ZCZR
#error "Select Tools -> Zigbee Mode = Zigbee ZCZR (coordinator/router) and Partition Scheme = Zigbee ZCZR 4MB"
#endif

// ---------- Pins ----------
#define CAN1_CS   D3
#define CAN2_CS   D5
#define CAN1_INT  D4
#define CAN2_INT  D6
#define SPI_SCK   D8
#define SPI_MISO  D9
#define SPI_MOSI  D10

#define CAN_SPEED_SEL CAN_50KBPS
#define CAN_CLOCK_SEL MCP_8MHZ
MCP_CAN CAN_H(CAN1_CS);   // HomeVent side
MCP_CAN CAN_B(CAN2_CS);   // BG02 side

// ---------- Limits (verified: BG02 humidity slider = 35..65 %, aa 1..100 fan, aa 0 = standby) ----------
#define FAN_MIN 0         // 0 = standby (as the BG02 slider at 0). Hoval advises >= 15 % in winter: raise this (and valueMin in the converter) if wanted
#define FAN_MAX 100
#define HUM_MIN 35
#define HUM_MAX 65

#define BG_ABSENT_MS   10000UL     // no BG02 frame for this long = BG02 absent
#define BOOT_DECIDE_MS 12000UL     // at this uptime: no BG02 seen -> resume ESP control from NVS
#define NV_DELAY_MS    10000UL     // write targets to flash this long after the last change
#define HB_TIMEOUT_S   10800UL     // 3 h without heartbeat

// ---------- Protocol ----------
#define GW_ID 0x481
#define HV_ID 0x208
#define DP_OUTDOOR   0
#define DP_EXTR_T    37602
#define DP_EXTR_H    37600
#define DP_ACT_FAN   38606
#define DP_STATUS    39652
#define DP_OPMODE    40650
#define DP_FAN_SET   40651
#define DP_HUM_SET   40687

// ---------- Live values read from the HomeVent ----------
struct HV {
  float outdoor = NAN, extrT = NAN;
  int extrH = -1, actFan = -1, status = -1, opMode = -1, fanSet = -1, humSet = -1;
  int mirror = -1;                 // 70A8000069 01 xx : 1 = party ON, 2 = party OFF (6 = transient)
  uint32_t lastRx = 0;
} hv;

// ---------- Control state ----------
bool espControl = false;
int tFan = -1, tHum = -1;                  // ESP-control targets (fan %, humidity %)
uint32_t tFanAt = 0, tHumAt = 0;           // when the target was last changed (publish grace)
int partyWant = -1; uint8_t partyTries = 0; uint32_t nextTapAt = 0;
bool bgSeen = false; uint32_t bgLastRx = 0;
uint8_t lAA = 0, lBB = 0, lCtr = 0; uint8_t lFirst[6] = {0x70, 0xA8, 0x00, 0x00, 0x68, 0x04};

// ---------- NVS ----------
Preferences prefs;
int nvFan = -1, nvHum = -1; bool nvDirty = false; uint32_t nvDirtyAt = 0;
uint8_t hdrSaved[6] = {0}; bool hdrDirty = false;

// ---------- heartbeat ----------
uint32_t hbTimeoutS = HB_TIMEOUT_S, hbLast = 0; bool hbArmed = false, fellBack = false; int fbFan = -1, fbHum = -1;
volatile bool zHb = false;

// ---------- Zigbee ----------
#define EP_FAN 1
#define EP_HUM 2
#define EP_PARTY 3
#define EP_MODE 4
#define EP_CLIMATE 5
#define EP_OUTDOOR 6
#define EP_ACTFAN 7
#define EP_STATUS 8
#define EP_OPMODE 9
#define EP_HB 10
ZigbeeAnalog zbFan(EP_FAN), zbHum(EP_HUM);   // analog OUTPUTS = numeric sliders in Z2M/HA
ZigbeeLight zbParty(EP_PARTY), zbMode(EP_MODE);
ZigbeeTempSensor zbClimate(EP_CLIMATE), zbOutdoor(EP_OUTDOOR);
ZigbeeAnalog zbActFan(EP_ACTFAN), zbStatus(EP_STATUS), zbOpMode(EP_OPMODE);
ZigbeeAnalog zbHb(EP_HB);                    // heartbeat: written by HA, never written by us (so no echo)
volatile bool zbUp = false;
volatile int zFan = -1, zHum = -1, zParty = -1, zMode = -1;   // requests from the Zigbee task (handled in loop())
static int pubFan = -1, pubHum = -1;
// echo suppression: callbacks caused by our own publish are ignored
static volatile bool inPublish = false;
static volatile uint32_t stMode = 0, stParty = 0, stFan = 0, stHum = 0;
static volatile int vMode = -1, vParty = -1, vFan = -1, vHum = -1;
#define ECHO(stamp, val, cur) (inPublish || ((cur) == (val) && millis() - (stamp) < 500))

static void onFan(float v) { int i = (int)lroundf(v); if (ECHO(stFan, i, vFan)) return; Serial.printf("#ZBCB fan %.1f t=%lu\n", v, (unsigned long)millis()); zFan = i; }
static void onHum(float v) { int i = (int)lroundf(v); if (ECHO(stHum, i, vHum)) return; Serial.printf("#ZBCB hum %.1f t=%lu\n", v, (unsigned long)millis()); zHum = i; }
static void onParty(bool on)  { if (ECHO(stParty, on ? 1 : 0, vParty)) return; Serial.printf("#ZBCB party %d t=%lu\n", on, (unsigned long)millis()); zParty = on ? 1 : 0; }
static void onModeSw(bool on) { if (ECHO(stMode, on ? 1 : 0, vMode)) return; Serial.printf("#ZBCB mode %d t=%lu\n", on, (unsigned long)millis()); zMode = on ? 1 : 0; }
static void onHb(float v)     { Serial.printf("#ZBCB hb %.1f t=%lu\n", v, (unsigned long)millis()); zHb = true; }

static void zigbeeTask(void *) {
  Zigbee.role(ZIGBEE_ROUTER);
  zbFan.setManufacturerAndModel("DIY", "HOVAL-HV-C6");
  zbFan.addAnalogOutput();  zbFan.setAnalogOutputApplication(EZB_ZCL_AI_PERCENTAGE_OTHER);  zbFan.setAnalogOutputDescription("Fan %");  zbFan.setAnalogOutputResolution(1);  zbFan.setAnalogOutputMinMax(FAN_MIN, FAN_MAX);  zbFan.onAnalogOutputChange(onFan);
  zbHum.addAnalogOutput();  zbHum.setAnalogOutputApplication(EZB_ZCL_AI_PERCENTAGE_OTHER);  zbHum.setAnalogOutputDescription("Humidity setpoint %");  zbHum.setAnalogOutputResolution(1);  zbHum.setAnalogOutputMinMax(HUM_MIN, HUM_MAX);  zbHum.onAnalogOutputChange(onHum);
  zbHb.addAnalogOutput();   zbHb.setAnalogOutputApplication(EZB_ZCL_AI_PERCENTAGE_OTHER);   zbHb.setAnalogOutputDescription("Heartbeat");  zbHb.setAnalogOutputResolution(1);  zbHb.setAnalogOutputMinMax(0, 100);  zbHb.onAnalogOutputChange(onHb);
  zbParty.onLightChange(onParty);
  zbMode.onLightChange(onModeSw);
  zbClimate.setMinMaxValue(-40, 60);  zbClimate.addHumiditySensor(0, 100, 1);
  zbOutdoor.setMinMaxValue(-40, 60);
  zbActFan.addAnalogInput();  zbActFan.setAnalogInputApplication(EZB_ZCL_AI_PERCENTAGE_OTHER);  zbActFan.setAnalogInputDescription("Actual fan %");  zbActFan.setAnalogInputResolution(1);
  zbStatus.addAnalogInput();  zbStatus.setAnalogInputApplication(EZB_ZCL_AI_PERCENTAGE_OTHER);  zbStatus.setAnalogInputDescription("Ventilation status");  zbStatus.setAnalogInputResolution(1);
  zbOpMode.addAnalogInput();  zbOpMode.setAnalogInputApplication(EZB_ZCL_AI_PERCENTAGE_OTHER);  zbOpMode.setAnalogInputDescription("Operating mode");  zbOpMode.setAnalogInputResolution(1);
  Zigbee.addEndpoint(&zbFan);  Zigbee.addEndpoint(&zbHum);  Zigbee.addEndpoint(&zbParty);  Zigbee.addEndpoint(&zbMode);
  Zigbee.addEndpoint(&zbClimate);  Zigbee.addEndpoint(&zbOutdoor);
  Zigbee.addEndpoint(&zbActFan);  Zigbee.addEndpoint(&zbStatus);  Zigbee.addEndpoint(&zbOpMode);
  Zigbee.addEndpoint(&zbHb);
  Zigbee.setTimeout(60000);
  Serial.println("#ZB starting (router)");
  if (!Zigbee.begin()) {
    // NOTE: an unpaired device restarts here every ~60 s. Pair it once (Z2M "permit join").
    Serial.println("#ZB begin failed -> restart");
    delay(500); ESP.restart();
  }
  while (!Zigbee.connected()) { static int n = 0; if (++n % 25 == 0) Serial.println("#ZB waiting for network (Z2M permit join?)"); delay(200); }
  zbClimate.setReporting(0, 60, 0);  zbClimate.setHumidityReporting(0, 60, 0);  zbOutdoor.setReporting(0, 60, 0);
  zbActFan.setAnalogInputReporting(0, 60, 0);  zbStatus.setAnalogInputReporting(0, 60, 0);  zbOpMode.setAnalogInputReporting(0, 60, 0);
  Serial.println("#ZB connected");
  zbUp = true;
  vTaskDelete(NULL);
}

// ---------- CAN helpers ----------
static bool initController(MCP_CAN &c) {
  if (c.begin(MCP_ANY, CAN_SPEED_SEL, CAN_CLOCK_SEL) != CAN_OK) return false;
  return c.setMode(MCP_NORMAL) == CAN_OK;
}
static bool initBoth() {
  bool a = initController(CAN_H), b = initController(CAN_B);
  Serial.printf("#INIT H=%s B=%s\n", a ? "ok" : "FAIL", b ? "ok" : "FAIL");
  return a && b;
}
// sendMsgBuf() returns SENDMSGTIMEOUT although the frame is queued (3 ms frame > 2.5 ms library timeout)
static bool sendRetry(MCP_CAN &dst, uint32_t id, byte ext, byte len, byte *buf) {
  for (byte i = 0; i < 10; i++) {
    byte r = dst.sendMsgBuf(id, ext, len, buf);
    if (r == CAN_OK || r == CAN_SENDMSGTIMEOUT) return true;
  }
  return false;
}
static uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t c = 0xB006;
  for (size_t i = 0; i < n; i++) {
    uint8_t b = d[i], r = 0;
    for (int k = 0; k < 8; k++) if (b & (1 << k)) r |= 1 << (7 - k);
    c ^= (uint16_t)r << 8;
    for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  uint16_t o = 0;
  for (int k = 0; k < 16; k++) if (c & (1 << k)) o |= 1 << (15 - k);
  return o;
}
static void sendGet(uint16_t dp) {
  uint32_t id = (0x7FUL << 22) | ((uint32_t)GW_ID << 11) | HV_ID;
  byte b[6] = {0x01, 0x40, 50, 0, (byte)(dp >> 8), (byte)(dp & 0xFF)};
  sendRetry(CAN_H, id, 1, 6, b);
}

// humidity % <-> BG02 slider byte (verified: hum = 35 + 0.3 * bb)
static uint8_t humToBB(int h) { return (uint8_t)constrain(((h - HUM_MIN) * 10 + 2) / 3, 0, 100); }   // ceil((h-35)/0.3): value lands in [h, h+0.3) -> reads back as h whether the HomeVent rounds or truncates
static bool bgPresent() { return bgLastRx != 0 && millis() - bgLastRx < BG_ABSENT_MS; }

// one BG02-style control message (2 frames) on the HomeVent side
static void sendBG(uint8_t aa, uint8_t bb, uint8_t cc, uint8_t dd, uint8_t ctrOff) {
  uint8_t ctr = lCtr + ctrOff, m[10];
  memcpy(m, lFirst, 6); m[6] = aa; m[7] = bb; m[8] = cc; m[9] = dd;
  uint16_t c = crc16(m, 10);
  byte f1[8] = {0x11, ctr, lFirst[0], lFirst[1], lFirst[2], lFirst[3], lFirst[4], lFirst[5]};
  byte f2[7] = {ctr, aa, bb, cc, dd, (byte)(c >> 8), (byte)(c & 0xFF)};
  sendRetry(CAN_H, 0x1F4007FFUL, 1, 8, f1);
  sendRetry(CAN_H, 0x1E8007FFUL, 1, 7, f2);
  lCtr = ctr;
}
static uint8_t curAA() { return (uint8_t)constrain(tFan, 0, 100); }
static uint8_t curBB() { return humToBB(tHum); }

static uint32_t tapRelAt = 0;
static void startTap() {
  sendBG(curAA(), curBB(), 1, 1, 0x40);        // button press (as verified under the stream: cc=1 toggles in both directions)
  tapRelAt = millis() + 150;
  Serial.printf("#TAP press t=%lu mirror=%d\n", (unsigned long)millis(), hv.mirror);
}
static void streamTick() {                      // the BG02 replacement: every second, ESP control only
  static uint32_t last = 0;
  if (!espControl || tFan < 0 || tHum < 0 || millis() - last < 1000) return;
  last = millis();
  sendBG(curAA(), curBB(), (hv.mirror == 1) ? 1 : 2, 0, 1);
}

// ---------- RX ----------
static void parseHV(uint32_t id, byte len, const byte *d) {
  if (id != 0x1FD047FFUL || len < 7 || d[0] != 0x01) return;
  if (d[1] == 0x70 && d[2] == 0xA8 && len == 8 && d[5] == 0x69 && d[6] == 0x01) { hv.mirror = d[7]; hv.lastRx = millis(); return; }
  if (d[1] != 0x42 || d[2] != 50 || d[3] != 0) return;
  uint16_t dp = (d[4] << 8) | d[5];
  int v8 = d[6]; float t = (len == 8) ? (int16_t)((d[6] << 8) | d[7]) / 10.0f : NAN;
  hv.lastRx = millis();
  switch (dp) {
    case DP_OUTDOOR: if (len == 8) hv.outdoor = t; break;
    case DP_EXTR_T:  if (len == 8) hv.extrT = t; break;
    case DP_EXTR_H:  hv.extrH = v8; break;
    case DP_ACT_FAN: hv.actFan = v8; break;
    case DP_STATUS:  hv.status = v8; break;
    case DP_OPMODE:  hv.opMode = v8; break;
    case DP_FAN_SET: hv.fanSet = v8; break;
    case DP_HUM_SET: hv.humSet = v8; break;
  }
}
static void trackBG02(uint32_t id, byte len, const byte *b) {
  if (id == 0x1F4007FFUL && len == 8 && b[0] == 0x11) {
    memcpy(lFirst, b + 2, 6); if (!espControl) lCtr = b[1]; bgSeen = true; bgLastRx = millis();
    if (memcmp(lFirst, hdrSaved, 6) != 0) hdrDirty = true;     // remember the real BG02 header for BG02-less operation
  }
  else if (id == 0x1E8007FFUL && len == 7) { lAA = b[1]; lBB = b[2]; bgLastRx = millis(); }
}

static uint32_t cntHB = 0, cntBH = 0, cntDrop = 0, cntSkip = 0;
static bool absentCleared = false;
static void service(MCP_CAN &src, MCP_CAN &dst, bool fromH) {
  for (byte guard = 0; guard < 8 && src.checkReceive() == CAN_MSGAVAIL; guard++) {
    unsigned long rawId = 0; byte len = 0, buf[8] = {0};
    if (src.readMsgBuf(&rawId, &len, buf) != CAN_OK) return;
    bool ext = rawId & 0x80000000UL, rtr = rawId & 0x40000000UL;
    uint32_t id = rawId & 0x1FFFFFFFUL;
    if (rtr) continue;
    if (len > 8) len = 8;
    if (fromH) parseHV(id, len, buf); else if (ext) trackBG02(id, len, buf);
    if (!fromH && espControl) continue;         // ESP control: the BG02 must not reach the HomeVent (our stream replaces it)
    if (fromH) {
      if (bgPresent() || millis() < BG_ABSENT_MS) absentCleared = false;
      else {                                    // BG02 absent: the two buses are separate, so simply forward nothing to the BG02 bus (CAN_B)
        if (!absentCleared) { absentCleared = true; initController(CAN_B); Serial.println("#BG02 absent: CAN_B queue cleared, no forwarding to the BG02 bus"); }
        cntSkip++; continue;
      }
    }
    if (sendRetry(dst, id, ext ? 1 : 0, len, buf)) { if (fromH) cntHB++; else cntBH++; } else cntDrop++;
  }
}

// ---------- NVS ----------
static void nvTouch() { nvDirty = true; nvDirtyAt = millis(); }
static void nvTick() {
  if (nvDirty && millis() - nvDirtyAt >= NV_DELAY_MS) {
    nvDirty = false;
    if (tFan >= 0 && tFan != nvFan) { prefs.putShort("fan", tFan); nvFan = tFan; Serial.printf("#NV fan=%d stored\n", nvFan); }
    if (tHum >= 0 && tHum != nvHum) { prefs.putShort("hum", tHum); nvHum = tHum; Serial.printf("#NV hum=%d stored\n", nvHum); }
  }
  if (hdrDirty && millis() > 20000) {
    hdrDirty = false; memcpy(hdrSaved, lFirst, 6); prefs.putBytes("hdr", hdrSaved, 6);
    Serial.printf("#NV BG02 header stored %02X %02X %02X %02X %02X %02X\n", lFirst[0], lFirst[1], lFirst[2], lFirst[3], lFirst[4], lFirst[5]);
  }
}
static void setTFan(int v) { v = constrain(v, FAN_MIN, FAN_MAX); if (v != tFan) nvTouch(); tFan = v; tFanAt = millis(); }
static void setTHum(int v) { v = constrain(v, HUM_MIN, HUM_MAX); if (v != tHum) nvTouch(); tHum = v; tHumAt = millis(); }

// ---------- Control logic ----------
// on: targets = (fan,hum) if given, else adopt the current real values (HomeVent readback, else last BG02 message, else defaults)
static void setEspControl(bool on, int fan = -1, int hum = -1) {
  if (on == espControl) return;
  partyWant = -1; partyTries = 0; tapRelAt = 0;
  if (on) {
    int f = fan >= 0 ? fan : (hv.fanSet >= 0 ? hv.fanSet : (bgSeen ? lAA : 50));
    int h = hum >= 0 ? hum : (hv.humSet >= 0 ? hv.humSet : (bgSeen ? HUM_MIN + (int)lroundf(lBB * 0.3f) : 50));
    setTFan(f); setTHum(h);
  } else tFan = tHum = -1;
  espControl = on;
  pubFan = pubHum = -1;
  Serial.printf("#MODE %s (targets fan=%d hum=%d)\n", on ? "ESP control (own 1 Hz stream)" : "BG02 control (repeater)", tFan, tHum);
}
static void controlTick() {
  uint32_t now = millis();
  if (tapRelAt && now >= tapRelAt) { sendBG(curAA(), curBB(), 1, 0, 1); tapRelAt = 0; Serial.println("#TAP release"); }
  if (!espControl) { partyWant = -1; return; }
  // party: tap, verify via mirror, retry (3 s spacing, max 5)
  if (partyWant >= 0) {
    if (hv.mirror == (partyWant ? 1 : 2)) { Serial.printf("#PARTY ok (%d) after %u taps\n", partyWant, partyTries); partyWant = -1; partyTries = 0; }
    else if (now >= nextTapAt && !tapRelAt) {
      if (partyTries >= 5) { Serial.println("#PARTY give up"); partyWant = -1; partyTries = 0; }
      else { startTap(); partyTries++; nextTapAt = now + 3000; }
    }
  }
}
static void heartbeatTick() {
  if (!hbArmed || !espControl || millis() - hbLast < hbTimeoutS * 1000UL) return;
  if (bgPresent()) {
    fbFan = tFan; fbHum = tHum;
    setEspControl(false); fellBack = true;
    Serial.printf("#HB lost for %lu s, BG02 present -> repeater (will return to ESP control fan=%d hum=%d when heartbeats come back)\n", (unsigned long)hbTimeoutS, fbFan, fbHum);
  } else {
    static uint32_t lastMsg = 0;
    if (millis() - lastMsg > 600000UL || !lastMsg) { lastMsg = millis(); Serial.println("#HB lost, BG02 absent -> keep ESP control with the last targets"); }
  }
}

// ---------- our own publishes (callbacks they trigger are ignored: see ECHO) ----------
static void pubSetMode(bool v)  { vMode = v;  stMode = millis();  inPublish = true; zbMode.setLight(v);  inPublish = false; }
static void pubSetParty(bool v) { vParty = v; stParty = millis(); inPublish = true; zbParty.setLight(v); inPublish = false; }
static void pubSetFan(int v)    { vFan = v;   stFan = millis();   inPublish = true; zbFan.setAnalogOutput(v); zbFan.reportAnalogOutput(); inPublish = false; }
static void pubSetHum(int v)    { vHum = v;   stHum = millis();   inPublish = true; zbHum.setAnalogOutput(v); zbHum.reportAnalogOutput(); inPublish = false; }

// ---------- Zigbee <-> state ----------
static void zigbeeTick() {
  if (!zbUp) { zFan = zHum = zParty = zMode = -1; zHb = false; return; }
  int v;
  if (zHb) {
    zHb = false; hbLast = millis(); hbArmed = true;
    Serial.printf("#HB heartbeat received t=%lu\n", (unsigned long)hbLast);
    if (fellBack) { fellBack = false; setEspControl(true, fbFan, fbHum); Serial.println("#HB back -> ESP control resumed"); }
  }
  if ((v = zMode) >= 0)  { zMode = -1; if ((v == 1) != espControl) { fellBack = false; setEspControl(v == 1); } }   // equal = echo of our own publish: ignore
  if ((v = zFan) >= 0)   { zFan = -1;   if (espControl) { setTFan(v); Serial.printf("#ZB fan %d -> aa=%d\n", v, tFan); } else pubFan = -1; }
  if ((v = zHum) >= 0)   { zHum = -1;   if (espControl) { setTHum(v); Serial.printf("#ZB hum %d -> bb=%d\n", v, humToBB(tHum)); } else pubHum = -1; }
  if ((v = zParty) >= 0) { zParty = -1; if (espControl) { Serial.printf("#ZB party %d\n", v); partyWant = v; partyTries = 0; nextTapAt = 0; } }

  static uint32_t lastPub = 0;
  if (millis() - lastPub < 2000) return;
  lastPub = millis();
  // publish the REAL state (also resets a Zigbee write that was ignored in BG02 mode)
  pubSetMode(espControl);
  if (hv.mirror == 1 || hv.mirror == 2) { if (partyWant < 0) pubSetParty(hv.mirror == 1); }
  bool fanPend = espControl && hv.fanSet != tFan && millis() - tFanAt < 6000;
  bool humPend = espControl && hv.humSet != tHum && millis() - tHumAt < 6000;
  if (!fanPend && hv.fanSet >= 0 && hv.fanSet != pubFan) { pubFan = hv.fanSet; pubSetFan(hv.fanSet); }
  if (!humPend && hv.humSet >= 0 && hv.humSet != pubHum) { pubHum = hv.humSet; pubSetHum(constrain(hv.humSet, HUM_MIN, HUM_MAX)); }
  static uint32_t lastRep = 0;
  if (millis() - lastRep < 30000) return;
  lastRep = millis();
  if (!isnan(hv.extrT)) zbClimate.setTemperature(hv.extrT);
  if (hv.extrH >= 0) zbClimate.setHumidity(hv.extrH);
  zbClimate.report();
  if (!isnan(hv.outdoor)) { zbOutdoor.setTemperature(hv.outdoor); zbOutdoor.report(); }
  if (hv.actFan >= 0) { zbActFan.setAnalogInput(hv.actFan); zbActFan.reportAnalogInput(); }
  if (hv.status >= 0) { zbStatus.setAnalogInput(hv.status); zbStatus.reportAnalogInput(); }
  if (hv.opMode >= 0) { zbOpMode.setAnalogInput(hv.opMode); zbOpMode.reportAnalogInput(); }
}

// ---------- polling ----------
static void pollTick() {
  static uint32_t last = 0; static uint8_t i = 0;
  static const uint16_t dps[] = {DP_ACT_FAN, DP_FAN_SET, DP_HUM_SET, DP_STATUS, DP_OPMODE, DP_EXTR_T, DP_EXTR_H, DP_OUTDOOR};
  if (millis() < 5000 || millis() - last < 300) return;
  last = millis();
  sendGet(dps[i++ % (sizeof(dps) / sizeof(dps[0]))]);
}

static void printStat() {
  uint32_t now = millis();
  Serial.printf("#ST t=%lus mode=%s zb=%d fwdHB=%lu fwdBH=%lu drop=%lu skip=%lu fanSet=%d hum=%d act=%d st=%d op=%d mirror=%d tFan=%d tHum=%d nv=%d/%d hb=%s%lus%s ext=%.1f/%d out=%.1f bg=%d\n",
                (unsigned long)(now / 1000), espControl ? "ESP" : "BG02", zbUp ? 1 : 0, (unsigned long)cntHB, (unsigned long)cntBH, (unsigned long)cntDrop, (unsigned long)cntSkip,
                hv.fanSet, hv.humSet, hv.actFan, hv.status, hv.opMode, hv.mirror, tFan, tHum, nvFan, nvHum,
                hbArmed ? "" : "unarmed:", hbArmed ? (unsigned long)((now - hbLast) / 1000) : 0UL, fellBack ? "(fellback)" : "",
                hv.extrT, hv.extrH, hv.outdoor, bgPresent() ? 1 : 0);
}

// ---------- serial commands ----------
static void serialTick() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { line += c; continue; }
    line.trim();
    if (line.length()) {
      int n = line.substring(line.lastIndexOf(' ') + 1).toInt();
      if (line == "mode esp") { fellBack = false; setEspControl(true); }
      else if (line == "mode bg02") { fellBack = false; setEspControl(false); }
      else if (line == "party on") { partyWant = 1; partyTries = 0; nextTapAt = 0; }
      else if (line == "party off") { partyWant = 0; partyTries = 0; nextTapAt = 0; }
      else if (line.startsWith("fan ")) { if (espControl) setTFan(n); else Serial.println("#need mode esp"); }
      else if (line.startsWith("hum ")) { if (espControl) setTHum(n); else Serial.println("#need mode esp"); }
      else if (line == "st") printStat();
      else if (line == "hb") zHb = true;
      else if (line.startsWith("hbto ")) { hbTimeoutS = n; Serial.printf("#HB timeout %lu s\n", (unsigned long)hbTimeoutS); }
      else if (line == "nv") Serial.printf("#NV fan=%d hum=%d hdr=%02X %02X %02X %02X %02X %02X dirty=%d\n", nvFan, nvHum, hdrSaved[0], hdrSaved[1], hdrSaved[2], hdrSaved[3], hdrSaved[4], hdrSaved[5], nvDirty);
      else if (line == "nvclear") { prefs.clear(); nvFan = nvHum = -1; Serial.println("#NV cleared"); }
      else if (line == "zb reset") Zigbee.factoryReset();
      else Serial.println("#?");
    }
    line = "";
  }
}

static uint32_t lastStat = 0;
static bool bootDecided = false;
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  delay(1500);
  Serial.printf("#BOOT HVAC gateway step3 v19 (option B + NVS + boot logic + heartbeat + diagnostics) reset_reason=%d\n", (int)esp_reset_reason());
  prefs.begin("hvac", false);
  nvFan = prefs.getShort("fan", -1); nvHum = prefs.getShort("hum", -1);
  if (prefs.getBytesLength("hdr") == 6) { prefs.getBytes("hdr", hdrSaved, 6); memcpy(lFirst, hdrSaved, 6); }
  Serial.printf("#NV loaded fan=%d hum=%d hdr=%02X %02X %02X %02X %02X %02X\n", nvFan, nvHum, lFirst[0], lFirst[1], lFirst[2], lFirst[3], lFirst[4], lFirst[5]);
  pinMode(BOOT_PIN, INPUT_PULLUP);
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  pinMode(CAN1_INT, INPUT_PULLUP); pinMode(CAN2_INT, INPUT_PULLUP);
  xTaskCreate(zigbeeTask, "zb", 12288, NULL, 5, NULL);   // start Zigbee first: independent of the CAN side
  while (!initBoth()) { Serial.println("#INIT retry"); delay(2000); }
  Serial.println("#MODE BG02 control (default, repeater) - decision in 12 s");
}

static uint32_t loopMaxMs = 0;
void loop() {
  { static uint32_t lastLoop = 0; uint32_t n = millis(); if (lastLoop) { uint32_t g = n - lastLoop; if (g > loopMaxMs) loopMaxMs = g; if (g > 300) Serial.printf("#SLOW loop gap %lu ms at t=%lu\n", (unsigned long)g, (unsigned long)n); } lastLoop = n; }
  // BOOT button held 3 s = Zigbee factory reset (forget network) and reboot
  static uint32_t btnT = 0;
  if (digitalRead(BOOT_PIN) == LOW) { if (!btnT) btnT = millis(); else if (millis() - btnT > 3000) { Serial.println("#ZB factory reset"); delay(300); Zigbee.factoryReset(); } } else btnT = 0;
  service(CAN_H, CAN_B, true);
  service(CAN_B, CAN_H, false);
  serialTick();
  streamTick();
  controlTick();
  pollTick();
  zigbeeTick();
  heartbeatTick();
  nvTick();
  uint32_t now = millis();
  if (!bootDecided && now > BOOT_DECIDE_MS) {          // boot logic: no BG02 on the bus -> take over from the stored targets
    bootDecided = true;
    if (!bgPresent()) { Serial.println("#BOOT no BG02 seen -> ESP control from stored targets"); setEspControl(true, nvFan >= 0 ? max(nvFan, 15) : -1, nvHum); }
    else Serial.println("#BOOT BG02 present -> repeater");
  }
  if (now - lastStat >= 30000) {
    lastStat = now;
    printStat();
    Serial.printf("#DIAG loopmax=%lums heap=%u minheap=%u eflgH=%02X eflgB=%02X\n", (unsigned long)loopMaxMs, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(), CAN_H.getError(), CAN_B.getError()); loopMaxMs = 0;
    if (CAN_H.getError() & 0x20) { Serial.println("#BUSOFF H reinit"); initController(CAN_H); }
    if (CAN_B.getError() & 0x20) { Serial.println("#BUSOFF B reinit"); initController(CAN_B); }
  }
}
