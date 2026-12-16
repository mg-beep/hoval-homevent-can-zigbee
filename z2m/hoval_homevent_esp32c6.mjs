// Zigbee2MQTT (2.x) external converter for the Hoval HomeVent CAN-Zigbee gateway (ESP32-C6).
// Install: copy to <z2m data dir>/external_converters/ (keep only ONE version: same fingerprint),
//          set `advanced.enable_external_js: true` if required by your Z2M version, restart Z2M, then permit join.
// Read-only property names: fan_actual, status_vent, mode_op. Endpoint ids = EP_* defines in the sketch.
import {onOff, temperature, humidity, numeric, forceDeviceType} from 'zigbee-herdsman-converters/lib/modernExtend';

export default {
    fingerprint: [{modelID: 'HOVAL-HV-C6', manufacturerName: 'DIY'}],
    model: 'HOVAL-HV-C6',
    vendor: 'DIY',
    description: 'ESP32-C6 gateway for Hoval HomeVent (fan, humidity setpoint, party, mode, sensors, heartbeat)',
    endpoint: () => ({fan: 1, humidity: 2, party: 3, esp_control: 4, extract: 5, outdoor: 6, actual: 7, vent: 8, op: 9, heartbeat: 10}),
    extend: [
        forceDeviceType({type: 'Router'}),
        // EP1/EP2: analog outputs = numeric sliders; ranges as in the firmware (FAN_MIN..FAN_MAX, HUM_MIN..HUM_MAX)
        numeric({name: 'setpoint', cluster: 'genAnalogOutput', attribute: 'presentValue', unit: '%',
            description: 'Fan setpoint %, 0 = standby (BG02 aa byte). Only effective in ESP control.',
            access: 'ALL', valueMin: 0, valueMax: 100, valueStep: 1, endpointNames: ['fan']}),
        numeric({name: 'setpoint', cluster: 'genAnalogOutput', attribute: 'presentValue', unit: '%',
            description: 'Humidity setpoint %, 35..65 (BG02 slider range). Only effective in ESP control.',
            access: 'ALL', valueMin: 35, valueMax: 65, valueStep: 1, endpointNames: ['humidity']}),
        // EP10: heartbeat, write a CHANGING value 0..100 every 30 min; 3 h without it = Zigbee link considered lost
        numeric({name: 'setpoint', cluster: 'genAnalogOutput', attribute: 'presentValue',
            description: 'Heartbeat from HA (write a changing value 0..100 every 30 min). 3 h without heartbeat: ESP control falls back to the BG02 if one is connected.',
            access: 'ALL', valueMin: 0, valueMax: 100, valueStep: 1, endpointNames: ['heartbeat']}),
        // EP3/EP4: party switch and "ESP control" (ON) / "BG02 control" (OFF) switch
        onOff({endpointNames: ['party', 'esp_control'], powerOnBehavior: false}),
        // EP5: extract temp + humidity, EP6: outdoor temp
        temperature({endpointNames: ['extract', 'outdoor']}),
        humidity({endpointNames: ['extract']}),
        // EP7..9: read-only analog inputs
        numeric({name: 'fan', cluster: 'genAnalogInput', attribute: 'presentValue', unit: '%',
            description: 'Actual fan modulation (dp 38606)', access: 'STATE_GET', endpointNames: ['actual']}),
        numeric({name: 'status', cluster: 'genAnalogInput', attribute: 'presentValue',
            description: 'Ventilation status (dp 39652): 0 off, 1 normal, 2 VOC, 3 humidity, 4 frost protection, 5 CoolVent, 6 fault, 7 summer humidity, 8 stop',
            access: 'STATE_GET', endpointNames: ['vent']}),
        numeric({name: 'mode', cluster: 'genAnalogInput', attribute: 'presentValue',
            description: 'Operating mode (dp 40650): 0 standby, 1 week1, 2 week2, 4 constant, 5 eco',
            access: 'STATE_GET', endpointNames: ['op']}),
    ],
    meta: {multiEndpoint: true},
};
