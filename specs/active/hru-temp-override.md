# Feature Spec: temperature sensor override for the HRU 250/300

Status: Active
Owner:
Related ADR(s): [ADR-0005](../../docs/adr/ADR-0005-mqtt-integration-design.md) (new command and topic, decision unchanged)

## Summary

The HRU 250/300 can use a given value instead of one of its temperature sensors (manual operation, message 4F30). It lets the unit work with external sensors, for example in the duct work, and keeps it running normally when one of its own sensors is defective. The add-on makes it available over MQTT for the eight temperature sensors.

- Set on `<base>/cmd`: `{"temp_override":"blend","temp_override_value":5.0}`
- Release: `{"temp_override":"blend","temp_override_release":true}`, `all` releases every sensor
- Sensors, 4F30 index 1 to 8: `return`, `outside`, `supply`, `cec`, `blend`, `blend_heated`, `waste`, `waste_heated`
- State on `<base>/tempoverride` (retained): `{"hold_time":600,"seconds_left":594,"sensors":{"blend":{"override":true,"value":5}},"error":""}`

The unit has one countdown for all overrides (4F30 index 0, the hold time). When it ends, the unit uses its own sensors again. The add-on writes the hold time with every set command and never repeats an override by itself, so the sender has to send a value again within the hold time. A hold time of 0 has no countdown.

## Acceptance Criteria

- [x] `itho_4f30` (off by default) and `itho_4f30_hold` (0 to 3600 s, default 600) are in the system settings. An empty or invalid hold time keeps the old value, because 0 is indefinite
- [x] On another device, for an unknown sensor, for a value outside -20 to 70 °C, or for a new value with the setting off, the command gets a fail response with the reason and nothing goes to the unit
- [x] The hold time is confirmed by the unit before the override is sent. The unit starts with hold time 0, so in the other order a lost message would leave an override without an end
- [x] The add-on sends nothing between commands except queries
- [x] Commands for all eight sensors sent right after each other all reach the unit. They are sent in one I2C job that is never dropped, and `error` names each sensor whose last command was not confirmed
- [x] A release leaves overrides of fans and valves alone
- [x] A release is only sent, or sent again, when the sensor was just read as on. A second release of the same sensor can stop the countdown of the other overrides
- [x] Switching `itho_4f30` off releases the sensor overrides. The add-on repeats this every 30 s until the unit has confirmed it. A release over MQTT is accepted while the setting is off
- [x] The state topic shows an override that ended by itself after the next status poll

## Architecture Impact

- MQTT: new command keys on `<base>/cmd` and a new topic `<base>/tempoverride`. Existing topics do not change. No REST endpoint
- Config: two new keys in the system config

## Risks

- A wrong value can switch off the frost protection or disturb the bypass and flow control. Off by default, with a warning in the settings, on the API page and in the manual
- One countdown for all sensors: a value for one sensor also keeps an old value of another sensor in use
- The unit adds 1 to a count for each override message with enable 1 and subtracts 1 for each with enable 0, whether or not that override was on. When a release brings the count to 0, the countdown stops and the other overrides stay on. Seen in a simulation. The add-on avoids it, but another I2C master that releases an override that is off can still cause it. The next set command starts the countdown again
- After a change of the hold time from 0 to another value, an active override keeps running without an end until the next value is sent
- The unit does not reply for up to 1.5 s while it handles its own messages, and these can take the place of a reply. Measured on an HRU 300 ECO: 21 of 79 queries failed, up to 4 in a row. A message is tried up to 10 times, 300 ms apart, about 4 s. Other I2C jobs wait during that time
- A power cycle of the unit always clears all overrides. A restart of the add-on alone, such as a firmware update, does not. The add-on reads all sensors after a start when the setting is on
- A restart of the add-on also ends the repeated release after the setting is switched off
- While overrides are on, every status poll has one extra query plus one per sensor

## Test Requirements

- [x] Native unit test `test_native_i2c_service`: frames, reply, range, sensor names
- [x] Native unit test `test_native_config`: defaults and hold time validation
- [x] Live, manual on an HRU 300 ECO (fw 10): all eight sensors at once, negative value, end of the hold time, release, indefinite, switching the setting off
- [x] Live, manual: refused commands change nothing on the unit, also with the setting off
- [x] Simulated unit, not in the repo: refusal reasons, the repeated release, `error`, an override that ends by itself, and a release while a fan and a valve override are on
- [x] Simulated unit, not in the repo: a release with up to 30% of the messages and replies lost never stops the countdown of another override
- [ ] Live, automated: `tests/mqtt/test_mqtt_responses.py`, refused commands only. Written, not run yet
- [ ] Not tested live: a release while a fan or valve override is on, and the messages on `<base>/tempoverride` and `<base>/cmd/response`

## Rollback Strategy

Safe to `git revert`. Release the overrides first when the hold time is 0, or power cycle the unit. Older firmware ignores the two config keys.

## Related Components

`main/ithodevice/SensorOverride.{h,cpp}`, `main/ithodevice/i2c_service.h`, `main/api/WebAPIv2.cpp` (`processSetTempOverride`), `main/api/MqttAPI.cpp`, `main/tasks/task_mqtt.cpp`, `main/tasks/task_syscontrol.cpp`, `main/websocket.cpp`, `main/config/SystemConfig.{h,cpp}`, `main/webroot_source/controls_js_sources/{html_systemsettings_start.html,html_api.html,javascript.js}`
