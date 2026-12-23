# Feature Spec: zone mode and demand over I2C for the HRU 250/300 Duo Zone

Status: Active
Owner:
Related ADR(s): [ADR-0005](../../docs/adr/ADR-0005-mqtt-integration-design.md) and [ADR-0006](../../docs/adr/ADR-0006-rest-api-v2-logic-routing-split.md) (new command, topics and endpoint, decisions unchanged)

## Summary

A Duo Zone unit has a living and a sleeping zone, each with a mode and a demand. Until now the add-on could only control them over RF. This feature reads and writes both over I2C, and reads the CO2 of each zone.

- Command on `<base>/cmd` or `POST /api/v2/duozone`: `{"zone":"living","zonemode":"high"}`, `{"zone":"sleeping","zonemode":"auto","zonedemand":45}`
- Timer: `{"zone":"living","zonetimer":10}`, or 20 or 30 minutes. High speed, then auto
- Modes: `low`, `medium`, `high`, `auto`, `autonight`. Demand in whole percent, which the unit only uses in auto and autonight
- The whole house: `{"zone":"house","zonemode":"high"}`, with `low`, `high` and `auto`, or `zonetimer`, and `zonedemand`. It works next to the two zones: low for the house does not slow down a zone that needs more
- State on `<base>/zone/living`, `<base>/zone/sleeping` and `<base>/zone/house` (retained) and in `GET /api/v2/duozone`: `{"mode":"auto","timer":0,"demand":45,"co2":617,"source":"remote","bridge_ok":true,"age":0}`

The fan (0x82) and the RF bridge behind its display (0x80) each have their own copy of the mode and the demand. They exchange Modbus frames in message 4F3A. The fan acts on its own copy, the wall remotes show and change the one of the bridge. A mode goes to the bridge first, which confirms it, and then to the fan, which does not. The bridge refuses a demand from the add-on, so that only goes to the fan.

The fan does not end a timer of a zone itself. The bridge counts the minutes in register A035 down and then sets its mode to auto. So the add-on writes the minutes and the timer mode to the bridge, and sends the mode to the fan only when the bridge has confirmed both.

The house is node 2 of the bridge, the zones are 3 and 4. The fan runs a timer for the house itself. Its mode code alone means 10 minutes, so the add-on sends the minutes after the mode in the same frame. The bridge only gets the mode. The add-on counts the minutes left itself. For a timer from a remote for the house they are `null`. The fan puts the house in auto at the end.

Auto for the house, also at the end of its timer, puts both zones in auto. The fan does that. The bridge passes the auto button of a remote for the house on as medium, and the fan turns that into auto.

The house is the extract side of the unit, `EXTRA` in the zone menu of the display. The fan runs fast enough for the larger of the demand of the house and that of the two zones together, so a lower demand for the house changes nothing. 0 has the same effect as no demand, which is what the bridge reports for the house (FFFF).

The display sends every answer of the bridge to the fan. The add-on takes it from the I2C sniffer.

The debug page can send a custom Modbus frame through the tunnel and shows the answer (websocket `{"i2ctunnel":{"dest":128,"data":"03 03 A0 28 00 07"}}`).

## Acceptance Criteria

- [x] `itho_zonecontrol` is in the system settings and is off by default
- [x] `itho_zonedemand_hold` (0 to 1440 minutes, default 0, which is off) is in the system settings. Without a new `zonedemand` for that long, the fan gets the demand that the bridge has for the zone, or 0. Also once after a start of the add-on. An empty or invalid value keeps the old one
- [x] A command gets a fail response with the reason, and nothing goes to the unit, when the setting is off, on another device, without sniffer hardware, before the fan has polled the house and both zones, during zone set-up, and for an unknown zone, mode or demand
- [x] The code that builds the frames only accepts registers A028, A02E and A035 of nodes 2, 3 and 4, a demand of 0 to 100, the five mode codes, the timer code 0D, and 0, 10, 20 or 30 minutes. The house gets no autonight, and its minutes only go to the fan, after the mode. A035 only goes to the bridge. Other values can halt the fan
- [x] The add-on tries to write a mode to the bridge up to 8 times and then reads it back. The fan gets the mode in any case, except a timer. `bridge_ok` is false until the bridge has it
- [x] A timer that the bridge does not confirm is dropped, and the state goes back to the mode before it
- [x] Another mode from the add-on during a timer also sets the minutes in the bridge to 0
- [x] The state has the minutes left of a timer, as the bridge counts them. The add-on reads them every 30 s
- [x] The last one wins. The add-on takes over a change by a wall remote or sensor and does not undo it
- [x] A read of a zone goes out within 100 ms after the fan has moved on to the next node. The fan would otherwise store the answer as one of its settings
- [x] One I2C job does one exchange, so other jobs run in between
- [x] The debug command refuses the values that are known to halt the fan
- [x] A mode from a remote that the fan missed is sent to it again after the next read, within about 35 s. Not a timer, and not auto for the house, which would undo the modes of the zones after a restart of the fan
- [x] Live, house: low, high and auto from the add-on, and the buttons of the remote for the house
- [x] Live, house: a demand sent with `i2ctunnel` changes the fan speed when it asks for more than the zones do
- [x] Live, house: `zonedemand` 80 and 0
- [x] Live, house: a 20-minute timer with `zonetimer`, which the fan ends after 20 minutes. It also puts a zone on high back in auto
- [ ] Live: a demand that is not repeated ends after `itho_zonedemand_hold`
- [x] Live, living zone: a full 10-minute timer with `zonetimer`, a new timer during a timer, and another mode during a timer
- [x] Live on an HRU 300 ECO Duo Zone: all modes and a demand on both zones, and a button on a wall remote after a command

## Architecture Impact

- MQTT: new command keys on `<base>/cmd` and three new topics. REST: new endpoint `/api/v2/duozone`. Not in the Home Assistant discovery, which is frozen
- Config: one new key in the system config
- I2C sniffer: a callback can get every frame. While it is set the sniffer interrupt runs, also with the sniffer switched off

## Risks

- A wrong value halts the fan until its watchdog resets it. This also ends all temperature sensor overrides
- The sniffer interrupt waits through every message on the bus, up to 15 ms each. It runs all the time while the setting is on
- A read holds the I2C bus for up to 4.6 s, and the system control task waits as long
- The fan forgets the mode and the demand when it restarts. The add-on reads the mode from the bridge and sends it to the fan again every 5 minutes. It does not repeat a demand, because it cannot check whether that is still the last one. The state then shows a demand that the fan no longer has, until the home automation sends it again
- RF demands and commands to the same zones overwrite the values of this feature
- When a timer is over, the bridge tells the fan itself. If the fan misses that message, the zone stays at high until the next read by the add-on, or for good when zone control is off
- When the fan misses a timer from the remote for the house, the state keeps showing `timer` until the next button or command. The bridge shows the same then
- The fan has no timeout. A zone stays as it is when the home automation stops
- Flash: about 10 KB

## Test Requirements

- [x] Not in the repo: the frames against known ones and a 30-minute bus capture, and the state machine against a simulated fan and bridge that lose frames
- [x] Native unit test `test_native_zone_frames`: writable values, frames, answers, custom frames and the last-one-wins rule
- [x] Live, manual: modes, demand and autonight on both zones, buttons on the wall remote of the living zone, 20 mode writes in a row to the bridge

## Rollback Strategy

Switch the setting off, or `git revert`. Set both zones to auto with demand 0 first, because the unit keeps the last values. Older firmware ignores the config key.

## Related Components

`main/ithodevice/zone_frames.h`, `main/ithodevice/ZoneTunnel.{h,cpp}`, `main/ithodevice/ZoneControl.{h,cpp}`, `main/ithodevice/i2c_sniffer.{h,cpp}`, `main/ithodevice/IthoI2CDebug.cpp`, `main/api/WebAPIv2.cpp` (`processZoneCommand`), `main/api/WebAPIv2Rest.cpp`, `main/api/MqttAPI.cpp`, `main/tasks/task_mqtt.cpp`, `main/tasks/task_syscontrol.cpp`, `main/websocket.cpp`, `main/config/SystemConfig.{h,cpp}`, `main/webroot_source/controls_js_sources/{html_systemsettings_start.html,html_api.html,html_debug.html,javascript.js}`
