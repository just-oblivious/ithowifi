#pragma once

// HRU 250/300: override of the temperature sensors with manual operation (0x4F30).
//
// The unit uses the override value instead of its own sensor until it is released, the unit
// restarts or the hold time runs out. The hold time is one countdown in the unit for all
// overrides together, 0 = no countdown. It is written with every set command and only then:
// the add-on never extends an override by itself.
//
// All functions with I2C traffic run from the I2C queue.

#include <cstdint>
#include <ArduinoJson.h>

extern bool updateMQTTtempOverride;

bool isHru250300Device();

// Queue a command. mask: bit n = 4F30 index n + 1
void sensorOverrideSet(uint8_t index, int16_t raw);
void sensorOverrideRelease(uint8_t mask);

// itho_4f30 changed: on = read the current state, off = release the sensor overrides that are on
void sensorOverrideSettingChanged();
// Runs from the system control loop: with an indefinite hold time nothing else ends the overrides,
// so the release is repeated until the unit has confirmed it
void sensorOverrideReleaseAfterOff();

// Read back the overrides that are on; nothing to do when none are
bool sensorOverridePollEnabled();
void sendQuerySensorOverride();

// Fills root with the last state read from the unit:
//   hold_time    the setting in seconds, 0 = indefinite
//   seconds_left until all overrides end, null without a countdown
//   sensors      {"blend":{"override":true,"value":5.0}, ...}, the sensors read so far
//   error        the sensors whose last command the unit did not confirm, empty when there are none
// Returns false when nothing was read yet or the status mutex could not be taken.
bool getSensorOverrideJSON(JsonObject root);
