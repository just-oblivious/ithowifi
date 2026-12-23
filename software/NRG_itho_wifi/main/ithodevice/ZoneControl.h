#pragma once

// HRU 250/300 Duo Zone: mode, demand and CO2 of the living and sleeping zone over I2C, without RF.
//
// The fan and the RF bridge each keep their own copy of a zone's mode and demand. The wall remotes show and change the
// one of the bridge, the fan acts on its own. So a command goes to both: to the bridge first, which confirms it, and
// then to the fan, which does not. What the remotes and RF sensors ask for is read from the bridge every 30 s, and
// changes are also picked up from the bus when they happen. The last one wins, whoever it is.
//
// The fan has no timeout: a zone stays as it is until the next command. Only the bridge can end a timer, so the fan gets
// a timer after the bridge has confirmed it, and not at all without that.
//
// Needs an add-on with I2C sniffer, see ZoneTunnel.h.

#include <ArduinoJson.h>
#include <cstdint>

extern bool updateMQTTzones;

// Why a command is not possible now, nullptr when it is
const char *zoneControlUnavailable();
// Queue a command, -1 leaves the mode or demand as it is. zone and mode code: see zone_frames.h. minutes: only for
// MODE_TIMER.
void zoneControlSet(uint8_t zone, int mode, int demand, int minutes = 0);

// Runs from the system control loop, queues at most one I2C job at a time
void zoneControlLoop();

// Fills root with the state of a zone:
//   mode       "low", "medium", "high", "auto", "autonight", "timer" or another mode that a remote can select
//   timer      minutes left according to the bridge, 0 without a timer, null when not known
//   demand     percent, null without one. The fan only uses it in auto and autonight
//   co2        ppm from the zone's CO2 sensor, null without one
//   source     "addon" when the mode or demand that changed last came from the add-on, otherwise "remote"
//   bridge_ok  false when the bridge has not confirmed the last command or the last reads failed
//   age        seconds since the last successful read
// Returns false when nothing is known yet.
bool getZoneJSON(uint8_t zone, JsonObject root);
