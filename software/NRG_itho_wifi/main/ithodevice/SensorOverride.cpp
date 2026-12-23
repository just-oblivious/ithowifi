// HRU 250/300 temperature sensor override. See SensorOverride.h for what and when.

#include "SensorOverride.h"

#include "IthoDevice.h"
#include "i2c_service.h"
#include "globals.h"
#include "managers/I2CManager.h"
#include "sys_log.h"

#include <string>

bool updateMQTTtempOverride = false;

namespace
{
  // While the unit handles its own messages it does not reply for up to 1.5 s, and its 4F3A
  // messages to 0x80 can take the place of the reply. Together these are about 4 s.
  constexpr int ATTEMPTS = 10;
  constexpr uint32_t RETRY_DELAY_MS = 300;

  // Commands not sent yet. One job sends all of them, so a command for every sensor does not fill the I2C queue.
  portMUX_TYPE pendingMux = portMUX_INITIALIZER_UNLOCKED;
  uint8_t pendingSet = 0;
  uint8_t pendingRelease = 0;
  int16_t pendingValues[i2csvc::TEMP_SENSOR_COUNT]{};

  // Sensors to read back. All of them at start: overrides stay on when only the add-on restarts.
  uint8_t watched = 0xFF;

  // itho_4f30 was switched off and the unit has not confirmed the release of all sensors yet
  volatile bool releaseAfterOff = false;
  uint32_t lastReleaseTry = 0;
  constexpr uint32_t RELEASE_RETRY_MS = 30000;

  // Last state read from the unit, guarded by ithoStatusMutex
  uint8_t known = 0;
  uint8_t active = 0;
  int16_t values[i2csvc::TEMP_SENSOR_COUNT]{};
  uint32_t secondsLeft = 0;
  uint8_t failed = 0; // sensors whose last command was not confirmed

  void store(const i2csvc::ManualOpItem &item)
  {
    if (xSemaphoreTake(ithoStatusMutex, pdMS_TO_TICKS(100)) != pdTRUE)
      return;
    if (item.index == 0)
      secondsLeft = item.enabled ? item.value : 0; // without an active override the value is the hold time
    else
    {
      const uint8_t bit = 1 << (item.index - 1);
      known |= bit;
      active = item.enabled ? active | bit : active & ~bit;
      values[item.index - 1] = static_cast<int16_t>(item.value);
    }
    xSemaphoreGive(ithoStatusMutex);
  }

  std::string sensorNames(uint8_t mask)
  {
    std::string names;
    for (uint8_t i = 0; i < i2csvc::TEMP_SENSOR_COUNT; i++)
    {
      if (!(mask & (1 << i)))
        continue;
      if (!names.empty())
        names += ", ";
      names += i2csvc::tempSensorNames[i];
    }
    return names;
  }

  // Send one 4F30 message until the reply is about the same item and passes the check
  template <typename Check>
  bool exchange(uint8_t type, const uint8_t *data, size_t len, i2csvc::ManualOpItem &item, Check check, int attempts = ATTEMPTS)
  {
    uint8_t frame[i2csvc::MANUAL_OP_LEN + 7];
    const size_t n = i2csvc::buildFrame(frame, sizeof(frame), 0x82, i2csvc::CLASS_MANUAL_OP, type, data, len);
    for (int i = 0; n && i < attempts; i++)
    {
      if (i > 0)
        vTaskDelay(pdMS_TO_TICKS(RETRY_DELAY_MS));
      uint8_t rx[I2C_SLAVE_RX_BUF_LEN]{};
      const i2csvc::Reply r = i2csvc::parseReply(rx, sendI2cQuery(frame, n, rx, I2C_CMD_OTHER));
      if (r.ok && i2csvc::decodeManualOp(r.payload, r.len, item) && item.index == data[0] && check(item))
      {
        store(item);
        return true;
      }
    }
    return false;
  }

  bool readItem(uint8_t index, i2csvc::ManualOpItem &item)
  {
    return exchange(i2csvc::TYPE_QUERY, &index, 1, item, [index](const i2csvc::ManualOpItem &r)
                    { return index == 0 || r.datatype == i2csvc::DATATYPE_TEMP; });
  }

  bool writeHoldTime(uint16_t hold)
  {
    uint8_t data[i2csvc::MANUAL_OP_LEN];
    i2csvc::manualOpWrite(data, 0, hold, true);
    i2csvc::ManualOpItem item;
    // the reply has the seconds left, so it can already be lower
    return exchange(i2csvc::TYPE_WRITE, data, sizeof(data), item, [hold](const i2csvc::ManualOpItem &r)
                    { return hold == 0 ? r.value == 0 : r.value > 0 && r.value <= hold; });
  }

  bool enableSensor(uint8_t index, int16_t raw)
  {
    uint8_t data[i2csvc::MANUAL_OP_LEN];
    i2csvc::manualOpWrite(data, index, static_cast<uint16_t>(raw), true);
    i2csvc::ManualOpItem item;
    return exchange(i2csvc::TYPE_WRITE, data, sizeof(data), item, [raw](const i2csvc::ManualOpItem &r)
                    { return r.enabled && static_cast<int16_t>(r.value) == raw; });
  }

  // The unit counts every release, also of a sensor that is already off. At 0 it stops the countdown,
  // and the other overrides then stay on. So only send a release when the sensor was just read as on.
  bool releaseSensor(uint8_t index)
  {
    uint8_t data[i2csvc::MANUAL_OP_LEN];
    i2csvc::manualOpWrite(data, index, 0, false);
    i2csvc::ManualOpItem item;
    for (int i = 0; i < ATTEMPTS; i++)
    {
      if (!readItem(index, item))
        return false;
      if (!item.enabled)
        return true;
      if (exchange(i2csvc::TYPE_WRITE, data, sizeof(data), item, [](const i2csvc::ManualOpItem &r)
                   { return !r.enabled; }, 1))
        return true;
      vTaskDelay(pdMS_TO_TICKS(RETRY_DELAY_MS)); // the reply may be lost, read before the next try
    }
    return false;
  }

  // Both return the sensors that failed

  uint8_t setSensors(uint8_t mask, const int16_t (&raw)[i2csvc::TEMP_SENSOR_COUNT])
  {
    // Hold time first: the unit starts with 0, so an override without it would stay on
    if (!writeHoldTime(systemConfig.itho_4f30_hold))
      return mask;
    uint8_t notSet = 0;
    i2csvc::ManualOpItem item;
    for (uint8_t index = 1; index <= i2csvc::TEMP_SENSOR_COUNT; index++)
    {
      const uint8_t bit = 1 << (index - 1);
      if (!(mask & bit))
        continue;
      if (!readItem(index, item))
      {
        notSet |= bit;
        continue;
      }
      watched |= bit;
      if (!enableSensor(index, raw[index - 1]))
        notSet |= bit;
    }
    return notSet;
  }

  uint8_t releaseSensors(uint8_t mask)
  {
    i2csvc::ManualOpItem item;
    watched |= mask;
    if (!readItem(0, item)) // no contact, do not try every sensor
      return mask;
    uint8_t notReleased = 0;
    for (uint8_t index = 1; index <= i2csvc::TEMP_SENSOR_COUNT; index++)
    {
      const uint8_t bit = 1 << (index - 1);
      if (!(mask & bit))
        continue;
      if (releaseSensor(index))
        watched &= ~bit;
      else
        notReleased |= bit;
    }
    return notReleased;
  }

  void sendPending()
  {
    int16_t raw[i2csvc::TEMP_SENSOR_COUNT];
    portENTER_CRITICAL(&pendingMux);
    const uint8_t set = pendingSet;
    const uint8_t release = pendingRelease;
    memcpy(raw, pendingValues, sizeof(raw));
    pendingSet = 0;
    pendingRelease = 0;
    portEXIT_CRITICAL(&pendingMux);

    uint8_t notConfirmed = 0;
    if (release)
      notConfirmed |= releaseSensors(release);
    if (release == 0xFF && !notConfirmed)
      releaseAfterOff = false;
    if (set && systemConfig.itho_4f30 == 1)
      notConfirmed |= setSensors(set, raw);
    i2csvc::ManualOpItem item;
    readItem(0, item);

    if (notConfirmed)
      W_LOG("I2C: sensor override not confirmed: %s", sensorNames(notConfirmed).c_str());
    if (xSemaphoreTake(ithoStatusMutex, portMAX_DELAY) == pdTRUE)
    {
      failed = (failed & ~(set | release)) | notConfirmed;
      xSemaphoreGive(ithoStatusMutex);
    }
    updateMQTTtempOverride = true;
  }

  // The last command for a sensor counts
  void addPending(uint8_t set, uint8_t release, int16_t raw)
  {
    portENTER_CRITICAL(&pendingMux);
    const bool queued = pendingSet || pendingRelease;
    pendingSet = (pendingSet & ~release) | set;
    pendingRelease = (pendingRelease & ~set) | release;
    for (uint8_t i = 0; i < i2csvc::TEMP_SENSOR_COUNT; i++)
      if (set & (1 << i))
        pendingValues[i] = raw;
    portEXIT_CRITICAL(&pendingMux);
    // Not i2cQueueAddCmd: that drops the job when the queue is full. This adds one job at most.
    if (!queued)
      i2cManager.queueAdd(sendPending);
  }
} // namespace

bool isHru250300Device()
{
  return currentIthoDeviceGroup() == 0x07 && currentIthoDeviceID() == 0x01;
}

void sensorOverrideSet(uint8_t index, int16_t raw)
{
  addPending(1 << (index - 1), 0, raw);
}

void sensorOverrideRelease(uint8_t mask)
{
  addPending(0, mask, 0);
}

void sensorOverrideSettingChanged()
{
  if (systemConfig.itho_4f30 == 1)
    watched = 0xFF; // the next poll reads them
  lastReleaseTry = millis() - RELEASE_RETRY_MS;
  releaseAfterOff = systemConfig.itho_4f30 != 1;
}

void sensorOverrideReleaseAfterOff()
{
  if (!releaseAfterOff || !isHru250300Device() || millis() - lastReleaseTry < RELEASE_RETRY_MS)
    return;
  lastReleaseTry = millis();
  sensorOverrideRelease(0xFF);
}

bool sensorOverridePollEnabled()
{
  return systemConfig.itho_4f30 == 1 && watched != 0 && isHru250300Device();
}

void sendQuerySensorOverride()
{
  i2csvc::ManualOpItem item;
  if (!readItem(0, item))
    return; // next poll
  for (uint8_t index = 1; index <= i2csvc::TEMP_SENSOR_COUNT; index++)
  {
    const uint8_t bit = 1 << (index - 1);
    if ((watched & bit) && readItem(index, item) && !item.enabled)
      watched &= ~bit;
  }
  updateMQTTtempOverride = true;
}

bool getSensorOverrideJSON(JsonObject root)
{
  if (xSemaphoreTake(ithoStatusMutex, pdMS_TO_TICKS(100)) != pdTRUE)
    return false;
  const bool any = known != 0 || failed != 0;
  root["hold_time"] = systemConfig.itho_4f30_hold;
  if (active && secondsLeft > 0)
    root["seconds_left"] = secondsLeft;
  else
    root["seconds_left"] = nullptr;
  JsonObject sensors = root["sensors"].to<JsonObject>();
  for (uint8_t i = 0; i < i2csvc::TEMP_SENSOR_COUNT; i++)
  {
    if (!(known & (1 << i)))
      continue;
    JsonObject s = sensors[i2csvc::tempSensorNames[i]].to<JsonObject>();
    const bool on = active & (1 << i);
    s["override"] = on;
    if (on)
      s["value"] = values[i] / 10.0;
  }
  root["error"] = failed ? "not confirmed: " + sensorNames(failed) : std::string();
  xSemaphoreGive(ithoStatusMutex);
  return any;
}
