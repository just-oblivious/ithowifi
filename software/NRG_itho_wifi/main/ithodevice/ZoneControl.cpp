// HRU 250/300 Duo Zone mode and demand. See ZoneControl.h for what and why.

#include "ZoneControl.h"

#include "IthoDevice.h"
#include "ZoneTunnel.h"
#include "globals.h"
#include "managers/HardwareManager.h"
#include "managers/I2CManager.h"
#include "sys_log.h"

using namespace duozone;

bool updateMQTTzones = false;

namespace
{
  constexpr uint32_t READ_INTERVAL_MS = 30000;
  constexpr uint32_t REPAIR_INTERVAL_MS = 300000; // the fan forgets both values when it restarts
  constexpr uint32_t CHECK_DELAY_MS = 3000;       // read again after a mode change or a repair
  constexpr uint32_t FAN_REPEAT_MS = 1000;
  constexpr uint8_t READ_TRIES = 3;
  constexpr uint8_t WRITE_TRIES = 8;
  constexpr uint8_t FAN_SENDS = 2; // it does not confirm, and ignores a mode word it already has

  enum Reg : uint8_t
  {
    DEMAND,
    MODE,
    REG_COUNT
  };
  constexpr uint16_t regAddress[REG_COUNT]{REG_DEMAND, REG_MODE};
  constexpr uint16_t sameMask[REG_COUNT]{0xFFFF, 0x00FF};

  // Registers read in one go from REG_DEMAND on. A block with a register that the node does not have, or has no value
  // for, is refused as a whole, so the timer is left out then, then the CO2, and after that the two registers are read one by one.
  constexpr uint8_t blockSizes[]{REG_TIMER - REG_DEMAND + 1, REG_CO2 - REG_DEMAND + 1, REG_MODE - REG_DEMAND + 1, 1};

  struct Zone
  {
    Value values[REG_COUNT];
    bool fromAddon = false; // source of the last change
    uint16_t co2 = 0xFFFF;
    uint16_t minutes = 0xFFFF; // left of the timer
    uint32_t minutesAt = 0;    // house only: when that was, as nobody reports them after the start
    bool everRead = false;
    uint32_t lastRead = 0;
    bool readFailed = false;
    int pending[REG_COUNT]{-1, -1}; // commands not started yet
    int pendingMinutes = 0;         // with a pending MODE_TIMER
    uint32_t demandAt = 0;          // last command with a demand, or the start
    bool demandExpired = false;     // no command since then for the hold time

    // Only used by the jobs
    uint8_t block = 0; // index in blockSizes
    uint8_t readTries = 0;
    uint32_t nextRead = 0;
    uint32_t lastRepair = 0;
    bool repairCheck = false;
    uint16_t repairedMode = 0;
    struct
    {
      uint8_t left = 0;
      uint16_t value = 0;
      uint32_t due = 0;
    } fan[REG_COUNT]; // sends to the fan still to do
  };

  // The sniffer task, the web and MQTT tasks and the jobs all use the zones
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  Zone zones[ZONE_COUNT];
  uint8_t nodesSeen = 0; // zones that the fan has polled
  volatile bool zoneSetup = false;
  // The auto button of a remote for the house: the bridge reports medium, and the fan makes that auto
  bool houseMedium = false;       // the last report was medium
  bool houseMediumIsAuto = false; // the fan has done it, so the remote has no real medium

  // The command that is being carried out
  enum class Phase : uint8_t
  {
    idle,
    read,
    minutes,
    write,
    verify
  };
  struct
  {
    Phase phase = Phase::idle;
    uint8_t zone = 0;
    int todo[REG_COUNT]{-1, -1};
    int minutes = -1; // still to write to REG_TIMER: before a timer, or 0 after the mode that replaces one. Not for the house
    int houseMinutes = 0; // of the last house timer, which only the fan gets
    Reg reg = DEMAND;
    uint8_t tries = 0;
    Value before; // the mode and its source, to go back to when the bridge does not take a timer
    bool beforeFromAddon = false;
  } op;

  bool running = false;
  volatile bool stepQueued = false;
  uint32_t pauseStart = 0;
  uint32_t pauseMs = 0;
  bool startAgain = false;

  // For times that are set again regularly, it is wrong for those of more than 24 days ago
  bool isDue(uint32_t t) { return static_cast<int32_t>(millis() - t) >= 0; }

  bool isDuoZoneDevice()
  {
    return currentIthoDeviceGroup() == 0x07 && currentIthoDeviceID() == 0x01;
  }

  Value getValue(uint8_t zone, Reg reg)
  {
    portENTER_CRITICAL(&mux);
    const Value v = zones[zone].values[reg];
    portEXIT_CRITICAL(&mux);
    return v;
  }

  // Take over a value from the bus. The caller holds mux.
  Seen seen(uint8_t zone, Reg reg, uint16_t value, bool report)
  {
    Zone &z = zones[zone];
    const Seen result = reconcile(z.values[reg], value, report, sameMask[reg]);
    if (result == Seen::adopted)
    {
      z.fromAddon = z.values[reg].fromAddon;
      if (reg == MODE)
        z.minutes = 0xFFFF; // those of an older timer, the new ones come right after the mode
    }
    return result;
  }

  // ---------- listener, runs in the sniffer task ----------

  void takeReport(uint8_t node, uint16_t reg, uint16_t value)
  {
    const int zone = nodeZone(node);
    if (zone < 0)
      return;
    if (zone == HOUSE && reg == REG_TIMER && value == 0)
      return; // the bridge does not know the minutes of a house timer
    bool changed = false;
    portENTER_CRITICAL_SAFE(&mux);
    if (reg == REG_CO2)
    {
      changed = zones[zone].co2 != value;
      zones[zone].co2 = value;
    }
    else if (reg == REG_TIMER)
    {
      changed = zones[zone].minutes != value;
      zones[zone].minutes = value;
      zones[zone].minutesAt = millis();
    }
    else if (reg == REG_DEMAND)
      changed = seen(zone, DEMAND, value, true) != Seen::same;
    else if (reg == REG_MODE)
      changed = seen(zone, MODE, value, true) != Seen::same;
    portEXIT_CRITICAL_SAFE(&mux);
    if (changed)
      updateMQTTzones = true;
  }

  void onTunnelFrame(const TunnelFrame &t)
  {
    const uint8_t node = t.m[0];
    const uint8_t fn = t.m[1];
    if (t.toFan)
    {
      // The bridge tells the fan about a change by a remote or sensor
      if (fn == FN_REPORT && t.len >= 3 && t.len == 3 + 4u * t.m[2])
        for (size_t i = 3; i < t.len; i += 4)
        {
          const uint16_t reg = be16(t.m + i), value = be16(t.m + i + 2);
          if (nodeZone(node) == HOUSE && reg == REG_MODE)
          {
            houseMedium = (value & 0xFF) == MODE_MEDIUM;
            if (houseMedium && houseMediumIsAuto)
              continue; // the fan writes auto next
          }
          takeReport(node, reg, value);
        }
      return;
    }

    const int zone = nodeZone(node);
    if (zone < 0)
      return;
    nodesSeen |= 1 << zone;
    if (fn != FN_WRITE || t.len < 9 || t.len != 7u + t.m[6])
      return;
    const uint16_t reg = be16(t.m + 2);
    // The fan corrects a mode, for example of the other zone when one goes to autonight
    if (reg == REG_MODE)
    {
      if (zone == HOUSE && houseMedium && (be16(t.m + 7) & 0xFF) == MODE_AUTO)
        houseMediumIsAuto = true;
      takeReport(node, reg, be16(t.m + 7));
    }
    constexpr size_t setupPos = 7 + 2 * (REG_ZONE_SETUP - REG_FAN_STATUS);
    if (zone != HOUSE && reg == REG_FAN_STATUS && t.len >= setupPos + 2) // always 0 for the house
      zoneSetup = be16(t.m + setupPos) == 0;
  }

  // ---------- one exchange each ----------

  // Read a zone and take over what the bridge has. One try, twice as many requests when read one by one.
  bool readZone(uint8_t zone)
  {
    Zone &z = zones[zone];
    const uint8_t count = blockSizes[z.block];
    const uint8_t requests = count == 1 ? 2 : 1;
    uint16_t demand = 0, mode = 0, co2 = 0, minutes = 0;
    for (uint8_t i = 0; i < requests; i++)
    {
      uint8_t m[MAX_MODBUS];
      TunnelAnswer answer;
      const size_t n = buildRead(m, zoneNode(zone), i == 0 ? REG_DEMAND : REG_MODE, count);
      const TunnelResult result = tunnelRequest(m, n, z.readTries % 2 == 0, answer);
      const uint8_t code = result == TunnelResult::exception ? answer.parsed().m[2] : 0;
      if (count > 1 && (code == 2 || code == 5)) // no such register, or no value
      {
        z.block++;
        portENTER_CRITICAL(&mux);
        z.minutes = 0xFFFF; // from now on only from reports
        if (blockSizes[z.block] <= REG_CO2 - REG_DEMAND)
          z.co2 = 0xFFFF;
        portEXIT_CRITICAL(&mux);
        W_LOG("I2C: zone %s: block of %u registers refused by the bridge", zoneNames[zone], count);
      }
      if (result != TunnelResult::ok)
      {
        D_LOG("I2C: zone %s not read: %s", zoneNames[zone], tunnelResultText(result));
        return false;
      }
      const uint8_t *data = answer.parsed().m + 3;
      if (i == 0)
        demand = be16(data);
      else
        mode = be16(data);
      if (count > REG_MODE - REG_DEMAND)
        mode = be16(data + 2 * (REG_MODE - REG_DEMAND));
      if (count > REG_CO2 - REG_DEMAND)
        co2 = be16(data + 2 * (REG_CO2 - REG_DEMAND));
      if (count > REG_TIMER - REG_DEMAND)
        minutes = be16(data + 2 * (REG_TIMER - REG_DEMAND));
    }

    portENTER_CRITICAL(&mux);
    seen(zone, DEMAND, demand, false);
    const Seen modeSeen = seen(zone, MODE, mode, false);
    if (count > REG_CO2 - REG_DEMAND)
      z.co2 = co2;
    if (count > REG_TIMER - REG_DEMAND && (zone != HOUSE || minutes != 0)) // 0: not known for the house
    {
      z.minutes = minutes;
      z.minutesAt = millis();
    }
    // Not seen on the bus when it changed. The fan can have missed it too, or have got the repeat of an older command
    // after it: repair now.
    if (modeSeen == Seen::adopted && z.everRead)
      z.lastRepair = millis() - REPAIR_INTERVAL_MS;
    z.everRead = true;
    z.lastRead = millis();
    z.readFailed = false;
    portEXIT_CRITICAL(&mux);
    if (modeSeen == Seen::adopted)
      D_LOG("I2C: zone %s: mode %s", zoneNames[zone], modeName(mode & 0xFF).c_str());
    return true;
  }

  // Write a register of the bridge, once
  TunnelResult writeRegister(uint8_t zone, uint16_t reg, uint16_t value, uint8_t tryNr)
  {
    uint8_t m[MAX_MODBUS];
    TunnelAnswer answer;
    const size_t n = buildBridgeWrite(m, zone, reg, value);
    return n ? tunnelRequest(m, n, tryNr % 2 == 0, answer) : TunnelResult::invalid;
  }

  // Write the current mode of the add-on to the bridge, once
  TunnelResult writeBridge(uint8_t zone, uint8_t tryNr)
  {
    const uint16_t value = getValue(zone, MODE).value;
    const TunnelResult result = writeRegister(zone, REG_MODE, value, tryNr);
    if (result == TunnelResult::ok)
    {
      portENTER_CRITICAL(&mux);
      Value &v = zones[zone].values[MODE];
      if (v.value == value) // otherwise a remote was just faster
        v.unconfirmed = false;
      portEXIT_CRITICAL(&mux);
    }
    return result;
  }

  void sendToFanSoon(uint8_t zone, Reg reg, uint16_t value, uint8_t times)
  {
    auto &f = zones[zone].fan[reg];
    f.value = value;
    f.left = times;
    f.due = millis();
  }

  void readSoon(uint8_t zone, uint32_t delayMs)
  {
    zones[zone].readTries = 0;
    zones[zone].nextRead = millis() + delayMs;
  }

  // ---------- jobs, each returns true when it did something ----------

  bool stepFan()
  {
    for (uint8_t zone = 0; zone < ZONE_COUNT; zone++)
      for (uint8_t r = 0; r < REG_COUNT; r++)
      {
        auto &f = zones[zone].fan[r];
        if (f.left == 0 || !isDue(f.due))
          continue;
        if (getValue(zone, static_cast<Reg>(r)).value != f.value)
        {
          f.left = 0; // changed by a remote, which the fan already knows
          continue;
        }
        uint8_t m[MAX_MODBUS];
        const bool houseTimer = zone == HOUSE && r == MODE && (f.value & 0xFF) == MODE_TIMER;
        const size_t n = houseTimer ? buildHouseTimer(m, f.value, op.houseMinutes) : buildFanReport(m, zone, regAddress[r], f.value);
        if (houseTimer)
          takeReport(zoneNode(zone), REG_TIMER, op.houseMinutes);
        if (n && !tunnelSendToFan(m, n))
          W_LOG("I2C: zone %s: send to the fan failed", zoneNames[zone]);
        f.left--;
        f.due = millis() + FAN_REPEAT_MS;
        return true;
      }
    return false;
  }

  // Start with the next register of the command, or end it
  void nextWrite()
  {
    op.tries = 0;
    for (uint8_t r = 0; r < REG_COUNT; r++) // demand first, so that it is there when the mode becomes auto
    {
      if (op.todo[r] < 0)
        continue;
      if (r == MODE && op.minutes > 0) // the length first, so that the bridge has it when the timer starts
      {
        op.phase = Phase::minutes;
        return;
      }
      op.reg = static_cast<Reg>(r);
      op.phase = Phase::write;
      portENTER_CRITICAL(&mux);
      Zone &z = zones[op.zone];
      Value &v = z.values[r];
      const uint16_t value = r == MODE ? nextModeWord(bridgeValue(v), op.todo[r]) : op.todo[r];
      if (r == MODE)
      {
        op.before = v;
        op.beforeFromAddon = z.fromAddon;
        if (op.zone != HOUSE && op.todo[r] != MODE_TIMER && isTimerMode(bridgeValue(v) & 0xFF))
          op.minutes = 0; // or the bridge could end the new mode when the old timer is over
      }
      beginWrite(v, value);
      z.fromAddon = true;
      portEXIT_CRITICAL(&mux);
      op.todo[r] = value; // from here on the whole register, to see whether a remote changes it
      return;
    }
    if (op.minutes == 0)
    {
      op.phase = Phase::minutes;
      return;
    }
    op.phase = Phase::idle;
    for (uint8_t zone = 0; zone < ZONE_COUNT; zone++) // autonight changes the other zone too
      readSoon(zone, CHECK_DELAY_MS);
    updateMQTTzones = true;
  }

  // The bridge has the value or does not take it: now the fan
  void finishWrite(bool sendToFan)
  {
    if (sendToFan)
      sendToFanSoon(op.zone, op.reg, op.todo[op.reg], FAN_SENDS);
    op.todo[op.reg] = -1;
    nextWrite();
  }

  void retryLater()
  {
    pauseStart = millis();
    pauseMs = 50 + op.tries * 37 % 200; // not every time at the same point of the fan's polling
  }

  // Only the bridge can end the timer of a zone, so the fan does not get one that the bridge may not have
  void dropTimer()
  {
    W_LOG("I2C: zone %s: timer not confirmed by the bridge, dropped", zoneNames[op.zone]);
    portENTER_CRITICAL(&mux);
    Zone &z = zones[op.zone];
    if (z.values[MODE].unconfirmed && z.values[MODE].value == op.todo[MODE])
    {
      z.values[MODE] = op.before;
      z.fromAddon = op.beforeFromAddon;
    }
    portEXIT_CRITICAL(&mux);
    op.minutes = 0; // the bridge has them already
    finishWrite(false);
  }

  // The minutes of a timer: one try to write them
  void stepMinutes()
  {
    // A remote can have started a new timer after the add-on's mode, that one keeps its minutes
    const bool needed = op.minutes > 0 || !isTimerMode(getValue(op.zone, MODE).value & 0xFF);
    const TunnelResult result = needed ? writeRegister(op.zone, REG_TIMER, op.minutes, op.tries - 1) : TunnelResult::ok;
    if (result != TunnelResult::ok && result != TunnelResult::exception && op.tries < WRITE_TRIES)
    {
      retryLater();
      return;
    }
    if (result != TunnelResult::ok)
    {
      W_LOG("I2C: zone %s: timer of %d minutes not written: %s", zoneNames[op.zone], op.minutes, tunnelResultText(result));
      if (op.minutes > 0)
        op.todo[MODE] = -1;
    }
    else if (needed)
    {
      portENTER_CRITICAL(&mux);
      zones[op.zone].minutes = op.minutes;
      portEXIT_CRITICAL(&mux);
    }
    op.minutes = -1;
    nextWrite();
  }

  bool stepCommand()
  {
    if (op.phase == Phase::idle)
    {
      for (uint8_t zone = 0; zone < ZONE_COUNT && op.phase == Phase::idle; zone++)
      {
        portENTER_CRITICAL(&mux);
        for (uint8_t r = 0; r < REG_COUNT; r++)
        {
          op.todo[r] = zones[zone].pending[r];
          zones[zone].pending[r] = -1;
          if (op.todo[r] >= 0)
            op.phase = Phase::read;
        }
        op.minutes = zone != HOUSE && op.todo[MODE] == MODE_TIMER ? zones[zone].pendingMinutes : -1;
        if (zone == HOUSE && op.todo[MODE] == MODE_TIMER)
          op.houseMinutes = zones[zone].pendingMinutes;
        portEXIT_CRITICAL(&mux);
        op.zone = zone;
        op.tries = 0;
      }
      if (op.phase == Phase::idle)
        return false;
    }

    const char *name = zoneNames[op.zone];
    op.tries++;
    zones[op.zone].readTries = op.tries - 1;
    if (op.phase == Phase::read)
    {
      if (readZone(op.zone) || op.tries >= READ_TRIES)
        nextWrite();
      return true;
    }
    if (op.phase == Phase::minutes)
    {
      stepMinutes();
      return true;
    }

    const uint16_t value = op.todo[op.reg];
    const char *what = op.reg == MODE ? "mode" : "demand";
    const bool timer = op.zone != HOUSE && op.reg == MODE && (value & 0xFF) == MODE_TIMER; // one that the bridge has to end
    if (getValue(op.zone, op.reg).value != value)
    {
      N_LOG("I2C: zone %s: %s changed by a remote, command dropped", name, what);
      if (timer)
        op.minutes = 0;
      finishWrite(false);
      return true;
    }

    if (op.reg == DEMAND) // the bridge refuses a demand from the add-on, only the fan takes it
    {
      N_LOG("I2C: zone %s: demand %u to the fan", name, value);
      finishWrite(true);
      return true;
    }

    if (op.phase == Phase::write)
    {
      const TunnelResult result = writeBridge(op.zone, op.tries - 1);
      if (result == TunnelResult::ok)
      {
        N_LOG("I2C: zone %s: %s %04X confirmed by the bridge, try %u", name, what, value, op.tries);
        finishWrite(true);
      }
      else if (result == TunnelResult::exception)
      {
        W_LOG("I2C: zone %s: %s %04X refused by the bridge", name, what, value);
        if (timer)
          dropTimer();
        else
          finishWrite(true);
      }
      else if (op.tries >= WRITE_TRIES)
      {
        op.phase = Phase::verify; // the confirmation itself can be what got lost
        op.tries = 0;
      }
      else
        retryLater();
      return true;
    }

    if (readZone(op.zone) || op.tries >= READ_TRIES)
    {
      // Without a confirmation too, except for the timer of a zone: ventilation matters more than the display of a remote
      const Value v = getValue(op.zone, op.reg);
      if (timer && v.unconfirmed)
      {
        dropTimer();
        return true;
      }
      if (v.unconfirmed)
        W_LOG("I2C: zone %s: %s %04X not confirmed by the bridge", name, what, value);
      finishWrite(v.value == value);
    }
    return true;
  }

  // Everything after a successful periodic read
  void afterRead(uint8_t zone)
  {
    Zone &z = zones[zone];
    // The bridge lost a write, or it never arrived
    if (getValue(zone, MODE).unconfirmed)
      writeBridge(zone, 0);

    const Value mode = getValue(zone, MODE);
    // A button was pressed between the read and the repair: the fan can have the old mode
    const bool changed = z.repairCheck && mode.value != z.repairedMode;
    z.repairCheck = false;
    if (mode.unconfirmed || !(changed || millis() - z.lastRepair >= REPAIR_INTERVAL_MS))
      return;
    z.lastRepair = millis();
    if (!isSendableMode(mode.value & 0xFF)) // not a timer either: its end is up to the bridge, or for the house to the fan
      return;
    if (zone == HOUSE)
    {
      // Auto for the house also puts both zones in auto, so do not repeat it: after a restart the fan would undo their modes
      if ((mode.value & 0xFF) == MODE_AUTO)
        return;
      if ((mode.value & 0xFF) == MODE_MEDIUM && houseMediumIsAuto) // the fan missed the auto button
      {
        zoneControlSet(zone, MODE_AUTO, -1);
        return;
      }
    }
    // Not the demand: the bridge does not have the one of the add-on, and a remembered one can be out of date
    sendToFanSoon(zone, MODE, mode.value, 1);
    z.repairCheck = true;
    z.repairedMode = mode.value;
    readSoon(zone, CHECK_DELAY_MS);
  }

  // Without a new demand for the hold time, whoever sent them is gone: back to what the zone's own sensors ask for. Also
  // once after a start, as the fan can still have a demand from before it.
  void expireDemand(uint8_t zone)
  {
    const uint32_t hold = systemConfig.itho_zonedemand_hold * 60000UL;
    portENTER_CRITICAL(&mux);
    Zone &z = zones[zone];
    Value &v = z.values[DEMAND];
    const bool expired = hold && v.known && !z.demandExpired && z.pending[DEMAND] < 0 && millis() - z.demandAt >= hold;
    const uint16_t bridge = bridgeValue(v);
    const uint16_t demand = bridge <= 100 ? bridge : 0;
    if (expired)
    {
      z.demandExpired = true;
      if (v.fromAddon)
        z.fromAddon = false;
      v = Value();
      v.known = true;
      v.value = demand;
    }
    portEXIT_CRITICAL(&mux);
    if (!expired)
      return;
    N_LOG("I2C: zone %s: no new demand, back to %u", zoneNames[zone], demand);
    sendToFanSoon(zone, DEMAND, demand, FAN_SENDS);
  }

  bool stepRead()
  {
    for (uint8_t zone = 0; zone < ZONE_COUNT; zone++)
    {
      Zone &z = zones[zone];
      if (!isDue(z.nextRead))
        continue;
      if (readZone(zone))
      {
        readSoon(zone, READ_INTERVAL_MS);
        afterRead(zone);
      }
      else if (++z.readTries < READ_TRIES)
        return true;
      else
      {
        portENTER_CRITICAL(&mux);
        z.readFailed = true;
        portEXIT_CRITICAL(&mux);
        readSoon(zone, READ_INTERVAL_MS);
      }
      expireDemand(zone);
      updateMQTTzones = true;
      return true;
    }
    return false;
  }

  void step()
  {
    if (running && !zoneSetup && !stepFan() && !stepCommand())
      stepRead();
    stepQueued = false;
  }

  bool anythingToDo()
  {
    if (op.phase != Phase::idle)
      return true;
    for (const Zone &z : zones)
    {
      if (z.pending[DEMAND] >= 0 || z.pending[MODE] >= 0 || isDue(z.nextRead))
        return true;
      for (const auto &f : z.fan)
        if (f.left && isDue(f.due))
          return true;
    }
    return false;
  }

  void start()
  {
    portENTER_CRITICAL(&mux);
    for (Zone &z : zones)
    {
      z = Zone();
      z.nextRead = z.lastRepair = z.demandAt = millis();
    }
    portEXIT_CRITICAL(&mux);
    op.phase = Phase::idle;
    nodesSeen = 0;
    zoneSetup = houseMedium = houseMediumIsAuto = false;
  }
} // namespace

const char *zoneControlUnavailable()
{
  if (systemConfig.itho_zonecontrol != 1)
    return "zone control is off in the system settings";
  if (!isDuoZoneDevice())
    return "only for HRU 250/300 Duo Zone";
  if (!hardwareManager.isSnifferCapable())
    return "needs an add-on with I2C sniffer hardware";
  if (!running || nodesSeen != (1 << ZONE_COUNT) - 1)
    return "no zones seen on the I2C bus yet";
  if (zoneSetup)
    return "the unit is in zone set-up";
  return nullptr;
}

void zoneControlSet(uint8_t zone, int mode, int demand, int minutes)
{
  if (zone >= ZONE_COUNT)
    return;
  portENTER_CRITICAL(&mux);
  if (mode >= 0)
  {
    zones[zone].pending[MODE] = mode;
    zones[zone].pendingMinutes = minutes;
  }
  if (demand >= 0)
  {
    zones[zone].pending[DEMAND] = demand;
    zones[zone].demandAt = millis();
    zones[zone].demandExpired = false;
  }
  portEXIT_CRITICAL(&mux);
}

void zoneControlLoop()
{
  const bool enable = systemConfig.itho_zonecontrol == 1 && isDuoZoneDevice() && hardwareManager.isSnifferCapable();
  if (enable != running)
  {
    if (enable)
      start();
    running = enable;
    tunnelListen(enable ? onTunnelFrame : nullptr);
  }
  if (running && zoneSetup)
    startAgain = true;
  else if (running && startAgain)
  {
    startAgain = false; // nothing from before the set-up counts any more
    start();
  }
  if (!running || stepQueued || zoneSetup || nodesSeen != (1 << ZONE_COUNT) - 1 || millis() - pauseStart < pauseMs || !anythingToDo())
    return;
  // One exchange per job, so that other commands get their turn. Not i2cQueueAddCmd: that drops the job when the
  // queue is full. This adds one job at most.
  stepQueued = true;
  i2cManager.queueAdd(step);
}

bool getZoneJSON(uint8_t zone, JsonObject root)
{
  portENTER_CRITICAL(&mux);
  const Value mode = zones[zone].values[MODE];
  const Value demand = zones[zone].values[DEMAND];
  const uint16_t co2 = zones[zone].co2;
  uint16_t minutes = zones[zone].minutes;
  const uint32_t minutesAt = zones[zone].minutesAt;
  const bool fromAddon = zones[zone].fromAddon;
  const bool everRead = zones[zone].everRead;
  const bool readFailed = zones[zone].readFailed;
  const uint32_t lastRead = zones[zone].lastRead;
  portEXIT_CRITICAL(&mux);
  if (!running || !(mode.known || demand.known))
    return false;

  if (mode.known)
    root["mode"] = modeName(mode.value & 0xFF);
  else
    root["mode"] = nullptr;
  if (zone == HOUSE && minutes > 0 && minutes != 0xFFFF)
  {
    const uint32_t passed = (millis() - minutesAt) / 60000;
    minutes = passed < minutes ? minutes - passed : 1;
  }
  if (!mode.known || !isTimerMode(mode.value & 0xFF))
    root["timer"] = 0;
  else if (minutes > 0 && minutes != 0xFFFF)
    root["timer"] = minutes;
  else
    root["timer"] = nullptr; // just started by a remote, or not reported by the bridge
  if (demand.known && demand.value <= 100)
    root["demand"] = demand.value;
  else
    root["demand"] = nullptr;
  if (co2 != 0xFFFF)
    root["co2"] = co2;
  else
    root["co2"] = nullptr;
  root["source"] = fromAddon ? "addon" : "remote";
  root["bridge_ok"] = everRead && !readFailed && !mode.unconfirmed;
  if (everRead)
    root["age"] = (millis() - lastRead) / 1000;
  else
    root["age"] = nullptr;
  return true;
}
