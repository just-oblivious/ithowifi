#pragma once

// HRU 250/300 Duo Zone: Modbus frames in the 4F3A tunnel between the fan (0x82) and the RF bridge behind its display
// (0x80), and the rules for the zone registers.
// Pure helpers without Arduino/RTOS dependencies.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "i2c_service.h"

namespace duozone
{
  constexpr uint16_t CLASS_TUNNEL = 0xCF3A;
  constexpr uint8_t ADDR_BRIDGE = 0x80; // the display, which passes the frames on to the bridge
  constexpr uint8_t ADDR_FAN = 0x82;
  constexpr uint8_t SUB_MODBUS = 0x02; // first data byte: a Modbus RTU frame follows

  constexpr uint8_t FN_READ = 0x03;
  constexpr uint8_t FN_WRITE_ONE = 0x06;
  constexpr uint8_t FN_WRITE = 0x10;
  constexpr uint8_t FN_REPORT = 0x66; // to the fan: register and value pairs, never answered

  constexpr uint16_t REG_DEMAND = 0xA028; // percent, 0xFFFF = none
  constexpr uint16_t REG_MODE = 0xA02E;   // high byte sequence number, low byte mode code
  constexpr uint16_t REG_CO2 = 0xA032;    // ppm, 0xFFFF = none
  constexpr uint16_t REG_TIMER = 0xA035;  // minutes left. For a zone the bridge counts them down and then sets the mode to auto
  constexpr uint16_t REG_FAN_STATUS = 0xA474; // block that the fan writes to each node
  constexpr uint16_t REG_ZONE_SETUP = 0xA482; // in that block: 0 while zone set-up runs

  constexpr size_t MAX_MODBUS = i2csvc::MAX_DATA - 3; // without CRC
  constexpr size_t MAX_FRAME = i2csvc::MAX_DATA + 7;

  // ---------- zones ----------

  // The house is a node of its own next to the two zones. The fan combines what all three ask for.
  constexpr uint8_t ZONE_COUNT = 3;
  constexpr uint8_t FIRST_NODE = 2; // house 2, living 3, sleeping 4
  constexpr uint8_t HOUSE = 0;
  inline const char *const zoneNames[ZONE_COUNT]{"house", "living", "sleeping"};

  constexpr uint8_t zoneNode(uint8_t zone) { return FIRST_NODE + zone; }

  // Zone of a Modbus node or a name, -1 for none
  inline int nodeZone(uint8_t node) { return node >= FIRST_NODE && node < FIRST_NODE + ZONE_COUNT ? node - FIRST_NODE : -1; }
  inline int zoneByName(const char *name)
  {
    for (int i = 0; name && i < ZONE_COUNT; i++)
      if (strcmp(name, zoneNames[i]) == 0)
        return i;
    return -1;
  }

  // ---------- modes ----------

  constexpr uint8_t MODE_MEDIUM = 0x02;
  constexpr uint8_t MODE_AUTO = 0x18;
  constexpr uint8_t MODE_AUTONIGHT = 0x19;
  constexpr uint8_t MODE_TIMER = 0x0D; // what the remotes send for each of their timers, the minutes are in REG_TIMER

  struct Mode
  {
    const char *name;
    uint8_t code;
  };
  // The only codes the add-on sends, apart from MODE_TIMER. Many others halt the fan, see haltsFan().
  inline constexpr Mode modes[]{{"low", 0x01}, {"medium", MODE_MEDIUM}, {"high", 0x03}, {"auto", MODE_AUTO}, {"autonight", MODE_AUTONIGHT}};

  inline bool isSendableMode(uint8_t code)
  {
    for (const Mode &m : modes)
      if (m.code == code)
        return true;
    return false;
  }

  inline bool modeByName(const char *name, uint8_t &code)
  {
    for (const Mode &m : modes)
      if (name && strcmp(name, m.name) == 0)
      {
        code = m.code;
        return true;
      }
    return false;
  }

  inline bool isTimerMode(uint8_t code) { return code >= 0x0B && code <= 0x14; }

  // The lengths that the remotes have
  inline bool isTimerLength(int minutes) { return minutes == 10 || minutes == 20 || minutes == 30; }

  // Name of any FanInfo code, as in fanInfo (error_info_labels.h): a remote can select more than the add-on sends
  inline std::string modeName(uint8_t code)
  {
    for (const Mode &m : modes)
      if (m.code == code)
        return m.name;
    if (code >= 0x04 && code <= 0x0A)
      return "speed " + std::to_string(code);
    if (isTimerMode(code))
      return "timer";
    switch (code)
    {
    case 0x00:
      return "off";
    case 0x15:
      return "away";
    case 0x16:
      return "absolute minimum";
    case 0x17:
      return "absolute maximum";
    default:
      return "unknown";
    }
  }

  // Whether this value in a zone node's register sends the fan's firmware into an endless loop. Its watchdog then
  // resets it, which also ends all sensor overrides.
  inline bool haltsFan(uint16_t reg, uint16_t value)
  {
    if (reg == REG_DEMAND)
      return value > 100 && value != 0xFFFF;
    if (reg != REG_MODE)
      return false;
    const uint8_t code = value & 0xFF;
    return (code >= 0x04 && code <= 0x0C) || (code >= 0x0E && code <= 0x14) || code > MODE_AUTONIGHT;
  }

  // What the zone control may write: these registers only, with values that are known to be safe
  inline bool isWritable(uint16_t reg, uint16_t value)
  {
    const uint8_t code = value & 0xFF;
    return (reg == REG_DEMAND && value <= 100) || (reg == REG_MODE && (isSendableMode(code) || code == MODE_TIMER)) ||
           (reg == REG_TIMER && (value == 0 || isTimerLength(value)));
  }

  // Modes for a command. The house has fewer: medium is what the bridge makes of the auto button of a remote, and autonight
  // is only for the zones
  inline bool zoneHasMode(uint8_t zone, uint8_t code)
  {
    return zone < ZONE_COUNT && (zone != HOUSE || (code != MODE_MEDIUM && code != MODE_AUTONIGHT));
  }

  // The same for a zone. The house gets the minutes of a timer through buildHouseTimer(). Medium too, when a remote has set
  // that.
  inline bool isWritable(uint8_t zone, uint16_t reg, uint16_t value)
  {
    if (zone >= ZONE_COUNT || !isWritable(reg, value))
      return false;
    return zone != HOUSE || reg == REG_DEMAND || (reg == REG_MODE && (value & 0xFF) != MODE_AUTONIGHT);
  }

  // The fan ignores a mode word equal to its last one, so every new one has the next sequence number
  inline uint16_t nextModeWord(uint16_t current, uint8_t code)
  {
    return static_cast<uint16_t>(((current & 0xFF00) + 0x0100) | code);
  }

  // ---------- frames ----------

  // CRC-16/MODBUS, sent low byte first
  inline uint16_t crc16(const uint8_t *p, size_t n)
  {
    uint16_t c = 0xFFFF;
    while (n--)
    {
      c ^= *p++;
      for (int i = 0; i < 8; i++)
        c = (c & 1) ? static_cast<uint16_t>((c >> 1) ^ 0xA001) : static_cast<uint16_t>(c >> 1);
    }
    return c;
  }

  inline uint16_t be16(const uint8_t *p) { return static_cast<uint16_t>(p[0] << 8 | p[1]); }

  // Complete I2C frame around a Modbus frame without CRC; returns its length, 0 if it does not fit
  inline size_t buildTunnel(uint8_t (&out)[MAX_FRAME], uint8_t dest, const uint8_t *modbus, size_t len)
  {
    if (!modbus || len < 2 || len > MAX_MODBUS)
      return 0;
    uint8_t data[i2csvc::MAX_DATA];
    data[0] = SUB_MODBUS;
    memcpy(data + 1, modbus, len);
    const uint16_t crc = crc16(modbus, len);
    data[1 + len] = crc & 0xFF;
    data[2 + len] = crc >> 8;
    return i2csvc::buildFrame(out, sizeof(out), dest, CLASS_TUNNEL, i2csvc::TYPE_INFORM, data, len + 3);
  }

  // Modbus frames without CRC. The write builders return 0 for anything isWritable() does not allow.

  constexpr size_t READ_LEN = 6;
  inline size_t buildRead(uint8_t (&out)[MAX_MODBUS], uint8_t node, uint16_t reg, uint8_t count)
  {
    const uint8_t m[READ_LEN]{node, FN_READ, static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg), 0, count};
    memcpy(out, m, sizeof(m));
    return sizeof(m);
  }

  inline size_t buildBridgeWrite(uint8_t (&out)[MAX_MODBUS], uint8_t zone, uint16_t reg, uint16_t value)
  {
    if (!isWritable(zone, reg, value))
      return 0;
    const uint8_t m[]{zoneNode(zone), FN_WRITE, static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg), 0, 1, 2,
                      static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
    memcpy(out, m, sizeof(m));
    return sizeof(m);
  }

  inline size_t buildFanReport(uint8_t (&out)[MAX_MODBUS], uint8_t zone, uint16_t reg, uint16_t value)
  {
    if (reg == REG_TIMER || !isWritable(zone, reg, value))
      return 0;
    const uint8_t m[]{zoneNode(zone), FN_REPORT, 1, static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg),
                      static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
    memcpy(out, m, sizeof(m));
    return sizeof(m);
  }

  // Start a timer for the house. The fan runs and ends that one itself. The minutes have to come after the mode, which
  // alone means 10 minutes.
  inline size_t buildHouseTimer(uint8_t (&out)[MAX_MODBUS], uint16_t word, uint16_t minutes)
  {
    size_t n = (word & 0xFF) == MODE_TIMER && isTimerLength(minutes) ? buildFanReport(out, HOUSE, REG_MODE, word) : 0;
    if (n == 0)
      return 0;
    out[2] = 2; // pairs
    for (const uint8_t b : {REG_TIMER >> 8, REG_TIMER & 0xFF, minutes >> 8, minutes & 0xFF})
      out[n++] = b;
    return n;
  }

  // A frame between fan and bridge, as seen by the sniffer
  struct TunnelFrame
  {
    bool ok = false;      // complete, both checksums good
    bool toFan = false;   // from the bridge (or sent in its name) to the fan, otherwise from the fan to the bridge
    const uint8_t *m = nullptr; // Modbus frame from the node address, without CRC
    size_t len = 0;
  };

  inline TunnelFrame parseTunnel(const uint8_t *f, size_t n)
  {
    TunnelFrame t;
    if (!f || n < 12 || f[2] != (CLASS_TUNNEL >> 8) || f[3] != (CLASS_TUNNEL & 0xFF) || f[6] != SUB_MODBUS)
      return t;
    t.toFan = f[0] == ADDR_FAN && f[1] == ADDR_BRIDGE;
    if (!t.toFan && !(f[0] == ADDR_BRIDGE && f[1] == ADDR_FAN))
      return t;
    const size_t dataLen = f[5];
    if (dataLen + 7 != n || i2csvc::checksum(f, n - 1) != f[n - 1])
      return t;
    t.m = f + 7;
    t.len = dataLen - 3;
    const uint16_t crc = crc16(t.m, t.len);
    t.ok = t.m[t.len] == (crc & 0xFF) && t.m[t.len + 1] == (crc >> 8);
    return t;
  }

  enum class Answer : uint8_t
  {
    none, // not an answer to this request
    ok,
    exception
  };

  // Whether a sniffed frame is the bridge's answer to a request. The answer to a read does not name the register.
  inline Answer matchAnswer(const TunnelFrame &t, const uint8_t *req, size_t reqLen)
  {
    if (!t.ok || !t.toFan || !req || reqLen < 2 || t.m[0] != req[0] || (t.m[1] & 0x7F) != req[1])
      return Answer::none;
    if (t.m[1] & 0x80)
      return t.len == 3 ? Answer::exception : Answer::none;
    switch (req[1])
    {
    case 0x03:
    case 0x04:
      return reqLen == READ_LEN && t.len == t.m[2] + 3u && t.m[2] == 2 * be16(req + 4) ? Answer::ok : Answer::none;
    case FN_WRITE_ONE:
    case FN_WRITE:
      return reqLen >= READ_LEN && t.len == 6 && memcmp(t.m + 2, req + 2, 4) == 0 ? Answer::ok : Answer::none;
    default:
      return Answer::ok;
    }
  }

  // ---------- poll window ----------
  // The fan polls nodes 2, 3 and 4 in turn with function 3 and stores any answer with the node and function of its
  // pending request, whatever register was asked for. An answer to another read would overwrite its copy of settings
  // 34, 82 or 85. So such a read is only sent right after the fan has moved on to the next node.
  inline bool needsPollWindow(uint8_t node, uint8_t fn) { return fn == FN_READ && node >= 2 && node <= 4; }
  inline uint8_t nextPolledNode(uint8_t node) { return node == 4 ? 2 : node + 1; }

  // ---------- custom frames (debug page) ----------

  // Why a custom Modbus frame (without CRC) is refused, nullptr when it is allowed
  inline const char *customRefusal(const uint8_t *m, size_t len)
  {
    constexpr uint16_t REG_BOOTLOADER = 0xB3B0; // of node 1: most likely restarts the bridge in its bootloader
    if (!m || len < 2 || len > MAX_MODBUS)
      return "2 to 29 bytes: node, function, data";
    // Position of the first register and value, and the distance to the next one
    size_t reg = 2, value = 4, regStep = 0, valueStep = 2;
    switch (m[1])
    {
    case FN_WRITE_ONE:
      break;
    case FN_WRITE:
      value = 7;
      break;
    case FN_REPORT:
      reg = 3;
      value = 5;
      regStep = valueStep = 4;
      break;
    case 0x03:
    case 0x04:
      return len == READ_LEN ? nullptr : "a read is node, function, register (2 bytes), count (2 bytes)";
    default:
      return "only functions 03, 04, 06, 10 and 66";
    }
    if (len < value + 2)
      return "incomplete write";
    if (m[1] == FN_WRITE && (m[6] != len - 7 || be16(m + 4) * 2u != m[6]))
      return "register count or byte count does not match the data";
    if (m[1] == FN_WRITE_ONE && len != 6)
      return "a function 06 write has one register and one value";
    if (m[1] == FN_REPORT && len != 3 + 4u * m[2])
      return "pair count does not match the data";
    uint16_t offset = 0;
    for (; value + 1 < len; reg += regStep, value += valueStep, offset++)
    {
      const uint16_t r = be16(m + reg) + (regStep ? 0 : offset);
      if (haltsFan(r, be16(m + value)))
        return "this mode or demand halts the fan";
      if (r == REG_BOOTLOADER)
        return "register B3B0 can stop the bridge";
    }
    return nullptr;
  }

  // "A028=002D A029=FFFF" for a read, "written", "exception 2 (illegal data address)" or the bytes
  inline std::string answerText(const TunnelFrame &t, const uint8_t *req)
  {
    char s[64];
    if (t.m[1] & 0x80)
    {
      static const char *const names[]{"unknown", "illegal function", "illegal data address", "illegal data value", "device failure", "acknowledge", "device busy"};
      const uint8_t code = t.m[2];
      snprintf(s, sizeof(s), "exception %u (%s)", code, names[code < sizeof(names) / sizeof(names[0]) ? code : 0]);
      return s;
    }
    if (req[1] == FN_WRITE || req[1] == FN_WRITE_ONE)
      return "written";
    std::string out;
    for (size_t i = 0; i + 1 < t.m[2]; i += 2)
    {
      const unsigned v = be16(t.m + 3 + i);
      snprintf(s, sizeof(s), "%s%04X=%04X (%u)", i ? ", " : "", static_cast<unsigned>(be16(req + 2) + i / 2) & 0xFFFF, v, v);
      out += s;
    }
    return out;
  }

  // ---------- one register of a zone, as known by the add-on ----------
  // The last one wins: a wall remote, an RF sensor or the add-on. The bridge has the registers, but a write to it can
  // get lost without a sign.

  struct Value
  {
    bool known = false;
    uint16_t value = 0;
    bool fromAddon = false;
    bool unconfirmed = false; // written by the add-on, not seen in the bridge yet
    bool beforeKnown = false;
    uint16_t before = 0; // what the bridge had before that write
  };

  enum class Seen : uint8_t
  {
    same,
    confirmed, // the bridge has the add-on's write
    lost,      // the bridge still has the value from before the write
    adopted    // a new value from a remote or sensor
  };

  inline void beginWrite(Value &v, uint16_t value)
  {
    if (!v.unconfirmed) // otherwise the bridge still has the value from before the earlier write
    {
      v.beforeKnown = v.known;
      v.before = v.value;
    }
    v.known = v.fromAddon = v.unconfirmed = true;
    v.value = value;
  }

  // What the bridge has as far as known: the base for the next mode word
  inline uint16_t bridgeValue(const Value &v) { return v.unconfirmed ? v.before : v.value; }

  // Compare with a value read from the bridge, or with one that the bridge or the fan just reported (always a change).
  // sameMask: a change outside these bits alone keeps the source, for the sequence number of the mode.
  inline Seen reconcile(Value &v, uint16_t seen, bool report, uint16_t sameMask)
  {
    if (v.known && seen == v.value)
    {
      const bool confirmed = v.unconfirmed;
      v.unconfirmed = false;
      return confirmed ? Seen::confirmed : Seen::same;
    }
    if (v.unconfirmed && !report)
    {
      if (!v.beforeKnown)
      {
        v.beforeKnown = true;
        v.before = seen;
      }
      if (seen == v.before)
        return Seen::lost;
    }
    v.fromAddon = v.known && v.fromAddon && ((seen ^ v.value) & sameMask) == 0;
    v.known = true;
    v.unconfirmed = false;
    v.value = seen;
    return Seen::adopted;
  }
} // namespace duozone
