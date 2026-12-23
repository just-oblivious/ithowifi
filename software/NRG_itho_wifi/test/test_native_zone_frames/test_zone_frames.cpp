// Native unit tests for the zone control of the HRU 250/300 Duo Zone (main/ithodevice/zone_frames.h):
// which values may be written, the Modbus frames in the 4F3A tunnel, matching the answers of the bridge, the
// custom frames of the debug page and the last-one-wins rule. Frames marked "captured" come from an HRU 300 ECO.

#include <unity.h>
#include <cstdint>
#include <cstring>
#include <string>

#include "../../main/ithodevice/zone_frames.h"

using namespace duozone;

constexpr uint8_t LIVING = 1;
constexpr uint8_t SLEEPING = 2;

void setUp() {}
void tearDown() {}

// Captured: the bridge tells the fan that the timer of node 2 has 5 minutes left
static const uint8_t captured[]{0x82, 0x80, 0xCF, 0x3A, 0x05, 0x0A, 0x02, 0x02, 0x66, 0x01, 0xA0, 0x35, 0x00, 0x05, 0xFE, 0xCB, 0xD8};

// A tunnel frame between fan and bridge, parsed. The buffer is static because the result points into it.
static TunnelFrame tunnel(bool toFan, const uint8_t *modbus, size_t len)
{
  static uint8_t f[MAX_FRAME];
  const size_t n = buildTunnel(f, toFan ? ADDR_FAN : ADDR_BRIDGE, modbus, len);
  if (!toFan) // buildTunnel always sends as 0x80, the fan sends as 0x82
  {
    f[1] = ADDR_FAN;
    f[n - 1] = i2csvc::checksum(f, n - 1);
  }
  return parseTunnel(f, n);
}

void test_zones()
{
  TEST_ASSERT_EQUAL_INT(HOUSE, zoneByName("house"));
  TEST_ASSERT_EQUAL_INT(LIVING, zoneByName("living"));
  TEST_ASSERT_EQUAL_INT(SLEEPING, zoneByName("sleeping"));
  TEST_ASSERT_EQUAL_INT(-1, zoneByName("kitchen"));
  TEST_ASSERT_EQUAL_INT(-1, zoneByName(""));
  TEST_ASSERT_EQUAL_INT(-1, zoneByName(nullptr));
  TEST_ASSERT_EQUAL_UINT8(2, zoneNode(HOUSE));
  TEST_ASSERT_EQUAL_UINT8(3, zoneNode(LIVING));
  TEST_ASSERT_EQUAL_UINT8(4, zoneNode(SLEEPING));
  TEST_ASSERT_EQUAL_INT(-1, nodeZone(1));
  TEST_ASSERT_EQUAL_INT(HOUSE, nodeZone(2));
  TEST_ASSERT_EQUAL_INT(LIVING, nodeZone(3));
  TEST_ASSERT_EQUAL_INT(SLEEPING, nodeZone(4));
  TEST_ASSERT_EQUAL_INT(-1, nodeZone(5));
}

void test_mode_names()
{
  uint8_t code = 0;
  TEST_ASSERT_TRUE(modeByName("autonight", code));
  TEST_ASSERT_EQUAL_HEX8(0x19, code);
  code = 0x55;
  TEST_ASSERT_FALSE(modeByName("timer", code)); // has its own command
  TEST_ASSERT_FALSE(modeByName("away", code));
  TEST_ASSERT_FALSE(modeByName(nullptr, code));
  TEST_ASSERT_EQUAL_HEX8(0x55, code);

  TEST_ASSERT_EQUAL_STRING("auto", modeName(0x18).c_str());
  TEST_ASSERT_EQUAL_STRING("timer", modeName(MODE_TIMER).c_str());
  TEST_ASSERT_EQUAL_STRING("speed 4", modeName(0x04).c_str());
  TEST_ASSERT_EQUAL_STRING("away", modeName(0x15).c_str());
  TEST_ASSERT_EQUAL_STRING("unknown", modeName(0x1A).c_str());
}

void test_writable_values()
{
  TEST_ASSERT_TRUE(isWritable(REG_DEMAND, 0));
  TEST_ASSERT_TRUE(isWritable(REG_DEMAND, 100));
  TEST_ASSERT_FALSE(isWritable(REG_DEMAND, 101));
  TEST_ASSERT_FALSE(isWritable(REG_DEMAND, 0xFFFF));
  TEST_ASSERT_TRUE(isWritable(REG_MODE, 0x0718));
  TEST_ASSERT_TRUE(isWritable(REG_MODE, 0xFF0D));
  TEST_ASSERT_FALSE(isWritable(REG_MODE, 0x0100));
  TEST_ASSERT_FALSE(isWritable(REG_MODE, 0x0115));
  for (int minutes = 0; minutes <= 0xFFFF; minutes++)
    TEST_ASSERT_EQUAL(minutes == 0 || minutes == 10 || minutes == 20 || minutes == 30, isWritable(REG_TIMER, minutes));
}

// The most important rule: no value that the add-on can write halts the fan, and no other register is written
void test_nothing_writable_halts_the_fan()
{
  for (uint32_t reg = 0; reg <= 0xFFFF; reg++)
  {
    const bool known = reg == REG_DEMAND || reg == REG_MODE || reg == REG_TIMER;
    for (uint32_t value = 0; value <= 0xFFFF; value += known ? 1 : 0x0101)
    {
      if (!isWritable(reg, value))
        continue;
      TEST_ASSERT_TRUE_MESSAGE(known, "writes another register");
      TEST_ASSERT_FALSE_MESSAGE(haltsFan(reg, value), "halts the fan");
    }
  }
}

void test_values_that_halt_the_fan()
{
  TEST_ASSERT_TRUE(haltsFan(REG_DEMAND, 101));
  TEST_ASSERT_FALSE(haltsFan(REG_DEMAND, 0xFFFF)); // none
  for (const uint16_t word : {0x0104, 0x010C, 0x010E, 0x0114, 0x011A, 0x01FF})
    TEST_ASSERT_TRUE(haltsFan(REG_MODE, word));
  for (const uint16_t word : {0x0100, 0x0103, 0x010D, 0x0115, 0x0117, 0x0119, 0xFF18})
    TEST_ASSERT_FALSE(haltsFan(REG_MODE, word));
}

void test_next_mode_word()
{
  TEST_ASSERT_EQUAL_HEX16(0x0803, nextModeWord(0x0718, 0x03));
  TEST_ASSERT_EQUAL_HEX16(0x0818, nextModeWord(0x0718, 0x18)); // the same mode again is a new word too
  TEST_ASSERT_EQUAL_HEX16(0x0018, nextModeWord(0xFF01, 0x18));
}

void test_build_matches_captured_frame()
{
  uint8_t f[MAX_FRAME];
  const size_t n = buildTunnel(f, ADDR_FAN, captured + 7, 7);
  TEST_ASSERT_EQUAL_UINT32(sizeof(captured), n);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(captured, f, sizeof(captured));
}

void test_build_tunnel_length_limits()
{
  uint8_t f[MAX_FRAME];
  uint8_t m[MAX_MODBUS + 1]{};
  TEST_ASSERT_EQUAL_UINT32(0, buildTunnel(f, ADDR_BRIDGE, nullptr, 6));
  TEST_ASSERT_EQUAL_UINT32(0, buildTunnel(f, ADDR_BRIDGE, m, 1));
  TEST_ASSERT_EQUAL_UINT32(MAX_FRAME, buildTunnel(f, ADDR_BRIDGE, m, MAX_MODBUS));
  TEST_ASSERT_EQUAL_UINT32(0, buildTunnel(f, ADDR_BRIDGE, m, MAX_MODBUS + 1));
}

void test_build_modbus_frames()
{
  uint8_t m[MAX_MODBUS];
  const uint8_t read[]{0x03, 0x03, 0xA0, 0x28, 0x00, 0x0E};
  TEST_ASSERT_EQUAL_UINT32(sizeof(read), buildRead(m, 3, REG_DEMAND, 14));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(read, m, sizeof(read));

  const uint8_t write[]{0x04, 0x10, 0xA0, 0x2E, 0x00, 0x01, 0x02, 0x07, 0x18};
  TEST_ASSERT_EQUAL_UINT32(sizeof(write), buildBridgeWrite(m, SLEEPING, REG_MODE, 0x0718));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(write, m, sizeof(write));

  const uint8_t report[]{0x03, 0x66, 0x01, 0xA0, 0x28, 0x00, 0x2D};
  TEST_ASSERT_EQUAL_UINT32(sizeof(report), buildFanReport(m, LIVING, REG_DEMAND, 45));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(report, m, sizeof(report));
}

void test_write_builders_refuse()
{
  uint8_t m[MAX_MODBUS];
  TEST_ASSERT_EQUAL_UINT32(0, buildBridgeWrite(m, ZONE_COUNT, REG_MODE, 0x0118)); // no such zone
  TEST_ASSERT_EQUAL_UINT32(0, buildFanReport(m, ZONE_COUNT, REG_MODE, 0x0118));
  TEST_ASSERT_EQUAL_UINT32(0, buildBridgeWrite(m, LIVING, REG_MODE, 0x0104)); // halts the fan
  TEST_ASSERT_EQUAL_UINT32(0, buildFanReport(m, LIVING, REG_DEMAND, 101));
  TEST_ASSERT_EQUAL_UINT32(0, buildFanReport(m, LIVING, REG_CO2, 600)); // not a register for the add-on
  // The minutes of a timer only go to the bridge
  TEST_ASSERT_EQUAL_UINT32(9, buildBridgeWrite(m, LIVING, REG_TIMER, 10));
  TEST_ASSERT_EQUAL_UINT32(0, buildFanReport(m, LIVING, REG_TIMER, 10));
}

void test_house_has_fewer_modes()
{
  TEST_ASSERT_TRUE(zoneHasMode(HOUSE, 0x01));
  TEST_ASSERT_TRUE(zoneHasMode(HOUSE, 0x03));
  TEST_ASSERT_TRUE(zoneHasMode(HOUSE, MODE_AUTO));
  TEST_ASSERT_TRUE(zoneHasMode(HOUSE, MODE_TIMER));
  TEST_ASSERT_FALSE(zoneHasMode(HOUSE, MODE_MEDIUM));
  TEST_ASSERT_FALSE(zoneHasMode(HOUSE, MODE_AUTONIGHT));
  TEST_ASSERT_TRUE(zoneHasMode(LIVING, MODE_MEDIUM));
  TEST_ASSERT_TRUE(zoneHasMode(SLEEPING, MODE_AUTONIGHT));
  TEST_ASSERT_FALSE(zoneHasMode(ZONE_COUNT, MODE_AUTO));

  uint8_t m[MAX_MODBUS];
  TEST_ASSERT_EQUAL_UINT32(0, buildBridgeWrite(m, HOUSE, REG_MODE, 0x0119));
  TEST_ASSERT_EQUAL_UINT32(7, buildFanReport(m, HOUSE, REG_DEMAND, 45));
  TEST_ASSERT_EQUAL_UINT32(0, buildFanReport(m, HOUSE, REG_DEMAND, 101)); // halts the fan
  TEST_ASSERT_EQUAL_UINT32(0, buildFanReport(m, HOUSE, REG_DEMAND, 0xFFFF));
  TEST_ASSERT_EQUAL_UINT32(0, buildBridgeWrite(m, HOUSE, REG_TIMER, 10)); // the fan runs that timer
  TEST_ASSERT_EQUAL_UINT32(9, buildBridgeWrite(m, HOUSE, REG_MODE, 0x010D));
}

void test_house_timer()
{
  uint8_t m[MAX_MODBUS];
  const uint8_t want[]{0x02, 0x66, 0x02, 0xA0, 0x2E, 0x05, 0x0D, 0xA0, 0x35, 0x00, 0x14}; // the minutes after the mode
  TEST_ASSERT_EQUAL_UINT32(sizeof(want), buildHouseTimer(m, 0x050D, 20));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(want, m, sizeof(want));
  TEST_ASSERT_NULL(customRefusal(m, sizeof(want))); // well-formed
  TEST_ASSERT_EQUAL_UINT32(0, buildHouseTimer(m, 0x050D, 0));
  TEST_ASSERT_EQUAL_UINT32(0, buildHouseTimer(m, 0x050D, 45));
  TEST_ASSERT_EQUAL_UINT32(0, buildHouseTimer(m, 0x0503, 20)); // not a timer
}

void test_parse_captured_frame()
{
  const TunnelFrame t = parseTunnel(captured, sizeof(captured));
  TEST_ASSERT_TRUE(t.ok);
  TEST_ASSERT_TRUE(t.toFan);
  TEST_ASSERT_EQUAL_UINT32(7, t.len);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(captured + 7, t.m, 7);
}

void test_parse_direction()
{
  const uint8_t poll[]{0x03, 0x03, 0xA0, 0x28, 0x00, 0x01};
  const TunnelFrame t = tunnel(false, poll, sizeof(poll));
  TEST_ASSERT_TRUE(t.ok);
  TEST_ASSERT_FALSE(t.toFan);
}

void test_parse_rejects_damaged_frames()
{
  uint8_t f[sizeof(captured) + 1]{};
  for (size_t i = 0; i < sizeof(captured); i++)
  {
    memcpy(f, captured, sizeof(captured));
    f[i] ^= 0x01;
    TEST_ASSERT_FALSE(parseTunnel(f, sizeof(captured)).ok);
  }
  memcpy(f, captured, sizeof(captured));
  for (size_t n = 0; n < sizeof(captured); n++)
    TEST_ASSERT_FALSE(parseTunnel(f, n).ok);
  TEST_ASSERT_FALSE(parseTunnel(f, sizeof(captured) + 1).ok);
  TEST_ASSERT_FALSE(parseTunnel(nullptr, 17).ok);

  f[14] ^= 0x01; // wrong CRC, right I2C checksum
  f[16] = i2csvc::checksum(f, 16);
  TEST_ASSERT_FALSE(parseTunnel(f, sizeof(captured)).ok);
}

void test_answer_to_read()
{
  const uint8_t req[]{0x03, 0x03, 0xA0, 0x28, 0x00, 0x02};
  const uint8_t good[]{0x03, 0x03, 0x04, 0x00, 0x2D, 0xFF, 0xFF};
  TEST_ASSERT_TRUE(Answer::ok == matchAnswer(tunnel(true, good, sizeof(good)), req, sizeof(req)));
  TEST_ASSERT_TRUE(Answer::none == matchAnswer(tunnel(false, good, sizeof(good)), req, sizeof(req))); // from the fan

  const uint8_t otherNode[]{0x04, 0x03, 0x04, 0x00, 0x2D, 0xFF, 0xFF};
  TEST_ASSERT_TRUE(Answer::none == matchAnswer(tunnel(true, otherNode, sizeof(otherNode)), req, sizeof(req)));
  const uint8_t otherCount[]{0x03, 0x03, 0x02, 0x00, 0x2D}; // the answer to a poll of the fan
  TEST_ASSERT_TRUE(Answer::none == matchAnswer(tunnel(true, otherCount, sizeof(otherCount)), req, sizeof(req)));
  const uint8_t report[]{0x03, 0x66, 0x01, 0xA0, 0x28, 0x00, 0x2D};
  TEST_ASSERT_TRUE(Answer::none == matchAnswer(tunnel(true, report, sizeof(report)), req, sizeof(req)));
  TEST_ASSERT_TRUE(Answer::none == matchAnswer(TunnelFrame{}, req, sizeof(req)));
}

void test_answer_to_write()
{
  uint8_t req[MAX_MODBUS];
  const size_t len = buildBridgeWrite(req, LIVING, REG_MODE, 0x0403);
  const uint8_t good[]{0x03, 0x10, 0xA0, 0x2E, 0x00, 0x01};
  TEST_ASSERT_TRUE(Answer::ok == matchAnswer(tunnel(true, good, sizeof(good)), req, len));
  const uint8_t otherReg[]{0x03, 0x10, 0xA0, 0x35, 0x00, 0x01};
  TEST_ASSERT_TRUE(Answer::none == matchAnswer(tunnel(true, otherReg, sizeof(otherReg)), req, len));
  const uint8_t refused[]{0x03, 0x90, 0x02};
  TEST_ASSERT_TRUE(Answer::exception == matchAnswer(tunnel(true, refused, sizeof(refused)), req, len));
}

void test_answer_text()
{
  const uint8_t read[]{0x03, 0x03, 0xA0, 0x28, 0x00, 0x02};
  const uint8_t values[]{0x03, 0x03, 0x04, 0x00, 0x2D, 0xFF, 0xFF};
  TEST_ASSERT_EQUAL_STRING("A028=002D (45), A029=FFFF (65535)", answerText(tunnel(true, values, sizeof(values)), read).c_str());
  const uint8_t write[]{0x03, 0x10, 0xA0, 0x2E, 0x00, 0x01, 0x02, 0x04, 0x03};
  const uint8_t written[]{0x03, 0x10, 0xA0, 0x2E, 0x00, 0x01};
  TEST_ASSERT_EQUAL_STRING("written", answerText(tunnel(true, written, sizeof(written)), write).c_str());
  const uint8_t refused[]{0x03, 0x90, 0x02};
  TEST_ASSERT_EQUAL_STRING("exception 2 (illegal data address)", answerText(tunnel(true, refused, sizeof(refused)), write).c_str());
  const uint8_t odd[]{0x03, 0x90, 0x63};
  TEST_ASSERT_EQUAL_STRING("exception 99 (unknown)", answerText(tunnel(true, odd, sizeof(odd)), write).c_str());
}

void test_poll_window()
{
  TEST_ASSERT_FALSE(needsPollWindow(1, FN_READ));
  TEST_ASSERT_TRUE(needsPollWindow(2, FN_READ));
  TEST_ASSERT_TRUE(needsPollWindow(4, FN_READ));
  TEST_ASSERT_FALSE(needsPollWindow(5, FN_READ));
  TEST_ASSERT_FALSE(needsPollWindow(3, FN_WRITE));
  TEST_ASSERT_EQUAL_UINT8(3, nextPolledNode(2));
  TEST_ASSERT_EQUAL_UINT8(4, nextPolledNode(3));
  TEST_ASSERT_EQUAL_UINT8(2, nextPolledNode(4));
}

template <size_t N>
static const char *refusal(const uint8_t (&m)[N]) { return customRefusal(m, N); }

void test_custom_frames_allowed()
{
  TEST_ASSERT_NULL(refusal({0x03, 0x03, 0xA0, 0x28, 0x00, 0x0E}));
  TEST_ASSERT_NULL(refusal({0x01, 0x04, 0x00, 0x00, 0x00, 0x01}));
  TEST_ASSERT_NULL(refusal({0x03, 0x06, 0xA0, 0x2E, 0x01, 0x18}));
  TEST_ASSERT_NULL(refusal({0x03, 0x10, 0xA0, 0x2E, 0x00, 0x01, 0x02, 0x01, 0x18}));
  TEST_ASSERT_NULL(refusal({0x03, 0x66, 0x02, 0xA0, 0x2E, 0x01, 0x18, 0xA0, 0x28, 0x00, 0x2D}));
}

void test_custom_frames_malformed()
{
  TEST_ASSERT_NOT_NULL(customRefusal(nullptr, 6));
  TEST_ASSERT_NOT_NULL(refusal({0x03}));
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x03, 0xA0, 0x28, 0x00}));                                      // short read
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x05, 0xA0, 0x28, 0x00, 0x01}));                                // other function
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x06, 0xA0, 0x2E, 0x01}));                                      // incomplete
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x06, 0xA0, 0x2E, 0x01, 0x18, 0x00}));                          // too long
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x10, 0xA0, 0x2E, 0x00, 0x02, 0x02, 0x01, 0x18}));              // register count
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x10, 0xA0, 0x2E, 0x00, 0x01, 0x04, 0x01, 0x18}));              // byte count
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x66, 0x02, 0xA0, 0x2E, 0x01, 0x18}));                          // pair count
  uint8_t m[MAX_MODBUS + 1]{0x03, 0x66, 0x07};
  TEST_ASSERT_NOT_NULL(customRefusal(m, sizeof(m)));
}

void test_custom_frames_that_do_harm()
{
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x06, 0xA0, 0x28, 0x00, 0x65}));
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x10, 0xA0, 0x2E, 0x00, 0x01, 0x02, 0x01, 0x04}));
  // In a later register or pair
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x10, 0xA0, 0x2D, 0x00, 0x02, 0x04, 0x00, 0x00, 0x01, 0x04}));
  TEST_ASSERT_NOT_NULL(refusal({0x03, 0x66, 0x02, 0xA0, 0x28, 0x00, 0x2D, 0xA0, 0x2E, 0x01, 0x1A}));
  TEST_ASSERT_NOT_NULL(refusal({0x01, 0x06, 0xB3, 0xB0, 0x00, 0x01}));
  TEST_ASSERT_NOT_NULL(refusal({0x01, 0x10, 0xB3, 0xAF, 0x00, 0x02, 0x04, 0x00, 0x00, 0x00, 0x01}));
}

constexpr uint16_t MODE_MASK = 0x00FF;

void test_reconcile_confirmed_write()
{
  Value v;
  TEST_ASSERT_TRUE(Seen::adopted == reconcile(v, 0x0118, false, MODE_MASK)); // first read
  TEST_ASSERT_FALSE(v.fromAddon);
  beginWrite(v, 0x0203);
  TEST_ASSERT_TRUE(v.unconfirmed);
  TEST_ASSERT_EQUAL_HEX16(0x0118, bridgeValue(v));
  TEST_ASSERT_TRUE(Seen::confirmed == reconcile(v, 0x0203, false, MODE_MASK));
  TEST_ASSERT_TRUE(Seen::same == reconcile(v, 0x0203, false, MODE_MASK));
  TEST_ASSERT_TRUE(v.fromAddon);
  TEST_ASSERT_EQUAL_HEX16(0x0203, bridgeValue(v));
}

void test_reconcile_lost_write()
{
  Value v;
  reconcile(v, 0x0118, false, MODE_MASK);
  beginWrite(v, 0x0203);
  TEST_ASSERT_TRUE(Seen::lost == reconcile(v, 0x0118, false, MODE_MASK));
  TEST_ASSERT_EQUAL_HEX16(0x0203, v.value); // still wanted
  beginWrite(v, 0x0201);                    // a second write: the bridge still has the first value
  TEST_ASSERT_EQUAL_HEX16(0x0118, bridgeValue(v));
  TEST_ASSERT_TRUE(Seen::lost == reconcile(v, 0x0118, false, MODE_MASK));
}

void test_reconcile_write_before_first_read()
{
  Value v;
  beginWrite(v, 0x0103);
  TEST_ASSERT_TRUE(Seen::lost == reconcile(v, 0x0518, false, MODE_MASK));
  TEST_ASSERT_EQUAL_HEX16(0x0518, bridgeValue(v));
  TEST_ASSERT_TRUE(Seen::adopted == reconcile(v, 0x0602, false, MODE_MASK)); // changed since: a remote
  TEST_ASSERT_EQUAL_HEX16(0x0602, v.value);
}

void test_reconcile_remote_wins()
{
  Value v;
  reconcile(v, 0x0118, false, MODE_MASK);
  beginWrite(v, 0x0203);
  TEST_ASSERT_TRUE(Seen::adopted == reconcile(v, 0x0201, false, MODE_MASK));
  TEST_ASSERT_FALSE(v.fromAddon);
  TEST_ASSERT_FALSE(v.unconfirmed);
  TEST_ASSERT_EQUAL_HEX16(0x0201, v.value);

  // A report is always a change, also back to the value from before the write
  beginWrite(v, 0x0303);
  TEST_ASSERT_TRUE(Seen::adopted == reconcile(v, 0x0201, true, MODE_MASK));
  TEST_ASSERT_EQUAL_HEX16(0x0201, v.value);
}

void test_reconcile_source_with_other_sequence()
{
  Value v;
  beginWrite(v, 0x0203);
  reconcile(v, 0x0203, false, MODE_MASK);
  TEST_ASSERT_TRUE(Seen::adopted == reconcile(v, 0x0303, false, MODE_MASK));
  TEST_ASSERT_TRUE(v.fromAddon); // only the sequence number differs
  reconcile(v, 0x0318, false, MODE_MASK);
  TEST_ASSERT_FALSE(v.fromAddon);
}

int main(int argc, char **argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_zones);
  RUN_TEST(test_mode_names);
  RUN_TEST(test_writable_values);
  RUN_TEST(test_nothing_writable_halts_the_fan);
  RUN_TEST(test_values_that_halt_the_fan);
  RUN_TEST(test_next_mode_word);
  RUN_TEST(test_build_matches_captured_frame);
  RUN_TEST(test_build_tunnel_length_limits);
  RUN_TEST(test_build_modbus_frames);
  RUN_TEST(test_write_builders_refuse);
  RUN_TEST(test_house_has_fewer_modes);
  RUN_TEST(test_house_timer);
  RUN_TEST(test_parse_captured_frame);
  RUN_TEST(test_parse_direction);
  RUN_TEST(test_parse_rejects_damaged_frames);
  RUN_TEST(test_answer_to_read);
  RUN_TEST(test_answer_to_write);
  RUN_TEST(test_answer_text);
  RUN_TEST(test_poll_window);
  RUN_TEST(test_custom_frames_allowed);
  RUN_TEST(test_custom_frames_malformed);
  RUN_TEST(test_custom_frames_that_do_harm);
  RUN_TEST(test_reconcile_confirmed_write);
  RUN_TEST(test_reconcile_lost_write);
  RUN_TEST(test_reconcile_write_before_first_read);
  RUN_TEST(test_reconcile_remote_wins);
  RUN_TEST(test_reconcile_source_with_other_sequence);
  return UNITY_END();
}
