// HRU 250/300 Duo Zone: 4F3A tunnel to the RF bridge. See ZoneTunnel.h.

#include "ZoneTunnel.h"

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "IthoDevice.h"
#include "i2c_sniffer.h"
#include "managers/HardwareManager.h"

namespace
{
  constexpr uint32_t WINDOW_TIMEOUT_MS = 4000; // the fan visits its three nodes in about 1.8 s
  constexpr uint32_t WINDOW_LATE_US = 100000;  // the window lasts at least 0.5 s; send well inside it or not at all
  constexpr uint32_t GAP_IN_WINDOW_MS = 50;
  constexpr uint32_t GAP_TIMEOUT_MS = 700;
  constexpr uint32_t GAP_LATE_US = 5000;       // the fan's next request follows about 15 ms after an answer
  constexpr uint32_t ANSWER_TIMEOUT_MS = 500;  // the fan gets its answers within 25 ms
  constexpr uint32_t OWN_FRAME_US = 500000;

  enum Phase : uint8_t
  {
    IDLE,
    WAIT_WINDOW,
    WAIT_GAP,
    WAIT_ANSWER
  };

  // Shared with the sniffer task
  volatile Phase phase = IDLE;
  volatile TunnelListener listener = nullptr;
  SemaphoreHandle_t event = nullptr;
  uint8_t request[duozone::MAX_MODBUS];
  size_t requestLen = 0;
  uint8_t lastPolled = 0;
  volatile uint32_t windowUs = 0;
  uint8_t answerFrame[sizeof(TunnelAnswer::frame)];
  size_t answerLen = 0;

  // The add-on's last frame to the fan: on the bus it looks the same as one from the bridge
  uint8_t ownFrame[duozone::MAX_FRAME];
  volatile size_t ownLen = 0;
  uint32_t ownUs = 0;

  uint32_t nowUs() { return static_cast<uint32_t>(esp_timer_get_time()); }

  void signal(Phase next)
  {
    phase = next;
    xSemaphoreGive(event);
  }

  bool isOwnFrame(const uint8_t *f, size_t n)
  {
    if (ownLen == 0 || n != ownLen || memcmp(f, ownFrame, n) != 0)
      return false;
    ownLen = 0;
    return nowUs() - ownUs < OWN_FRAME_US;
  }

  // Runs in the sniffer task for every complete frame on the bus
  void frameWatch(const uint8_t *f, size_t n, uint32_t busUs)
  {
    const duozone::TunnelFrame t = duozone::parseTunnel(f, n);
    if (!t.ok || isOwnFrame(f, n))
      return;
    const TunnelListener l = listener;
    if (l)
      l(t);

    const uint32_t lateUs = busUs ? nowUs() - busUs : UINT32_MAX; // the task can run behind the bus
    switch (phase)
    {
    case WAIT_WINDOW:
      if (t.toFan)
        break;
      if (lastPolled == request[0] && t.m[0] == duozone::nextPolledNode(request[0]) && lateUs < WINDOW_LATE_US / 2)
      {
        windowUs = busUs;
        signal(IDLE);
      }
      lastPolled = t.m[0];
      break;
    case WAIT_GAP:
      if (t.toFan && t.m[1] != duozone::FN_REPORT && lateUs < GAP_LATE_US)
        signal(IDLE);
      break;
    case WAIT_ANSWER:
      if (n <= sizeof(answerFrame) && duozone::matchAnswer(t, request, requestLen) != duozone::Answer::none)
      {
        memcpy(answerFrame, f, n);
        answerLen = n;
        signal(IDLE);
      }
      break;
    default:
      break;
    }
  }

  bool waitFor(Phase p, uint32_t timeoutMs)
  {
    xSemaphoreTake(event, 0); // drop a late one from an earlier wait
    phase = p;
    const bool seen = xSemaphoreTake(event, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
    phase = IDLE;
    return seen;
  }

  TunnelResult exchange(const uint8_t *frame, size_t n, bool afterAnswer)
  {
    if (duozone::needsPollWindow(request[0], request[1]))
    {
      lastPolled = 0;
      if (!waitFor(WAIT_WINDOW, WINDOW_TIMEOUT_MS))
        return TunnelResult::noWindow;
      if (afterAnswer)
        waitFor(WAIT_GAP, GAP_IN_WINDOW_MS);
      if (nowUs() - windowUs > WINDOW_LATE_US)
        return TunnelResult::noWindow;
    }
    else if (afterAnswer)
      waitFor(WAIT_GAP, GAP_TIMEOUT_MS);

    // Ready before the send: the answer can be in before i2cSendBytes returns
    xSemaphoreTake(event, 0);
    answerLen = 0;
    phase = WAIT_ANSWER;
    const bool sent = i2cSendBytes(frame, n, I2C_CMD_OTHER);
    const bool answered = sent && xSemaphoreTake(event, pdMS_TO_TICKS(ANSWER_TIMEOUT_MS)) == pdTRUE;
    phase = IDLE;
    return answered ? TunnelResult::ok : sent ? TunnelResult::noAnswer : TunnelResult::sendFailed;
  }
} // namespace

const char *tunnelResultText(TunnelResult result)
{
  switch (result)
  {
  case TunnelResult::ok:
    return "ok";
  case TunnelResult::exception:
    return "refused by the bridge";
  case TunnelResult::noWindow:
    return "not sent, no safe moment seen in the polling of the fan";
  case TunnelResult::sendFailed:
    return "send failed";
  case TunnelResult::noAnswer:
    return "no answer seen";
  default:
    return "invalid frame";
  }
}

TunnelResult tunnelRequest(const uint8_t *modbus, size_t len, bool afterAnswer, TunnelAnswer &answer)
{
  answer.len = 0;
  uint8_t frame[duozone::MAX_FRAME];
  const size_t n = duozone::buildTunnel(frame, duozone::ADDR_BRIDGE, modbus, len);
  if (!event)
    event = xSemaphoreCreateBinary();
  if (!n || !event)
    return TunnelResult::invalid;
  memcpy(request, modbus, len);
  requestLen = len;

  I2CBusLock lock; // the add-on's other queries pause the sniffer
  i2cSnifferSetFrameWatch(frameWatch);
  TunnelResult result = exchange(frame, n, afterAnswer);
  if (!listener)
    i2cSnifferSetFrameWatch(nullptr);

  if (result == TunnelResult::ok)
  {
    memcpy(answer.frame, answerFrame, answerLen);
    answer.len = answerLen;
    if (answer.parsed().m[1] & 0x80)
      result = TunnelResult::exception;
  }
  return result;
}

bool tunnelSendToFan(const uint8_t *modbus, size_t len)
{
  uint8_t frame[duozone::MAX_FRAME];
  const size_t n = duozone::buildTunnel(frame, duozone::ADDR_FAN, modbus, len);
  if (!n)
    return false;
  I2CBusLock lock;
  ownLen = 0;
  memcpy(ownFrame, frame, n);
  ownUs = nowUs();
  ownLen = n;
  return i2cSendBytes(frame, n, I2C_CMD_OTHER);
}

void tunnelListen(TunnelListener newListener)
{
  if (newListener && !event)
    event = xSemaphoreCreateBinary(); // the watch must never run without it
  listener = newListener;
  i2cSnifferSetFrameWatch(newListener ? frameWatch : nullptr);
}
