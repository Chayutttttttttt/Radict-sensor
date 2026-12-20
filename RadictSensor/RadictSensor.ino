#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLESecurity.h>
#include <esp_timer.h>
#include <esp_random.h>
#include <atomic>

namespace Gait {

constexpr char serviceUuid[] = "ee0adee2-7ab4-4f26-b665-eede2ac74abf";
constexpr char uuidPrefix[] = "530971ee-c6da-4e29-bb89-deb791553b";
constexpr uint8_t resetPin = D1, intPin = D2, csPin = D3, wakePin = D4;
constexpr uint32_t spiHz = 2000000;
static_assert(SCK == D8 && MISO == D9 && MOSI == D10);
static_assert(D1 == 3 && D2 == 4 && D3 == 5 && D4 == 6 && D8 == 8 && D9 == 9 && D10 == 10);
constexpr uint32_t periodUs = 10000, toleranceUs = 5000;
// G sessions follow the 100 Hz gyro. Allow one nominal 125 Hz accel period
// of skew, independently of the 15 ms interruption threshold.
constexpr uint32_t maxSkewUs = 8000, lookaheadUs = 25000;
constexpr uint16_t capacity = 220;
constexpr uint8_t batch = 5;
constexpr uint8_t accel = 1, gyro = 2, stepDetector = 0x18, stepCounter = 0x11;

uint64_t nowUs() {
  return esp_timer_get_time();
}

uint16_t get16(const uint8_t *p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

uint32_t get32(const uint8_t *p) {
  return get16(p) | (uint32_t(get16(p + 2)) << 16);
}

struct __attribute__((packed)) Sample {
  uint16_t offsetUs;
  int16_t gyroDeltaUs;
  uint8_t accSeq, gyroSeq, flags, quality;
  int16_t axis[6];
};

// Optional T-session trailer after the last populated sample (also on Replay).
// Detector time is on the same board clock as the IMU, independent of BLE delivery.
struct __attribute__((packed)) StepData {
  uint64_t detectorUs;  // 0 if no new event
  int32_t counter;      // SH-2 cumulative uint16, -1 until the first report
};

struct __attribute__((packed)) Frame {
  uint32_t session, boot, number, firstSample;
  uint64_t startUs;
  uint8_t count, tickUs, reserved, version;
  Sample samples[batch];
  StepData steps;
};

static_assert(sizeof(Sample) == 20 && offsetof(Frame, steps) == 128 && sizeof(Frame) == 140);
constexpr uint8_t hasAcc = 1, hasGyro = 2, accLoss = 4, gyroLoss = 8;
constexpr uint8_t timeGap = 16, restartGap = 32, estimatedTime = 64, clipped = 128;

struct Report {
  uint64_t stamp;
  int16_t axis[3];
  uint8_t seq, quality, flags;
};

struct Stream {
  Report pending[8];
  uint8_t size, lastSeq;
  uint64_t lastTime;
  uint32_t received, lost;
  uint16_t hz;
  bool inSession;
};

struct Session {
  uint32_t id, frames, samples, incomplete, imuGaps, resets, txErrors;
  uint64_t start, stop, last, lastTick;
  uint32_t surplus;
  bool running, gyroClock, withSteps;
  uint64_t detectorUs, pendingDetector;
  int32_t counter;
  uint32_t lostDetectors;
  uint8_t detectorSeq;
  uint8_t pendingFlags;
};

Frame history[capacity], partial;
Session run = {};
int32_t chipCounter = -1;
Stream streams[2];
uint32_t bootId;
uint64_t deviceId;
int16_t latest[6];
uint64_t latestTime;
uint32_t product, ranges[2], busErrors, badPackets;
bool configured;
uint64_t configuredAt;
uint32_t reportBaseline[2];

uint32_t oldest() {
  return run.frames > capacity ? run.frames - capacity : 0;
}

void seal() {
  if (!partial.count) return;
  if (run.withSteps) {
    partial.steps = {run.pendingDetector, run.counter};
    run.pendingDetector = 0;
  }
  history[run.frames % capacity] = partial;
  ++run.frames;
  partial.count = 0;
}

void appendSample(const Report *a, const Report *g) {
  const uint64_t stamp = a ? a->stamp : g->stamp;
  if (a && g) {
    memcpy(latest, a->axis, 6);
    memcpy(latest + 3, g->axis, 6);
    latestTime = stamp;
  }
  if (!run.running || stamp < run.start) return;
  if (run.last && stamp <= run.last) {
    run.pendingFlags |= timeGap;
    ++run.imuGaps;
    return;
  }
  // Protocol 2 still carries the original acceleration timestamp and signed
  // gyro offset. Only the cadence check follows the gyro clock.
  const uint64_t tick = run.gyroClock && g ? g->stamp : stamp;
  const uint64_t previous = run.lastTick ? run.lastTick : run.start;
  if (tick > previous + periodUs + toleranceUs) {
    run.pendingFlags |= timeGap;
    ++run.imuGaps;
  }
  run.last = stamp;
  run.lastTick = tick;
  if (partial.count && stamp - partial.startUs > UINT16_MAX) seal();
  if (!partial.count) {
    partial = {run.id, bootId, run.frames, run.samples, stamp, 0, 1, uint8_t(run.withSteps), 2, {}, {}};
  }
  Sample &s = partial.samples[partial.count++];
  s.offsetUs = stamp - partial.startUs;
  s.flags = run.pendingFlags;
  run.pendingFlags = 0;
  if (a) {
    memcpy(s.axis, a->axis, 6);
    s.flags |= hasAcc | a->flags;
    s.accSeq = a->seq;
    s.quality = a->quality;
  }
  if (g) {
    memcpy(s.axis + 3, g->axis, 6);
    s.flags |= hasGyro | g->flags;
    s.gyroSeq = g->seq;
    s.quality |= g->quality << 2;
  }
  if (a && g) s.gyroDeltaUs = int64_t(g->stamp) - int64_t(a->stamp);
  else ++run.incomplete;
  ++run.samples;
  if (partial.count == batch) seal();
}

void pop(Stream &s) {
  --s.size;
  memmove(s.pending, s.pending + 1, s.size * sizeof(Report));
}

uint64_t skew(uint64_t a, uint64_t b) {
  return a > b ? a - b : b - a;
}

void skipExtraAccel(Stream &a) {
  // A skipped report may itself be the first after a real sequence loss.
  run.pendingFlags |= a.pending[0].flags & accLoss;
  ++run.surplus;
  pop(a);
}

// The queues are sorted and bounded to eight entries. Matching the earliest
// feasible pair first counts how many remaining gyro ticks can be served.
uint8_t remainingPairs(const Stream &a, const Stream &g, uint8_t ai) {
  uint8_t count = 0;
  for (uint8_t gi = 1; gi < g.size && ai < a.size; ++gi) {
    const uint64_t tick = g.pending[gi].stamp;
    while (ai < a.size && a.pending[ai].stamp + maxSkewUs < tick) ++ai;
    if (ai < a.size && a.pending[ai].stamp <= tick + maxSkewUs) {
      ++ai;
      ++count;
    }
  }
  return count;
}

// A pair uses the accel stamp on the wire. If it crosses a following
// gyro tick, that tick must also have a later accel, otherwise its
// standalone timestamp would go backwards. Check the entire overlap.
bool orderedPair(const Stream &a, const Stream &g, uint8_t ai) {
  for (uint8_t gi = 1; gi < g.size && a.pending[ai].stamp >= g.pending[gi].stamp; ++gi) {
    ++ai;
    if (ai >= a.size || a.pending[ai].stamp > g.pending[gi].stamp + maxSkewUs) return false;
  }
  return true;
}

// The BNO086 may deliver 125 accel and 100 gyro reports/s for identical
// requests. Choose a nearby real measurement without starving later ticks.
// No interpolation, reuse or waiting beyond the bounded lookahead.
void matchGyroTicks(uint64_t now, bool drain) {
  Stream &a = streams[0], &g = streams[1];
  while (a.size || g.size) {
    const uint64_t tick = g.size ? g.pending[0].stamp : a.pending[0].stamp;
    if (!drain && a.size < 8 && g.size < 8 && now < tick + lookaheadUs) break;
    if (!g.size || (a.size && a.pending[0].stamp + maxSkewUs < tick)) {
      const uint64_t last = run.lastTick ? run.lastTick : run.start;
      // Preserve standalone readings during an actual gyro outage.
      if (a.pending[0].stamp >= last + periodUs &&
          (!g.size || tick > last + periodUs + toleranceUs)) {
        appendSample(a.pending, nullptr);
        pop(a);
      } else {
        skipExtraAccel(a);
      }
      continue;
    }
    if (!a.size || a.pending[0].stamp > tick + maxSkewUs || !orderedPair(a, g, 0)) {
      appendSample(nullptr, g.pending);
      pop(g);
      continue;
    }
    while (a.size > 1 && skew(a.pending[1].stamp, tick) < skew(a.pending[0].stamp, tick)) {
      if (!orderedPair(a, g, 1) || remainingPairs(a, g, 2) < remainingPairs(a, g, 1)) break;
      skipExtraAccel(a);
    }
    appendSample(a.pending, g.pending);
    pop(a);
    pop(g);
  }
}

void matchReports(uint64_t now, bool drain = false) {
  if (run.running && run.gyroClock) return matchGyroTicks(now, drain);
  Stream &a = streams[0], &g = streams[1];
  while (a.size || g.size) {
    const Report *ar = a.size ? a.pending : nullptr;
    const Report *gr = g.size ? g.pending : nullptr;
    if (ar && gr) {
      if (ar->stamp + toleranceUs < gr->stamp) gr = nullptr;
      else if (gr->stamp + toleranceUs < ar->stamp) ar = nullptr;
    } else if (!drain && a.size < 8 && g.size < 8 &&
               now < (ar ? ar->stamp : gr->stamp) + 3 * periodUs) {
      break;
    }
    appendSample(ar, gr);
    if (ar) pop(a);
    if (gr) pop(g);
  }
}

void acceptReport(const uint8_t *p, uint64_t stamp, bool estimated) {
  // SH-2 can deliver a buffered pre-start report just after the start command.
  if (run.running && run.gyroClock && stamp < run.start) return;
  const int index = p[0] - 1;
  Stream &s = streams[index];
  if (s.lastTime && (stamp <= s.lastTime || (p[1] == s.lastSeq && stamp - s.lastTime < 1000000))) {
    ++badPackets;
    if (run.running) run.pendingFlags |= timeGap;
    return;
  }
  if (s.size == 8) matchReports(stamp);
  Report &r = s.pending[s.size++];
  r = {stamp, {}, p[1], uint8_t(p[2] & 3), uint8_t(estimated ? estimatedTime : 0)};
  if (run.running && s.inSession && stamp >= run.start) {
    const uint8_t missed = uint8_t(r.seq - s.lastSeq - 1);
    if (missed) {
      s.lost += missed;
      r.flags |= index ? gyroLoss : accLoss;
    }
  }
  for (int i = 0; i < 3; ++i) {
    r.axis[i] = int16_t(get16(p + 4 + 2 * i));
    const uint32_t limit = ranges[index];
    if (r.axis[i] == INT16_MAX || r.axis[i] == INT16_MIN ||
        (limit && uint32_t(abs(int(r.axis[i]))) >= limit)) r.flags |= clipped;
  }
  s.inSession = run.running && stamp >= run.start;
  s.lastTime = stamp;
  s.lastSeq = r.seq;
  ++s.received;
}

void stopSession() {
  if (!run.running) return;
  matchReports(nowUs(), true);
  seal();
  run.running = false;
  run.stop = nowUs();
  const uint64_t previous = run.lastTick ? run.lastTick : run.start;
  if (run.stop > previous + periodUs + toleranceUs) ++run.imuGaps;
}

bool ready(uint64_t now) {
  return configured && latestTime && now < latestTime + 150000;
}

TaskHandle_t imuTask;
volatile uint64_t intTime;
portMUX_TYPE intLock = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR dataReady() {
  portENTER_CRITICAL_ISR(&intLock);
  intTime = esp_timer_get_time();
  portEXIT_CRITICAL_ISR(&intLock);
  BaseType_t wake = pdFALSE;
  vTaskNotifyGiveFromISR(imuTask, &wake);
  if (wake) portYIELD_FROM_ISR();
}

alignas(4) uint8_t packet[1024];
uint8_t control[21], controlSeq;
uint64_t packetTime, retryAt;
bool timeEstimated;
uint8_t failures;

uint64_t takeEdge() {
  portENTER_CRITICAL(&intLock);
  const uint64_t edge = intTime;
  intTime = 0;
  portEXIT_CRITICAL(&intLock);
  return edge;
}

int exchangePacket() {
  const uint64_t edge = takeEdge();
  const uint64_t start = nowUs();
  timeEstimated = !edge || start - edge > 30000;
  packetTime = timeEstimated ? start : edge;

  const uint16_t outgoing = control[0];
  if (outgoing) memcpy(packet, control, outgoing);
  else memset(packet, 0, 4);
  SPI.beginTransaction(SPISettings(spiHz, MSBFIRST, SPI_MODE3));
  digitalWrite(csPin, LOW);
  delayMicroseconds(1);
  if (outgoing) digitalWrite(wakePin, HIGH);
  SPI.transfer(packet, 4);
  const uint16_t incoming = get16(packet);
  const bool valid = !incoming || (incoming >= 4 && incoming <= sizeof(packet));
  const uint16_t sent = outgoing ? outgoing : 4;
  const uint16_t length = valid && incoming > sent ? incoming : sent;
  if (length > sent) memset(packet + sent, 0, length - sent);
  if (length > 4) SPI.transfer(packet + 4, length - 4);
  digitalWrite(csPin, HIGH);
  SPI.endTransaction();
  control[0] = 0;
  return valid ? int(incoming) : -1;
}

void acceptStep(const uint8_t *p, uint64_t stamp) {
  if (p[0] == stepCounter) {
    chipCounter = get16(p + 8);
    if (run.running && run.withSteps && stamp >= run.start) run.counter = chipCounter;
    return;
  }
  if (!run.running || !run.withSteps) return;
  // CEVA SH-2 Step Detector carries the detection latency in microseconds.
  const uint32_t latency = get32(p + 4);
  if (stamp <= latency || stamp - latency < run.start) return;
  const uint64_t event = stamp - latency;
  if (run.detectorUs) {
    if (event <= run.detectorUs || p[1] == run.detectorSeq) return;
    run.lostDetectors += uint8_t(p[1] - run.detectorSeq - 1);
  }
  run.detectorSeq = p[1];
  run.detectorUs = event;
  // Default step separation is 300 ms, a 5-sample frame spans ~50 ms.
  // If SH-2 delivers a burst, seal early or report loss without inventing IMU rows.
  if (run.pendingDetector) seal();
  if (run.pendingDetector) ++run.lostDetectors;
  run.pendingDetector = event;
}

void parseReports(const uint8_t *p, size_t length, uint64_t irq, bool estimated) {
  int64_t base = 0;
  while (length) {
    if ((*p == 0xfb || *p == 0xfa) && length >= 5) {
      if (*p == 0xfb) base = -int64_t(get32(p + 1));
      else base += int32_t(get32(p + 1));
      p += 5;
      length -= 5;
    } else {
      // CEVA sh2.c report lengths, including the 4-byte common header.
      const size_t size = *p == accel || *p == gyro ? 10 :
                          *p == stepDetector ? 8 : *p == stepCounter ? 12 : 0;
      if (!size || length < size) {
        ++badPackets;
        break;
      }
      const uint16_t delayTicks = ((p[2] & 0xfc) << 6) | p[3];
      const int64_t stamp = int64_t(irq) + 100 * (base + delayTicks);
      if (stamp > 0 && stamp <= int64_t(irq) + periodUs && stamp >= int64_t(irq) - 500000) {
        if (*p == stepDetector || *p == stepCounter) acceptStep(p, stamp);
        else acceptReport(p, stamp, estimated);
      } else {
        ++badPackets;
      }
      p += size;
      length -= size;
    }
  }
}

enum Phase { Search, Resetting, Booting, Identify, AccRange, GyroRange, StartDetector, StartCounter, StartAccel, StartGyro, Streaming };
Phase phase = Search;

void offline() {
  digitalWrite(wakePin, HIGH);
  control[0] = 0;
  if (configured) {
    matchReports(nowUs(), true);
    seal();
    if (run.running) {
      ++run.resets;
      run.pendingFlags |= restartGap;
    }
  }
  for (Stream &s : streams) {
    s.size = 0;
    s.lastTime = 0;
    s.inSession = false;
    s.hz = 0;
  }
  chipCounter = -1;
  if (run.running && run.withSteps) {
    run.counter = -1;
    if (run.pendingDetector) ++run.lostDetectors;
    run.pendingDetector = run.detectorUs = 0;
  }
  latestTime = 0;
  configured = false;
  phase = Search;
  retryAt = nowUs() + 1000000;
}

void queueControl(Phase next, const uint8_t *payload, size_t size) {
  if (control[0] || size > sizeof(control) - 4) {
    ++busErrors;
    return offline();
  }
  control[0] = size + 4;
  control[1] = 0;
  control[2] = 2;
  control[3] = controlSeq++;
  memcpy(control + 4, payload, size);
  phase = next;
  retryAt = nowUs() + 50000;
  digitalWrite(wakePin, LOW);
}

void enableReport(uint8_t id) {
  uint8_t cmd[17] = {0xfd, id};
  // Steps are event-driven. Keep the two motion report intervals at 10 ms.
  const uint32_t interval = (id == stepDetector || id == stepCounter) ? 50000 : periodUs;
  memcpy(cmd + 5, &interval, 4);
  const Phase next = id == stepDetector ? StartDetector : id == stepCounter ? StartCounter :
                     id == accel ? StartAccel : StartGyro;
  queueControl(next, cmd, sizeof(cmd));
}

void readRange(bool isGyro) {
  uint8_t cmd[] = {0xf4, 0, 0, 0, uint8_t(isGyro ? 6 : 2), 0xe3, 2, 0};
  queueControl(isGyro ? GyroRange : AccRange, cmd, sizeof(cmd));
}

void controlSent() {
  if (phase == StartDetector) {
    enableReport(stepCounter);
  } else if (phase == StartCounter) {
    enableReport(accel);
  } else if (phase == StartAccel) {
    enableReport(gyro);
  } else if (phase == StartGyro) {
    configuredAt = nowUs();
    configured = true;
    phase = Streaming;
  } else {
    retryAt = nowUs() + (phase == Identify ? 500000 : 150000);
  }
}

void handlePacket(int length) {
  if (length <= 4) return;
  const uint8_t channel = packet[2];
  const uint8_t *p = packet + 4;
  if (channel == 1 && p[0] == 1) {
    if (phase != Booting) return offline();
    const uint8_t request[] = {0xf9, 0};
    queueControl(Identify, request, sizeof(request));
  } else if (channel == 2 && phase == Identify && p[0] == 0xf8 && length >= 20) {
    product = get32(p + 4);
    if (product) readRange(false);
  } else if (channel == 2 && (phase == AccRange || phase == GyroRange) &&
             length >= 20 && p[0] == 0xf3) {
    const bool isGyro = phase == GyroRange;
    if (get16(p + 12) != (isGyro ? 0xe306 : 0xe302)) return;
    const int offset = get16(p + 2);
    const int words = p[1] >> 4;
    if (offset <= 1 && words > 1 - offset && words <= 2) {
      ranges[isGyro] = get32(p + 4 + 4 * (1 - offset));
    }
    if (ranges[isGyro] || (p[1] & 15)) {
      if (isGyro) enableReport(stepDetector);
      else readRange(true);
    }
  } else if ((configured || phase == StartAccel || phase == StartGyro) && (channel == 3 || channel == 4)) {
    parseReports(p, length - 4, packetTime, timeEstimated);
  }
}

void serviceImu() {
  const uint64_t now = nowUs();
  if (phase == Search) {
    if (now < retryAt) return;
    digitalWrite(csPin, HIGH);
    digitalWrite(wakePin, HIGH);
    digitalWrite(resetPin, LOW);
    phase = Resetting;
    retryAt = now + 10000;
    return;
  }
  if (phase == Resetting) {
    if (now < retryAt) return;
    controlSeq = failures = 0;
    product = ranges[0] = ranges[1] = 0;
    takeEdge();
    digitalWrite(resetPin, HIGH);
    phase = Booting;
    retryAt = now + 2000000;
    return;
  }
  if (!configured && now >= retryAt) {
    if (!control[0] && phase == AccRange) readRange(true);
    else if (!control[0] && phase == GyroRange) enableReport(stepDetector);
    else {
      ++busErrors;
      return offline();
    }
  }
  if (configured && now > configuredAt + 1000000 &&
      (now > streams[0].lastTime + 500000 || now > streams[1].lastTime + 500000)) {
    return offline();
  }
  for (int i = 0; i < 6 && digitalRead(intPin) == LOW; ++i) {
    const bool sending = control[0] != 0;
    const int n = exchangePacket();
    if (n < 0) {
      ++busErrors;
      if (sending || ++failures >= 5) return offline();
      break;
    }
    failures = 0;
    if (sending) controlSent();
    if (n) handlePacket(n);
    if (phase == Search || !n) break;
  }
  matchReports(nowUs());
  if (partial.count && now > partial.startUs + 60000 + (run.gyroClock ? lookaheadUs : 0)) seal();
}

enum Attribute { Heartbeat, Identity, Control, Status, Sync, Raw, Replay, Info, Preview, Result, Total };
BLECharacteristic *attr[Total];
std::atomic<int> connection{-1};
std::atomic<uint32_t> generation{0}, subscriptions{0}, rejected{0};
QueueHandle_t commands;
uint32_t linkVersion, liveCursor, heartbeatSeq;
bool liveEnabled;

struct Request {
  uint64_t received;
  uint32_t link;
  char text[20];
};

struct Transfer {
  Frame data;
  uint16_t bytes, chunk;
  uint8_t index, total;
  uint64_t deadline;
};

Transfer live, replay;

bool subscribed(Attribute id) {
  return subscriptions.load() & (1u << id);
}

bool encrypted() {
  ble_gap_conn_desc peer;
  const int handle = connection.load();
  return handle >= 0 && ble_gap_conn_find(handle, &peer) == 0 && peer.sec_state.encrypted;
}

bool notifyBytes(Attribute id, const void *data, size_t len) {
  const int handle = connection.load();
  if (handle < 0 || !subscribed(id) || linkVersion != generation.load()) return false;
  if (id != Heartbeat && !encrypted()) return false;
  if (ble_att_mtu(handle) < len + 3) return false;
  os_mbuf *buf = ble_hs_mbuf_from_flat(data, len);
  if (!buf) return false;
  return ble_gatts_notify_custom(handle, attr[id]->getHandle(), buf) == 0;
}

void publish(Attribute id, const char *message) {
  attr[id]->setValue(message);
  if (subscribed(id)) notifyBytes(id, message, strlen(message));
}

class ConnectionEvents : public BLEServerCallbacks {
  void onConnect(BLEServer *, ble_gap_conn_desc *peer) override {
    subscriptions = 0;
    ++generation;
    connection = peer->conn_handle;
  }

  void onDisconnect(BLEServer *) override {
    connection = -1;
    subscriptions = 0;
    ++generation;
  }
};

portMUX_TYPE snapshotLock = portMUX_INITIALIZER_UNLOCKED;
char statusText[480], infoText[220], previewText[80];

void cacheText(char *target, size_t capacityBytes, const char *text) {
  const size_t length = min(strlen(text), capacityBytes - 1);
  portENTER_CRITICAL(&snapshotLock);
  memcpy(target, text, length);
  target[length] = 0;
  portEXIT_CRITICAL(&snapshotLock);
}

class AttributeEvents : public BLECharacteristicCallbacks {
  void onRead(BLECharacteristic *source) override {
    const char *text = nullptr;
    if (source == attr[Gait::Status]) text = statusText;
    if (source == attr[Info]) text = infoText;
    if (source == attr[Preview]) text = previewText;
    if (!text) return;
    char snapshot[sizeof(statusText)];
    portENTER_CRITICAL(&snapshotLock);
    memcpy(snapshot, text, strlen(text) + 1);
    portEXIT_CRITICAL(&snapshotLock);
    source->setValue(snapshot);
  }

  void onSubscribe(BLECharacteristic *source, ble_gap_conn_desc *, uint16_t value) override {
    for (int id = 0; id < Total; ++id) {
      if (source != attr[id]) continue;
      if (value & 1) subscriptions.fetch_or(1u << id);
      else subscriptions.fetch_and(~(1u << id));
      break;
    }
  }

  void onWrite(BLECharacteristic *source) override {
    Request req = {};
    req.received = nowUs();
    req.link = generation.load();
    const size_t len = source->getLength();
    if ((source != attr[Control] && source != attr[Sync]) ||
        len != (source == attr[Sync] ? 8 : 19) || memchr(source->getData(), 0, len)) {
      ++rejected;
      return;
    }
    memcpy(req.text, source->getData(), len);
    if (xQueueSend(commands, &req, 0) != pdTRUE) ++rejected;
  }
};

void updateStatus() {
  char s[480];
  const uint64_t now = nowUs();
  snprintf(s, sizeof(s),
    "boot=%08lX sid=%08lX state=%s imu=%s bus=SPI ready=%d n=%lu frames=%lu oldest=%lu "
    "partial=%u incomplete=%lu gaps=%lu resets=%lu missing=%lu,%lu hz=%u,%u spi=%lu malformed=%lu "
    "txerr=%lu rejected=%lu start=%llu stop=%llu next=%lu free=%lu min=%lu clock=%s extra_acc=%lu",
    bootId, run.id, run.running ? "RUN" : (run.id ? "END" : "IDLE"),
    configured ? "ON" : (phase == Search ? "ABSENT" : "INIT"), ready(now),
    run.samples, run.frames, oldest(), partial.count, run.incomplete, run.imuGaps, run.resets,
    streams[0].lost, streams[1].lost, streams[0].hz, streams[1].hz,
    busErrors, badPackets, run.txErrors, rejected.load(), run.start, run.stop, liveCursor, ESP.getFreeHeap(), ESP.getMinFreeHeap(),
    run.gyroClock ? "gyro" : "raw", run.surplus);
  if (run.withSteps) {
    const size_t n = strlen(s);
    snprintf(s + n, sizeof(s) - n, " sc=%ld sd_tail=%llu sd_lost=%lu",
             run.counter, run.pendingDetector, run.lostDetectors);
  }
  cacheText(statusText, sizeof(statusText), s);
  snprintf(s, sizeof(s),
    "fw=2.3 proto=2 part=%08lX reports=01,02 q=8,9 units=m/s2,rad/s axes=XYZ,XYZ "
    "rangeQ=%lu,%lu target_us=10000 tolerance_us=5000 tick_us=1 capacity=%u gyro_sync_us=%lu steps=18,11",
    product, ranges[0], ranges[1], capacity, maxSkewUs);
  cacheText(infoText, sizeof(infoText), s);
  if (ready(now)) {
    snprintf(s, sizeof(s), "a=%d,%d,%d g=%d,%d,%d", latest[0], latest[1], latest[2], latest[3], latest[4], latest[5]);
  } else {
    strcpy(s, "NO_PAIR");
  }
  cacheText(previewText, sizeof(previewText), s);
}

void answer(const char *message) {
  updateStatus();
  publish(Result, message);
}

bool loadFrame(Transfer &tx, uint32_t number) {
  const int handle = connection.load();
  if (handle < 0 || number < oldest() || number >= run.frames) return false;
  const uint16_t mtu = ble_att_mtu(handle);
  if (mtu < 23) return false;
  tx.data = history[number % capacity];
  tx.bytes = offsetof(Frame, samples) + tx.data.count * sizeof(Sample);
  if (tx.data.reserved == 1) {
    // A short final frame has fewer than five samples. Omit the unused slots.
    memmove(reinterpret_cast<uint8_t *>(&tx.data) + tx.bytes, &tx.data.steps, sizeof(StepData));
    tx.bytes += sizeof(StepData);
  }
  tx.chunk = min(uint16_t(mtu - 9), tx.bytes);
  tx.index = 0;
  tx.total = (tx.bytes + tx.chunk - 1) / tx.chunk;
  tx.deadline = nowUs() + 500000;
  return true;
}

bool sendPart(Transfer &tx, Attribute id) {
  if (!tx.total) return false;
  if (nowUs() > tx.deadline || !subscribed(id)) {
    ++run.txErrors;
    tx.total = 0;
    if (id == Replay) answer("REPLAY_TIMEOUT");
    return false;
  }
  uint8_t fragment[6 + sizeof(Frame)];
  memcpy(fragment, &tx.data.number, 4);
  fragment[4] = tx.index;
  fragment[5] = tx.total;
  const size_t offset = tx.index * tx.chunk;
  const size_t size = min(size_t(tx.chunk), size_t(tx.bytes - offset));
  memcpy(fragment + 6, reinterpret_cast<const uint8_t *>(&tx.data) + offset, size);
  if (notifyBytes(id, fragment, size + 6) && ++tx.index == tx.total) {
    tx.total = 0;
    if (id == Replay) answer("REPLAY_SENT");
    return true;
  }
  return false;
}

void sendFrames() {
  if (!subscribed(Raw) || !encrypted()) {
    live.total = 0;
    liveEnabled = false;
  } else {
    liveEnabled = true;
    if (!live.total) {
      if (liveCursor < oldest()) {
        run.txErrors += oldest() - liveCursor;
        liveCursor = oldest();
      }
      if (liveCursor < run.frames) loadFrame(live, liveCursor);
    }
    if (sendPart(live, Raw)) ++liveCursor;
  }
  sendPart(replay, Replay);
}

bool hex32(const char *text, uint32_t &out) {
  out = 0;
  for (int i = 0; i < 8; ++i) {
    const char c = text[i];
    uint8_t n;
    if (c >= '0' && c <= '9') n = c - '0';
    else if (c >= 'a' && c <= 'f') n = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') n = c - 'A' + 10;
    else return false;
    out = (out << 4) | n;
  }
  return true;
}

void beginSession(uint32_t id, bool gyroClock = false, bool withSteps = false) {
  if (run.running) {
    return answer(id == run.id ? "RUN" : "BUSY");
  }
  if (id <= run.id) return answer("OLD_SESSION");
  if (!ready(nowUs())) return answer("NO_IMU");
  if (live.total || replay.total || (liveEnabled && liveCursor < run.frames)) return answer("DRAINING");
  for (int i = 0; i < 2; ++i) {
    streams[i].size = 0;
    streams[i].lost = 0;
    streams[i].inSession = false;
  }
  run = {};
  run.id = id;
  run.gyroClock = gyroClock;
  run.withSteps = withSteps;
  run.counter = chipCounter;
  run.start = nowUs();
  run.running = true;
  liveCursor = 0;
  partial.count = 0;
  answer("RUN");
}

void handleRequest(const Request &req) {
  if (req.link != generation.load() || !encrypted()) return;
  const char *s = req.text;
  uint32_t id, arg;
  if (strlen(s) == 8) {
    if (!hex32(s, id)) return answer("FORMAT");
    if (!subscribed(Sync)) return answer("NEED_SYNC_NOTIFY");
    uint8_t response[20];
    memcpy(response, &id, 4);
    memcpy(response + 4, &req.received, 8);
    const uint64_t sent = nowUs();
    memcpy(response + 12, &sent, 8);
    if (!notifyBytes(Sync, response, sizeof(response))) return answer("SYNC_ERROR");
    return;
  }
  if (s[1] != ':' || s[10] != ':' || !hex32(s + 2, id) || !hex32(s + 11, arg) || !id) {
    return answer("FORMAT");
  }
  if (s[0] == 'P') {
    if (id != run.id) return answer("SESSION");
    if (!subscribed(Replay)) return answer("NEED_REPLAY_NOTIFY");
    if (replay.total) return answer("BUSY");
    if (arg < oldest()) return answer("GAP");
    if (arg >= run.frames) return answer("NOT_READY");
    return answer(loadFrame(replay, arg) ? "REPLAY" : "LINK");
  }
  if (arg != bootId) return answer("BOOT");
  // Only T opts into the trailer. S and G keep their original byte layout.
  if (s[0] == 'T') return beginSession(id, true, true);
  if (s[0] == 'S' || s[0] == 'G') return beginSession(id, s[0] == 'G');
  if (s[0] != 'E') return answer("FORMAT");
  if (id != run.id) return answer("SESSION");
  stopSession();
  answer("END");
}

void serviceLink() {
  const uint32_t version = generation.load();
  if (linkVersion != version) {
    linkVersion = version;
    liveEnabled = false;
    live.total = replay.total = 0;
    attr[Result]->setValue("LINK");
  }
  Request req;
  if (xQueueReceive(commands, &req, 0) == pdTRUE) handleRequest(req);
  sendFrames();
}

bool startBluetooth() {
  Preferences store;
  if (!store.begin("radict", false)) return false;
  deviceId = store.getULong64("device", 0);
  if (!deviceId) {
    esp_fill_random(&deviceId, sizeof(deviceId));
    if (!deviceId || store.putULong64("device", deviceId) != 8) return false;
  }
  store.end();
  char name[24];
  snprintf(name, sizeof(name), "Radict Sensor %04X", uint16_t(deviceId));
  if (!BLEDevice::init(name)) return false;
  bootId = esp_random();
  BLEDevice::setMTU(247);
  static BLESecurity security;
  security.setAuthenticationMode(true, false, true);
  security.setForceAuthentication(false);
  BLEServer *server = BLEDevice::createServer();
  if (!server) return false;
  static ConnectionEvents events;
  server->setCallbacks(&events);
  server->advertiseOnDisconnect(true);
  BLEService *service = server->createService(BLEUUID(serviceUuid), 48);
  if (!service) return false;
  const uint32_t read = BLECharacteristic::PROPERTY_READ;
  const uint32_t privateRead = read | BLECharacteristic::PROPERTY_READ_ENC;
  const uint32_t write = BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_ENC;
  const uint32_t notify = BLECharacteristic::PROPERTY_NOTIFY;
  constexpr uint8_t suffix[] = {0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x8a, 0x8b, 0x8c};
  const uint32_t properties[] = {
    read | notify, privateRead, write, privateRead, write | notify, notify, notify,
    privateRead, privateRead, privateRead | notify
  };
  static_assert(sizeof(suffix) / sizeof(suffix[0]) == Total);
  static_assert(sizeof(properties) / sizeof(properties[0]) == Total);
  static AttributeEvents callbacks;
  for (int i = 0; i < Total; ++i) {
    char uuid[37];
    snprintf(uuid, sizeof(uuid), "%s%02x", uuidPrefix, suffix[i]);
    attr[i] = service->createCharacteristic(uuid, properties[i]);
    if (!attr[i]) return false;
    attr[i]->setCallbacks(&callbacks);
  }
  char id[48];
  snprintf(id, sizeof(id), "id=%016llX boot=%08lX", deviceId, bootId);
  attr[Identity]->setValue(id);
  attr[Heartbeat]->setValue("seq=0");
  attr[Result]->setValue("IDLE");
  updateStatus();
  attr[Status]->setValue(statusText);
  attr[Info]->setValue(infoText);
  attr[Preview]->setValue(previewText);
  if (!service->start()) return false;
  server->start();
  if (!server->isStarted()) return false;
  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  if (!advertising) return false;
  advertising->addServiceUUID(serviceUuid);
  advertising->setScanResponse(true);
  return advertising->start();
}

void begin() {
  commands = xQueueCreate(8, sizeof(Request));
  imuTask = xTaskGetCurrentTaskHandle();
  pinMode(csPin, OUTPUT);
  digitalWrite(csPin, HIGH);
  pinMode(wakePin, OUTPUT);
  digitalWrite(wakePin, HIGH);
  pinMode(resetPin, OUTPUT);
  digitalWrite(resetPin, LOW);
  pinMode(intPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(intPin), dataReady, FALLING);
  if (!commands || !SPI.begin(SCK, MISO, MOSI, -1) || !startBluetooth()) {
    delay(5000);
    ESP.restart();
  }
  SPI.setDataMode(SPI_MODE3);
}

void tick() {
  static uint64_t nextStatus, lastRate;
  serviceImu();
  serviceLink();
  const uint64_t now = nowUs();
  if (now >= nextStatus) {
    if (lastRate) {
      for (int i = 0; i < 2; ++i) {
        Stream &s = streams[i];
        s.hz = (uint64_t(s.received - reportBaseline[i]) * 1000000 + (now - lastRate) / 2) / (now - lastRate);
        reportBaseline[i] = s.received;
      }
    }
    lastRate = now;
    nextStatus = now + 1000000;
    char text[20];
    snprintf(text, sizeof(text), "seq=%lu", ++heartbeatSeq);
    publish(Heartbeat, text);
    updateStatus();
  }
  ulTaskNotifyTake(pdTRUE, 1);
}
}

void setup() {
  Gait::begin();
}

void loop() {
  Gait::tick();
}
