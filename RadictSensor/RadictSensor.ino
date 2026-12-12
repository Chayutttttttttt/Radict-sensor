#include <Arduino.h>
#include <Wire.h>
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
constexpr uint8_t intPin = 4, batteryPin = 3;
constexpr uint32_t periodUs = 10000, toleranceUs = 5000;
constexpr uint16_t stopMv = 3400;
constexpr float batteryGain = 2.0f;
constexpr int batteryOffsetMv = 0;
constexpr uint16_t capacity = 220;
constexpr uint8_t batch = 5;
constexpr uint8_t accel = 1, gyro = 2;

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

struct __attribute__((packed)) Frame {
  uint32_t session, boot, number, firstSample;
  uint64_t startUs;
  uint8_t count, tickUs, side, version;
  Sample samples[batch];
};

static_assert(sizeof(Sample) == 20 && sizeof(Frame) == 128);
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
  uint64_t start, stop, last;
  char side;
  bool running;
  uint8_t pendingFlags;
  const char *reason;
};

Frame history[capacity], partial;
Session run = {};
Stream streams[2];
uint32_t bootId;
uint64_t deviceId;
uint16_t batteryMv;
bool lowBattery;
uint8_t lowCount;
int16_t latest[6];
uint64_t latestTime;
uint32_t product, ranges[2], busErrors, badPackets;
uint8_t address;
bool configured;
uint64_t configuredAt;
uint32_t reportBaseline[2];

uint32_t oldest() {
  return run.frames > capacity ? run.frames - capacity : 0;
}

void seal() {
  if (!partial.count) return;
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
  const uint64_t previous = run.last ? run.last : run.start;
  if (stamp > previous + periodUs + toleranceUs) {
    run.pendingFlags |= timeGap;
    ++run.imuGaps;
  }
  run.last = stamp;
  if (partial.count && stamp - partial.startUs > UINT16_MAX) seal();
  if (!partial.count) {
    partial = {run.id, bootId, run.frames, run.samples, stamp, 0, 1, uint8_t(run.side), 1, {}};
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

void matchReports(uint64_t now, bool drain = false) {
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

void stopSession(const char *reason) {
  if (!run.running) return;
  matchReports(nowUs(), true);
  seal();
  run.running = false;
  run.stop = nowUs();
  const uint64_t previous = run.last ? run.last : run.start;
  if (run.stop > previous + periodUs + toleranceUs) ++run.imuGaps;
  run.reason = reason;
}

bool ready(uint64_t now) {
  return configured && latestTime && now < latestTime + 150000;
}

void readBattery() {
  uint32_t mv = 0;
  for (int i = 0; i < 16; ++i) mv += analogReadMilliVolts(batteryPin);
  const int value = lroundf(mv * batteryGain / 16.0f) + batteryOffsetMv;
  batteryMv = value >= 2000 && value <= 4500 ? value : 0;
  if (batteryMv && batteryMv < stopMv) {
    if (lowCount < 3) ++lowCount;
    if (lowCount == 3) {
      lowBattery = true;
      stopSession("LOW");
    }
  } else {
    lowCount = 0;
    if (batteryMv >= stopMv + 150) lowBattery = false;
  }
}

volatile uint64_t intTime;
portMUX_TYPE intLock = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR dataReady() {
  portENTER_CRITICAL_ISR(&intLock);
  intTime = esp_timer_get_time();
  portEXIT_CRITICAL_ISR(&intLock);
}

uint8_t channelSeq[3];
uint8_t packet[1024];
uint64_t packetTime, retryAt, nextProbe;
bool timeEstimated;
uint8_t failures;

bool writePacket(uint8_t channel, const uint8_t *data, uint8_t n) {
  uint8_t header[] = {uint8_t(n + 4), 0, channel, channelSeq[channel]++};
  Wire.beginTransmission(address);
  Wire.write(header, 4);
  Wire.write(data, n);
  if (!Wire.endTransmission()) return true;
  ++busErrors;
  return false;
}

int readPacket() {
  portENTER_CRITICAL(&intLock);
  const uint64_t edge = intTime;
  intTime = 0;
  portEXIT_CRITICAL(&intLock);
  const uint64_t start = nowUs();
  timeEstimated = !edge || start - edge > 30000;
  packetTime = timeEstimated ? start : edge;
  if (Wire.requestFrom(address, size_t(4)) != 4) return -1;
  uint8_t header[4];
  if (Wire.readBytes(header, 4) != 4) return -1;
  const uint16_t length = get16(header) & 0x7fff;
  if (!length) return 0;
  if (length < 4 || length > sizeof(packet)) return -1;
  size_t offset = 0;
  while (offset < length) {
    const size_t skip = offset ? 4 : 0;
    const size_t chunk = min(size_t(128), length - offset + skip);
    if (Wire.requestFrom(address, chunk) != chunk) return -1;
    for (size_t i = 0; i < skip; ++i) Wire.read();
    if (Wire.readBytes(packet + offset, chunk - skip) != chunk - skip) return -1;
    offset += chunk - skip;
  }
  if ((get16(packet) & 0x7fff) != length || packet[2] != header[2] || packet[3] != header[3]) return -1;
  return length;
}

void parseReports(const uint8_t *p, size_t length, uint64_t irq, bool estimated) {
  int64_t base = 0;
  while (length) {
    if ((*p == 0xfb || *p == 0xfa) && length >= 5) {
      if (*p == 0xfb) base = -int64_t(get32(p + 1));
      else base += int32_t(get32(p + 1));
      p += 5;
      length -= 5;
    } else if ((*p == accel || *p == gyro) && length >= 10) {
      const uint16_t delayTicks = ((p[2] & 0xfc) << 6) | p[3];
      const int64_t stamp = int64_t(irq) + 100 * (base + delayTicks);
      if (stamp > 0 && stamp <= int64_t(irq) + periodUs && stamp >= int64_t(irq) - 500000) {
        acceptReport(p, stamp, estimated);
      } else {
        ++badPackets;
      }
      p += 10;
      length -= 10;
    } else {
      ++badPackets;
      break;
    }
  }
}

enum Phase { Search, Booting, Identify, AccRange, GyroRange, Streaming };
Phase phase = Search;

void offline() {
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
  latestTime = 0;
  configured = false;
  phase = Search;
  retryAt = nowUs() + 1000000;
}

bool enableReport(uint8_t id) {
  uint8_t cmd[17] = {0xfd, id};
  memcpy(cmd + 5, &periodUs, 4);
  return writePacket(2, cmd, sizeof(cmd));
}

void setupReports() {
  if (!enableReport(accel) || !enableReport(gyro)) {
    offline();
    return;
  }
  configuredAt = nowUs();
  configured = true;
  phase = Streaming;
}

void readRange(bool isGyro) {
  phase = isGyro ? GyroRange : AccRange;
  uint8_t cmd[] = {0xf4, 0, 0, 0, uint8_t(isGyro ? 6 : 2), 0xe3, 2, 0};
  writePacket(2, cmd, sizeof(cmd));
  retryAt = nowUs() + 150000;
}

void handlePacket(int length) {
  if (length <= 4) return;
  const uint8_t channel = packet[2];
  const uint8_t *p = packet + 4;
  if (channel == 1 && p[0] == 1 && phase == Streaming) {
    offline();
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
      if (isGyro) setupReports();
      else readRange(true);
    }
  } else if (configured && (channel == 3 || channel == 4)) {
    parseReports(p, length - 4, packetTime, timeEstimated);
  }
}

void serviceImu() {
  const uint64_t now = nowUs();
  if (phase == Search) {
    if (now < retryAt) return;
    retryAt = now + 1500000;
    address = 0;
    for (uint8_t candidate : {0x4a, 0x4b}) {
      Wire.beginTransmission(candidate);
      if (Wire.endTransmission() == 0) {
        address = candidate;
        break;
      }
    }
    if (!address) return;
    memset(channelSeq, 0, sizeof(channelSeq));
    product = ranges[0] = ranges[1] = 0;
    failures = 0;
    const uint8_t reset = 1;
    if (!writePacket(1, &reset, 1)) return;
    phase = Booting;
    retryAt = now + 300000;
    return;
  }
  if (phase == Booting && now >= retryAt) {
    const uint8_t request[] = {0xf9, 0};
    if (!writePacket(2, request, sizeof(request))) return offline();
    phase = Identify;
    retryAt = now + 500000;
  } else if (phase == Identify && now >= retryAt) {
    return offline();
  } else if (phase == AccRange && now >= retryAt) {
    readRange(true);
  } else if (phase == GyroRange && now >= retryAt) {
    setupReports();
  }
  if (phase == Search) return;
  if (configured && now > configuredAt + 1000000 &&
      (now > streams[0].lastTime + 500000 || now > streams[1].lastTime + 500000)) {
    return offline();
  }
  for (int i = 0; i < 6; ++i) {
    if (digitalRead(intPin) != LOW && (i || now < nextProbe)) break;
    nextProbe = now + (configured ? 12000 : 20000);
    const int n = readPacket();
    if (n < 0) {
      ++busErrors;
      if (++failures >= 5 && phase != Booting) offline();
      break;
    }
    failures = 0;
    if (!n) break;
    handlePacket(n);
    if (phase == Search) return;
  }
  matchReports(nowUs());
  if (partial.count && now > partial.startUs + 60000) seal();
}

enum Attribute { Heartbeat, Identity, Control, Status, Sync, Raw, Replay, Battery, Info, Preview, Result, Total };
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
    "boot=%08lX sid=%08lX side=%c state=%s imu=%s addr=%02X ready=%d n=%lu frames=%lu oldest=%lu "
    "partial=%u incomplete=%lu gaps=%lu resets=%lu missing=%lu,%lu hz=%u,%u i2c=%lu malformed=%lu "
    "txerr=%lu rejected=%lu start=%llu stop=%llu free=%lu min=%lu",
    bootId, run.id, run.side ? run.side : '-', run.running ? "RUN" : (run.reason ? run.reason : "IDLE"),
    configured ? "ON" : (address ? "INIT" : "ABSENT"), address, ready(now) && !lowBattery,
    run.samples, run.frames, oldest(), partial.count, run.incomplete, run.imuGaps, run.resets,
    streams[0].lost, streams[1].lost, streams[0].hz, streams[1].hz,
    busErrors, badPackets, run.txErrors, rejected.load(), run.start, run.stop, ESP.getFreeHeap(), ESP.getMinFreeHeap());
  cacheText(statusText, sizeof(statusText), s);
  snprintf(s, sizeof(s),
    "fw=1.0 proto=1 part=%08lX reports=01,02 q=8,9 units=m/s2,rad/s axes=XYZ,XYZ "
    "rangeQ=%lu,%lu target_us=10000 tolerance_us=5000 tick_us=1 capacity=%u",
    product, ranges[0], ranges[1], capacity);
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

void checkPower() {
  readBattery();
  char text[21];
  if (batteryMv) snprintf(text, sizeof(text), "%umV %s", batteryMv, lowBattery ? "LOW UNCAL" : "UNCAL");
  else strcpy(text, "UNKNOWN UNCAL");
  publish(Battery, text);
}

bool loadFrame(Transfer &tx, uint32_t number) {
  const int handle = connection.load();
  if (handle < 0 || number < oldest() || number >= run.frames) return false;
  const uint16_t mtu = ble_att_mtu(handle);
  if (mtu < 23) return false;
  tx.data = history[number % capacity];
  tx.bytes = offsetof(Frame, samples) + tx.data.count * sizeof(Sample);
  tx.chunk = min(uint16_t(mtu - 9), tx.bytes);
  tx.index = 0;
  tx.total = (tx.bytes + tx.chunk - 1) / tx.chunk;
  tx.deadline = nowUs() + 500000;
  return true;
}

void sendPart(Transfer &tx, Attribute id) {
  if (!tx.total) return;
  if (nowUs() > tx.deadline || !subscribed(id)) {
    ++run.txErrors;
    tx.total = 0;
    if (id == Replay) answer("REPLAY_TIMEOUT");
    return;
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
  }
}

void sendFrames() {
  if (!subscribed(Raw) || !encrypted()) {
    live.total = 0;
    liveEnabled = false;
  } else {
    if (!liveEnabled) {
      liveCursor = run.frames;
      liveEnabled = true;
    }
    if (liveCursor < oldest()) {
      run.txErrors += oldest() - liveCursor;
      liveCursor = oldest();
    }
    if (!live.total && liveCursor < run.frames && loadFrame(live, liveCursor)) ++liveCursor;
    sendPart(live, Raw);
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

void beginSession(uint32_t id, char side) {
  if (run.running) {
    return answer(id == run.id && side == run.side ? "RUN" : "BUSY");
  }
  if (id <= run.id) return answer("OLD_SESSION");
  if (lowBattery) return answer("LOW");
  if (!ready(nowUs())) return answer("NO_IMU");
  if (live.total || replay.total || (liveEnabled && liveCursor < run.frames)) return answer("DRAINING");
  for (int i = 0; i < 2; ++i) {
    streams[i].size = 0;
    streams[i].lost = 0;
    streams[i].inSession = false;
  }
  run = {};
  run.id = id;
  run.side = side;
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
  if (s[0] == 'L' || s[0] == 'R') return beginSession(id, s[0]);
  if (s[0] != 'E') return answer("FORMAT");
  if (id != run.id) return answer("SESSION");
  stopSession("END");
  answer(run.reason);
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
  const uint32_t properties[Total] = {
    read | notify, privateRead, write, privateRead, write | notify, notify, notify,
    read | notify, privateRead, privateRead, privateRead | notify
  };
  static AttributeEvents callbacks;
  for (int i = 0; i < Total; ++i) {
    char uuid[37];
    snprintf(uuid, sizeof(uuid), "%s%02x", uuidPrefix, 0x82 + i);
    attr[i] = service->createCharacteristic(uuid, properties[i]);
    if (!attr[i]) return false;
    attr[i]->setCallbacks(&callbacks);
  }
  char id[48];
  snprintf(id, sizeof(id), "id=%016llX boot=%08lX", deviceId, bootId);
  attr[Identity]->setValue(id);
  attr[Heartbeat]->setValue("seq=0");
  attr[Result]->setValue("IDLE");
  checkPower();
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
  pinMode(intPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(intPin), dataReady, FALLING);
  analogReadResolution(12);
  analogSetPinAttenuation(batteryPin, ADC_11db);
  if (!commands || !Wire.begin(6, 7, 400000) || !startBluetooth()) {
    delay(5000);
    ESP.restart();
  }
  Wire.setTimeOut(15);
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
    checkPower();
    updateStatus();
  }
  delay(1);
}
}

void setup() {
  Gait::begin();
}

void loop() {
  Gait::tick();
}
