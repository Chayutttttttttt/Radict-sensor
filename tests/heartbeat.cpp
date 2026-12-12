#include <cassert>
#include <cstdint>
#include <cstdio>
#include <string>

#define ARDUINO_USB_CDC_ON_BOOT 1
#define ARDUINO_USB_MODE 1

static uint32_t nowMs = 0;

uint32_t millis() {
  return nowMs;
}

void delay(uint32_t ms) {
  nowMs += ms;
}

struct FakeSerial {
  std::string output;
  uint32_t writeTimeMs = 0;
  bool writable = true;

  void begin(uint32_t baud) {
    assert(baud == 115200);
  }

  void setTxTimeoutMs(uint32_t timeout) {
    assert(timeout > 0 && timeout < 1000);
  }

  size_t printf(const char* format, uint32_t value) {
    nowMs += writeTimeMs;
    if (!writable) {
      return 0;
    }
    char line[64];
    const int length = std::snprintf(line, sizeof(line), format, value);
    assert(length > 0 && length < static_cast<int>(sizeof(line)));
    output += line;
    return static_cast<size_t>(length);
  }
};

FakeSerial Serial;

#include "../RadictSensor/RadictSensor.ino"

int main() {
  setup();
  loop();
  loop();
  assert(Serial.output == "Radict XIAO ESP32-C3 seq=0\r\nRadict XIAO ESP32-C3 seq=1\r\n");
  assert(nowMs == 2000);

  Serial.output.clear();
  Serial.writable = false;
  Serial.writeTimeMs = 40;
  loop();
  assert(Serial.output.empty() && nowMs == 3000);
  Serial.writable = true;
  loop();
  assert(Serial.output == "Radict XIAO ESP32-C3 seq=3\r\n" && nowMs == 4000);

  Serial.output.clear();
  sequence = UINT32_MAX;
  nowMs = UINT32_MAX - 9;
  loop();
  loop();
  assert(Serial.output == "Radict XIAO ESP32-C3 seq=4294967295\r\nRadict XIAO ESP32-C3 seq=0\r\n");
  assert(nowMs == 1990);

  Serial.writeTimeMs = 1200;
  loop();
  assert(nowMs == 3190);
}
