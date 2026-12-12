#include <inttypes.h>

#if !ARDUINO_USB_CDC_ON_BOOT || !ARDUINO_USB_MODE
#error "Select XIAO_ESP32C3 and enable USB CDC On Boot"
#endif

constexpr uint32_t intervalMs = 1000;
uint32_t sequence = 0;

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(2);
}

void loop() {
  const uint32_t start = millis();
  Serial.printf("Radict XIAO ESP32-C3 seq=%" PRIu32 "\r\n", sequence++);
  const uint32_t elapsed = millis() - start;
  if (elapsed < intervalMs) {
    delay(intervalMs - elapsed);
  }
}
