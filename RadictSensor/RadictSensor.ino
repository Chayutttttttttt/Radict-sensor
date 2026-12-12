#include <BLEDevice.h>
#include <BLEServer.h>

const char deviceName[] = "Radict Sensor";
const char serviceUuid[] = "ee0adee2-7ab4-4f26-b665-eede2ac74abf";
const char heartbeatUuid[] = "530971ee-c6da-4e29-bb89-deb791553b82";

BLECharacteristic *heartbeat = nullptr;
uint32_t sequence = 0;

bool startBluetooth() {
  if (!BLEDevice::init(deviceName)) {
    return false;
  }

  BLEServer *server = BLEDevice::createServer();
  if (!server) {
    return false;
  }
  server->advertiseOnDisconnect(true);

  BLEService *service = server->createService(serviceUuid);
  if (!service) {
    return false;
  }

  heartbeat = service->createCharacteristic(
    heartbeatUuid, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  if (!heartbeat) {
    return false;
  }
  heartbeat->setValue("seq=0");
  if (!service->start()) {
    return false;
  }

  server->start();
  if (!server->isStarted()) {
    return false;
  }

  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  if (!advertising) {
    return false;
  }
  advertising->addServiceUUID(serviceUuid);
  advertising->setScanResponse(true);
  return advertising->start();
}

void setup() {
  if (!startBluetooth()) {
    delay(5000);
    ESP.restart();
  }
}

void loop() {
  delay(1000);
  heartbeat->setValue(String("seq=") + ++sequence);
  heartbeat->notify();
}
