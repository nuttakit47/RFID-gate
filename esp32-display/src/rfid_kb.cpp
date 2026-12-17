#include "rfid_kb.h"
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>

namespace {
// Keyboard, report ID 1: 8 modifier bits, reserved byte, 5 LED out bits, 6 keys.
const uint8_t kReportMap[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xC0};

NimBLEHIDDevice *gHid = nullptr;
NimBLEServer *gServer = nullptr;
uint32_t gAdvRestarts = 0;
NimBLECharacteristic *gInput = nullptr;
volatile bool gConnected = false;
volatile bool gSubscribed = false;
volatile int8_t gAuth = 0;
volatile uint32_t gConnectMs = 0;
volatile uint32_t gAuthMs = 0;
volatile bool gCaps = false;
uint32_t gSent = 0, gFailed = 0, gResends = 0;

class ServerCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *server, NimBLEConnInfo &info) override {
    gConnected = true;
    gSubscribed = false;
    gAuth = 0;
    gConnectMs = millis() | 1;
    // ask for a quick, steady link: 15-30 ms interval, no latency, 4 s timeout
    server->updateConnParams(info.getConnHandle(), 12, 24, 0, 400);
    Serial.printf("[BLE] connected %s\n", info.getAddress().toString().c_str());
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int reason) override {
    gConnected = false;
    gSubscribed = false;
    gAuth = 0;
    gConnectMs = 0;
    Serial.printf("[BLE] disconnected (reason %d)\n", reason);
    NimBLEDevice::startAdvertising();
  }
  void onAuthenticationComplete(NimBLEConnInfo &info) override {
    gAuth = info.isEncrypted() ? 1 : -1;
    gAuthMs = millis();
    Serial.printf("[BLE] security %s\n", gAuth == 1 ? "OK" : "FAILED");
    if (gAuth != 1) {
      // old pairing on the phone/PC: drop ours too so the next try starts clean
      NimBLEDevice::deleteBond(info.getIdAddress());
    }
  }
};

class InputCb : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic *, NimBLEConnInfo &, uint16_t subValue) override {
    gSubscribed = (subValue & 0x0001) != 0;
    Serial.printf("[BLE] key notifications %s\n", gSubscribed ? "on" : "off");
  }
};

class OutputCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue();
    if (v.length() >= 1) gCaps = (v[0] & 0x02) != 0;
  }
};

ServerCb gServerCb;
InputCb gInputCb;
OutputCb gOutputCb;
}  // namespace

namespace kb {

void begin(const char *name) {
  NimBLEDevice::init(name);
  NimBLEDevice::setPower(9);  // dBm, strongest
  NimBLEDevice::setSecurityAuth(true, false, true);  // bond, no MITM ("Just Works"), Secure Connections
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  NimBLEServer *server = NimBLEDevice::createServer();
  gServer = server;
  server->setCallbacks(&gServerCb, false);
  server->advertiseOnDisconnect(true);

  gHid = new NimBLEHIDDevice(server);
  gHid->setManufacturer("GMR");
  gHid->setPnp(0x02, 0x05ac, 0x820a, 0x0210);
  gHid->setHidInfo(0x00, 0x01);
  gHid->setReportMap(const_cast<uint8_t *>(kReportMap), sizeof(kReportMap));
  gInput = gHid->getInputReport(1);
  gInput->setCallbacks(&gInputCb);
  gHid->getOutputReport(1)->setCallbacks(&gOutputCb);
  gHid->setBatteryLevel(100);
  gHid->startServices();
  server->start();

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setAppearance(0x03C1);  // keyboard
  adv->addServiceUUID(gHid->getHidService()->getUUID());
  adv->setName(name);
  adv->start();
}

bool connected() { return gConnected; }
bool subscribed() { return gSubscribed; }
bool authFailed() { return gAuth < 0; }
int8_t authState() { return gAuth; }
bool capsLock() { return gCaps; }
uint32_t sent() { return gSent; }
uint32_t failed() { return gFailed; }
uint32_t resends() { return gResends; }
uint32_t advRestarts() { return gAdvRestarts; }

// Keeps the keyboard findable however long nobody connects: advertising can
// stop (a connection attempt that never completed, a stack hiccup) and then
// the phone/PC can never connect again until the ESP32 is reset.
void service() {
  static uint32_t lastCheckMs = 0, lastKickMs = 0;
  const uint32_t now = millis();
  if (now - lastCheckMs < 1000) return;
  lastCheckMs = now;
  if (gServer && gConnected && gServer->getConnectedCount() == 0) {
    // missed the disconnect event: we are actually free
    gConnected = false;
    gSubscribed = false;
    gAuth = 0;
    gConnectMs = 0;
  }
  if (gConnected) {
    lastKickMs = now;
    return;
  }
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (!adv->isAdvertising()) {
    adv->start();
    ++gAdvRestarts;
    Serial.println("[BLE] advertising had stopped - restarted");
    lastKickMs = now;
  } else if (now - lastKickMs > 60000) {
    // nobody connected for a minute: restart advertising anyway (cheap, clears stuck states)
    adv->stop();
    adv->start();
    lastKickMs = now;
  }
}

bool ready() {
  if (!gConnected || gAuth < 0) return false;
  const uint32_t now = millis();
  if (gAuth == 1 && gSubscribed) return now - gAuthMs > 1000;  // let the host finish setting up
  // some hosts subscribe before/without our seeing the events: fall back after 8 s
  return gConnectMs != 0 && now - gConnectMs > 8000 && gAuth != -1;
}

bool sendState(uint8_t modifiers, uint8_t usage) {
  uint8_t report[8] = {modifiers, 0, usage, 0, 0, 0, 0, 0};
  for (int attempt = 0; attempt < 20; ++attempt) {
    if (!gConnected) return false;
    if (gInput->notify(report, sizeof(report))) {
      ++gSent;
      return true;
    }
    ++gFailed;
    ++gResends;
    delay(10 + attempt * 5);  // buffers full: let the radio drain, then the same state again
  }
  return false;
}

}  // namespace kb
