// BLE HID keyboard on NimBLE (replaces the Bluedroid-based ESP32-BLE-Keyboard).
// NimBLE pairs reliably with Android and Windows, and its notify() reports
// whether a key report was really queued, so nothing is lost silently.
#pragma once
#include <Arduino.h>

namespace kb {
void begin(const char *name);
bool connected();      // a phone/PC is connected
bool ready();          // connected + encrypted + subscribed: keys will arrive
bool authFailed();     // pairing failed (old pairing on the phone/PC)
int8_t authState();    // 1 ok, 0 not yet, -1 failed
bool subscribed();     // phone/PC turned on key notifications
bool capsLock();       // PC/phone Caps Lock LED
uint32_t sent();       // reports queued OK
uint32_t failed();     // reports the stack refused (then resent)
uint32_t resends();
uint32_t advRestarts();
// call from loop(): restarts advertising if it stopped while nobody is connected
void service();
// Sends one keyboard state (modifier byte + one key, 0 = none); retries until
// the stack accepts it. Same state twice is harmless.
bool sendState(uint8_t modifiers, uint8_t usage);
}  // namespace kb
