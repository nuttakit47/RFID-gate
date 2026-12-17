// ESP32 (LilyGo TTGO T-Display) firmware.
//
// Talks newline-delimited JSON to the Pi over a wired RS-422 UART
// (GPIO39 RX / GPIO13 TX) - see PROTOCOL.md for the message types
// (status/scan_result/scan_control/ping/pong/error). The display always
// shows the latest reading for one of 2 channels at a time - each
// channel combines a pair of antennas in hardware before the Pi ever
// sees the data, so there is one reading per channel, not per antenna.
//
// - GPIO25 (digital input, interrupt-driven) selects which channel is
//   displayed: LOW = channel 1, HIGH = channel 2. This tracks external
//   hardware (e.g. the antenna bank switch), it is not a manual UI
//   toggle - but every change is also sent to the Pi as a `select`
//   command.
// - Every distinct EPC seen is kept in an export table, counted overall
//   ("Logged: N") and per channel (shown on that channel's card).
// - Panel buttons (GPIO0/27 white, GPIO26 yellow, GPIO32 green, GPIO33
//   red) each send a `scan_control` command to the Pi: select (the
//   channel switch, above), start, stop, reset, export - see
//   PROTOCOL.md. Reset also clears the ESP32's own tag tables; export
//   also types the current table into a BLE HID keyboard link
//   ("ESP32-RFID") a PC can pair with, then puts the ESP32 into a live
//   mode where every new tag arriving from the Pi is typed as it comes
//   in, until stop is pressed.
// - GPIO15/22/17/21 are opto-isolated outputs that directly mirror the
//   yellow/white/green/red button inputs while they are held (steady
//   level, not a pulse) - a hardware echo for external equipment,
//   independent of what those buttons also trigger above.
// - GPIO35/36/2/12 (PLACEHOLDERS - confirm against the real board before
//   wiring; several assumed-free pins on this project have turned out to
//   already be spoken for) read feedback back from those same four
//   optocouplers. Captured into state but not yet wired to any output -
//   what to do with it is still unspecified.
//
// Wire format is documented in ../PROTOCOL.md.

#include <Arduino.h>
#include <ArduinoJson.h>
#include "rfid_kb.h"
#include <TFT_eSPI.h>
#include <Update.h>
#include "mbedtls/base64.h"

namespace {

constexpr const char *kBleKeyboardName = "RFID-Scanner";
constexpr uint8_t kChannelPin = 25;       // digital 0/1 channel-select input, interrupt-driven
constexpr uint8_t kExportButtonPin = 0;   // onboard top button: package + send the log
constexpr uint8_t kWhiteButtonPin = 27;   // external panel button: same as kExportButtonPin
constexpr uint8_t kYellowButtonPin = 26;  // external panel button: hold to clear the log
constexpr uint8_t kGreenButtonPin = 32;   // external panel button: tell the Pi to start scanning
constexpr uint8_t kRedButtonPin = 33;     // external panel button: tell the Pi to stop scanning

// Opto-isolated outputs, one per panel button, mirroring its pressed state.
constexpr uint8_t kYellowEchoPin = 15;
constexpr uint8_t kWhiteEchoPin = 22;
constexpr uint8_t kGreenEchoPin = 17;
constexpr uint8_t kRedEchoPin = 21;

// Feedback read back from those same four optocouplers. PLACEHOLDER pin
// numbers - confirm against the real board before wiring; several other
// "free" pins on this project turned out to already be spoken for.
constexpr uint8_t kYellowFeedbackPin = 35;
constexpr uint8_t kWhiteFeedbackPin = 36;
constexpr uint8_t kGreenFeedbackPin = 2;
constexpr uint8_t kRedFeedbackPin = 12;

// Wired RS-422 link to the Pi: newline-delimited JSON, both directions.
// RS-422 module terminal wiring: A+ -> kWireRxPin, A- -> kWireTxPin.
constexpr uint8_t kWireRxPin = 39;
constexpr uint8_t kWireTxPin = 13;
constexpr uint32_t kWireBaud = 57600;

constexpr size_t kLineBufferSize = 1024;  // fits one OTA data line (512 bytes as base64 + JSON)
constexpr uint32_t kDebounceMs = 250;
constexpr uint32_t kChannelPinDebounceMs = 30;
constexpr uint32_t kStaleTagMs = 5000;
constexpr uint32_t kPeriodicRedrawMs = 500;
constexpr uint32_t kStatusMessageMs = 3000;
constexpr uint32_t kClearHoldMs = 1500;
constexpr size_t kMaxExportEntries = 512;
// BLE HID pacing. Typing faster than the BLE link delivers reports drops
// key-up/shift reports on the PC: lost letters, wrong case, stuck keys.
// Each key = separate press and release reports, each followed by a pause.
// A BLE notify that hits a busy link is dropped without retry: a lost
// press = missing letter, a lost release = the next identical letter or
// the Enter does not register. Slower here = nothing lost.
constexpr uint32_t kPressHoldMs = 8;   // after each confirmed key state
constexpr uint32_t kKeyDelayMs = 10;   // after every character
constexpr uint32_t kLineDelayMs = 80;  // after every Enter
constexpr uint32_t kColumnDelayMs = 0; // extra pause after each line typed over the BLE keyboard (0 = as fast as the BLE pacing allows)

HardwareSerial gWireSerial(2);
TFT_eSPI gTft;
TFT_eSprite gScreen(&gTft);

char gWireLineBuffer[kLineBufferSize];
size_t gWireLineLength = 0;

// While a BLE-keyboard typing call is in progress (single live row or a
// full-table export), the wire UART is still drained inside its delay loop
// so bytes from the Pi are never lost - but any tag that arrives mid-type
// is queued here instead of typing it right away, which would otherwise
// recurse back into the typing code from inside its own delay.
volatile bool gTypingInProgress = false;
inline bool bleReady() { return kb::ready(); }
String gPendingLiveRows;

// Link health to the Pi, for the header indicator: the last time any byte
// arrived on the wire, and the last time a complete valid JSON frame did.
// Bytes without valid frames (wrong baud/polarity/noise) show as GARBLED.
uint32_t gLastPiByteMs = 0;
uint32_t gLastPiFrameMs = 0;
bool gHeardPiByte = false;
bool gHeardPiFrame = false;
constexpr uint32_t kPiLinkTimeoutMs = 4000;  // Pi pings every 0.5 s: 8 lost in a row before warning

// Batch-export progress, shown on screen while the (slow) typing runs.
// White toggles gExportPaused mid-typing; red sets gExportAborted.
bool gBatchExporting = false;
bool gExportPaused = false;
bool gExportAborted = false;
size_t gExportTotal = 0;
size_t gExportDone = 0;
bool gWhiteLatch = false;
uint32_t gLastPauseToggleMs = 0;
uint32_t gLastExportRedrawMs = 0;

struct ChannelState {
  bool hasTag = false;
  String epc;
  int rssi = 0;
  uint32_t count = 0;
  uint32_t lastSeenMs = 0;
};

// Index 0 unused; channels are numbered 1-2. Holds only the latest
// combined reading per channel, for the live display card.
ChannelState gChannels[3];

// One row per distinct (channel, EPC) seen since the last export. This is
// what "Logged: N" counts and what the export button sends as CSV/typing.
struct ExportEntry {
  uint8_t channel;
  char epc[25];
  int16_t rssi;
  uint32_t count;
  uint32_t lastSeenMs;
};

ExportEntry gExportLog[kMaxExportEntries];
size_t gExportLogSize = 0;

struct DeviceStatus {
  String deviceId = "--";
  uint8_t scanState = 0; // 0 stopped, 1 running, 2 complete, 3 error
  String errorText;
  bool hasError = false;
} gStatus;

volatile bool gChannelPinDirty = true; // force an initial read at boot
uint8_t gCurrentChannel = 1;           // 1 or 2, which antenna pair is displayed

bool gScreenDirty = true;
uint32_t gLastExportButtonMs = 0;
uint32_t gLastControlButtonMs = 0;
uint32_t gYellowPressStartMs = 0;
bool gYellowHoldHandled = false;
uint32_t gFlashStartMs = 0;
bool gRemoteExport = false;
// Typing settings from the Pi web page (sent in every status line).
uint32_t gKbGapMs = 1500;  // pause after each code: the customer's system takes a code once typing stops
bool gKbEnter = true;      // press Enter after each code  // "Send via BLE" pressed on the Pi web page = white button  // != 0: all four lights blink twice fast (log cleared)
String gStatusMessage;
uint32_t gStatusMessageUntilMs = 0;

// True from an "export" press until the next "stop": while active, every
// new tag reported by the Pi is typed into the BLE keyboard live, one by
// one, instead of waiting for the next export button press.
bool gLiveExportActive = false;

// EPCs already typed since the last export press, so live mode types each
// tag ONCE. The Pi reports every single read (several per second per tag);
// typing on each of them is what spammed the PC with endless code+Enter.
constexpr size_t kMaxTyped = 512;
char gTyped[kMaxTyped][25];
size_t gTypedCount = 0;
void clearTyped() { gTypedCount = 0; }
bool wasTyped(const char *epc) {
  for (size_t i = 0; i < gTypedCount; ++i)
    if (strcmp(gTyped[i], epc) == 0) return true;
  return false;
}
// Returns true if newly added (= should be typed now).
bool markTyped(const char *epc) {
  if (wasTyped(epc)) return false;
  if (gTypedCount < kMaxTyped) {
    strncpy(gTyped[gTypedCount], epc, sizeof(gTyped[0]) - 1);
    gTyped[gTypedCount][sizeof(gTyped[0]) - 1] = '\0';
    ++gTypedCount;
  }
  return true;
}

// Feedback read back from the four optocoupler outputs. Captured each
// loop; not yet wired to any display or outbound message.
bool gOptoFeedback[4] = {false, false, false, false};

uint8_t channelForAntenna(uint8_t antenna) { return antenna <= 2 ? 1 : 2; }

void IRAM_ATTR channelPinIsr() { gChannelPinDirty = true; }

void sendJsonToPi(JsonDocument &doc) {
  String out;
  serializeJson(doc, out);
  out += '\n';
  gWireSerial.print(out);
}

// Updates (or inserts) the export-table row for one channel/EPC pair.
void recordExportEntry(uint8_t channel, const char *epc, int rssi, uint32_t count) {
  for (size_t i = 0; i < gExportLogSize; ++i) {
    ExportEntry &entry = gExportLog[i];
    if (entry.channel == channel && strcmp(entry.epc, epc) == 0) {
      entry.rssi = static_cast<int16_t>(rssi);
      entry.count = count;
      entry.lastSeenMs = millis();
      return;
    }
  }
  if (gExportLogSize >= kMaxExportEntries) return; // table full: keep existing rows fresh, drop new tags

  ExportEntry &entry = gExportLog[gExportLogSize++];
  entry.channel = channel;
  strncpy(entry.epc, epc, sizeof(entry.epc) - 1);
  entry.epc[sizeof(entry.epc) - 1] = '\0';
  entry.rssi = static_cast<int16_t>(rssi);
  entry.count = count;
  entry.lastSeenMs = millis();
}

size_t countTagsForChannel(uint8_t channel) {
  size_t count = 0;
  for (size_t i = 0; i < gExportLogSize; ++i) {
    if (gExportLog[i].channel == channel) ++count;
  }
  return count;
}

void typeCharByChar(const String &text); // defined below, used by the live-export path
void flushPendingLiveRows(); // defined below, used by the live-export path
void redraw();               // defined below, called while a long export blocks loop()

// Applies one tag reading reported by the Pi. The antenna's two-per-
// channel pairing is merged upstream (in hardware, before the Pi), so
// "antenna" here only tells us which channel it belongs to; it is not a
// distinct display slot (see the file header comment).
void applyTagReading(uint8_t antenna, const char *epc, int rssi, uint32_t count) {
  if (antenna < 1 || antenna > 4) return;
  uint8_t channel = channelForAntenna(antenna);

  ChannelState &state = gChannels[channel];
  state.hasTag = true;
  state.epc = epc;
  state.rssi = rssi;
  state.count = count;
  state.lastSeenMs = millis();

  recordExportEntry(channel, epc, rssi, count);

  if (channel == gCurrentChannel) {
    gScreenDirty = true;
  }

  if (gLiveExportActive && bleReady() && markTyped(epc)) {
    String row = String(epc) + '\n'; // EPC only, like a barcode/QR scanner: code then Enter
    if (gTypingInProgress) {
      // A type (single row or full-table export) is already running and is
      // draining the wire UART itself - queue this row instead of typing it
      // now, which would recurse back into typeCharByChar from inside its
      // own delay loop.
      gPendingLiveRows += row;
    } else {
      gTypingInProgress = true;
      gExportAborted = false;
      typeCharByChar(row);
      gTypingInProgress = false;
      flushPendingLiveRows();
    }
  }
}

uint32_t otaCrc32(const uint8_t *data, size_t len);
uint32_t gBadLines = 0;

void handleScanResult(JsonDocument &doc) {
  int antenna = doc["antenna"] | 0;
  const char *epc = doc["epc"] | "";
  // Newer Pi software adds a CRC of the EPC text: a byte lost on the wire
  // would otherwise log/type a wrong code (e.g. "DENSIT-059") as a new tag.
  if (doc["c"].is<uint32_t>()) {
    const uint32_t want = doc["c"].as<uint32_t>();
    if (otaCrc32(reinterpret_cast<const uint8_t *>(epc), strlen(epc)) != want) {
      ++gBadLines;
      Serial.printf("[WIRE] scan_result CRC mismatch (%lu so far): %s\n", static_cast<unsigned long>(gBadLines), epc);
      return;
    }
  }
  int rssi = doc["rssi"] | 0;
  uint32_t count = doc["count"] | 1;
  applyTagReading(static_cast<uint8_t>(antenna), epc, rssi, count);
}

void handleStatus(JsonDocument &doc) {
  gStatus.deviceId = String((const char *)(doc["device_id"] | gStatus.deviceId.c_str()));
  const uint8_t wasState = gStatus.scanState;
  gStatus.scanState = doc["scan_state"] | gStatus.scanState;
  if (doc["kb_gap"].is<int>()) gKbGapMs = static_cast<uint32_t>(constrain(doc["kb_gap"].as<int>(), 0, 10000));
  if (doc["kb_enter"].is<int>()) gKbEnter = doc["kb_enter"].as<int>() != 0;
  if (wasState == 1 && gStatus.scanState != 1 && !gTypingInProgress) {
    // stopped from anywhere (web, Pi): live typing ends like with the red button,
    // so a later start from the web does not suddenly type into the PC
    gLiveExportActive = false;
  }
  const char *errorText = doc["error_text"] | "";
  gStatus.hasError = gStatus.scanState == 3 && strlen(errorText) > 0;
  gStatus.errorText = errorText;
  gScreenDirty = true;
}

void handleError(JsonDocument &doc) {
  gStatus.hasError = true;
  gStatus.errorText = String((const char *)(doc["message"] | "error"));
  gScreenDirty = true;
}

// "Clear" pressed on the Pi web page: same as holding yellow here.
void handleRemoteClear() {
  gLiveExportActive = false;
  gExportLogSize = 0;
  clearTyped();
  for (uint8_t channel = 1; channel <= 2; ++channel) gChannels[channel] = ChannelState{};
  gFlashStartMs = millis() | 1;
  gStatusMessage = "Log cleared (web)";
  gStatusMessageUntilMs = millis() + kStatusMessageMs;
  gScreenDirty = true;
  Serial.println("[RESET] cleared by the Pi web page");
}

void handlePing() {
  JsonDocument reply;
  reply["type"] = "pong";
  reply["ts"] = static_cast<uint32_t>(millis());
  reply["gate"] = gCurrentChannel;  // lets the Pi learn the channel at boot / after a reconnect
  sendJsonToPi(reply);
}

// ---------------------------------------------------------------------
// Firmware update over the RS-422 wire (no USB needed once this firmware
// is on the board). The Pi drives it, one acknowledged chunk at a time:
//   Pi  -> {"type":"ota_begin","size":N,"baud":230400}
//   ESP -> {"type":"ota_ack","seq":-1,"ok":true}   (then both switch baud)
//   Pi  -> {"type":"ota_sync"}                      at the new baud
//   ESP -> {"type":"ota_ack","seq":-2,"ok":true}
//   Pi  -> {"type":"ota_data","seq":k,"crc":C,"d":"<base64, <=512 bytes>"}
//   ESP -> {"type":"ota_ack","seq":k,"ok":true}     (or ok:false + msg)
//   Pi  -> {"type":"ota_end"}  -> ESP verifies, acks seq -3, reboots
// If the Pi goes quiet for kOtaTimeoutMs the update is aborted, the old
// firmware keeps running and the link drops back to kWireBaud.
constexpr uint32_t kOtaTimeoutMs = 8000;
bool gOtaActive = false;
size_t gOtaSize = 0;
size_t gOtaWritten = 0;
int32_t gOtaNextSeq = 0;
uint32_t gOtaLastRxMs = 0;
uint32_t gOtaBaud = kWireBaud;

uint32_t otaCrc32(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

void otaReply(int32_t seq, bool ok, const char *msg = nullptr) {
  JsonDocument doc;
  doc["type"] = "ota_ack";
  doc["seq"] = seq;
  doc["ok"] = ok;
  if (msg) doc["msg"] = msg;
  sendJsonToPi(doc);
}

void otaSetBaud(uint32_t baud) {
  if (baud == gOtaBaud) return;
  gWireSerial.flush();  // let the last reply leave at the old speed
  delay(20);
  gWireSerial.updateBaudRate(baud);
  gOtaBaud = baud;
}

// The 240x135 screen sprite takes ~64 KB of RAM. With BLE running there may
// not be 4 KB left for the update buffer ("refused: No Error"), so the
// sprite is freed for the update and drawn straight to the TFT meanwhile.
void otaFreeScreen() {
  if (gScreen.created()) gScreen.deleteSprite();
}

void otaRestoreScreen() {
  if (!gScreen.created()) {
    gScreen.createSprite(240, 135);
    gScreen.setSwapBytes(true);
  }
}

void otaStop(const char *why) {
  Update.abort();
  gOtaActive = false;
  otaSetBaud(kWireBaud);
  otaRestoreScreen();
  gStatusMessage = String("Update stopped: ") + why;
  gStatusMessageUntilMs = millis() + 10000;
  gScreenDirty = true;
  Serial.printf("[OTA] stopped: %s\n", why);
}

void drawOtaScreen(bool full = false) {
  // drawn directly on the TFT (the sprite is freed during an update)
  if (full) {
    gTft.fillScreen(TFT_BLACK);
    gTft.setTextColor(TFT_WHITE, TFT_BLACK);
    gTft.setTextDatum(TL_DATUM);
    gTft.drawString("Updating firmware...", 8, 10, 2);
    gTft.drawRect(8, 50, 224, 22, TFT_WHITE);
    gTft.drawString("Do not power off", 8, 108, 2);
  }
  const int pct = gOtaSize ? static_cast<int>(gOtaWritten * 100 / gOtaSize) : 0;
  gTft.fillRect(10, 52, 220 * pct / 100, 18, TFT_GREEN);
  gTft.setTextColor(TFT_WHITE, TFT_BLACK);
  gTft.drawString(String(pct) + "%  " + String(gOtaWritten / 1024) + "/" + String(gOtaSize / 1024) + " KB    ", 8, 82, 2);
}

// Returns true if the line was an OTA message (handled here).
bool handleOta(JsonDocument &doc, const char *type) {
  if (strncmp(type, "ota_", 4) != 0) return false;
  gOtaLastRxMs = millis();

  if (strcmp(type, "ota_begin") == 0) {
    Update.abort();  // also clears a half-started update ("already running")
    gLiveExportActive = false;  // no keyboard typing during an update
    gOtaSize = doc["size"] | 0;
    const uint32_t baud = doc["baud"] | kWireBaud;
    gOtaWritten = 0;
    gOtaNextSeq = 0;
    otaFreeScreen();
    if (gOtaSize == 0 || !Update.begin(gOtaSize, U_FLASH)) {
      gOtaActive = false;
      String why = gOtaSize == 0 ? String("size missing") : String(Update.errorString());
      if (gOtaSize != 0 && !Update.hasError())
        why = "no memory: free " + String(ESP.getFreeHeap()) + " largest " + String(ESP.getMaxAllocHeap());
      otaReply(-1, false, why.c_str());
      otaRestoreScreen();
      gScreenDirty = true;
      return true;
    }
    gOtaActive = true;
    otaReply(-1, true);
    otaSetBaud(baud);
    drawOtaScreen(true);
    return true;
  }
  if (strcmp(type, "ota_sync") == 0) {
    otaReply(-2, gOtaActive, gOtaActive ? nullptr : "not started");
    return true;
  }
  if (strcmp(type, "ota_abort") == 0) {
    otaStop("aborted by Pi");
    return true;
  }
  if (!gOtaActive) {
    otaReply(doc["seq"] | -9, false, "not started");
    return true;
  }
  if (strcmp(type, "ota_data") == 0) {
    const int32_t seq = doc["seq"] | -9;
    if (seq == gOtaNextSeq - 1) {  // our ack got lost: already written, just ack again
      otaReply(seq, true);
      return true;
    }
    if (seq != gOtaNextSeq) {
      otaReply(seq, false, "wrong seq");
      return true;
    }
    const char *b64 = doc["d"] | "";
    static uint8_t chunk[600];
    size_t len = 0;
    if (mbedtls_base64_decode(chunk, sizeof(chunk), &len, reinterpret_cast<const unsigned char *>(b64), strlen(b64)) != 0 ||
        len == 0 || otaCrc32(chunk, len) != (doc["crc"] | 0u)) {
      otaReply(seq, false, "bad chunk");  // Pi resends it
      return true;
    }
    if (Update.write(chunk, len) != len) {
      otaReply(seq, false, Update.errorString());
      otaStop("flash write failed");
      return true;
    }
    gOtaWritten += len;
    ++gOtaNextSeq;
    otaReply(seq, true);
    static uint32_t lastDraw = 0;
    if (millis() - lastDraw > 400) {
      lastDraw = millis();
      drawOtaScreen();
    }
    return true;
  }
  if (strcmp(type, "ota_end") == 0) {
    if (gOtaWritten != gOtaSize || !Update.end(true)) {
      otaReply(-3, false, gOtaWritten != gOtaSize ? "size mismatch" : Update.errorString());
      otaStop("verify failed");
      return true;
    }
    otaReply(-3, true);
    gWireSerial.flush();
    gTft.fillScreen(TFT_BLACK);
    gTft.setTextColor(TFT_GREEN, TFT_BLACK);
    gTft.drawString("Update OK - restarting", 8, 55, 2);
    delay(500);
    ESP.restart();
  }
  return true;
}

void pollOtaTimeout() {
  if (gOtaActive && millis() - gOtaLastRxMs > kOtaTimeoutMs) otaStop("timeout");
}

void processLine(char *line, size_t length) {
  if (length == 0) return;

  JsonDocument doc;
  if (deserializeJson(doc, line, length) != DeserializationError::Ok) {
    ++gBadLines;
    Serial.printf("[WIRE] dropped malformed line (%u bytes)\n", static_cast<unsigned>(length));
    return; // malformed frame: drop it and resync on the next newline
  }
  gLastPiFrameMs = millis();
  gHeardPiFrame = true;

  const char *type = doc["type"] | "";
  if (handleOta(doc, type)) return;
  if (gOtaActive) return;  // nothing else runs during an update
  if (strcmp(type, "scan_result") == 0) {
    handleScanResult(doc);
  } else if (strcmp(type, "status") == 0 || strcmp(type, "hello") == 0) {
    handleStatus(doc);
  } else if (strcmp(type, "ping") == 0) {
    handlePing();
  } else if (strcmp(type, "error") == 0) {
    handleError(doc);
  } else if (strcmp(type, "clear") == 0) {
    handleRemoteClear();
  } else if (strcmp(type, "export") == 0) {
    gRemoteExport = true;
  }
  // Unknown types are ignored so the schema can grow later.
}

void pollWireSerial() {
  while (gWireSerial.available()) {
    char c = static_cast<char>(gWireSerial.read());
    gLastPiByteMs = millis();
    gHeardPiByte = true;
    if (c == '\n') {
      processLine(gWireLineBuffer, gWireLineLength);
      gWireLineLength = 0;
      continue;
    }
    if (c == '\r') continue;
    if (gWireLineLength < kLineBufferSize - 1) {
      gWireLineBuffer[gWireLineLength++] = c;
    } else {
      gWireLineLength = 0; // line too long: drop and resync
    }
  }
}

void sendScanControl(const char *action) {
  JsonDocument doc;
  doc["type"] = "scan_control";
  doc["action"] = action;
  sendJsonToPi(doc);
}

void sendSelectGate(uint8_t gate) {
  JsonDocument doc;
  doc["type"] = "scan_control";
  doc["action"] = "select";
  doc["gate"] = gate;
  sendJsonToPi(doc);
}

// GPIO25 reflects an external channel-select signal (e.g. the antenna bank
// switch), not a manual UI control: LOW = channel 1, HIGH = channel 2.
// Every change is also announced to the Pi as a `select` command.
void pollChannelPin() {
  static uint32_t lastChangeMs = 0;
  if (!gChannelPinDirty) return;

  uint32_t now = millis();
  if (now - lastChangeMs < kChannelPinDebounceMs) return;
  gChannelPinDirty = false;
  lastChangeMs = now;

  uint8_t newChannel = (digitalRead(kChannelPin) == LOW) ? 1 : 2;
  if (newChannel != gCurrentChannel) {
    gCurrentChannel = newChannel;
    gScreenDirty = true;
    sendSelectGate(newChannel);
    Serial.printf("[CH] switched to channel %u\n", newChannel);
  }
}

// Yellow/white only light while held down AND their button would actually
// do something - lighting them regardless would look like the press
// worked when pollClearButton()/pollExportButton() silently ignored it,
// which is confusing on the panel. Green/red are not button echoes at
// all: they show which of the two mutually-exclusive states the Pi is in
// (exactly one of them is lit at all times) - green while scanning is
// running, red otherwise.
void setLights(bool yellow, bool white, bool green, bool red) {
  digitalWrite(kYellowEchoPin, yellow ? HIGH : LOW);
  digitalWrite(kWhiteEchoPin, white ? HIGH : LOW);
  digitalWrite(kGreenEchoPin, green ? HIGH : LOW);
  digitalWrite(kRedEchoPin, red ? HIGH : LOW);
}

void mirrorButtonEchoes() {
  const uint32_t nowMs = millis();

  // Log cleared (yellow hold or web): all four blink twice, fast.
  if (gFlashStartMs != 0) {
    const uint32_t t = nowMs - gFlashStartMs;
    if (t < 800) {
      const bool on = (t / 200) % 2 == 0;  // on-off-on-off, 200 ms each
      setLights(on, on, on, on);
      return;
    }
    gFlashStartMs = 0;
  }

  // No link to the Pi yet (just powered on) or lost: blink all four
  // together until the Pi answers.
  // 5 s (not the 2 s screen timeout) so a few lost pings never flash the panel
  const bool piLinked = gHeardPiFrame && nowMs - gLastPiFrameMs < 5000;
  if (!piLinked) {
    const bool on = (nowMs / 300) % 2;
    setLights(on, on, on, on);
    return;
  }

  // Typing over BLE: lights run round white -> yellow -> red -> green.
  // When typing ends the run carries on until it reaches red (= stopped),
  // so it does not just cut to red.
  static uint32_t chaseStartMs = 0;
  static bool chasing = false;
  if (gTypingInProgress && !chasing) {
    chasing = true;
    chaseStartMs = nowMs;
  }
  if (chasing) {
    const uint8_t step = ((nowMs - chaseStartMs) / 150) % 4;  // 0 white, 1 yellow, 2 red, 3 green
    if (gTypingInProgress || step != 2) {
      setLights(step == 1, step == 0, step == 3, step == 2);
      return;
    }
    chasing = false;  // reached red after typing ended: back to normal (red = stopped)
  }

  const bool running = gStatus.scanState == 1;
  const bool yellowHeld = digitalRead(kYellowButtonPin) == LOW || (gYellowPressStartMs != 0 && !gYellowHoldHandled);

  // Holding yellow to clear (same 1.5 s as before): red goes off, then red,
  // +green at 1/3 and 2/3; white comes on exactly when the log is cleared
  // (and everything blinks twice), so letting go before that = no clear.
  if (yellowHeld && !running && gYellowPressStartMs != 0 && !gYellowHoldHandled) {
    const uint32_t held = nowMs - gYellowPressStartMs;
    setLights(true, false, held >= kClearHoldMs * 2 / 3, held >= kClearHoldMs / 3);
    return;
  }

  const bool whiteHeld = digitalRead(kExportButtonPin) == LOW || digitalRead(kWhiteButtonPin) == LOW;
  setLights(yellowHeld && !running, whiteHeld && !running && gExportLogSize > 0, running, !running);
}

// Feedback read back from those same four optocoupler outputs. Captured
// into state each loop; not yet wired to any display or outbound message.
void pollOptoFeedback() {
  gOptoFeedback[0] = digitalRead(kYellowFeedbackPin) == HIGH;
  gOptoFeedback[1] = digitalRead(kWhiteFeedbackPin) == HIGH;
  gOptoFeedback[2] = digitalRead(kGreenFeedbackPin) == HIGH;
  gOptoFeedback[3] = digitalRead(kRedFeedbackPin) == HIGH;
}

// One BLE notify per character is fragile if sent in a tight burst - pace
// every single character rather than only every field, or whole words
// come out with letters silently missing.
// Runs between characters while typing: keeps draining the Pi link and the
// panel LEDs/screen alive (the main loop is blocked), lets the white button
// toggle pause/resume, and lets the red button cancel the export.
void exportYield() {
  pollWireSerial();
  mirrorButtonEchoes();

  const uint32_t now = millis();
  const bool whiteDown = digitalRead(kExportButtonPin) == LOW || digitalRead(kWhiteButtonPin) == LOW;
  if (whiteDown && !gWhiteLatch && now - gLastPauseToggleMs >= kDebounceMs) {
    gExportPaused = !gExportPaused;
    gLastPauseToggleMs = now;
    gScreenDirty = true;
  }
  gWhiteLatch = whiteDown;

  if (!gExportAborted && digitalRead(kRedButtonPin) == LOW) {
    gExportAborted = true;
    gExportPaused = false;
    gLiveExportActive = false;
    gPendingLiveRows = "";
    gStatus.scanState = 0;
    sendScanControl("stop");
    gScreenDirty = true;
  }

  if (gScreenDirty || now - gLastExportRedrawMs >= 250) {
    gLastExportRedrawMs = now;
    redraw();
    gScreenDirty = false;
  }
}

// Reliable BLE typing: see rfid_kb.cpp (NimBLE). Every key state is resent
// until the stack accepts it; resending the same state is harmless.

constexpr uint8_t kHidShift = 0x02;

// US-layout HID usage for printable ASCII; returns 0 if not typeable.
uint8_t hidUsage(char c, bool &shift) {
  shift = false;
  if (c >= 'a' && c <= 'z') return 0x04 + (c - 'a');
  if (c >= 'A' && c <= 'Z') { shift = true; return 0x04 + (c - 'A'); }
  if (c >= '1' && c <= '9') return 0x1E + (c - '1');
  switch (c) {
    case '0': return 0x27;
    case '\n': return 0x28;
    case '\t': return 0x2B;
    case ' ': return 0x2C;
    case '-': return 0x2D;  case '_': shift = true; return 0x2D;
    case '=': return 0x2E;  case '+': shift = true; return 0x2E;
    case '[': return 0x2F;  case '{': shift = true; return 0x2F;
    case ']': return 0x30;  case '}': shift = true; return 0x30;
    case '\\': return 0x31; case '|': shift = true; return 0x31;
    case ';': return 0x33;  case ':': shift = true; return 0x33;
    case '\'': return 0x34; case '"': shift = true; return 0x34;
    case '`': return 0x35;  case '~': shift = true; return 0x35;
    case ',': return 0x36;  case '<': shift = true; return 0x36;
    case '.': return 0x37;  case '>': shift = true; return 0x37;
    case '/': return 0x38;  case '?': shift = true; return 0x38;
    case '!': shift = true; return 0x1E;
    case '@': shift = true; return 0x1F;
    case '#': shift = true; return 0x20;
    case '$': shift = true; return 0x21;
    case '%': shift = true; return 0x22;
    case '^': shift = true; return 0x23;
    case '&': shift = true; return 0x24;
    case '*': shift = true; return 0x25;
    case '(': shift = true; return 0x26;
    case ')': shift = true; return 0x27;
    default: return 0;
  }
}

bool sendKeyState(uint8_t modifiers, uint8_t usage) { return kb::sendState(modifiers, usage); }

// One character = (shift down) -> key down -> all up, each state confirmed.
void typeChar(char c) {
  bool shift = false;
  const uint8_t usage = hidUsage(c, shift);
  if (usage == 0) return;
  if (kb::capsLock() && ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z'))) shift = !shift;  // PC has Caps Lock on
  const uint8_t mods = shift ? kHidShift : 0;
  if (mods) sendKeyState(mods, 0);
  sendKeyState(mods, usage);
  sendKeyState(0, 0);
  delay(c == '\n' ? kLineDelayMs : kKeyDelayMs);
}

void typeCharByChar(const String &text) {
  for (size_t i = 0; i < text.length() && !gExportAborted; ++i) {
    typeChar(text[i]);
    // This runs with gTypingInProgress already set by the caller, so any
    // scan_result read here queues into gPendingLiveRows instead of typing
    // (see applyTagReading) - this just keeps the wire UART's hardware RX
    // buffer from overflowing during a long batch export.
    exportYield();

    // Pause after every finished column (tab) and row (newline) so the PC
    // side has time to keep up. If the white button paused the export it
    // holds here, at a column boundary, until resumed or cancelled.
    if (text[i] == '\t' || text[i] == '\n') {
      const uint32_t start = millis();
      while (!gExportAborted && (gExportPaused || millis() - start < kColumnDelayMs)) {
        delay(10);
        exportYield();
      }
    }
  }
}

// Types whatever live rows arrived while a type was already running. Only
// called right after gTypingInProgress drops back to false.
void flushPendingLiveRows() {
  if (gPendingLiveRows.length() == 0) return;
  String rows = gPendingLiveRows;
  gPendingLiveRows = "";
  gTypingInProgress = true;
  gExportAborted = false;
  typeCharByChar(rows);
  gTypingInProgress = false;
  flushPendingLiveRows(); // more may have queued while flushing these
}

// Types the export table as tab-separated rows into whatever text field is
// focused on the paired PC, via the BLE HID keyboard link. Rows added by
// tags arriving mid-export are not part of this batch - they are typed
// live right after it (see applyTagReading).
// Pause between codes (web setting), still reacting to red (cancel) and
// white (pause) and to the Pi link while waiting.
void rowGap() {
  const uint32_t start = millis();
  while (!gExportAborted && (millis() - start < gKbGapMs || gExportPaused)) {
    exportYield();
    delay(5);
  }
  if (gKbGapMs == 0) delay(40);
}

void typeLogOverBleKeyboard() {
  gTypingInProgress = true;
  gExportAborted = false;
  gExportPaused = false;
  gBatchExporting = true;
  gExportTotal = gExportLogSize;
  gExportDone = 0;
  gWhiteLatch = true; // the press that started the export is still down
  gScreenDirty = true;

  // EPC only, one per line, like a barcode/QR scanner: code then Enter.
  for (size_t i = 0; i < gExportTotal && !gExportAborted; ++i) {
    const ExportEntry &entry = gExportLog[i];
    if (!markTyped(entry.epc)) {  // same EPC seen on both channels: type it once
      gExportDone = i + 1;
      continue;
    }
    String row = String(entry.epc);
    if (gKbEnter) row += '\n';
    typeCharByChar(row);
    gExportDone = i + 1;
    gScreenDirty = true;
    rowGap();
  }
  gBatchExporting = false;

  // A single dropped "key released" notification leaves the PC thinking a
  // key is still held down, which spams autorepeat forever - this one
  // call matters far more than any other, so retry it.
  for (int attempt = 0; attempt < 3; ++attempt) {
    kb::sendState(0, 0);
    delay(15);
  }
  gTypingInProgress = false;
  flushPendingLiveRows();
}

// Onboard button or external "white" panel button ("export"): sends a
// `scan_control export` command to the Pi, types the current table into
// the BLE keyboard link if a PC is paired there, then puts the ESP32 into
// live-export mode - see applyTagReading() for what that does. Ends on
// the next "stop" (pollControlButtons()). Only does anything while red is
// lit (scanning stopped) and there is at least one logged row - pressing
// it while scanning is running, or with nothing logged yet, is a no-op.
void pollExportButton() {
  uint32_t now = millis();
  const bool remote = gRemoteExport;
  gRemoteExport = false;
  if (!remote) {
    if (now - gLastExportButtonMs < kDebounceMs) return;
    if (digitalRead(kExportButtonPin) != LOW && digitalRead(kWhiteButtonPin) != LOW) return;
  }

  gLastExportButtonMs = now;

  if (gStatus.scanState == 1) {
    gStatusMessage = "Stop scanning before export";
    gStatusMessageUntilMs = now + kStatusMessageMs;
    gScreenDirty = true;
    return;
  }
  if (gExportLogSize == 0) {
    // Nothing logged: type a test line, so the phone/PC link can be checked
    // without scanning (put the cursor in a text box first).
    if (bleReady()) {
      gTypingInProgress = true;
      gExportAborted = false;
      const uint32_t r0 = kb::resends();
      typeCharByChar("RFID-TEST-123\n");
      gTypingInProgress = false;
      gStatusMessage = "No data - typed RFID-TEST-123 (fix:" + String(kb::resends() - r0) + ")";
    } else {
      gStatusMessage = "No data to export";
    }
    gStatusMessageUntilMs = now + kStatusMessageMs * 2;
    gScreenDirty = true;
    return;
  }

  if (!bleReady()) {
    // Nothing would reach the PC: say so and keep the log for the next try
    // (this used to report "Exported" and drop the rows).
    gStatusMessage = kb::authFailed() ? "Pair FAILED: forget RFID-Scanner on phone/PC, pair again"
                     : kb::connected() ? "Keyboard pairing... wait" : "Keyboard NOT linked - pair RFID-Scanner";
    Serial.println("[EXPORT] refused: BLE keyboard not connected");
    gStatusMessageUntilMs = now + kStatusMessageMs * 2;
    gScreenDirty = true;
    return;
  }

  sendScanControl("export");
  clearTyped();
  // No "live" mode any more: tags read after an export are NOT typed by
  // themselves (it surprised people: start scanning again -> a code typed).
  // They go into the log and are sent with the next white-button press.
  gLiveExportActive = false;

  size_t exported = gExportLogSize;
  typeLogOverBleKeyboard();

  if (gExportAborted) {
    // Cancelled with red: keep the log so the rest can be exported again.
    gStatusMessage = "Export cancelled at " + String(gExportDone) + "/" + String(gExportTotal);
    Serial.printf("[EXPORT] cancelled at %u/%u\n", static_cast<unsigned>(gExportDone),
                  static_cast<unsigned>(gExportTotal));
    gStatusMessageUntilMs = millis() + kStatusMessageMs;
    gScreenDirty = true;
    return;
  }

  gExportLogSize = 0; // next batch starts fresh
  gStatusMessage = "Exported " + String(exported) + " rows" +
      String(" fix:") + String(kb::resends());
  Serial.printf("[EXPORT] live mode on, sent %u rows\n", static_cast<unsigned>(exported));
  gStatusMessageUntilMs = millis() + kStatusMessageMs;
  gScreenDirty = true;
}

// External "yellow" panel button: holding it (not tapping) sends a
// `scan_control reset` command (the Pi clears its own tag tables) and
// clears the ESP32's own export log/counter, without rebooting anything.
void pollClearButton() {
  // A contact that bounces/flickers open for a moment while held must not
  // restart the 1.5 s hold (that made the clear + flash "sometimes" fail).
  static uint32_t lastDownMs = 0;
  bool pressed = digitalRead(kYellowButtonPin) == LOW;
  if (pressed) lastDownMs = millis();
  else if (gYellowPressStartMs != 0 && millis() - lastDownMs < 120) pressed = true;
  if (!pressed) {
    gYellowPressStartMs = 0;
    gYellowHoldHandled = false;
    return;
  }
  if (gYellowPressStartMs == 0) {
    gYellowPressStartMs = millis();
    return;
  }
  if (gYellowHoldHandled) return;
  if (millis() - gYellowPressStartMs < kClearHoldMs) return;

  gYellowHoldHandled = true;

  if (gStatus.scanState == 1) {
    gStatusMessage = "Stop scanning before reset";
    gStatusMessageUntilMs = millis() + kStatusMessageMs;
    gScreenDirty = true;
    return;
  }

  sendScanControl("reset");
  gLiveExportActive = false;
  gFlashStartMs = millis() | 1;
  gExportLogSize = 0;
  for (uint8_t channel = 1; channel <= 2; ++channel) {
    gChannels[channel] = ChannelState{};
  }
  gStatusMessage = "Log cleared";
  gStatusMessageUntilMs = millis() + kStatusMessageMs;
  gScreenDirty = true;
  Serial.println("[RESET] sent reset, cleared local log (yellow hold)");
}

// External "green"/"red" panel buttons: ask the Pi to start/stop
// scanning. Stop also ends live-export mode (see applyTagReading()).
void pollControlButtons() {
  uint32_t now = millis();
  if (now - gLastControlButtonMs < kDebounceMs) return;

  const char *action = nullptr;
  if (digitalRead(kGreenButtonPin) == LOW) {
    action = "start";
  } else if (digitalRead(kRedButtonPin) == LOW) {
    action = "stop";
  } else {
    return;
  }

  gLastControlButtonMs = now;
  sendScanControl(action);
  // Reflect the requested state on the green/red lights immediately rather
  // than waiting for the Pi's own status reply to come back over the wire
  // (or forever, if the Pi isn't connected yet) - a real status update
  // will simply confirm or correct this once it arrives.
  gStatus.scanState = (strcmp(action, "start") == 0) ? 1 : 0;
  if (strcmp(action, "stop") == 0) {
    gLiveExportActive = false;
  }
  gStatusMessage = String("Sent: ") + action;
  Serial.printf("[CTRL] sent scan_control %s\n", action);
  gStatusMessageUntilMs = now + kStatusMessageMs;
  gScreenDirty = true;
}

const char *scanStateText(uint8_t state) {
  switch (state) {
    case 1: return "RUNNING";
    case 2: return "COMPLETE";
    case 3: return "ERROR";
    default: return "STOPPED";
  }
}

// One combined card for the channel's single reading (its two antennas are
// already merged before this data ever arrives).
// Compact, full-width strip (not a big card anymore) - just enough for the
// channel header and one combined line of tag info, so the LOG box below
// it can span the full width and land dead-center on the screen instead of
// squeezed into half of it beside a tall card.
void drawChannelCard(int x, int y, int w, int h, uint8_t channel) {
  const ChannelState &state = gChannels[channel];

  gScreen.drawRoundRect(x, y, w, h, 4, TFT_DARKGREY);
  gScreen.setTextDatum(TL_DATUM);
  gScreen.setTextColor(TFT_CYAN, TFT_BLACK);
  gScreen.drawString("CHANNEL " + String(channel), x + 8, y + 4, 2);

  gScreen.setTextDatum(TR_DATUM);
  gScreen.setTextColor(TFT_YELLOW, TFT_BLACK);
  gScreen.drawString(String(countTagsForChannel(channel)) + " tags", x + w - 8, y + 4, 2);
  gScreen.setTextDatum(TL_DATUM);

  if (!state.hasTag) {
    gScreen.setTextColor(TFT_DARKGREY, TFT_BLACK);
    gScreen.drawString("no tag", x + 8, y + 21, 1);
    return;
  }

  uint32_t ageMs = millis() - state.lastSeenMs;
  bool stale = ageMs > kStaleTagMs;
  gScreen.setTextColor(stale ? TFT_DARKGREY : TFT_WHITE, TFT_BLACK);

  String epcShort = state.epc;
  String line = epcShort + "  " + String(state.rssi) + "dBm x" + String(state.count) +
                "  " + String(ageMs / 1000) + "s";
  while (epcShort.length() > 4 && gScreen.textWidth(line, 1) > w - 16) {
    epcShort.remove(0, 1); // trim from the front, keep the tail visible
    line = epcShort + "  " + String(state.rssi) + "dBm x" + String(state.count) +
           "  " + String(ageMs / 1000) + "s";
  }
  gScreen.drawString(line, x + 8, y + 21, 1);
}

// Big, hard-to-miss readout of the total logged tag count (gExportLogSize,
// the same number "Logged: N" in the footer already shows) - centered in
// its own box so it reads at a glance from across the room.
void drawLogCountBox(int x, int y, int w, int h) {
  gScreen.drawRoundRect(x, y, w, h, 4, TFT_DARKGREY);
  gScreen.setTextDatum(TC_DATUM);
  if (gBatchExporting) {
    // During a batch export the big number is the row typed so far.
    gScreen.setTextColor(gExportPaused ? TFT_ORANGE : TFT_GREEN, TFT_BLACK);
    String label = String(gExportPaused ? "PAUSED" : "EXPORTING") + " / " + String(gExportTotal);
    gScreen.drawString(label, x + w / 2, y + 4, 2);
  } else {
    gScreen.setTextColor(TFT_CYAN, TFT_BLACK);
    gScreen.drawString("LOG", x + w / 2, y + 4, 2);
  }

  char buf[8];
  snprintf(buf, sizeof(buf), "%03u",
           static_cast<unsigned>(gBatchExporting ? gExportDone : gExportLogSize));
  String countStr(buf);

  // Always zero-padded to 3 digits ("000".."512") - pick the largest font
  // that still fits the box rather than a fixed one, so it stays as big as
  // possible instead of guessing a size that might clip.
  const int candidateFonts[] = {7, 6, 4};
  int chosenFont = 4;
  for (int candidate : candidateFonts) {
    if (gScreen.textWidth(countStr, candidate) <= w - 8) {
      chosenFont = candidate;
      break;
    }
  }

  gScreen.setTextDatum(MC_DATUM);
  gScreen.setTextColor(TFT_WHITE, TFT_BLACK);
  gScreen.drawString(countStr, x + w / 2, y + 18 + (h - 18) / 2, chosenFont);
  gScreen.setTextDatum(TL_DATUM);
}

// The single dynamic footer line, in priority order: a transient export
// result/error, then a reader error, otherwise the running logged count.
void drawFooterStatusLine(int x, int y) {
  gScreen.setTextDatum(TL_DATUM);
  if (millis() < gStatusMessageUntilMs) {
    gScreen.setTextColor(TFT_YELLOW, TFT_BLACK);
    gScreen.drawString(gStatusMessage, x, y, 1);
  } else if (gStatus.hasError) {
    gScreen.setTextColor(TFT_RED, TFT_BLACK);
    gScreen.drawString(gStatus.errorText, x, y, 1);
  } else {
    gScreen.setTextColor(TFT_SILVER, TFT_BLACK);
    gScreen.drawString("Logged: " + String(gExportLogSize), x, y, 1);
  }
}

void redraw() {
  gScreen.fillSprite(TFT_BLACK);

  gScreen.setTextDatum(TL_DATUM);
  gScreen.setTextColor(TFT_WHITE, TFT_BLACK);
  gScreen.drawString("RFID Monitor", 4, 2, 2);

  gScreen.fillCircle(220, 8, 4, bleReady() ? TFT_GREEN : (kb::connected() ? TFT_ORANGE : TFT_DARKGREY));

  // Pi link: LINKED = valid frame within the timeout, GARBLED = bytes are
  // arriving but none parse (check baud/polarity/noise), NO LINK = silence.
  const uint32_t nowMs = millis();
  const bool frameOk = gHeardPiFrame && nowMs - gLastPiFrameMs < kPiLinkTimeoutMs;
  const bool bytesOk = gHeardPiByte && nowMs - gLastPiByteMs < kPiLinkTimeoutMs;
  const uint16_t piColor = frameOk ? TFT_GREEN : (bytesOk ? TFT_ORANGE : TFT_RED);
  const char *piText = frameOk ? "Pi LINKED" : (bytesOk ? "Pi GARBLED" : "Pi NO LINK");
  gScreen.fillCircle(232, 8, 4, piColor);
  gScreen.setTextDatum(TL_DATUM);
  gScreen.setTextColor(piColor, TFT_BLACK);
  gScreen.drawString(piText, 104, 5, 1);

  gScreen.setTextDatum(TR_DATUM);
  gScreen.setTextColor(TFT_YELLOW, TFT_BLACK);
  gScreen.drawString("CH " + String(gCurrentChannel), 204, 2, 2);

  drawChannelCard(4, 22, 232, 32, gCurrentChannel);
  drawLogCountBox(4, 56, 232, 44);

  gScreen.setTextDatum(TL_DATUM);
  gScreen.setTextColor(TFT_SILVER, TFT_BLACK);
  gScreen.drawString(gStatus.deviceId + " - " + scanStateText(gStatus.scanState), 4, 102, 1);

  drawFooterStatusLine(4, 113);

  gScreen.setTextColor(bleReady() ? TFT_GREEN : (kb::connected() ? TFT_ORANGE : TFT_DARKGREY), TFT_BLACK);
  String linkLine = bleReady() ? "Keyboard linked"
                  : kb::authFailed() ? "Pair FAILED - forget & pair again"
                  : (kb::connected() ? "Keyboard pairing..." : "Keyboard waiting...");
  if (kb::connected()) {
    // diagnostics: A auth (1 ok, 0 none, -1 fail), S subscriptions by the
    // phone/PC, C reports confirmed sent, F failed, R resent
    linkLine += " W" + String(gBadLines) + " A" + String(kb::authState()) + " S" + String(kb::subscribed() ? 1 : 0) + " C" + String(kb::sent()) +
                " R" + String(kb::resends());
  }

  gScreen.drawString(linkLine, 4, 124, 1);

  gScreen.pushSprite(0, 0);
}

} // namespace

void setup() {
  Serial.begin(115200);

  pinMode(kExportButtonPin, INPUT_PULLUP);
  pinMode(kWhiteButtonPin, INPUT_PULLUP);
  pinMode(kYellowButtonPin, INPUT_PULLUP);
  pinMode(kGreenButtonPin, INPUT_PULLUP);
  pinMode(kRedButtonPin, INPUT_PULLUP);

  pinMode(kYellowEchoPin, OUTPUT);
  pinMode(kWhiteEchoPin, OUTPUT);
  pinMode(kGreenEchoPin, OUTPUT);
  pinMode(kRedEchoPin, OUTPUT);

  pinMode(kYellowFeedbackPin, INPUT);
  pinMode(kWhiteFeedbackPin, INPUT);
  pinMode(kGreenFeedbackPin, INPUT);
  pinMode(kRedFeedbackPin, INPUT);

  pinMode(kChannelPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(kChannelPin), channelPinIsr, CHANGE);
  gCurrentChannel = (digitalRead(kChannelPin) == LOW) ? 1 : 2;

  gTft.init();
  gTft.setRotation(3); // landscape, 240x135, flipped 180 from rotation 1
  gTft.fillScreen(TFT_BLACK);
  gScreen.createSprite(240, 135);
  gScreen.setSwapBytes(true);

  kb::begin(kBleKeyboardName);
  // Default HW RX buffer is 256 bytes, which a several-second BLE-keyboard
  // export easily outlasts even with the mid-type draining above - a bigger
  // buffer gives that draining more slack before bytes actually get lost.
  gWireSerial.setRxBufferSize(4096);
  // RX FIFO-full interrupt at 32 bytes (default 112): the 128-byte hardware
  // FIFO then has ~96 bytes (17 ms at 57600) of slack when BLE or a flash
  // write delays the UART interrupt. With 112 the slack was ~3 ms and bytes
  // got lost (garbled codes, failed updates over the wire).
  gWireSerial.begin(kWireBaud, SERIAL_8N1, kWireRxPin, kWireTxPin, false, 20000UL, 32);

  gScreenDirty = true;
}

// Mirrors the panel's status line to the Pi, so the web page shows the
// result of "Send via BLE" (and of the white button).
void reportStatusToPi() {
  static String lastSent;
  const String key = gStatusMessage + '|' + String(gStatusMessageUntilMs);  // same text again = new event
  if (key == lastSent) return;
  lastSent = key;
  if (gStatusMessage.length() == 0) return;
  JsonDocument doc;
  doc["type"] = "panel_msg";
  doc["text"] = gStatusMessage;
  sendJsonToPi(doc);
}

void loop() {
  kb::service();
  reportStatusToPi();
  pollWireSerial();
  pollOtaTimeout();
  if (gOtaActive) return;  // keep the loop tight while flashing: wire link only
  pollChannelPin();
  pollExportButton();
  pollClearButton();
  pollControlButtons();
  mirrorButtonEchoes();
  pollOptoFeedback();

  static uint32_t lastRedraw = 0;
  uint32_t now = millis();
  if (gScreenDirty || now - lastRedraw > kPeriodicRedrawMs) {
    redraw();
    gScreenDirty = false;
    lastRedraw = now;
  }
}
