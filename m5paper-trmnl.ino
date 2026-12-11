// m5paper trmnl firmware
//
// A BYOD /api/display client. Out of scope, deliberately: OTA, /api/setup,
// captive-portal provisioning, reset_firmware, and special_function. WiFi
// credentials and the API key are compile-time.

#include <M5Unified.h>
#include <M5GFX.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <esp_sleep.h>
#include <esp_heap_caps.h>
#include <esp_netif.h>
#include <driver/gpio.h>

#define TRMNL_API_KEY "mR4qjBffdHwITBfySFNrnA"
const char* WIFI_SSID = "Hope Personal Devices";
const char* WIFI_PASS = "Orange&Blue";

#define API_BASE_URL "https://trmnl.app"

// Reuses M5PaperS3's server-side device model (same ED047TC1 panel);
// lower_snake_case per firmware v1.8.10 (see /api/models).
#define DEVICE_MODEL "paper_s3"

// ED047TC1: 540x960 native portrait -> 960x540 at rotation(1).
#define DISPLAY_ROTATION 1
#define DISPLAY_WIDTH 960
#define DISPLAY_HEIGHT 540

// Center press of the side rocker (M5EPD_KEY_PUSH). GPIO38 = RTC_GPIO2, a valid ext0
// wake source. It doubles as the power button, but the 2s long-press is only the
// power-ON latch; while we hold main power through deep sleep a short press just pulls
// the line LOW like any momentary button, so it wakes us and forces an immediate refresh.
#define M5PAPER_WAKE_BUTTON 38
#define M5PAPER_MAIN_PWR_PIN 2  // main power MOS hold pin

// Per attempt; a full-scan connect makes up to three. (port of upstream CONNECTION_TIMEOUT,
// WIFI_CONNECTION_ATTEMPTS)
#define WIFI_TIMEOUT_MS 15000
#define WIFI_CONNECT_ATTEMPTS 3

// A cached BSSID + channel lets WiFi.begin() skip the full channel scan, which is the
// bulk of the awake time on a scheduled wake.
#define WIFI_FAST_CONNECT_TIMEOUT_MS 5000
#define WIFI_FAST_CONNECT_MIN_RSSI   (-75)             // below this, rescan for a better AP
#define WIFI_FULL_SCAN_INTERVAL_SEC  (24UL * 60 * 60)  // force a roam scan daily

// The MAC suffix keeps multiple devices on one network distinct; the official build
// uses the server-issued friendly_id, which a BYOD sketch never receives.
#define HOSTNAME_PREFIX "TRMNL"

// Escalating backoff ladders (seconds).
const int WIFI_RETRY_TIMES[] = {60, 180, 300};
const int API_RETRY_TIMES[]  = {15, 30, 60};
#define API_FALLBACK_SLEEP 900

#define HTTP_TIMEOUT_MS          15000
#define IMAGE_TIMEOUT_DEFAULT_MS 30000
#define IMAGE_TIMEOUT_MAX_MS     65535   // uint16_t ceiling of HTTPClient::setTimeout
#define MAX_IMAGE_SIZE           750000

// The image timeout above is the total wall-clock budget for the download; this is the
// separate "the stream has gone quiet" limit, so a server that trickles a byte every few
// seconds can't hold us awake for the whole budget.
#define IMAGE_STREAM_INACTIVITY_MS 15000

// Survives deep sleep; lost only on full power loss, which self-heals on the next fetch.
RTC_DATA_ATTR int  lastRefreshRate = 900;      // last server-issued cadence (seconds)
RTC_DATA_ATTR int  wifiRetryCount  = 0;
RTC_DATA_ATTR int  apiRetryCount   = 0;
RTC_DATA_ATTR uint32_t notReadyStreak = 0;     // consecutive not-ready (202/500) responses
RTC_DATA_ATTR char lastImageKey[256] = "";     // identifies the image currently on the panel
RTC_DATA_ATTR bool usedCachedImage = false;    // last cycle skipped the redraw (Image-Cached header)
RTC_DATA_ATTR int  prevWakeTime    = 0;        // ms awake last cycle (Wake-Time header)

// Kept in RTC rather than NVS: a pure cache (losing it costs one full scan) that would
// otherwise mean a flash write on every wake.
RTC_DATA_ATTR uint8_t  cachedBssid[6]    = {0};
RTC_DATA_ATTR uint8_t  cachedChannel     = 0;  // 0 = no hint, go straight to a full scan
// Accumulated from the sleep durations we schedule; the official firmware uses NTP epoch
// time, which this sketch has no clock for. Starts at the threshold so a cold boot always
// scans.
RTC_DATA_ATTR uint32_t secsSinceFullScan = WIFI_FULL_SCAN_INTERVAL_SEC;

unsigned long bootMillis = 0;
float batteryVoltage = 0.0f;

const char* wakeupSource() {
  switch (esp_sleep_get_wakeup_cause()) {
    case ESP_SLEEP_WAKEUP_TIMER: return "timer";
    // On the classic ESP32 a deep-sleep button wake always reports EXT0
    // (never _GPIO, which is light-sleep only).
    case ESP_SLEEP_WAKEUP_EXT0:  return "button";
    default:                     return "powercycle";
  }
}

String wifiClientHostname() {
  String mac = WiFi.macAddress();  // "AA:BB:CC:DD:EE:FF"
  String suffix = mac.substring(12, 14) + mac.substring(15, 17);
  suffix.toLowerCase();
  return String(HOSTNAME_PREFIX) + "-" + suffix;
}

// WiFi.setHostname() alone is unreliable on arduino-esp32 3.x; the DHCP client reads the
// name off the netif, so set it there too. Must run after WiFi.mode(WIFI_STA) (which
// creates the netif) and before WiFi.begin().
void applyWifiHostname(const String& hostname) {
  WiFi.setHostname(hostname.c_str());
  esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
  if (netif) esp_netif_set_hostname(netif, hostname.c_str());
}

// Set from the WiFi event task. WiFi.status() can still hold a failure from the previous
// attempt, so connects wait on these instead. (port of upstream WifiEventData)
volatile bool wifiGotIp = false;
volatile bool wifiDisconnected = false;
volatile uint16_t wifiDisconnectReason = 0;

void onWifiGotIp(WiFiEvent_t, WiFiEventInfo_t) { wifiGotIp = true; }

void onWifiDisconnected(WiFiEvent_t, WiFiEventInfo_t info) {
  // This station leaving on purpose: WiFi.disconnect(), or begin() and reconnect() dropping
  // a live connection before they start.
  if (info.wifi_sta_disconnected.reason == WIFI_REASON_ASSOC_LEAVE) return;
  wifiDisconnectReason = info.wifi_sta_disconnected.reason;
  wifiDisconnected = true;
}

// Call right before each WiFi.begin().
void resetWifiEvents() {
  wifiGotIp = false;
  wifiDisconnected = false;
}

// Returning on the first disconnect keeps a bad password or a vanished AP from burning the
// full timeout awake.
bool waitForWifi(unsigned long timeoutMs) {
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    if (wifiGotIp) return true;
    if (wifiDisconnected) {
      Serial.printf("WiFi attempt failed: %s\n",
                    WiFi.disconnectReasonName((wifi_err_reason_t)wifiDisconnectReason));
      return false;
    }
    delay(100);
  }
  Serial.println("WiFi attempt timed out");
  return false;
}

// Bypassed when the periodic roam scan is due, so the device can still move to a nearer
// AP; a weak fast connect is dropped for the same reason.
bool tryFastConnect() {
  if (cachedChannel == 0) return false;

  if (secsSinceFullScan >= WIFI_FULL_SCAN_INTERVAL_SEC) {
    Serial.printf("Roam scan due (%lu s since last full scan); skipping fast connect\n",
                  (unsigned long)secsSinceFullScan);
    return false;
  }

  Serial.printf("Fast connect: channel %u, BSSID %02X:%02X:%02X:%02X:%02X:%02X\n",
                cachedChannel, cachedBssid[0], cachedBssid[1], cachedBssid[2],
                cachedBssid[3], cachedBssid[4], cachedBssid[5]);
  WiFi.setScanMethod(WIFI_FAST_SCAN);
  resetWifiEvents();
  WiFi.begin(WIFI_SSID, WIFI_PASS, cachedChannel, cachedBssid);

  if (waitForWifi(WIFI_FAST_CONNECT_TIMEOUT_MS)) {
    int32_t rssi = WiFi.RSSI();
    if (rssi >= WIFI_FAST_CONNECT_MIN_RSSI) {
      Serial.printf("Fast connect succeeded, RSSI %d dBm\n", (int)rssi);
      return true;
    }
    Serial.printf("Fast connect weak (%d dBm < %d dBm); scanning for a better AP\n",
                  (int)rssi, WIFI_FAST_CONNECT_MIN_RSSI);
  } else {
    Serial.println("Fast connect failed; falling back to a full channel scan");
  }

  WiFi.disconnect();
  delay(100);
  return false;
}

// arduino-esp32 defaults to WIFI_FAST_SCAN, which takes the *first* AP found regardless of
// signal, so a mesh/repeater network can latch onto a distant one. waitForWifi() returns on
// the first disconnect, which is often transient, so this retries 2 s and then 4 s later.
// (port of upstream tryConnectWithRetries)
bool connectFullScan() {
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  for (int attempt = 0; attempt < WIFI_CONNECT_ATTEMPTS; attempt++) {
    resetWifiEvents();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    if (waitForWifi(WIFI_TIMEOUT_MS)) return true;
    WiFi.disconnect();
    if (attempt < WIFI_CONNECT_ATTEMPTS - 1) delay(2000UL << attempt);
  }
  return false;
}

void cacheFastConnectHint(bool usedFullScan) {
  const uint8_t* bssid = WiFi.BSSID();
  if (!bssid) return;
  memcpy(cachedBssid, bssid, sizeof(cachedBssid));
  cachedChannel = (uint8_t)WiFi.channel();
  if (usedFullScan) secsSinceFullScan = 0;
}

void showError(const char* title, const char* detail) {
  // The banner replaces whatever image was on the panel. Without clearing the key, a
  // server still serving that same filename would match on the next healthy cycle, skip
  // the redraw, and leave the banner up indefinitely.
  lastImageKey[0] = '\0';

  M5.Display.setEpdMode(epd_mode_t::epd_text);
  M5.Display.fillScreen(TFT_WHITE);
  M5.Display.setTextColor(TFT_BLACK, TFT_WHITE);
  M5.Display.setTextSize(4);
  M5.Display.drawString(title, 60, 220);
  if (detail && strlen(detail) > 0) {
    M5.Display.setTextSize(2);
    M5.Display.drawString(detail, 60, 290);
  }
  M5.Display.display();
}

void prepareForSleep() {
  prevWakeTime = millis() - bootMillis;  // Wake-Time for the next request

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  M5.Display.waitDisplay();  // let the EPD refresh finish before powering down
  M5.Display.sleep();

  // Hold the main power MOS through deep sleep so the board stays powered on battery.
  gpio_hold_en((gpio_num_t)M5PAPER_MAIN_PWR_PIN);
  gpio_deep_sleep_hold_en();

  esp_sleep_enable_ext0_wakeup((gpio_num_t)M5PAPER_WAKE_BUTTON, 0);  // wake on LOW
}

void goToDeepSleep(int seconds) {
  Serial.printf("Sleeping for %d seconds (or until button press)...\n", seconds);
  secsSinceFullScan += (uint32_t)seconds + ((millis() - bootMillis) / 1000);
  prepareForSleep();
  esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000ULL);
  esp_deep_sleep_start();
}

// No timer wake source, so a dead AP can't drain the battery with periodic wake-ups.
void goToDeepSleepButtonOnly() {
  Serial.println("Retries exhausted; sleeping until button press only...");
  prepareForSleep();
  esp_deep_sleep_start();
}

// 15/30/60 -> 900s fallback.
void apiErrorSleep() {
  int seconds;
  if (apiRetryCount < (int)(sizeof(API_RETRY_TIMES) / sizeof(API_RETRY_TIMES[0]))) {
    seconds = API_RETRY_TIMES[apiRetryCount];
    apiRetryCount++;
  } else {
    seconds = API_FALLBACK_SLEEP;
  }
  goToDeepSleep(seconds);
}

// A server that says "not ready" (202 = no plugin attached, 500 = transient) may stay that
// way for days, so the poll has to decay or it quietly eats the battery. Upstream's
// RefreshInterval::fastPollSeconds ramps 5s -> 60s -> 900s -> 1h; this sketch starts at 60s
// because a BYOD client never runs the setup handshake that needs 5-second polling.
int notReadySleep(uint32_t streak) {
  if (streak <= 10) return 60;    // ~10 min of attentive polling
  if (streak <= 20) return 900;   // then 15 min for ~2.5 h
  return 3600;                    // then hourly
}

// 60/180/300 -> button-only.
void wifiErrorSleep() {
  showError("Wi-Fi connection failed", "Will retry automatically");
  // The cached AP just proved unreachable; drop the hint so the next wake goes straight
  // to a full scan instead of repeating the same doomed probe.
  cachedChannel = 0;
  int count = (int)(sizeof(WIFI_RETRY_TIMES) / sizeof(WIFI_RETRY_TIMES[0]));
  if (wifiRetryCount >= count) {
    goToDeepSleepButtonOnly();
  }
  int seconds = WIFI_RETRY_TIMES[wifiRetryCount];
  wifiRetryCount++;
  goToDeepSleep(seconds);
}

// A write-only Stream into a fixed buffer, for HTTPClient::writeToStream(). Writing past
// capacity or past the time budget fails, which writeToStream() reports as
// HTTPC_ERROR_STREAM_WRITE. writeToStream() itself only limits the gap between reads, so the
// budget is what stops a server that trickles a byte every few seconds.
// (port of upstream BodyBufferStream)
class BodyBufferStream : public Stream {
 public:
  BodyBufferStream(uint8_t* buffer, size_t capacity, unsigned long budgetMs)
      : _buffer(buffer), _capacity(capacity), _budgetMs(budgetMs), _start(millis()) {}

  size_t write(const uint8_t* data, size_t len) override {
    if (millis() - _start > _budgetMs) {
      _timedOut = true;
      return 0;
    }
    if (len > _capacity - _size) {
      _overflowed = true;
      return 0;
    }
    memcpy(_buffer + _size, data, len);
    _size += len;
    return len;
  }
  size_t write(uint8_t data) override { return write(&data, 1); }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }

  size_t size() const { return _size; }
  bool overflowed() const { return _overflowed; }
  bool timedOut() const { return _timedOut; }

 private:
  uint8_t* _buffer;
  size_t _capacity;
  unsigned long _budgetMs;
  unsigned long _start;
  size_t _size = 0;
  bool _overflowed = false;
  bool _timedOut = false;
};

uint8_t* allocImageBuffer(size_t len) {
  uint8_t* b = (uint8_t*)heap_caps_malloc(len, MALLOC_CAP_SPIRAM);
  if (!b) b = (uint8_t*)malloc(len);
  return b;
}

// BMP covers the 1bpp bottom-up rows TRMNL serves; M5GFX handles the row order itself.
bool showImageBuffer(uint8_t* buf, size_t len) {
  M5.Display.setEpdMode(epd_mode_t::epd_quality);  // 16-level grayscale, best fidelity
  M5.Display.fillScreen(TFT_WHITE);

  // With a middle_center datum, LGFX centers the image within the fit box whose origin is
  // (x,y) and whose size is maxWidth/maxHeight; passing (0,0) with maxWidth/maxHeight = 0
  // makes the fit box the full screen. NOT (cx,cy): that would start the fit box at screen
  // center and push the image off the lower-right. Pass scale_y = 1.0f explicitly (0.0f
  // would mean "inherit scale_x").
  auto png = [&]() { return M5.Display.drawPng(buf, len, 0, 0, 0, 0, 0, 0, 1.0f, 1.0f,
                                               m5gfx::datum_t::middle_center); };
  auto bmp = [&]() { return M5.Display.drawBmp(buf, len, 0, 0, 0, 0, 0, 0, 1.0f, 1.0f,
                                               m5gfx::datum_t::middle_center); };

  bool isPng = len >= 4 && buf[0] == 0x89 && buf[1] == 0x50 && buf[2] == 0x4E && buf[3] == 0x47;
  bool isBmp = len >= 2 && buf[0] == 'B' && buf[1] == 'M';

  bool ok;
  if (isPng)      ok = png();
  else if (isBmp) ok = bmp();
  else            ok = png() || bmp();  // unknown magic: try both decoders

  if (ok) {
    M5.Display.display();
    Serial.println("Image displayed.");
  } else {
    Serial.println("Image decode failed");
  }
  return ok;
}

bool downloadImage(const String& url, unsigned long timeoutMs) {
  WiFiClientSecure client;
  client.setInsecure();  // no on-device CA bundle / NTP; skip cert verification

  HTTPClient http;
  http.begin(client, url);
  http.setTimeout(timeoutMs);
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

  http.addHeader("Accept-Encoding", "identity");  // raw image bytes, no compression
  // Auth is only needed when the image is hosted on the API server itself; CDN-hosted
  // images need none. Matches upstream buildImageHeaders().
  if (url.startsWith(API_BASE_URL)) {
    http.addHeader("ID", WiFi.macAddress());
    http.addHeader("Access-Token", TRMNL_API_KEY);
  }

  int code = http.GET();
  if (code != HTTP_CODE_OK) {
    Serial.printf("Image GET failed: %d\n", code);
    http.end();
    return false;
  }

  int len = http.getSize();
  if (len == 0 || len > MAX_IMAGE_SIZE) {
    Serial.printf("Bad image length: %d\n", len);
    http.end();
    return false;
  }

  // getSize() returns -1 for chunked transfer-encoding or a missing Content-Length; allocate
  // the ceiling in PSRAM then.
  bool lengthKnown = (len > 0);
  size_t capacity = lengthKnown ? (size_t)len : MAX_IMAGE_SIZE;

  uint8_t* buffer = allocImageBuffer(capacity);
  if (!buffer) {
    Serial.println("Image buffer alloc failed");
    http.end();
    return false;
  }

  size_t read = 0;
  unsigned long start = millis();
  if (lengthKnown) {
    WiFiClient* stream = http.getStreamPtr();
    unsigned long lastData = start;
    while (read < capacity && (http.connected() || stream->available())) {
      size_t avail = stream->available();
      if (avail) {
        read += stream->readBytes(buffer + read, min(avail, capacity - read));
        lastData = millis();
      } else if (millis() - lastData > IMAGE_STREAM_INACTIVITY_MS) {
        Serial.println("Image stream stalled");
        break;
      } else if (millis() - start > timeoutMs) {
        Serial.println("Image download exceeded its time budget");
        break;
      } else {
        delay(1);
      }
    }
  } else {
    // The raw stream would keep chunk-size lines in the image. writeToStream() decodes them
    // and fails when a chunked body is cut off. A body with neither a length nor chunking
    // just ends at the close, so a cut one surfaces later as a decode failure.
    // (port of upstream #570, #675)
    Serial.println("No Content-Length; using writeToStream()");
    BodyBufferStream sink(buffer, capacity, timeoutMs);
    int written = http.writeToStream(&sink);
    if (written < 0) {
      Serial.printf("Image read failed: %s\n",
                    sink.overflowed() ? "over MAX_IMAGE_SIZE"
                    : sink.timedOut() ? "over its time budget"
                                      : http.errorToString(written).c_str());
      http.end();
      free(buffer);
      return false;
    }
    read = sink.size();
  }
  http.end();

  if (read == 0 || (lengthKnown && read != (size_t)len)) {
    Serial.printf("Image read incomplete: got %u/%d\n", (unsigned)read, len);
    free(buffer);
    return false;
  }
  Serial.printf("Downloaded %u bytes in %lu ms\n", (unsigned)read, millis() - start);

  bool shown = showImageBuffer(buffer, read);
  free(buffer);
  return shown;
}

void setup() {
  bootMillis = millis();
  Serial.begin(115200);

  auto cfg = M5.config();
  // The GPIO2 main-power hold is asserted automatically by M5.begin() via M5Unified's
  // POWER_HOLD pin table; output_power here just enables the external 5V (Grove) bus.
  cfg.output_power = true;
  cfg.internal_rtc = true;
  M5.begin(cfg);

  M5.Display.setRotation(DISPLAY_ROTATION);
  M5.Display.setEpdMode(epd_mode_t::epd_quality);

  setCpuFrequencyMhz(80);
  btStop();

  pinMode(M5PAPER_WAKE_BUTTON, INPUT);  // GPIO38 is input-only (external pull-up on board)

  // Read the battery BEFORE the radio is energized so WiFi current doesn't depress the
  // ADC reading reported to the server.
  batteryVoltage = M5.Power.getBatteryVoltage() / 1000.0f;  // mV -> V
  Serial.printf("Battery: %d%%, %.2f V\n", M5.Power.getBatteryLevel(), batteryVoltage);

  const char* updateSource = wakeupSource();
  Serial.printf("Wake source: %s\n", updateSource);

  Serial.println("Connecting to WiFi...");
  // Credentials are compiled in, and fast connect can call WiFi.begin() twice per wake;
  // skip arduino-esp32's redundant NVS writes of the AP config.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  // Every cycle ends in deep sleep, so a background reconnect is never useful; worse, it
  // races the disconnect()/rescan in tryFastConnect() and can reassociate with the very AP
  // we just rejected for weak signal. Upstream added the same call in v1.8.13 (#401).
  WiFi.setAutoReconnect(false);
  WiFi.onEvent(onWifiGotIp, ARDUINO_EVENT_WIFI_STA_GOT_IP);
  WiFi.onEvent(onWifiDisconnected, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  String hostname = wifiClientHostname();
  applyWifiHostname(hostname);
  Serial.printf("Hostname: %s\n", hostname.c_str());

  // Never touch the panel here, so the previously rendered image stays on screen until
  // we have new content (or an actual error) to show.
  bool usedFullScan = false;
  if (!tryFastConnect()) {
    usedFullScan = true;
    if (!connectFullScan()) {
      Serial.println("WiFi failed; backing off and sleeping...");
      wifiErrorSleep();
    }
  }
  Serial.printf("WiFi connected. IP %s, RSSI %d, ch %d, BSSID %s\n",
                WiFi.localIP().toString().c_str(), WiFi.RSSI(),
                WiFi.channel(), WiFi.BSSIDstr().c_str());
  cacheFastConnectHint(usedFullScan);
  wifiRetryCount = 0;

  Serial.println("Requesting display JSON from TRMNL...");
  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient http;
  http.begin(client, String(API_BASE_URL) + "/api/display");
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
  http.addHeader("Access-Token", TRMNL_API_KEY);
  http.addHeader("ID", WiFi.macAddress());
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Update-Source", updateSource);
  http.addHeader("Battery-Voltage", String(batteryVoltage, 2));
  int charging = (int)M5.Power.isCharging();  // 0 discharging, 1 charging, 2 unknown
  if (charging == 0 || charging == 1) {
    http.addHeader("Battery-Charging", charging == 1 ? "1" : "0");
  }
  http.addHeader("RSSI", String(WiFi.RSSI()));
  http.addHeader("Model", DEVICE_MODEL);
  http.addHeader("Width", String(DISPLAY_WIDTH));
  http.addHeader("Height", String(DISPLAY_HEIGHT));
  http.addHeader("Refresh-Rate", String(lastRefreshRate));
  http.addHeader("Image-Cached", usedCachedImage ? "true" : "false");
  http.addHeader("Wake-Time", String(prevWakeTime));
  http.addHeader("WiFi-Band", "2.4");  // 2.4GHz-only radio; server appends " GHz"

  // A single transient hiccup shouldn't cost a full sleep interval. Retry only on
  // connection errors / 5xx.
  int code = -1;
  for (int attempt = 0; attempt < 3; attempt++) {
    code = http.GET();
    if (code > 0 && code < 500) break;  // usable response (2xx/3xx/4xx)
    Serial.printf("GET attempt %d failed, code %d\n", attempt + 1, code);
    if (attempt < 2) delay(2000);
  }

  if (code == 404) {  // MAC / API key not registered
    Serial.println("404: device not registered");
    showError("Device not registered", "Check API key / pairing");
    http.end();
    goToDeepSleep(900);
  }

  // 429 is accepted because its body still carries a refresh_rate we should honor.
  if (!((code >= 200 && code < 300) || code == 429)) {
    Serial.printf("TRMNL GET failed, code %d\n", code);
    showError("Server unreachable", "Retrying with backoff");
    http.end();
    apiErrorSleep();
  }

  String payload = http.getString();
  http.end();
  JsonDocument doc;
  auto err = deserializeJson(doc, payload);
  if (err) {
    Serial.printf("JSON parse error: %s\n", err.c_str());
    showError("Bad server response", "Could not parse data");
    apiErrorSleep();
  }

  int respRefresh = doc["refresh_rate"] | 0;

  unsigned int status = doc["status"] | 0;
  if (status != 0) {
    // The server responded, so the API path itself is healthy: clear the backoff.
    apiRetryCount = 0;
    if (status == 202 || status == 500) {
      // 202 = plugin not attached yet; 500 = transient server error. Poll again soon, but
      // decay the interval so a device that is never configured doesn't poll forever.
      notReadyStreak++;
      int backoff = notReadySleep(notReadyStreak);
      int s = respRefresh > backoff ? respRefresh : backoff;  // never poll faster than the ladder
      Serial.printf("TRMNL not ready (status %u, streak %lu); polling again in %d s\n",
                    status, (unsigned long)notReadyStreak, s);
      goToDeepSleep(s);
    } else {
      // Unknown status: e-paper retains the prior image, so just re-sleep.
      Serial.printf("Unknown TRMNL status %u; keeping image, sleeping %d s\n", status, lastRefreshRate);
      goToDeepSleep(lastRefreshRate);
    }
  }

  // Reached only when status == 0: every branch above sleeps and never returns.
  apiRetryCount = 0;
  notReadyStreak = 0;  // real content, so the not-ready ladder starts over next time

  const char* imageUrl = doc["image_url"];
  if (!imageUrl || strlen(imageUrl) == 0) {
    Serial.println("No image_url in response; backing off");
    showError("No image from server", "Will retry");
    apiErrorSleep();
  }

  int refreshSec = respRefresh > 0 ? respRefresh : 900;  // default 15 min if missing
  lastRefreshRate = refreshSec;

  // filename is stable across signed/rotating URLs, so prefer it as the cache key.
  const char* filename = doc["filename"] | "";
  const char* cacheKey = (strlen(filename) > 0) ? filename : imageUrl;
  bool unchanged = (strcmp(cacheKey, lastImageKey) == 0);

  Serial.printf("Image URL: %s\nRefresh in: %d s\nCached: %s\n",
                imageUrl, refreshSec, unchanged ? "yes (skip redraw)" : "no");

  if (unchanged) {
    // E-paper is persistent, so skip the download and the costly full refresh. A
    // button-press refresh normally advances the playlist server-side, so this rarely
    // short-circuits a manual refresh.
    Serial.println("Image unchanged; skipping redraw.");
    usedCachedImage = true;
    goToDeepSleep(refreshSec);
  }

  // Clamp seconds first so the *1000 can't overflow a 32-bit unsigned long.
  unsigned long imageTimeout = IMAGE_TIMEOUT_DEFAULT_MS;
  uint32_t timeoutSec = doc["image_url_timeout"] | 0u;
  if (timeoutSec > 0) {
    if (timeoutSec > IMAGE_TIMEOUT_MAX_MS / 1000) timeoutSec = IMAGE_TIMEOUT_MAX_MS / 1000;
    imageTimeout = (unsigned long)timeoutSec * 1000UL;
  }

  Serial.printf("Downloading image (timeout %lu ms)...\n", imageTimeout);
  if (!downloadImage(String(imageUrl), imageTimeout)) {
    showError("Image failed to load", "Will retry");
    apiErrorSleep();
  }

  usedCachedImage = false;
  strncpy(lastImageKey, cacheKey, sizeof(lastImageKey) - 1);
  lastImageKey[sizeof(lastImageKey) - 1] = '\0';

  goToDeepSleep(refreshSec);
}

void loop() {
  // never reached; ESP32 restarts on wake from deep sleep
}
