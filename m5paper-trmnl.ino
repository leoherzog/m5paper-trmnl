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
#include <esp_timer.h>
#include <driver/gpio.h>

#define TRMNL_API_KEY "mR4qjBffdHwITBfySFNrnA"
const char* WIFI_SSID = "Hope Personal Devices";
const char* WIFI_PASS = "Orange&Blue";

#define API_BASE_URL "https://trmnl.app"

// Upstream's M5PaperS3 firmware model (same ED047TC1 panel). The rendering model is set on
// the device in TRMNL: m5_paper_s3 in /api/models.
#define DEVICE_MODEL "m5_papers3"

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

// A wake still running after this has hung. (port of upstream AWAKE_TIME_LIMIT_MS, #718)
#define AWAKE_TIME_LIMIT_MS (20UL * 60 * 1000)

// Per attempt; a full-scan connect makes up to three. (port of upstream CONNECTION_TIMEOUT,
// WIFI_CONNECTION_ATTEMPTS)
#define WIFI_TIMEOUT_MS 15000
#define WIFI_CONNECT_ATTEMPTS 3
#define WIFI_RECONNECT_TIMEOUT_MS 10000

// A cached BSSID + channel lets WiFi.begin() skip the full channel scan, which is the
// bulk of the awake time on a scheduled wake.
#define WIFI_FAST_CONNECT_TIMEOUT_MS 5000
#define WIFI_FAST_CONNECT_MIN_RSSI   (-75)             // below this, rescan for a better AP
#define WIFI_FULL_SCAN_INTERVAL_SEC  (24UL * 60 * 60)  // force a roam scan daily

// The MAC suffix keeps multiple devices on one network distinct; the official build
// uses the server-issued friendly_id, which a BYOD sketch never receives.
#define HOSTNAME_PREFIX "TRMNL"

// Slow retries after a failed wake. A timer wake keeps the current image through an hour of
// them before showing the error; a button or power-on wake shows it at once. Wi-Fi failures
// never stop retrying. (port of upstream refresh_interval.h, #635, #730)
#define SLOW_RETRY_SEC         300  // every failure retries in 5 minutes
#define WIFI_LONG_RETRY_SEC    900  // the Wi-Fi retry after each hour of failures
#define MAX_QUIET_SLOW_RETRIES 12   // 12 tries x 5 minutes = 1 hour

#define HTTP_TIMEOUT_MS          15000
#define HTTP_FAST_RETRY_ATTEMPTS 5
#define HTTP_FAST_RETRY_DELAY_MS 2000
#define IMAGE_TIMEOUT_DEFAULT_MS 30000
#define IMAGE_TIMEOUT_MAX_MS     65535   // uint16_t ceiling of HTTPClient::setTimeout
#define MAX_IMAGE_SIZE           750000

// A request's timeout above is also the total wall-clock budget for its body; this is the
// separate "the stream has gone quiet" limit, for API and image bodies alike.
#define IMAGE_STREAM_INACTIVITY_MS 30000

// Survives deep sleep; lost only on full power loss, which self-heals on the next fetch.
RTC_DATA_ATTR int  lastRefreshRate = 900;      // last server-issued cadence (seconds)
RTC_DATA_ATTR int  wifiRetryCount  = 0;        // consecutive wakes whose Wi-Fi connect failed
RTC_DATA_ATTR int  apiRetryCount   = 0;        // consecutive wakes whose request failed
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
const char* updateSource = "powercycle";
bool showErrorsNow = true;  // not a timer wake, so errors skip the quiet retries

// Declared above the first function: the Arduino builder inserts its generated prototypes
// there, and some of them use these types.

// How a GET ended, after its fast retries. (port of upstream https_request_err_e, the cases
// this client can hit)
enum FetchResult {
  FETCH_OK,
  FETCH_HTTP_ERROR,  // no response, or a status the caller doesn't accept; see code
  FETCH_CUT_SHORT,   // the body stopped before it was complete
  FETCH_TOO_BIG,
  FETCH_EMPTY,
  FETCH_NO_MEMORY,
};

struct HttpResponse {
  int code = 0;             // HTTP status, or a negative HTTPClient error
  uint8_t* body = nullptr;  // NUL-terminated past len; the caller frees it
  size_t len = 0;
};

// A panic reset, so the next boot can report it.
void awakeTimeLimitReached(void*) { esp_system_abort("Awake time limit reached"); }

// (port of upstream awake_time_limit_start)
void startAwakeTimeLimit() {
  esp_timer_create_args_t args = {};
  args.callback = awakeTimeLimitReached;
  args.name = "awake_limit";
  esp_timer_handle_t timer;
  if (esp_timer_create(&args, &timer) == ESP_OK) {
    esp_timer_start_once(timer, (uint64_t)AWAKE_TIME_LIMIT_MS * 1000);
  } else {
    Serial.println("Awake time limit timer not created");
  }
}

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

// Auto-reconnect is off, so a connection that drops between requests stays down until this
// brings it back. (port of upstream ensureWifiConnected, #732)
void ensureWifiConnected() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.println("WiFi dropped; reconnecting");
  resetWifiEvents();
  WiFi.reconnect();
  if (!waitForWifi(WIFI_RECONNECT_TIMEOUT_MS)) connectFullScan();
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

// A request that failed after its fast retries. From the 12th failed wake in a row the error
// shows on every one. (port of upstream applyRetryPolicy)
void requestFailedSleep(const char* title, const char* detail) {
  if (showErrorsNow) {
    // Leaves the count alone and keeps whichever interval was already due.
    showError(title, detail);
    goToDeepSleep(apiRetryCount > 0 ? SLOW_RETRY_SEC : lastRefreshRate);
  }
  if (apiRetryCount >= MAX_QUIET_SLOW_RETRIES - 1) showError(title, detail);
  apiRetryCount++;
  goToDeepSleep(SLOW_RETRY_SEC);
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

// The 12th failed connect in a row shows the error, waits 15 minutes and starts another quiet
// hour. (port of upstream wifiErrorDeepSleep)
void wifiErrorSleep() {
  // The cached AP just proved unreachable; drop the hint so the next wake goes straight
  // to a full scan instead of repeating the same doomed probe.
  cachedChannel = 0;
  bool limit = wifiRetryCount >= MAX_QUIET_SLOW_RETRIES - 1;
  if (showErrorsNow || limit) showError("Wi-Fi connection failed", "Will retry automatically");
  if (limit) {
    wifiRetryCount = 0;
    goToDeepSleep(WIFI_LONG_RETRY_SEC);
  }
  wifiRetryCount++;
  goToDeepSleep(SLOW_RETRY_SEC);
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

uint32_t readLe32(const uint8_t* p) {
  return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint32_t readBe32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3];
}

// The signature and IHDR chunk. A good header with corrupt data still reaches the decoder.
// (port of upstream parsePNGHeader, #552)
bool pngHeaderValid(const uint8_t* buf, size_t len) {
  static const uint8_t signature[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
  if (len < 33 || memcmp(buf, signature, 8) != 0 || memcmp(buf + 12, "IHDR", 4) != 0) {
    return false;  // 8 signature + 25 IHDR
  }
  uint32_t width = readBe32(buf + 16);
  uint32_t height = readBe32(buf + 20);
  if (width == 0 || height == 0) return false;
  Serial.printf("PNG %lux%lu, %u-bit\n", (unsigned long)width, (unsigned long)height, buf[24]);
  return true;
}

// Upstream's parseBMPHeader accepts only the OG's 800x480 1-bit layout. M5GFX draws any BMP,
// so this checks only that the header is whole. A negative height is a top-down BMP.
bool bmpHeaderValid(const uint8_t* buf, size_t len) {
  if (len < 54 || buf[0] != 'B' || buf[1] != 'M') return false;
  uint32_t dataOffset = readLe32(buf + 10);
  int32_t width = (int32_t)readLe32(buf + 18);
  int32_t height = (int32_t)readLe32(buf + 22);
  return dataOffset >= 54 && dataOffset < len && width > 0 && height != 0;
}

// BMP covers the 1bpp bottom-up rows TRMNL serves; M5GFX handles the row order itself.
// The header is checked before the panel is touched, so a body that isn't an image (an
// error page, a truncated transfer) leaves the current screen up.
bool showImageBuffer(uint8_t* buf, size_t len) {
  bool isPng = pngHeaderValid(buf, len);
  bool isBmp = !isPng && bmpHeaderValid(buf, len);
  if (!isPng && !isBmp) {
    Serial.println("Not a PNG or BMP; keeping the current screen");
    return false;
  }

  M5.Display.setEpdMode(epd_mode_t::epd_quality);  // 16-level grayscale, best fidelity
  M5.Display.fillScreen(TFT_WHITE);

  // With a middle_center datum, LGFX centers the image within the fit box whose origin is
  // (x,y) and whose size is maxWidth/maxHeight; passing (0,0) with maxWidth/maxHeight = 0
  // makes the fit box the full screen. NOT (cx,cy): that would start the fit box at screen
  // center and push the image off the lower-right. Pass scale_y = 1.0f explicitly (0.0f
  // would mean "inherit scale_x").
  bool ok = isPng ? M5.Display.drawPng(buf, len, 0, 0, 0, 0, 0, 0, 1.0f, 1.0f,
                                       m5gfx::datum_t::middle_center)
                 : M5.Display.drawBmp(buf, len, 0, 0, 0, 0, 0, 0, 1.0f, 1.0f,
                                       m5gfx::datum_t::middle_center);

  if (ok) {
    M5.Display.display();
    Serial.println("Image displayed.");
  } else {
    Serial.println("Image decode failed");
  }
  return ok;
}

FetchResult readBody(HTTPClient& http, unsigned long timeoutMs, HttpResponse& resp) {
  int len = http.getSize();
  if (len == 0) return FETCH_EMPTY;
  if (len > MAX_IMAGE_SIZE) {
    Serial.printf("Body too big: %d bytes\n", len);
    return FETCH_TOO_BIG;
  }

  // getSize() returns -1 for chunked transfer-encoding or a missing Content-Length; allocate
  // the ceiling in PSRAM then.
  bool lengthKnown = (len > 0);
  size_t capacity = lengthKnown ? (size_t)len : MAX_IMAGE_SIZE;

  uint8_t* buffer = allocImageBuffer(capacity + 1);  // + a NUL, so a JSON body is also a C string
  if (!buffer) {
    Serial.println("Body buffer alloc failed");
    return FETCH_NO_MEMORY;
  }

  size_t read = 0;
  unsigned long start = millis();
  if (lengthKnown) {
    WiFiClient* stream = http.getStreamPtr();
    if (!stream) {  // closed right after the headers
      free(buffer);
      return FETCH_CUT_SHORT;
    }
    unsigned long lastData = start;
    while (read < capacity && (http.connected() || stream->available())) {
      size_t avail = stream->available();
      if (avail) {
        read += stream->readBytes(buffer + read, min(avail, capacity - read));
        lastData = millis();
      } else if (millis() - lastData > IMAGE_STREAM_INACTIVITY_MS) {
        Serial.println("Stream stalled");
        break;
      } else if (millis() - start > timeoutMs) {
        Serial.println("Download exceeded its time budget");
        break;
      } else {
        delay(1);
      }
    }
  } else {
    // The raw stream would keep chunk-size lines in the body. writeToStream() decodes them
    // and fails when a chunked body is cut off. A body with neither a length nor chunking
    // just ends at the close, so a cut one surfaces later as a parse or decode failure.
    // (port of upstream #570, #675)
    Serial.println("No Content-Length; using writeToStream()");
    BodyBufferStream sink(buffer, capacity, timeoutMs);
    int written = http.writeToStream(&sink);
    if (written < 0) {
      Serial.printf("Body read failed: %s\n",
                    sink.overflowed() ? "over MAX_IMAGE_SIZE"
                    : sink.timedOut() ? "over its time budget"
                                      : http.errorToString(written).c_str());
      free(buffer);
      return sink.overflowed() ? FETCH_TOO_BIG : FETCH_CUT_SHORT;
    }
    read = sink.size();
  }

  if (lengthKnown && read != (size_t)len) {
    Serial.printf("Body incomplete: got %u/%d\n", (unsigned)read, len);
    free(buffer);
    return FETCH_CUT_SHORT;
  }
  if (read == 0) {
    free(buffer);
    return FETCH_EMPTY;
  }
  buffer[read] = '\0';
  resp.body = buffer;
  resp.len = read;
  Serial.printf("Received %u bytes in %lu ms\n", (unsigned)read, millis() - start);
  return FETCH_OK;
}

// timeoutMs is both the read timeout and the body's total budget.
FetchResult httpGetOnce(const String& url, void (*addHeaders)(HTTPClient&), bool accept429,
                        uint16_t timeoutMs, HttpResponse& resp) {
  WiFiClientSecure client;
  client.setInsecure();  // no on-device CA bundle / NTP; skip cert verification

  HTTPClient http;
  resp.code = 0;
  if (!http.begin(client, url)) {
    Serial.printf("Bad URL: %s\n", url.c_str());
    return FETCH_HTTP_ERROR;
  }
  http.setTimeout(timeoutMs);
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.addHeader("Accept-Encoding", "identity");  // plain bytes for both JSON and image bodies
  if (addHeaders) addHeaders(http);

  resp.code = http.GET();
  bool accepted = (resp.code >= 200 && resp.code < 300) || (accept429 && resp.code == 429);
  if (!accepted) {
    Serial.printf("GET failed, code %d\n", resp.code);
    http.end();
    return FETCH_HTTP_ERROR;
  }
  FetchResult result = readBody(http, timeoutMs, resp);
  http.end();
  return result;
}

// Retrying the same request only helps when the failure is usually transient: no response at
// all, 408 (the server gave up waiting), 5xx, or a body cut short even after a 200.
// (port of upstream shouldFastRetry, #764)
bool shouldFastRetry(int code, FetchResult result) {
  if (result == FETCH_CUT_SHORT) return true;
  return code <= 0 || code == 408 || (code >= 500 && code < 600);
}

// A GET that retries transient failures within this wake. On FETCH_OK the caller frees
// resp.body. (port of upstream HttpRetryRequest::execute)
FetchResult httpGet(const String& url, void (*addHeaders)(HTTPClient&), bool accept429,
                    uint16_t timeoutMs, HttpResponse& resp) {
  FetchResult result = FETCH_HTTP_ERROR;
  for (int attempt = 1; attempt <= HTTP_FAST_RETRY_ATTEMPTS; attempt++) {
    ensureWifiConnected();
    result = httpGetOnce(url, addHeaders, accept429, timeoutMs, resp);
    if (result == FETCH_OK || !shouldFastRetry(resp.code, result)) return result;
    Serial.printf("GET attempt %d/%d failed\n", attempt, HTTP_FAST_RETRY_ATTEMPTS);
    if (attempt < HTTP_FAST_RETRY_ATTEMPTS) delay(HTTP_FAST_RETRY_DELAY_MS);
  }
  return result;
}

#define RESET_REASON_CASE(reason) \
  case reason:                    \
    return #reason;

// Only the reasons every supported ESP-IDF version defines; a newer one is sent as its number.
// (port of upstream resetReasonName, #719)
String resetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    RESET_REASON_CASE(ESP_RST_UNKNOWN)
    RESET_REASON_CASE(ESP_RST_POWERON)
    RESET_REASON_CASE(ESP_RST_EXT)
    RESET_REASON_CASE(ESP_RST_SW)
    RESET_REASON_CASE(ESP_RST_PANIC)
    RESET_REASON_CASE(ESP_RST_INT_WDT)
    RESET_REASON_CASE(ESP_RST_TASK_WDT)
    RESET_REASON_CASE(ESP_RST_WDT)
    RESET_REASON_CASE(ESP_RST_DEEPSLEEP)
    RESET_REASON_CASE(ESP_RST_BROWNOUT)
    RESET_REASON_CASE(ESP_RST_SDIO)
    default:
      return String((int)reason);
  }
}

void addDisplayHeaders(HTTPClient& http) {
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
  http.addHeader("Reset-Reason", resetReasonName(esp_reset_reason()));
  http.addHeader("WiFi-Band", "2.4");  // 2.4GHz-only radio; server appends " GHz"
}

// Auth is only needed when the image is hosted on the API server itself; CDN-hosted
// images need none. Matches upstream buildImageHeaders().
void addImageAuthHeaders(HTTPClient& http) {
  http.addHeader("ID", WiFi.macAddress());
  http.addHeader("Access-Token", TRMNL_API_KEY);
}

void setup() {
  bootMillis = millis();
  Serial.begin(115200);
  startAwakeTimeLimit();

  auto cfg = M5.config();
  // The GPIO2 main-power hold is asserted automatically by M5.begin() via M5Unified's
  // POWER_HOLD pin table; output_power here just enables the external 5V (Grove) bus.
  cfg.output_power = true;
  cfg.internal_rtc = true;
  M5.begin(cfg);
  // Held from boot, not just through sleep: a panic restart from the awake limit would
  // otherwise drop main power on battery. M5.begin() has already driven it high.
  gpio_hold_en((gpio_num_t)M5PAPER_MAIN_PWR_PIN);

  M5.Display.setRotation(DISPLAY_ROTATION);
  M5.Display.setEpdMode(epd_mode_t::epd_quality);
  // The IT8951 panel otherwise refreshes after every draw call. With this off only display()
  // refreshes it, so an image that fails to decode never reaches the screen.
  M5.Display.setAutoDisplay(false);

  setCpuFrequencyMhz(80);
  btStop();

  pinMode(M5PAPER_WAKE_BUTTON, INPUT);  // GPIO38 is input-only (external pull-up on board)

  // Read the battery BEFORE the radio is energized so WiFi current doesn't depress the
  // ADC reading reported to the server.
  batteryVoltage = M5.Power.getBatteryVoltage() / 1000.0f;  // mV -> V
  Serial.printf("Battery: %d%%, %.2f V\n", M5.Power.getBatteryLevel(), batteryVoltage);

  updateSource = wakeupSource();
  showErrorsNow = (esp_sleep_get_wakeup_cause() != ESP_SLEEP_WAKEUP_TIMER);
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
  // 429 is accepted because its body still carries a refresh_rate we should honor.
  HttpResponse api;
  FetchResult apiResult = httpGet(String(API_BASE_URL) + "/api/display", addDisplayHeaders,
                                  true, HTTP_TIMEOUT_MS, api);

  if (api.code == 404) {  // MAC / API key not registered
    Serial.println("404: device not registered");
    showError("Device not registered", "Check API key / pairing");
    goToDeepSleep(900);
  }

  if (apiResult != FETCH_OK) {
    Serial.printf("TRMNL GET failed, code %d\n", api.code);
    requestFailedSleep("Server unreachable", "Will retry automatically");
  }

  // A const char* input makes ArduinoJson copy every string, so the body can go right away.
  JsonDocument doc;
  auto err = deserializeJson(doc, (const char*)api.body, api.len);
  free(api.body);
  if (err) {
    Serial.printf("JSON parse error: %s\n", err.c_str());
    requestFailedSleep("Bad server response", "Could not parse data");
  }

  int respRefresh = doc["refresh_rate"] | 0;

  unsigned int status = doc["status"] | 0;
  if (status != 0) {
    // The server responded, so the API path itself is healthy: clear the failure count.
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

  // Reached only when status == 0: every branch above sleeps and never returns. The failure
  // count resets only once the image is handled, so a failing download still counts.
  notReadyStreak = 0;  // real content, so the not-ready ladder starts over next time

  const char* imageUrl = doc["image_url"];
  if (!imageUrl || strlen(imageUrl) == 0) {
    Serial.println("No image_url in response");
    requestFailedSleep("No image from server", "Will retry");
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
    apiRetryCount = 0;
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
  String url(imageUrl);
  HttpResponse image;
  FetchResult imageResult = httpGet(url, url.startsWith(API_BASE_URL) ? addImageAuthHeaders : nullptr,
                                    false, imageTimeout, image);
  if (imageResult == FETCH_HTTP_ERROR) {
    // The API answered and only the image host failed, so this isn't a failed request: show
    // it now and wait for the next scheduled refresh. (port of upstream #635)
    showError("Image failed to load", "Will retry");
    apiRetryCount = 0;
    goToDeepSleep(refreshSec);
  }
  bool shown = (imageResult == FETCH_OK) && showImageBuffer(image.body, image.len);
  free(image.body);
  if (!shown) requestFailedSleep("Image failed to load", "Will retry");

  apiRetryCount = 0;

  usedCachedImage = false;
  strncpy(lastImageKey, cacheKey, sizeof(lastImageKey) - 1);
  lastImageKey[sizeof(lastImageKey) - 1] = '\0';

  goToDeepSleep(refreshSec);
}

void loop() {
  // never reached; ESP32 restarts on wake from deep sleep
}
