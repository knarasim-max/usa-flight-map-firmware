#include <Arduino.h>
#include <FastLED.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <time.h>
#include <math.h>
#include <vector>
#include <WiFiManager.h>
#include <DNSServer.h> // for WiFiManager's captive portal
#include <ESPmDNS.h>
#include <esp_sntp.h>
#include <esp_system.h> // esp_reset_reason()
#include <ImprovWiFiLibrary.h>

#include "buttons.h"
#include "manualBrightness.h"
#include "map_grid.h"      // lat/lon -> LED projection, chain layout, query areas
#include "flight_colors.h" // altitude -> colour
#include "flight_feed.h"   // ADS-B aggregator fetch + JSON parsing (adsb.fi)
#include "opensky_feed.h"  // second source: OpenSky Network (optional)
#include "ota_update.h"    // over-the-air firmware updates from GitHub

// --- HARDWARE DEFS ---
// XL-1615RGBC-WS2812B(-S): WS2812B protocol, GRB order.
#define LED_TYPE WS2812B
#define COLOR_ORDER GRB
#define MAX_AIRCRAFT_PER_LED 8 // overlapping aircraft on one LED take turns (0.5 s each)
#ifndef MAX_AIRCRAFT
#define MAX_AIRCRAFT 3000
#endif
#ifndef TIME_ZONE
#define TIME_ZONE "PST8PDT,M3.2.0,M11.1.0"
#endif

// One flat array for the whole 32 x 32 grid, in PCB wiring order
// (row-major, top row first). Each chain drives a slice of it - see map_grid.h.
CRGB leds[GRID_PIXELS];

// --- Aircraft tracking model ---------------------------------------------
// Unlike the NYC map (one LED per station, lit when a train reports that
// stop), aircraft are tracked by their ICAO address with their last known
// position, speed and track. Each frame, every aircraft is moved forward
// along its track by dead reckoning and drawn on whichever LED it is over,
// so planes keep gliding across the map between data refreshes.
//
// North America has several thousand aircraft airborne at busy times (the
// India map rarely had more than a few hundred), so each record is packed
// into 20 bytes: 3,000 of them take 60 KB. Position is stored in 1/180 deg
// steps (about 600 m - far finer than one LED), altitude in hundreds of feet.
struct Aircraft
{
    uint32_t icao = 0;           // 0 = free slot
    uint32_t posMs = 0;          // when (millis) the position was valid
    int16_t lat180 = 0;          // latitude x 180
    int16_t lon180 = 0;          // longitude x 180
    uint16_t lastSeenS = 0;      // millis()/1000 when last reported (wraps every 18 h)
    int16_t altHft = 0;          // altitude in hundreds of feet, or ALT_HFT_GROUND
    uint16_t gsKt = 0;           // ground speed (knots)
    int16_t trackDeg = -1;       // true track (whole degrees), -1 if unknown

    bool active() const { return icao != 0; }
    float lat() const { return lat180 / 180.0f; }
    float lon() const { return lon180 / 180.0f; }
};
// (Its size is printed at startup: "Aircraft table: ... x 20 bytes".)
static const int16_t ALT_HFT_GROUND = INT16_MIN;

// --- Data clock ----------------------------------------------------------
// Aircraft ages are measured on a clock that only runs while flight data is
// arriving. During an outage (adsb.fi down, Wi-Fi drop, rate limiting) it
// stops, so nothing expires and the map freezes instead of going blank; when
// data returns, the clock carries on from where it stopped.
static volatile unsigned long lastFetchOkMs = 0;  // last successful fetch (either source)
static const uint32_t DATA_FRESH_MS = 90000;       // data counts as flowing for 90 s after a success
static volatile uint32_t dataClockMs = 0;
static inline bool dataFlowing() { return (uint32_t)(millis() - lastFetchOkMs) < DATA_FRESH_MS; }

// Called from loop() every frame.
static void advanceDataClock()
{
    static uint32_t lastMs = millis();
    uint32_t now = millis();
    if (dataFlowing())
        dataClockMs += now - lastMs;
    lastMs = now;
}

static inline uint16_t nowS16() { return (uint16_t)(dataClockMs / 1000UL); }
static inline uint16_t ageS(const Aircraft &a) { return (uint16_t)(nowS16() - a.lastSeenS); }

// Drop an aircraft if no fetch has reported it for this long (data-clock
// time). A full sweep of the 101 adsb.fi areas takes roughly 4-5 min
// (OpenSky refreshes the main map every 2 min in between), so this allows
// for one missed sweep.
static const uint16_t AIRCRAFT_STALE_S = 540;

// Never dead-reckon further than this past the last real position (real
// time), so during an outage aircraft stop after 4 min rather than drifting.
static const float MAX_EXTRAPOLATE_S = 240.0f;

Aircraft fleet[MAX_AIRCRAFT];
SemaphoreHandle_t fleetMutex;

Preferences preferences;
BrightnessManager brightness;
ButtonManager buttons;

// --- Brightness Logic ---
bool isManualMode = false;

// Create the Improv instance using the Serial port
ImprovWiFi improvSerial(&Serial);

const char *ntpServers[] = {"us.pool.ntp.org", "time.google.com", "pool.ntp.org"};
// Local time for the brightness schedule (POSIX TZ string, set in
// platformio.ini; default US Pacific with daylight saving).
const char *time_zone = TIME_ZONE;

enum statusLedCommand
{
    LED_OFF = 0,
    LED_ON_GREEN = 1,
    LED_ON_RED = 2,
    LED_BLINK_GREEN_SLOW = 3, // 1Hz
    LED_BLINK_GREEN_FAST = 4, // 5Hz
    LED_BLINK_RED_SLOW = 5,   // 1Hz
    LED_BLINK_RED_FAST = 6    // 5Hz
};

void setStatusLedState(uint8_t pin1, statusLedCommand cmd1, uint8_t pin2, statusLedCommand cmd2);
void setStatusLedState(uint8_t pin, statusLedCommand command);

typedef struct
{
    uint8_t pin;
    statusLedCommand command;
    bool currentState;
    unsigned long lastToggle;
} statusLed;

TaskHandle_t statusLedTaskHandle;
TaskHandle_t flightPollTaskHandle;

const char *getLocalTime(time_t epoch)
{
    struct tm timeinfo;
    static char buffer[64];
    struct timeval tv;

    if (!localtime_r(&epoch, &timeinfo))
        return "No time available";
    gettimeofday(&tv, nullptr);
    int ms = tv.tv_usec / 1000;
    if (strftime(buffer, sizeof(buffer), "%H:%M:%S", &timeinfo))
    {
        snprintf(buffer + strlen(buffer), sizeof(buffer) - strlen(buffer), ".%03d", ms);
        return buffer;
    }
    return "Format error";
}

void timeavailable(struct timeval *t)
{
    Serial.println("NTP Synced");
}

void setCharlieplexedLED(uint8_t pin, statusLedCommand state)
{
    switch (state)
    {
    case LED_ON_GREEN:
        pinMode(pin, OUTPUT);
        digitalWrite(pin, HIGH);
        break;

    case LED_ON_RED:
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
        break;

    case LED_OFF:
    default:
        // Set as input (High Resistance) to disable output driver
        pinMode(pin, INPUT);
        break;
    }
}

void statusLedManagerTask(void *pvParameters)
{
    statusLed sleds[] = {{WIFI_LED_PIN, LED_OFF, false, 0}, {SERVER_LED_PIN, LED_OFF, false, 0}};
    const int numLeds = sizeof(sleds) / sizeof(sleds[0]);

    while (1)
    {
        uint32_t notification;
        if (xTaskNotifyWait(0, ULONG_MAX, &notification, 0) == pdTRUE)
        {
            // Process up to two commands
            for (int cmdIdx = 0; cmdIdx < 2; cmdIdx++)
            {
                uint8_t pin = (notification >> (24 - (cmdIdx * 16))) & 0xFF;
                statusLedCommand cmd = statusLedCommand((notification >> (16 - (cmdIdx * 16))) & 0xFF);

                // Skip invalid pins (0 means no command)
                if (pin == 0)
                    continue;

                for (int i = 0; i < numLeds; i++)
                {
                    if (sleds[i].pin == pin)
                    {
                        sleds[i].command = cmd;
                        if (cmd == LED_ON_GREEN || cmd == LED_ON_RED || cmd == LED_OFF)
                            setCharlieplexedLED(pin, cmd);
                        break;
                    }
                }
            }
        }

        // Handle blinking
        unsigned long now = millis();
        for (int i = 0; i < numLeds; i++)
        {
            if (sleds[i].command >= LED_BLINK_GREEN_SLOW)
            {
                const bool isGreen = (sleds[i].command == LED_BLINK_GREEN_SLOW || sleds[i].command == LED_BLINK_GREEN_FAST);
                const bool isRed = (sleds[i].command == LED_BLINK_RED_SLOW || sleds[i].command == LED_BLINK_RED_FAST);
                const bool isSlow = (sleds[i].command == LED_BLINK_GREEN_SLOW || sleds[i].command == LED_BLINK_RED_SLOW);

                if (isGreen || isRed)
                {
                    const unsigned long interval = isSlow ? 500 : 100;
                    const statusLedCommand color = isGreen ? LED_ON_GREEN : LED_ON_RED;

                    if (now - sleds[i].lastToggle >= interval)
                    {
                        sleds[i].currentState = !sleds[i].currentState;
                        setCharlieplexedLED(sleds[i].pin, sleds[i].currentState ? color : LED_OFF);
                        sleds[i].lastToggle = now;
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

void setStatusLedState(uint8_t pin1, statusLedCommand cmd1, uint8_t pin2, statusLedCommand cmd2)
{
    uint32_t notification = (pin1 << 24) | (cmd1 << 16) | (pin2 << 8) | cmd2;
    xTaskNotify(statusLedTaskHandle, notification, eSetValueWithOverwrite);
}

void setStatusLedState(uint8_t pin, statusLedCommand command)
{
    setStatusLedState(pin, command, 0, LED_OFF);
}

// Brightness schedule in local time (TIME_ZONE; brightness 0-255).
// US domestic traffic runs from early morning to late evening.
uint8_t getScheduledBrightness()
{
    struct tm timeinfo;
    if (!getLocalTime(&timeinfo, 0))
        return 100; // Default if time not synced

    int minutes = timeinfo.tm_hour * 60 + timeinfo.tm_min;

    if (minutes < 6 * 60)
        return 60;  // Night: Medium
    if (minutes < 11 * 60 + 30)
        return 60;  // Morning: Medium
    if (minutes < 12 * 60)
        return 90;  // Late morning: Bright
    if (minutes < 17 * 60)
        return 120; // Day: Very Bright
    if (minutes < 19 * 60)
        return 90;  // Dusk: Bright
    return 60;      // Evening: Medium
}

void onBrightnessDown()
{
    isManualMode = true;
    brightness.decrease();
    Serial.println("Manual Brightness Mode: DECREASE");
}

void onBrightnessUp()
{
    isManualMode = true;
    brightness.increase();
    Serial.println("Manual Brightness Mode: INCREASE");
}

void onPower()
{
    isManualMode = false; // Reset to automatic
    Serial.println("Automatic Brightness Mode Restored");
}

// Holding the power button for 3 s opens the setup page (Wi-Fi network
// "USAFlightMap-Setup") on the next start, to change the Wi-Fi network or the
// OpenSky login. The restart waits until the button is released: the power
// button is GPIO9, the ESP32-C3's BOOT pin, and restarting while it is held
// down would put the chip into USB download mode instead.
static volatile bool setupPortalRequested = false;

void onPowerLongPress()
{
    setupPortalRequested = true;
    Serial.println("Setup page requested - release the button to restart into setup");
    setStatusLedState(WIFI_LED_PIN, LED_BLINK_RED_FAST);
}

// Called from loop().
static void handleSetupPortalRequest()
{
    if (!setupPortalRequested || digitalRead(POWER_BUTTON) == LOW)
        return;
    preferences.begin("setup");
    preferences.putBool("portal", true);
    preferences.end();
    delay(200);
    ESP.restart();
}

// --- OpenSky login, stored on the board (Preferences "opensky") ---
static void loadOpenSkyLogin()
{
    preferences.begin("opensky", true);
    openSkyClientId = preferences.getString("id", "");
    openSkyClientSecret = preferences.getString("secret", "");
    preferences.end();
}

static void saveOpenSkyLogin(const char *id, const char *secret)
{
    preferences.begin("opensky");
    preferences.putString("id", id);
    preferences.putString("secret", secret);
    preferences.end();
    openSkyClientId = id;
    openSkyClientSecret = secret;
    Serial.printf("OpenSky login saved (%s)\n", strlen(id) ? id : "none - OpenSky off");
}

// --- Self-healing ----------------------------------------------------------
// The board must keep running for days without anyone power-cycling it, so
// every way it could get stuck has a way out:
//   * FastLED.show() can wait forever if an RMT interrupt is lost (a known
//     FastLED issue). FASTLED_RMT_MAX_TICKS_FOR_GTX_SEM in platformio.ini
//     makes it give up after 2 s instead, and the loop watchdog reboots the
//     board if loop() ever stalls for 5 s anyway.
//   * Wi-Fi drops: reconnect after 1 min, restart after 10 min.
//   * No flight data from either source for 4 min: reconnect Wi-Fi; for
//     10 min: restart.
//   * Heap too fragmented for an HTTPS connection: restart before fetching.
// The reason for a self-restart is kept in RTC memory and printed after the
// reboot, so the serial log shows what happened.

static const unsigned long WIFI_RECONNECT_MS   = 60UL * 1000;
static const unsigned long WIFI_RESTART_MS     = 10UL * 60 * 1000;
static const unsigned long NO_DATA_RECONNECT_MS = 4UL * 60 * 1000;
static const unsigned long NO_DATA_RESTART_MS  = 10UL * 60 * 1000;
static const uint32_t MIN_FREE_HEAP   = 50 * 1024;  // below this, TLS may fail
static const uint32_t MIN_LARGEST_BLOCK = 24 * 1024;  // TLS needs ~17 KB in one piece

static const uint32_t RESTART_MAGIC = 0x1F11A7ED;
RTC_NOINIT_ATTR static uint32_t rtcRestartMagic;
RTC_NOINIT_ATTR static char rtcRestartWhy[64];

// Consecutive brownout resets (kept across resets, cleared by a power-on).
// Each brownout halves the LED power budget for the rest of the session, so a
// supply that cannot deliver LED_MAX_MILLIAMPS settles at a level it can
// instead of resetting over and over.
static const uint32_t BROWNOUT_MAGIC = 0xB0A7D0E5;
RTC_NOINIT_ATTR static uint32_t rtcBrownoutMagic;
RTC_NOINIT_ATTR static uint32_t rtcBrownoutCount;
static uint32_t ledBudgetMa = LED_MAX_MILLIAMPS;

[[noreturn]] void restartBecause(const char *why)
{
    strncpy(rtcRestartWhy, why, sizeof(rtcRestartWhy) - 1);
    rtcRestartWhy[sizeof(rtcRestartWhy) - 1] = '\0';
    rtcRestartMagic = RESTART_MAGIC;
    Serial.printf("*** Restarting: %s\n", why);
    delay(200); // let the message out (no Serial.flush - it can block with no USB host)
    ESP.restart();
    while (true) {}
}

// Called by the poll task before every HTTPS request.
static void checkHeapBeforeFetch()
{
    uint32_t freeHeap = ESP.getFreeHeap(), largest = ESP.getMaxAllocHeap();
    if (freeHeap < MIN_FREE_HEAP || largest < MIN_LARGEST_BLOCK)
    {
        char why[64];
        snprintf(why, sizeof(why), "low memory (free %u, largest block %u)", (unsigned)freeHeap, (unsigned)largest);
        restartBecause(why);
    }
}

// Called from loop() every few seconds.
static void healthCheck()
{
    static unsigned long wifiDownSince = 0, lastReconnectMs = 0;
    unsigned long now = millis();

    if (WiFi.status() != WL_CONNECTED)
    {
        if (wifiDownSince == 0)
            wifiDownSince = now;
        if (now - wifiDownSince > WIFI_RESTART_MS)
            restartBecause("Wi-Fi down for 10 min");
        if (now - wifiDownSince > WIFI_RECONNECT_MS && now - lastReconnectMs > WIFI_RECONNECT_MS)
        {
            Serial.println("Wi-Fi down for over a minute - reconnecting");
            WiFi.reconnect();
            lastReconnectMs = now;
        }
        return;
    }
    wifiDownSince = 0;

    unsigned long sinceData = now - lastFetchOkMs;
    if (sinceData > NO_DATA_RESTART_MS)
        restartBecause("no flight data for 10 min");
    if (sinceData > NO_DATA_RECONNECT_MS && now - lastReconnectMs > NO_DATA_RECONNECT_MS)
    {
        Serial.println("No flight data for 4 min - reconnecting Wi-Fi");
        WiFi.reconnect();
        lastReconnectMs = now;
    }
}

// --- Aircraft model ------------------------------------------------------

// Adds or refreshes one aircraft (thread-safe). Overlapping query circles
// report the same aircraft more than once; it is matched by ICAO address so
// it is only ever stored once. If the table is full, the aircraft heard from
// least recently is replaced.
void upsertAircraft(const AircraftReport &r)
{
#if !SHOW_GROUND_AIRCRAFT
    if (r.altFt == ALT_GROUND)
        return;
#endif
    // The query circles reach well past the map; don't spend table space on
    // aircraft that would not light any LED.
    int row, col;
    if (!latLonToCell(r.lat, r.lon, row, col))
        return;

    uint32_t now = millis();
    uint32_t posMs = now - (uint32_t)(constrain(r.seenPosS, 0.0f, 300.0f) * 1000.0f);
    float lon = r.lon >= 180.0f ? r.lon - 360.0f : r.lon;

    xSemaphoreTake(fleetMutex, portMAX_DELAY);
    int match = -1, freeSlot = -1, oldest = -1;
    for (int i = 0; i < MAX_AIRCRAFT; i++)
    {
        if (fleet[i].icao == r.icao)
        {
            match = i;
            break;
        }
        if (!fleet[i].active())
        {
            if (freeSlot < 0)
                freeSlot = i;
        }
        else if (oldest < 0 || ageS(fleet[i]) > ageS(fleet[oldest]))
            oldest = i;
    }
    int t = match >= 0 ? match : (freeSlot >= 0 ? freeSlot : oldest);
    Aircraft &a = fleet[t];

    // When two sources or circles overlap, keep whichever report has the newer position.
    if (match < 0 || (int32_t)(posMs - a.posMs) >= 0)
    {
        a.icao = r.icao;
        a.lat180 = (int16_t)lroundf(r.lat * 180.0f);
        a.lon180 = (int16_t)lroundf(lon * 180.0f);
        a.altHft = (r.altFt == ALT_GROUND) ? ALT_HFT_GROUND
                                           : (int16_t)constrain((r.altFt + 50) / 100, -20L, 1500L);
        a.gsKt = (uint16_t)constrain(lroundf(r.gsKt), 0L, 2000L);
        a.trackDeg = r.trackDeg < 0.0f ? -1 : (int16_t)lroundf(r.trackDeg) % 360;
        a.posMs = posMs;
    }
    a.lastSeenS = nowS16();
    xSemaphoreGive(fleetMutex);
}

// Removes aircraft that have not been reported for AIRCRAFT_STALE_S.
int expireStaleAircraft()
{
    int active = 0;
    xSemaphoreTake(fleetMutex, portMAX_DELAY);
    for (int i = 0; i < MAX_AIRCRAFT; i++)
    {
        if (!fleet[i].active())
            continue;
        if (ageS(fleet[i]) > AIRCRAFT_STALE_S)
            fleet[i].icao = 0;
        else
            active++;
    }
    xSemaphoreGive(fleetMutex);
    return active;
}

static inline int32_t altFtOf(const Aircraft &a)
{
    return a.altHft == ALT_HFT_GROUND ? ALT_GROUND : (int32_t)a.altHft * 100;
}

// Moves a position forward along its track at its ground speed (flat-earth
// approximation - fine over the < 20 km an aircraft covers in two minutes).
static void deadReckon(const Aircraft &a, unsigned long now, float &lat, float &lon)
{
    lat = a.lat();
    lon = a.lon();
    if (a.altHft == ALT_HFT_GROUND || a.gsKt < 30 || a.trackDeg < 0)
        return;
    float dt = (int32_t)((uint32_t)now - a.posMs) / 1000.0f;
    dt = constrain(dt, 0.0f, MAX_EXTRAPOLATE_S);
    float distNm = a.gsKt * dt / 3600.0f;
    float trk = radians((float)a.trackDeg);
    lat += distNm * cosf(trk) / 60.0f;
    lon += distNm * sinf(trk) / (60.0f * cosf(radians(lat)));
}

// Server status LED after a fetch: green = OK, red = this request failed,
// slow red blink = no data from either source for over a minute.
static void showFetchStatus(bool ok)
{
    if (ok)
        setStatusLedState(SERVER_LED_PIN, LED_ON_GREEN);
    else if ((uint32_t)(millis() - lastFetchOkMs) > 60000)
        setStatusLedState(SERVER_LED_PIN, LED_BLINK_RED_SLOW);
    else
        setStatusLedState(SERVER_LED_PIN, LED_ON_RED);
}

// OpenSky (second source): one request for the whole map every
// OPENSKY_INTERVAL_S, slotted in between the adsb.fi area requests.
static unsigned long nextOpenSkyMs = 0;

static void pollOpenSkyIfDue()
{
    if (!openSkyEnabled() || (long)(millis() - nextOpenSkyMs) < 0)
        return;
    checkHeapBeforeFetch();
    setStatusLedState(SERVER_LED_PIN, LED_BLINK_GREEN_FAST);
    FetchResult res = fetchOpenSky([](const AircraftReport &r) { upsertAircraft(r); });
    if (res.httpCode == HTTP_CODE_OK)
        lastFetchOkMs = millis();
    showFetchStatus(res.httpCode == HTTP_CODE_OK);

    // Pace by the credits left on the account. Several boards can share one
    // account, so as the daily allowance runs low every board stretches its
    // interval instead of using it up and then waiting hours for the reset.
    unsigned long waitS = OPENSKY_INTERVAL_S;
    if (res.httpCode == HTTP_CODE_OK && openSkyCreditsLeft >= 0)
    {
        if (openSkyCreditsLeft < 200)
            waitS = max(waitS, 3600UL);      // nearly out: once an hour
        else if (openSkyCreditsLeft < 600)
            waitS *= 6;
        else if (openSkyCreditsLeft < 1200)
            waitS *= 3;
        else if (openSkyCreditsLeft < 2000)
            waitS = waitS * 3 / 2;
        if (waitS != OPENSKY_INTERVAL_S)
            Serial.printf("OpenSky: %ld credits left - next request in %lu s\n", openSkyCreditsLeft, waitS);
    }
    if (res.httpCode == 429)
        waitS = max((unsigned long)OPENSKY_INTERVAL_S, openSkyRetryAfterS);  // daily credits used up
    else if (res.httpCode != HTTP_CODE_OK)
        waitS = 60;  // network/auth hiccup: try again in a minute
    nextOpenSkyMs = millis() + waitS * 1000UL;
}

// FreeRTOS task: sweeps the 101 adsb.fi query areas over and over, with an
// OpenSky request for the whole map every couple of minutes in between.
// Runs on its own task so a slow HTTPS fetch never stalls the LED animation.
//
// A failed area is retried once after 3 s (most failures are a dropped
// connection or a reply cut off part way). Areas that still fail are listed
// in the "Sweep done" line with their HTTP code (negative = connection error,
// 200 = reply cut off or not understood).
static FetchResult fetchAreaOnce(int i)
{
    checkHeapBeforeFetch();
    setStatusLedState(SERVER_LED_PIN, LED_BLINK_GREEN_FAST);
    return fetchArea(QUERY_AREAS[i].lat, QUERY_AREAS[i].lon, QUERY_AREAS[i].radiusNm,
                     [](const AircraftReport &r) { upsertAircraft(r); });
}

void flightPollTask(void *pvParameters)
{
    if (openSkyEnabled())
        Serial.printf("OpenSky enabled: whole map every %d s\n", OPENSKY_INTERVAL_S);
    else
        Serial.println("OpenSky disabled (no login - hold the power button 3 s and enter it on the setup page)");

    if (otaEnabled())
        Serial.printf("OTA updates: checking %s every %d h\n", OTA_VERSION_URL, OTA_CHECK_HOURS);
    else
        Serial.println("OTA updates off (set OTA_VERSION_URL in platformio.ini)");
    unsigned long nextOtaMs = millis() + 3UL * 60 * 1000;  // first check 3 min after start

    while (true)
    {
        // Firmware update check, between sweeps so no other download is running.
        if (otaEnabled() && (long)(millis() - nextOtaMs) >= 0 && WiFi.status() == WL_CONNECTED)
        {
            checkHeapBeforeFetch();
            setStatusLedState(SERVER_LED_PIN, LED_BLINK_GREEN_SLOW);
            OtaResult ota = otaCheckAndInstall();
            if (ota == OTA_INSTALLED)
                restartBecause("firmware updated over the air");
            // After a failed install try again in an hour, otherwise at the normal interval.
            nextOtaMs = millis() + (ota == OTA_FAILED ? 3600000UL : OTA_CHECK_HOURS * 3600000UL);
        }

        int okAreas = 0, reports = 0, retried = 0;
        char failed[160] = "";  // "index:code ..." of areas that failed twice
        unsigned long sweepStart = millis();

        for (int i = 0; i < NUM_QUERY_AREAS; i++)
        {
            if (WiFi.status() != WL_CONNECTED)
            {
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
            pollOpenSkyIfDue();

            FetchResult res = fetchAreaOnce(i);
            bool ok = res.httpCode == HTTP_CODE_OK && res.parseOk;
            if (!ok && res.httpCode != 429 && WiFi.status() == WL_CONNECTED)
            {
                retried++;
                vTaskDelay(pdMS_TO_TICKS(3000));
                res = fetchAreaOnce(i);
                ok = res.httpCode == HTTP_CODE_OK && res.parseOk;
            }
            if (res.httpCode == HTTP_CODE_OK)
                lastFetchOkMs = millis();  // even a cut-off reply proves the feed is up
            showFetchStatus(ok);
            if (ok)
            {
                okAreas++;
                reports += res.aircraft;
            }
            else if (strlen(failed) < sizeof(failed) - 12)
            {
                snprintf(failed + strlen(failed), sizeof(failed) - strlen(failed), " %d:%d", i, res.httpCode);
            }

            if (res.httpCode == 429)
            {
                // Rate limited: back off for a minute before carrying on.
                Serial.println("Flight API rate limit (429) - pausing 60 s");
                setStatusLedState(SERVER_LED_PIN, LED_BLINK_RED_SLOW);
                vTaskDelay(pdMS_TO_TICKS(60000));
            }
            vTaskDelay(pdMS_TO_TICKS(REQUEST_GAP_MS));
        }

        Serial.printf("Sweep done in %lu s: %d/%d areas OK (%d retried), %d reports, %d aircraft tracked, "
                      "heap free %u / largest block %u, up %lu min\n",
                      (millis() - sweepStart) / 1000, okAreas, NUM_QUERY_AREAS, retried, reports,
                      expireStaleAircraft(), (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap(),
                      millis() / 60000);
        if (failed[0])
            Serial.printf("  Areas still failing after a retry (index:HTTP code):%s\n", failed);
    }
}

// Renders the aircraft model onto the grid, cycling through overlapping
// aircraft on the same LED every 500 ms.
void updateLEDDisplay()
{
    static uint8_t cand[GRID_PIXELS][MAX_AIRCRAFT_PER_LED];  // altitude codes (8 KB)
    static uint8_t count[GRID_PIXELS];
    memset(count, 0, sizeof(count));

    unsigned long now = millis();
    xSemaphoreTake(fleetMutex, portMAX_DELAY);
    for (int i = 0; i < MAX_AIRCRAFT; i++)
    {
        const Aircraft &a = fleet[i];
        if (!a.active())
            continue;
        float lat, lon;
        deadReckon(a, now, lat, lon);
        int row, col;
        if (!latLonToCell(lat, lon, row, col))
            continue;
        uint16_t idx = cellToLed(row, col);
        if (count[idx] < MAX_AIRCRAFT_PER_LED)
            cand[idx][count[idx]++] = altitudeCode(altFtOf(a));
    }
    xSemaphoreGive(fleetMutex);

    uint8_t phase = (now / 500) & 0xFF;
    for (int i = 0; i < GRID_PIXELS; i++)
        leds[i] = count[i] ? altitudeCodeColor(cand[i][phase % count[i]]) : CRGB::Black;

    FastLED.show();
}

// Bring-up check: each chain lights in its own colour, then a dot runs along
// row 1 of each chain from west to east. Confirms all three data lines and the
// pixel order before any flight data arrives.
void ledSelfTest()
{
    // Run the test at a fixed, clearly visible brightness with full-strength
    // colours. (The first version used dim colours at the saved brightness:
    // after the gamma curve and green colour correction, green rounded down
    // to zero, so the Central rows looked dead when they were fine.)
    const uint8_t savedBrightness = FastLED.getBrightness();
    FastLED.setBrightness(48);
    // Every LED is lit at once here, so hold the test to at most 1 A.
    FastLED.setMaxPowerInVoltsAndMilliamps(5, min(ledBudgetMa, (uint32_t)1000));

    fill_solid(leds, LED_NORTH_PIXELS, CRGB::Red);
    fill_solid(leds + LED_NORTH_PIXELS, LED_CENTRAL_PIXELS, CRGB::Green);
    //fill_solid(leds + LED_NORTH_PIXELS, LED_CENTRAL_PIXELS, CRGB::White);
    fill_solid(leds + LED_NORTH_PIXELS + LED_CENTRAL_PIXELS, LED_SOUTH_PIXELS, CRGB::Blue);
    FastLED.show();
    delay(2000);

    const int firstRows[] = {0, LED_NORTH_ROWS, LED_NORTH_ROWS + LED_CENTRAL_ROWS};
    for (int c = 0; c < GRID_COLS; c++)
    {
        FastLED.clear();
        for (int r : firstRows)
            leds[cellToLed(r, c)] = CRGB::White;
        FastLED.show();
        delay(40);
    }
    FastLED.clear(true);
    FastLED.setBrightness(savedBrightness);
    FastLED.setMaxPowerInVoltsAndMilliamps(5, ledBudgetMa);
}

void improvSerialTask(void *pvParameters)
{
    while (true)
    {
        improvSerial.handleSerial();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void setup()
{
    Serial.begin(115200);
    // Don't let Serial.print() stall the firmware when no computer is reading
    // the USB port (it would wait 100 ms per write otherwise).
    Serial.setTxTimeoutMs(0);

    // After a self-restart or a crash, come straight back to the map: short
    // serial wait and no LED self-test.
    esp_reset_reason_t resetReason = esp_reset_reason();
    // A brownout is NOT treated as a cold boot: the LED self-test lights every
    // LED at the full power budget, which on a weak supply causes the next
    // brownout - an endless restart loop.
    const bool coldBoot = (resetReason == ESP_RST_POWERON || resetReason == ESP_RST_EXT ||
                           resetReason == ESP_RST_UNKNOWN);

    if (rtcBrownoutMagic != BROWNOUT_MAGIC || resetReason == ESP_RST_POWERON || resetReason == ESP_RST_EXT)
    {
        rtcBrownoutMagic = BROWNOUT_MAGIC;
        rtcBrownoutCount = 0;
    }
    if (resetReason == ESP_RST_BROWNOUT && rtcBrownoutCount < 3)
        rtcBrownoutCount++;
    ledBudgetMa = max((uint32_t)LED_MAX_MILLIAMPS >> rtcBrownoutCount, (uint32_t)300);
    delay(coldBoot ? 5000 : 500);

    Serial.println("--- USA Live Flight Map: PCB VALIDATION START ---");
    Serial.printf("Aircraft table: %d x %u bytes, %d query areas\n", MAX_AIRCRAFT, (unsigned)sizeof(Aircraft),
                  NUM_QUERY_AREAS);
    Serial.printf("Reset reason: %d%s\n", (int)resetReason,
                  resetReason == ESP_RST_TASK_WDT ? " (watchdog - loop() stalled)" :
                  resetReason == ESP_RST_PANIC ? " (crash)" :
                  resetReason == ESP_RST_BROWNOUT ? " (brownout - check the power supply)" : "");
    if (rtcBrownoutCount > 0)
        Serial.printf("*** %u brownout(s) since power-on: LED power budget cut to %u mA (of %u). "
                      "Use a stronger 5 V supply or lower LED_MAX_MILLIAMPS.\n",
                      (unsigned)rtcBrownoutCount, (unsigned)ledBudgetMa, (unsigned)LED_MAX_MILLIAMPS);
    if (rtcRestartMagic == RESTART_MAGIC)
    {
        Serial.printf("Previous self-restart: %s\n", rtcRestartWhy);
        rtcRestartMagic = 0;
    }

    fleetMutex = xSemaphoreCreateMutex();

    xTaskCreate(statusLedManagerTask, "Status LED Manager", 1024, NULL, 1, &statusLedTaskHandle);
    setStatusLedState(WIFI_LED_PIN, LED_BLINK_GREEN_FAST, SERVER_LED_PIN, LED_OFF);

    // --- Setup Addressable LEDs ---
#if defined(LVL_Shifter_EN)
    pinMode(LVL_Shifter_EN, OUTPUT);
    digitalWrite(LVL_Shifter_EN, HIGH); // Disable LVL Shifter
#endif
    pinMode(LED_5V_EN, OUTPUT);
    digitalWrite(LED_5V_EN, LOW); // Disable 5V Power

    // Three chains, each a slice of the one row-major leds[] array.
    FastLED.addLeds<LED_TYPE, LED_NORTH_PIN, COLOR_ORDER>(leds, 0, LED_NORTH_PIXELS)
        .setCorrection(TypicalLEDStrip);
    FastLED.addLeds<LED_TYPE, LED_CENTRAL_PIN, COLOR_ORDER>(leds, LED_NORTH_PIXELS, LED_CENTRAL_PIXELS)
        .setCorrection(TypicalLEDStrip);
    FastLED.addLeds<LED_TYPE, LED_SOUTH_PIN, COLOR_ORDER>(leds, LED_NORTH_PIXELS + LED_CENTRAL_PIXELS, LED_SOUTH_PIXELS)
        .setCorrection(TypicalLEDStrip);
    // 1,024 LEDs at full white would draw far more than USB-C can supply;
    // FastLED scales brightness down to stay inside this budget.
    FastLED.setMaxPowerInVoltsAndMilliamps(5, ledBudgetMa);
    FastLED.clear(true);

#if defined(LVL_Shifter_EN)
    digitalWrite(LVL_Shifter_EN, LOW); // Enable LVL Shifter
#endif
    digitalWrite(LED_5V_EN, HIGH); // Enable 5V Power
    Serial.println("LEDs Initialized");

    brightness.begin();
    if (coldBoot)
        ledSelfTest();

    // Setup Buttons
    buttons.add(BRIGHTNESS_DOWN_BUTTON, onBrightnessDown);
    buttons.add(BRIGHTNESS_UP_BUTTON, onBrightnessUp);
    buttons.add(POWER_BUTTON, onPower, onPowerLongPress, 3000);
    buttons.begin();

    // Time Setup
    sntp_set_time_sync_notification_cb(timeavailable);
    sntp_set_sync_interval(1000 * 60 * 15); // Set sync interval to 15 minutes
    sntp_set_sync_mode(SNTP_SYNC_MODE_IMMED);
    configTzTime(time_zone, ntpServers[0], ntpServers[1], ntpServers[2]);

    // initially set to blinking green to indicate startup
    setStatusLedState(WIFI_LED_PIN, LED_BLINK_GREEN_FAST, SERVER_LED_PIN, LED_OFF);

    // WiFiManager Setup
    WiFi.mode(WIFI_AP_STA);
    WiFi.setTxPower(WIFI_POWER_11dBm); // Lower power to prevent brownout
    Serial.println("WiFi Power set to 11dBm");

    if (MDNS.begin("usaflightmap"))
    { // http://usaflightmap.local
        Serial.println("MDNS responder started");
    }

    // Firmware version and OpenSky login
    Serial.printf("Firmware %s %s\n", FIRMWARE, FIRMWARE_VERSION);
    loadOpenSkyLogin();

    WiFiManager wm;
    // wm.resetSettings(); // Uncomment to reset WiFi settings on each boot (for testing)

    wm.setCaptivePortalEnable(true);
    // Android prefers 10.0.1.1 over 192.168.4.1 for the captive portal
    wm.setAPStaticIPConfig(IPAddress(10, 0, 1, 1), IPAddress(10, 0, 1, 1), IPAddress(255, 255, 255, 0));
    std::vector<const char *> menu = {"wifi", "info", "exit"};
    wm.setMenu(menu);
    wm.setConfigPortalTimeout(180); // 3 minutes, then reboot and try again

    // OpenSky login fields on the Wi-Fi page. The secret is never shown:
    // leave it empty to keep the stored one, or type "-" to remove the login.
    WiFiManagerParameter osHeading("<p><b>OpenSky Network (optional)</b><br>"
                                   "API client from opensky-network.org &rarr; Account</p>");
    WiFiManagerParameter osId("osid", "OpenSky client ID", openSkyClientId.c_str(), 64);
    WiFiManagerParameter osSecret("ossecret", "OpenSky client secret (empty = keep current)", "", 64);
    wm.addParameter(&osHeading);
    wm.addParameter(&osId);
    wm.addParameter(&osSecret);
    static bool portalSaved = false;
    wm.setSaveConfigCallback([]() { portalSaved = true; });
    wm.setSaveParamsCallback([]() { portalSaved = true; });

    // Setup page requested with a 3 s press of the power button?
    preferences.begin("setup");
    const bool forcePortal = preferences.getBool("portal", false);
    if (forcePortal)
        preferences.remove("portal");
    preferences.end();

    bool connected;
    if (forcePortal)
    {
        Serial.println("Opening the setup page (Wi-Fi network USAFlightMap-Setup) for 5 min");
        wm.setConfigPortalTimeout(300);
        connected = wm.startConfigPortal("USAFlightMap-Setup");
        if (!connected)
            connected = WiFi.status() == WL_CONNECTED || wm.autoConnect("USAFlightMap-Setup");
    }
    else
    {
        // Start the Access Point "USAFlightMap-Setup" if no known WiFi is found
        connected = wm.autoConnect("USAFlightMap-Setup");
    }

    if (portalSaved)
    {
        const char *id = osId.getValue();
        const char *secret = osSecret.getValue();
        if (strcmp(secret, "-") == 0 || strcmp(id, "-") == 0)
            saveOpenSkyLogin("", "");
        else if (strlen(id) > 0 && strlen(secret) > 0)
            saveOpenSkyLogin(id, secret);
        else if (strlen(id) > 0 && strcmp(id, openSkyClientId.c_str()) == 0)
            ;  // same ID, secret left empty: keep the stored login
        else if (strlen(id) > 0)
            Serial.println("OpenSky: new client ID entered without a secret - not saved");
    }

    if (!connected)
    {
        Serial.println("Failed to connect. Restarting...");
        delay(3000);
        ESP.restart();
    }

    Serial.println("WiFi Connected! IP:");
    Serial.println(WiFi.localIP());
    setStatusLedState(WIFI_LED_PIN, LED_ON_GREEN, SERVER_LED_PIN, LED_OFF);

    // Flight polling on its own task. HTTPS (mbedTLS) plus JSON parsing needs
    // a large stack; an overflow here reboots the board, which looks like the
    // WiFi LED stuck in its fast boot blink - check the serial log for a
    // "Guru Meditation Error" if that happens.
    lastFetchOkMs = millis();
    xTaskCreate(flightPollTask, "Flight Poller", 16384, NULL, 1, &flightPollTaskHandle);

    // Reboot automatically if loop() (the LED display) ever stalls for 5 s.
    enableLoopWDT();
}

void loop()
{
    brightness.update();
    advanceDataClock();
    handleSetupPortalRequest();

    // Keep the WiFi status LED in step with the real connection state.
    static wl_status_t lastWifiStatus = WL_IDLE_STATUS;
    wl_status_t wifiStatus = WiFi.status();
    if (wifiStatus != lastWifiStatus)
    {
        setStatusLedState(WIFI_LED_PIN, wifiStatus == WL_CONNECTED ? LED_ON_GREEN : LED_BLINK_GREEN_FAST);
        lastWifiStatus = wifiStatus;
    }

    // Drop aircraft that have not been reported for a while, and check that
    // Wi-Fi and the data feeds are still alive.
    static unsigned long lastExpirySweep = 0;
    if (millis() - lastExpirySweep > 5000)
    {
        expireStaleAircraft();
        healthCheck();
        lastExpirySweep = millis();
    }

    // Automatic brightness
    if (!isManualMode)
    {
        static unsigned long lastBrightnessCheck = 0;
        if (lastBrightnessCheck == 0 || millis() - lastBrightnessCheck > 60000)
        {
            Serial.println("Current time: " + String(getLocalTime(time(nullptr))) + " | Updating brightness based on schedule");
            brightness.set(getScheduledBrightness());
            lastBrightnessCheck = millis();
        }
    }

    // Redraw 10 times a second. Over the USA there can be a few thousand
    // aircraft to dead-reckon each frame (software floating point on the
    // ESP32-C3), and 10 fps is plenty for aircraft that move one LED every
    // ten minutes or so - it also leaves the single CPU core free for the
    // HTTPS fetches.
    static unsigned long lastFrameMs = 0;
    unsigned long frameStart = millis();
    if (frameStart - lastFrameMs >= 100)
    {
        lastFrameMs = frameStart;
        updateLEDDisplay();
    }
    delay(10);
}
