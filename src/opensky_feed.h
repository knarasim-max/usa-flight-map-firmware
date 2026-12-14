#pragma once
// Second flight data source: OpenSky Network (https://opensky-network.org).
//
// OpenSky runs its own receiver network, separate from adsb.fi's, so it
// adds aircraft the first source misses. Every aircraft is stored by its
// ICAO address, so one reported by both sources still appears only once.
//
// Needs a free OpenSky account: on the Account page create an "API client",
// then enter its client_id and client_secret on the board's setup page (the
// "USAFlightMap-Setup" Wi-Fi network; hold the power button for 3 s to open
// it on a board that is already set up). They are stored on the board, not
// built into the firmware, so the firmware file can be published for
// over-the-air updates. Left empty, OpenSky is skipped.
//
// Cost: one request covers the whole main map (48 x 59 deg, about 2,800 square
// degrees), which is OpenSky's top size band at 4 credits. A free account gets
// 4,000 credits a day; one board at the default of one request every 300 s uses ~1,150 a
// day. The Alaska and Hawaii insets are not requested here (that would cost
// more credits); adsb.fi covers them.
//
// Over the USA the response holds several thousand state vectors at busy
// times (well over 1 MB), so it is read row by row and never held in RAM.
#include <Arduino.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <time.h>

#include "map_grid.h"
#include "flight_colors.h"
#include "flight_feed.h"   // AircraftReport, FetchResult, parseIcaoHex

// Loaded from the board's stored settings (Preferences "opensky") at startup.
static String openSkyClientId;
static String openSkyClientSecret;
#ifndef OPENSKY_INTERVAL_S
#define OPENSKY_INTERVAL_S 120
#endif

static const char *OPENSKY_TOKEN_URL =
    "https://auth.opensky-network.org/auth/realms/opensky-network/protocol/openid-connect/token";
static const char *OPENSKY_STATES_URL = "https://opensky-network.org/api/states/all";

static inline bool openSkyEnabled()
{
    return openSkyClientId.length() > 0 && openSkyClientSecret.length() > 0;
}

// OAuth2 access token (valid 30 minutes; refreshed a minute early).
static String openSkyToken;
static unsigned long openSkyTokenExpiresMs = 0;

static bool openSkyRefreshToken()
{
    WiFiClientSecure client;
    client.setInsecure();
    client.setHandshakeTimeout(20);  // seconds (default 120)
    HTTPClient http;
    if (!http.begin(client, OPENSKY_TOKEN_URL))
        return false;
    http.setConnectTimeout(10000);
    http.setTimeout(15000);
    http.addHeader("Content-Type", "application/x-www-form-urlencoded");
    String body = String("grant_type=client_credentials&client_id=") + openSkyClientId +
                  "&client_secret=" + openSkyClientSecret;
    int code = http.POST(body);
    if (code != HTTP_CODE_OK)
    {
        Serial.printf("OpenSky token request failed (%d) - check the OpenSky client ID/secret on the setup page\n", code);
        http.end();
        return false;
    }
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, http.getString());
    http.end();
    if (err || !doc["access_token"].is<const char *>())
    {
        Serial.println("OpenSky token response not understood");
        return false;
    }
    openSkyToken = doc["access_token"].as<const char *>();
    long lifeS = doc["expires_in"] | 1800L;
    openSkyTokenExpiresMs = millis() + (unsigned long)max(lifeS - 60L, 60L) * 1000UL;
    Serial.println("OpenSky token OK");
    return true;
}

// Seconds OpenSky asked us to wait after a 429 (0 if none).
static unsigned long openSkyRetryAfterS = 0;

// Credits left on the account after the last request (-1 if unknown).
// Every board using the same OpenSky account sees the same number, so they
// all slow down together as the allowance runs low (see pollOpenSkyIfDue).
static long openSkyCreditsLeft = -1;

/**
 * Fetches every aircraft OpenSky has inside the map rectangle and calls
 * onAircraft(const AircraftReport&) for each one with a position.
 *
 * The response can hold several hundred state vectors, so it is never held
 * in RAM as a whole: the "states" array is read one row at a time straight
 * off the network stream (ArduinoJson's documented item-by-item pattern).
 */
template <typename AircraftCallback>
FetchResult fetchOpenSky(AircraftCallback onAircraft)
{
    FetchResult res;
    openSkyRetryAfterS = 0;

    if (openSkyToken.length() == 0 || (long)(millis() - openSkyTokenExpiresMs) >= 0)
    {
        if (!openSkyRefreshToken())
        {
            res.httpCode = -1;
            return res;
        }
    }

    char url[192];
    snprintf(url, sizeof(url), "%s?lamin=%.4f&lomin=%.4f&lamax=%.4f&lomax=%.4f", OPENSKY_STATES_URL,
             MAP_LAT_MIN, MAP_LON_MIN, MAP_LAT_MAX, MAP_LON_MAX);

    WiFiClientSecure client;
    client.setInsecure();
    client.setHandshakeTimeout(20);  // seconds (default 120)
    HTTPClient http;
    http.useHTTP10(true);  // no chunked encoding, so the body can be read straight off the socket
    http.setConnectTimeout(10000);
    http.setTimeout(30000);  // long body over the USA
    if (!http.begin(client, url))
    {
        res.httpCode = -1;
        return res;
    }
    http.addHeader("Authorization", String("Bearer ") + openSkyToken);
    http.addHeader("User-Agent", "USAFlightMap/" FIRMWARE_VERSION " (ESP32-C3 LED map)");
    const char *wanted[] = {"X-Rate-Limit-Remaining", "X-Rate-Limit-Retry-After-Seconds"};
    http.collectHeaders(wanted, 2);

    res.httpCode = http.GET();
    if (res.httpCode == 401)
    {
        openSkyToken = "";  // expired early - get a new one next time
    }
    if (res.httpCode == 429)
    {
        openSkyRetryAfterS = http.header("X-Rate-Limit-Retry-After-Seconds").toInt();
        Serial.printf("OpenSky daily credits used up - waiting %lu s\n", openSkyRetryAfterS);
    }
    if (res.httpCode != HTTP_CODE_OK)
    {
        if (res.httpCode != 429)
            Serial.printf("OpenSky fetch failed (%d)\n", res.httpCode);
        http.end();
        return res;
    }

    String remaining = http.header("X-Rate-Limit-Remaining");
    openSkyCreditsLeft = remaining.length() ? remaining.toInt() : -1;
    Stream &s = *http.getStreamPtr();
    time_t nowUnix = time(nullptr);
    const bool clockOk = nowUnix > 1700000000;  // NTP has synced

    // "states" is null when no aircraft are in the box.
    if (s.find("\"states\":["))
    {
        do
        {
            JsonDocument row;
            if (deserializeJson(row, s))
                break;
            JsonArray v = row.as<JsonArray>();
            // [0] icao24, [1] callsign, [3] time_position, [5] lon, [6] lat,
            // [7] baro_altitude (m), [8] on_ground, [9] velocity (m/s),
            // [10] true_track (deg), [13] geo_altitude (m)
            if (v.size() < 11 || v[5].isNull() || v[6].isNull())
                continue;

            AircraftReport r;
            r.icao = parseIcaoHex(v[0] | "");
            if (r.icao == 0)
                continue;
            r.lon = v[5].as<float>();
            r.lat = v[6].as<float>();

            if (v[8].as<bool>())
                r.altFt = ALT_GROUND;
            else if (!v[7].isNull())
                r.altFt = (int32_t)(v[7].as<float>() * 3.28084f);
            else if (v.size() > 13 && !v[13].isNull())
                r.altFt = (int32_t)(v[13].as<float>() * 3.28084f);
            else
                r.altFt = 0;

            r.gsKt = v[9].isNull() ? 0.0f : v[9].as<float>() * 1.94384f;
            r.trackDeg = v[10].isNull() ? -1.0f : v[10].as<float>();

            // How old the position is (time_position is null if no position
            // in the last 15 s; OpenSky still reports the last known one).
            if (clockOk && !v[3].isNull())
                r.seenPosS = constrain((float)(nowUnix - v[3].as<long>()), 0.0f, 300.0f);
            else
                r.seenPosS = 15.0f;

            const char *cs = v[1] | "";
            strncpy(r.flight, cs, sizeof(r.flight) - 1);
            r.flight[sizeof(r.flight) - 1] = '\0';
            for (int i = strlen(r.flight) - 1; i >= 0 && r.flight[i] == ' '; i--)
                r.flight[i] = '\0';

            onAircraft(r);
            res.aircraft++;
            if ((res.aircraft & 63) == 0)
                vTaskDelay(1);  // a long response: let the LED loop run
        } while (s.findUntil(",", "]"));
        res.parseOk = true;
    }

    http.end();
    Serial.printf("OpenSky: %d aircraft, %s credits left today\n", res.aircraft,
                  remaining.length() ? remaining.c_str() : "?");
    return res;
}
