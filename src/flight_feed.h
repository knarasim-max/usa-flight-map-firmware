#pragma once
// Replaces the NYC gtfs_rt.h (MTA GTFS-realtime protobuf feeds).
//
// Live aircraft positions come from a community ADS-B aggregator. They serve
// the same "readsb" JSON format and need no API key, but each request returns
// only the aircraft within a circle of up to 250 nm, so the map (lower 48,
// southern Canada, Mexico, the Caribbean and the Alaska/Hawaii insets) is
// covered by the 101 circles listed in map_grid.h, fetched one after another.
//
//   2 = adsb.fi (default): 1 request/s per IP, personal non-commercial use
//       only, and adsb.fi must be credited (https://adsb.fi).
//   1 = adsb.lol: limited to 500 requests per day per IP (about 18 sweeps),
//       so only useful for testing or with a much longer REQUEST_GAP_MS.
//   3 = airplanes.live: asks projects to contact them for access first.
//
// OpenSky Network (opensky_feed.h) is used as a second source: one request
// covers the whole main map, but its daily credits only allow one every
// couple of minutes, so it fills gaps rather than replacing this feed.
//
// Response shape (only the fields we keep):
//   { "ac": [ { "hex": "a1b2c3", "flight": "UAL123  ", "lat": 37.6, "lon": -122.4,
//               "alt_baro": 35000 | "ground", "gs": 450.2, "track": 270.1,
//               "seen_pos": 1.4 }, ... ], ... }
//
// A circle over a busy US area can hold several hundred aircraft, so the
// "ac" array is read one aircraft at a time straight off the network stream
// (with an ArduinoJson filter), and only one aircraft is ever held in RAM.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

#include "map_grid.h"
#include "flight_colors.h"

#ifndef FLIGHT_API
#define FLIGHT_API 2
#endif

#if FLIGHT_API == 1
static const char *FLIGHT_API_HOST = "api.adsb.lol";
static const char *FLIGHT_API_PATH_FMT = "/v2/lat/%.2f/lon/%.2f/dist/%d";
#elif FLIGHT_API == 2
static const char *FLIGHT_API_HOST = "opendata.adsb.fi";
static const char *FLIGHT_API_PATH_FMT = "/api/v3/lat/%.2f/lon/%.2f/dist/%d";  // v2 is deprecated and uses a different format
#elif FLIGHT_API == 3
static const char *FLIGHT_API_HOST = "api.airplanes.live";
static const char *FLIGHT_API_PATH_FMT = "/v2/point/%.2f/%.2f/%d";
#else
#error "FLIGHT_API must be 1 (adsb.lol), 2 (adsb.fi) or 3 (airplanes.live)"
#endif

struct AircraftReport
{
    uint32_t icao;       // 24-bit ICAO address
    float lat, lon;
    int32_t altFt;       // barometric altitude, or ALT_GROUND
    float gsKt;          // ground speed (knots), 0 if unknown
    float trackDeg;      // true track (degrees), -1 if unknown
    float seenPosS;      // seconds since this position was received
    char flight[9];      // callsign, trimmed ("" if unknown)
};

// Result of one area fetch.
struct FetchResult
{
    int httpCode = 0;    // HTTP status, or a negative HTTPClient error
    int aircraft = 0;    // reports passed to the callback
    bool parseOk = false;
};

// Skips JSON whitespace without consuming the next real character.
static void skipJsonSpace(Stream &s)
{
    while (true)
    {
        int c = s.peek();
        if (c == ' ' || c == '\n' || c == '\r' || c == '\t')
            s.read();
        else if (c < 0)
        {
            // Nothing buffered yet: wait briefly for more of the body.
            unsigned long t0 = millis();
            while (s.peek() < 0 && millis() - t0 < 2000)
                delay(1);
            if (s.peek() < 0)
                return;
        }
        else
            return;
    }
}

// Reads the stream up to and including the '[' that opens the array under
// key1 (or key2), tolerating whitespace around the ':'. Returns false if
// neither key is found before the body ends (or times out).
static bool findJsonArray(Stream &s, const char *key1, const char *key2)
{
    char want1[24], want2[24];
    snprintf(want1, sizeof(want1), "\"%s\"", key1);
    snprintf(want2, sizeof(want2), "\"%s\"", key2);
    const size_t n1 = strlen(want1), n2 = strlen(want2);
    size_t m1 = 0, m2 = 0;
    while (true)
    {
        int c = s.read();
        if (c < 0)
        {
            unsigned long t0 = millis();
            while ((c = s.read()) < 0 && millis() - t0 < 5000)
                delay(1);
            if (c < 0)
                return false;
        }
        m1 = (c == want1[m1]) ? m1 + 1 : (c == want1[0] ? 1 : 0);
        m2 = (c == want2[m2]) ? m2 + 1 : (c == want2[0] ? 1 : 0);
        if (m1 == n1 || m2 == n2)
        {
            skipJsonSpace(s);
            if (s.peek() != ':')
            {
                m1 = m2 = 0;
                continue;  // the word appeared as a value, not a key
            }
            s.read();
            skipJsonSpace(s);
            if (s.peek() == '[')
            {
                s.read();
                return true;
            }
            m1 = m2 = 0;  // key with a non-array value (e.g. null)
        }
    }
}

static uint32_t parseIcaoHex(const char *s)
{
    if (!s)
        return 0;
    if (*s == '~')       // TIS-B / non-ICAO addresses: keep them distinct
        s++;
    return (uint32_t)strtoul(s, nullptr, 16) & 0xFFFFFF;
}

/**
 * Fetches the aircraft within radiusNm (max 250) of (lat, lon) and calls
 * onAircraft(const AircraftReport&) once per aircraft that has a position.
 */
template <typename AircraftCallback>
FetchResult fetchArea(float lat, float lon, int radiusNm, AircraftCallback onAircraft)
{
    FetchResult res;

    WiFiClientSecure client;
    client.setInsecure();  // no certificate pinning - add a root CA for production use
    client.setHandshakeTimeout(20);  // seconds (default 120)

    char path[96];
    snprintf(path, sizeof(path), FLIGHT_API_PATH_FMT, lat, lon, radiusNm);
    String url = String("https://") + FLIGHT_API_HOST + path;

    HTTPClient http;
    http.useHTTP10(true);  // no chunked encoding, so the body can be parsed straight off the socket
    http.setConnectTimeout(10000);
    http.setTimeout(15000);
    if (!http.begin(client, url))
    {
        res.httpCode = -1;
        return res;
    }
    http.addHeader("User-Agent", "USAFlightMap/" FIRMWARE_VERSION " (ESP32-C3 LED map)");
    http.addHeader("Accept", "application/json");

    res.httpCode = http.GET();
    if (res.httpCode != HTTP_CODE_OK)
    {
        Serial.printf("Flight fetch failed (%d): %s\n", res.httpCode, path);
        http.end();
        return res;
    }

    // Keep only the fields we use; everything else is skipped while parsing.
    JsonDocument filter;
    filter["hex"] = true;
    filter["flight"] = true;
    filter["lat"] = true;
    filter["lon"] = true;
    filter["alt_baro"] = true;
    filter["gs"] = true;
    filter["track"] = true;
    filter["seen_pos"] = true;

    Stream &body = *http.getStreamPtr();
    // The list is called "ac" on every current endpoint; adsb.fi's deprecated
    // v2 called it "aircraft".
    if (!findJsonArray(body, "ac", "aircraft"))
    {
        Serial.printf("Flight JSON: no aircraft list: %s\n", path);
        http.end();
        return res;
    }
    res.parseOk = true;

    // An empty list is just "[]".
    skipJsonSpace(body);
    if (body.peek() == ']')
    {
        http.end();
        return res;
    }

    do
    {
        JsonDocument a;
        DeserializationError err = deserializeJson(a, body, DeserializationOption::Filter(filter));
        if (err)
        {
            // IncompleteInput just means the connection dropped part way;
            // the aircraft read before that are still good.
            if (err != DeserializationError::IncompleteInput)
                Serial.printf("Flight JSON error (%s): %s\n", err.c_str(), path);
            res.parseOk = false;
            break;
        }
        if (a["lat"].isNull() || a["lon"].isNull())
            continue;  // no position yet (e.g. Mode S only)

        AircraftReport r;
        r.icao = parseIcaoHex(a["hex"] | "");
        if (r.icao == 0)
            continue;
        r.lat = a["lat"].as<float>();
        r.lon = a["lon"].as<float>();

        JsonVariant alt = a["alt_baro"];
        if (alt.is<const char *>())          // "ground"
            r.altFt = ALT_GROUND;
        else if (alt.isNull())
            r.altFt = 0;
        else
            r.altFt = alt.as<int32_t>();

        r.gsKt = a["gs"] | 0.0f;
        r.trackDeg = a["track"] | -1.0f;
        r.seenPosS = a["seen_pos"] | 0.0f;

        const char *cs = a["flight"] | "";
        strncpy(r.flight, cs, sizeof(r.flight) - 1);
        r.flight[sizeof(r.flight) - 1] = '\0';
        for (int i = strlen(r.flight) - 1; i >= 0 && r.flight[i] == ' '; i--)
            r.flight[i] = '\0';

        onAircraft(r);
        res.aircraft++;
        if ((res.aircraft & 63) == 0)
            vTaskDelay(1);  // a busy area: let the LED loop run
    } while (body.findUntil(",", "]"));

    http.end();
    return res;
}
