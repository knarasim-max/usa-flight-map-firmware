#pragma once
// Over-the-air firmware updates from a GitHub repository.
//
// Every board checks OTA_VERSION_URL (a small JSON file in the repository)
// a few minutes after it starts and then every OTA_CHECK_HOURS:
//
//   { "version": "1.1.1",
//     "url": "https://raw.githubusercontent.com/<user>/<repo>/main/usa/firmware.bin",
//     "size": 1234567,
//     "md5": "0123456789abcdef0123456789abcdef" }
//
// If "version" is newer than FIRMWARE_VERSION, the board downloads the file
// into the spare program slot (needs the min_spiffs.csv layout - two 1.9 MB
// slots), checks its size and MD5, and only then switches to it and
// restarts. Any failure leaves the running firmware untouched; it simply
// tries again at the next check.
//
// tools/make_release.py writes version.json and copies firmware.bin into
// the right folder of your local clone of the repository; commit and push
// both, and every board picks the update up within OTA_CHECK_HOURS.
//
// No secrets are built into the firmware any more (the OpenSky login is
// entered on the setup page), so the firmware file can sit in a public
// repository.
#include <Arduino.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Update.h>

#ifndef OTA_VERSION_URL
#define OTA_VERSION_URL ""
#endif
#ifndef OTA_CHECK_HOURS
#define OTA_CHECK_HOURS 6
#endif

static inline bool otaEnabled()
{
    // Disabled until platformio.ini points at a real repository.
    return strlen(OTA_VERSION_URL) > 0 && strstr(OTA_VERSION_URL, "YOUR_GITHUB_USER") == nullptr;
}

// "1.10.2" > "1.9.7": compares up to three numeric parts.
static int compareVersions(const char *a, const char *b)
{
    int va[3] = {0, 0, 0}, vb[3] = {0, 0, 0};
    sscanf(a, "%d.%d.%d", &va[0], &va[1], &va[2]);
    sscanf(b, "%d.%d.%d", &vb[0], &vb[1], &vb[2]);
    for (int i = 0; i < 3; i++)
        if (va[i] != vb[i])
            return va[i] < vb[i] ? -1 : 1;
    return 0;
}

enum OtaResult
{
    OTA_NO_UPDATE,   // already up to date (or checking failed - see log)
    OTA_FAILED,      // an update was found but could not be installed
    OTA_INSTALLED    // new firmware written; restart to run it
};

/**
 * Checks for a newer firmware and installs it if there is one.
 * Blocking (a download takes about a minute); call it from the flight poll
 * task between requests, never from loop().
 */
static OtaResult otaCheckAndInstall()
{
    if (!otaEnabled())
        return OTA_NO_UPDATE;

    // --- 1. version.json ---
    String binUrl, md5;
    long size = 0;
    {
        WiFiClientSecure client;
        client.setInsecure();  // see the note on security in platformio.ini
        client.setHandshakeTimeout(20);
        HTTPClient http;
        http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
        http.setConnectTimeout(10000);
        http.setTimeout(15000);
        if (!http.begin(client, OTA_VERSION_URL))
            return OTA_NO_UPDATE;
        http.addHeader("Cache-Control", "no-cache");
        int code = http.GET();
        if (code != HTTP_CODE_OK)
        {
            Serial.printf("OTA: version check failed (%d)\n", code);
            http.end();
            return OTA_NO_UPDATE;
        }
        JsonDocument doc;
        DeserializationError err = deserializeJson(doc, http.getString());
        http.end();
        if (err || !doc["version"].is<const char *>() || !doc["url"].is<const char *>())
        {
            Serial.println("OTA: version.json not understood");
            return OTA_NO_UPDATE;
        }
        const char *latest = doc["version"];
        if (compareVersions(latest, FIRMWARE_VERSION) <= 0)
        {
            Serial.printf("OTA: up to date (running %s, latest %s)\n", FIRMWARE_VERSION, latest);
            return OTA_NO_UPDATE;
        }
        Serial.printf("OTA: updating %s -> %s\n", FIRMWARE_VERSION, latest);
        binUrl = doc["url"].as<const char *>();
        md5 = doc["md5"] | "";
        size = doc["size"] | 0L;
    }

    // --- 2. firmware.bin, streamed straight into the spare slot ---
    WiFiClientSecure client;
    client.setInsecure();
    client.setHandshakeTimeout(20);
    HTTPClient http;
    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    http.setConnectTimeout(10000);
    http.setTimeout(30000);
    if (!http.begin(client, binUrl))
        return OTA_FAILED;
    int code = http.GET();
    if (code != HTTP_CODE_OK)
    {
        Serial.printf("OTA: download failed (%d)\n", code);
        http.end();
        return OTA_FAILED;
    }
    int len = http.getSize();
    if (len <= 0)
        len = size;
    if (len <= 0 || (size > 0 && len != size))
    {
        Serial.printf("OTA: unexpected file size (%d, expected %ld)\n", len, size);
        http.end();
        return OTA_FAILED;
    }
    if (!Update.begin(len))
    {
        Serial.printf("OTA: no room for %d bytes - is the flash layout min_spiffs.csv?\n", len);
        http.end();
        return OTA_FAILED;
    }
    if (md5.length() == 32)
        Update.setMD5(md5.c_str());

    size_t written = Update.writeStream(*http.getStreamPtr());
    http.end();
    if (written != (size_t)len || !Update.end())  // end() also checks the MD5
    {
        Serial.printf("OTA: install failed (%u of %d bytes): %s\n", (unsigned)written, len,
                      Update.errorString());
        Update.abort();
        return OTA_FAILED;
    }
    Serial.println("OTA: new firmware installed and verified");
    return OTA_INSTALLED;
}
