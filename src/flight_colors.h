#pragma once
// Replaces the NYC line_colors.h (route_id -> MTA line colour).
//
// Aircraft are coloured by altitude instead, warm for low and cool for high,
// so departures and arrivals around airports stand out from cruising traffic:
//
//   ground (optional)      dim white
//   below  3,000 ft        red
//   ~10,000 ft             orange / yellow
//   ~20,000 ft             green
//   ~30,000 ft             cyan / blue
//   40,000 ft and above    violet
#include <Arduino.h>
#include <FastLED.h>

static const int32_t ALT_GROUND = INT32_MIN;  // marker for "on the ground"

static inline CRGB altitudeColor(int32_t altFt)
{
    if (altFt == ALT_GROUND)
        return CRGB(40, 40, 40);

    // Hue 0 (red) at 3,000 ft and below, rising linearly to 200 (violet) at 40,000 ft.
    long a = constrain((long)altFt, 3000L, 40000L);
    uint8_t hue = (uint8_t)map(a, 3000L, 40000L, 0L, 200L);
    return CHSV(hue, 255, 255);
}

// Compact form used by the display buffer (1 byte per aircraft instead of 3):
// the hue above, or ALT_CODE_GROUND.
static const uint8_t ALT_CODE_GROUND = 255;

static inline uint8_t altitudeCode(int32_t altFt)
{
    if (altFt == ALT_GROUND)
        return ALT_CODE_GROUND;
    long a = constrain((long)altFt, 3000L, 40000L);
    return (uint8_t)map(a, 3000L, 40000L, 0L, 200L);
}

static inline CRGB altitudeCodeColor(uint8_t code)
{
    return code == ALT_CODE_GROUND ? CRGB(40, 40, 40) : CRGB(CHSV(code, 255, 255));
}
