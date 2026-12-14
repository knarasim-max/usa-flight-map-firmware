// Central chain diagnostic - built only by the [env:central-test] environment.
//
// Phase 1 (30 s): GPIO3 toggles slowly as a plain output (1 s high, 1 s low)
//   so you can follow the signal with a multimeter:
//     TP2 (GPIO3, U3 pin 20)     -> should swing 0 V / 3.3 V
//     U3 pin 4 (A2) / R10 pin 2  -> should swing 0 V / 5 V
//     TP3 (R10 pin 1, D1301 DIN) -> should swing 0 V / 5 V
//   The first point where it stops swinging is where the fault is.
//
// Phase 2 (forever): FastLED drives ONLY the Central chain (GPIO3, rows
//   13-21) - dim green, with a white dot running along row 13.
//   * Lights now, but not in the main firmware -> output-channel problem in
//     the firmware (tell Claude).
//   * Still dark -> hardware (use the phase 1 readings).
//   * Only part of it lights -> the first dark LED, or the one just before
//     it, is faulty.
#include <Arduino.h>
#include <FastLED.h>

static const int CENTRAL_PIN = 3;
static const int CENTRAL_LEDS = 9 * 32;
CRGB leds[CENTRAL_LEDS];

void setup()
{
    Serial.begin(115200);
    delay(3000);
    Serial.println("--- Central chain diagnostic ---");

    // LED power on, level shifter enabled (same sequence as the main firmware)
    pinMode(LVL_Shifter_EN, OUTPUT);
    digitalWrite(LVL_Shifter_EN, LOW);
    pinMode(LED_5V_EN, OUTPUT);
    digitalWrite(LED_5V_EN, HIGH);
    // Hold the other two data lines low
    pinMode(LED_NORTH_PIN, OUTPUT);
    digitalWrite(LED_NORTH_PIN, LOW);
    pinMode(LED_SOUTH_PIN, OUTPUT);
    digitalWrite(LED_SOUTH_PIN, LOW);

    Serial.println("Phase 1: GPIO3 toggling 1 s high / 1 s low for 30 s - measure TP2, U3 pin 4, TP3");
    pinMode(CENTRAL_PIN, OUTPUT);
    for (int i = 0; i < 15; i++)
    {
        digitalWrite(CENTRAL_PIN, HIGH);
        Serial.println("  GPIO3 HIGH");
        delay(1000);
        digitalWrite(CENTRAL_PIN, LOW);
        Serial.println("  GPIO3 LOW");
        delay(1000);
    }

    Serial.println("Phase 2: FastLED on the Central chain only (GPIO3)");
    FastLED.addLeds<WS2812B, CENTRAL_PIN, GRB>(leds, CENTRAL_LEDS);
    FastLED.setBrightness(40);
    FastLED.setMaxPowerInVoltsAndMilliamps(5, 1000);
}

void loop()
{
    for (int c = 0; c < 32; c++)
    {
        fill_solid(leds, CENTRAL_LEDS, CRGB(0, 40, 0));
        leds[c] = CRGB::White; // row 13, west to east
        FastLED.show();
        delay(60);
    }
}
