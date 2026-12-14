#pragma once

#include <Arduino.h>
#include <FastLED.h>
#include <Preferences.h>

// Preferences is in main.cpp
extern Preferences preferences;

class BrightnessManager {
  public:
	BrightnessManager() {}

	void begin() {
		load(preferences);
		setBrightness(false);
	}

	// Button presses are saved so they survive a power cycle.
	void increase() {
		brightness += BRIGHTNESS_STEP;
		brightness = constrain(brightness, MIN_BRIGHTNESS, MAX_BRIGHTNESS);
		setBrightness(true);
	}

	void decrease() {
		brightness -= BRIGHTNESS_STEP;
		brightness = constrain(brightness, MIN_BRIGHTNESS, MAX_BRIGHTNESS);
		setBrightness(true);
	}

	void toggle() {
		powerOn = !powerOn;
		setBrightness(false);
	}

	void setPower(bool on) {
		powerOn = on;
		setBrightness(false);
	}

	void save(Preferences &preferences) {
		preferences.begin("brightness");
		preferences.putInt("brightness", int(brightness));
		preferences.end();
	}

	void load(Preferences &preferences) {
		preferences.begin("brightness");
		brightness = float(preferences.getInt("brightness", int(brightness)));
		preferences.end();
	}

	void update() {
		yield();  // Allow background tasks to run
	}

	// persist = true writes the level to flash (NVS). The automatic schedule
	// calls set() every minute, so it does NOT persist - the NYC version saved
	// on every call, which wears the flash for no benefit.
	void setBrightness(bool persist) {
		// Apply gamma correction for perceived brightness
		float gamma = 2.2f;
		uint8_t gammaBrightness = static_cast<uint8_t>(pow((brightness / 255.0f), gamma) * 255.0f);

		// Update the LEDs
		FastLED.setBrightness(powerOn ? gammaBrightness : 0);

		Serial.printf("Brightness set to %0.0f/255\n", brightness);

		if (persist)
			save(preferences);
	}

	void set(uint8_t level) {
		// Only touch the LEDs if the level actually changes.
		float target = (float)constrain(level, MIN_BRIGHTNESS, MAX_BRIGHTNESS);
		if (target == brightness && powerOn)
			return;
		brightness = target;
		powerOn = true;
		setBrightness(false);
	}

  private:
	float brightness = MIN_BRIGHTNESS + BRIGHTNESS_STEP;  // Current brightness level (0-255)
	bool powerOn = true;								  // Power state
};
