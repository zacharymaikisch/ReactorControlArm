#include <Adafruit_NeoPixel.h>

#define LEDout 8
#define NUMPIXELS 15

Adafruit_NeoPixel pixels(NUMPIXELS, LEDout, NEO_GRB + NEO_KHZ800);

// ======================== COLOR CONFIG ========================
// Define the RGB values for your target color at full brightness.
// Currently set to your Fallout Amber (R:255, G:182, B:66)
uint8_t targetR = 137; 
uint8_t targetG = 255; 
uint8_t targetB = 0;  

void setup() {
  pixels.begin();
  pixels.setBrightness(100); 
}

void loop() {
  // ======================== THROBBING RGB EFFECT ========================
  
  // 1. Calculate the base sine wave (returns a value from 0.0 to 1.0)
  float pulseWave = (sin(millis() / 750.0) + 1.0) / 2.0; 

  // 2. Create an "intensity multiplier" so the LEDs don't go completely black.
  // We map the 0.0-1.0 wave to a 0.15-1.0 range (15% to 100% brightness).
  float intensity = 0.15 + (pulseWave * 0.85);

  // 3. Multiply your target RGB values by the intensity percentage
  uint8_t currentR = targetR * intensity;
  uint8_t currentG = targetG * intensity;
  uint8_t currentB = targetB * intensity;

  // 4. Apply the mixed RGB color to the strip
  pixels.fill(pixels.Color(currentR, currentG, currentB), 0, NUMPIXELS);
  pixels.show();

  delay(10); 
}