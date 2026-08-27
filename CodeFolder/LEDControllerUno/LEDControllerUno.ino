#include <Adafruit_NeoPixel.h>

#define LEDout 8
#define NUMPIXELS 40

Adafruit_NeoPixel pixels(NUMPIXELS, LEDout, NEO_GRB + NEO_KHZ800);

const int PACKET_SIZE = 11;
uint8_t rxBuffer[PACKET_SIZE];
int bufferIndex = 0;

bool currentScramState = false; 

// Trackers for our non-blocking timers
unsigned long lastByteTime = 0;
unsigned long lastFrameTime = 0;

void setup() {
  Serial.begin(115200); 
  pixels.begin();
  pixels.setBrightness(255); 
}

void loop() {
  unsigned long currentMillis = millis();

  // ==================== 1. ANIMATION ENGINE (THROTTLED) ====================
  // Only update the LEDs every 20 milliseconds (50 Frames Per Second).
  // This prevents pixels.show() from constantly blocking the Serial interrupts!
  if (currentMillis - lastFrameTime >= 20) {
    lastFrameTime = currentMillis;
    
    // Calculate the current pulse brightness
    int pulseBrightness = (sin(currentMillis / 400.0) * 110) + 145;

    // Apply the color based on the SCRAM state
    if (currentScramState == true) {
      pixels.fill(pixels.Color(pulseBrightness, 0, 0), 0, NUMPIXELS);
    } else {
      pixels.fill(pixels.Color(0, pulseBrightness, 0), 0, NUMPIXELS);
    }
    
    pixels.show();
  }


  // ==================== 2. EFFICIENT PACKET RECEIVER ====================
  while (Serial.available() > 0) {
    
    // TIME-BASED SYNC: The Giga pauses for 200ms between packets. 
    // If we haven't seen a byte in over 50ms, this incoming byte 
    // is definitely the start of a new packet.
    if (currentMillis - lastByteTime > 50) {
      bufferIndex = 0;
    }
    lastByteTime = currentMillis;

    // Read the incoming byte
    uint8_t incomingByte = Serial.read();
    
    // Store it in the buffer
    if (bufferIndex < PACKET_SIZE) {
      rxBuffer[bufferIndex] = incomingByte;
      bufferIndex++;
    }
    
    // Once the buffer is full, process it
    if (bufferIndex == PACKET_SIZE) {
      
      // Double check that the final byte is our sync byte
      if (rxBuffer[10] == 0x24) {
        // Read bit 0 of the first byte (packet1)
        currentScramState = bitRead(rxBuffer[0], 0); 
      }
      
      // Reset the buffer to prevent overflows while waiting for the next packet
      bufferIndex = 0; 
    }
  }
}