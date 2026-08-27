#include <AccelStepper.h>
#include <SPI.h>
#include <Ethernet.h>
#include <ArduinoJson.h>
#include <mbed.h>
#include <Arduino_GigaDisplay_GFX.h>
#include <Adafruit_NeoPixel.h>

// Define hardware pins and counts BEFORE using them
#define LEDout 8
#define NUMPIXELS 15 

// Setup LED strip
Adafruit_NeoPixel pixels(NUMPIXELS, LEDout, NEO_GRB + NEO_KHZ800);
// Display
GigaDisplay_GFX display;

using namespace std::chrono_literals;

// ======================== ETHERNET CONFIG ========================
byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};
IPAddress ip(134, 50, 51, 22);
IPAddress piIP(134, 50, 51, 24);
EthernetServer server(80);
EthernetServer commandServer(5005);

const uint16_t piPort = 6006;
const unsigned long pushIntervalMs = 20;
unsigned long lastPushTime = 0;
bool ethernetLinkUp = false;
unsigned long lastLinkCheck = 0;
const int CS_Pin = 10;

// ======================== SERIAL CONFIG ========================
unsigned long lastTxTime = 0; 
const unsigned long txIntervalMs = 200;

// ======================== HARDWARE PINS ========================
// Analog input pins
int positionSetPin = A0;
int positionReadPin = A1;
int rotaryKnobReadPin1 = A2;
int rotaryKnobReadPin2 = A3;

// Digital input pins - Packet 1
int scramPin = 53;
int powerPin = 52;
int electromagnetPin = 51;
int forwardPin = 50;
int backwardPin = 49;
int rodPositionMinPin = 48;
int rodPositionMaxPin = 47;

// Digital input pins - Packet 2
int speedPin = 46;

// Stepper Hardware (Using pins from Serial sketch)
const uint8_t stepPin = 6;
const uint8_t dirPin = 5;
const uint8_t _dirPin = 7;
const uint8_t motorInterfaceType = 1;
const float stepsPerRevolution = 6400.0;

// ======================== STATE VARIABLES ========================
// Latched (toggled) states
bool scramToggledState = false;
bool powerToggledState = false;
bool magnetToggledState = false;
bool forwardToggledState = false;
bool backwardToggledState = false;
bool posMinToggledState = false;
bool posMaxToggledState = false;
bool speedToggledState = false;

// Button debouncing states
bool lastScramButtonReading = HIGH;
bool lastPowerButtonReading = HIGH;
bool lastMagnetButtonReading = HIGH;
bool lastForwardButtonReading = HIGH;
bool lastBackwardButtonReading = HIGH;
bool lastPosMinButtonReading = HIGH;
bool lastPosMaxButtonReading = HIGH;
bool lastSpeedButtonReading = HIGH;

unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50;

// ======================== DISPLAY COLORS & TRACKERS ========================
#define COLOR_BG      0x0000 // Black
#define COLOR_TEXT    0xFFFF // White
#define COLOR_HEADER  0x07FF // Cyan
#define COLOR_ON      0x07E0 // Green
#define COLOR_OFF     0xF800 // Red

// Track old values for zero-flicker updating
String old_scram, old_power, old_magnet;
String old_fwd, old_bwd, old_speed;
String old_posMin, old_posMax;
String old_posSet, old_posRead;
String old_knob1, old_knob2;
String old_pkt1, old_pkt2, old_control;
String old_link;

// ======================== MOTOR SETUP ========================
volatile bool controlPin = false; 
AccelStepper stepper = AccelStepper(motorInterfaceType, stepPin, dirPin);
mbed::Ticker stepperTicker;

// Hardware timer for stepper (non-blocking)
void updateMotor() {
  if (controlPin) {
    stepper.runSpeed();
  }
}

// Function prototypes
void drawDiagnosticUI();
void updateDigitalField(int x, int y, int width, bool state, String activeText, String inactiveText, String &oldValue);
void updateNumericField(int x, int y, int width, String newValue, String &oldValue);

void setup() {
  // LED Setup
  pixels.begin();
  pixels.setBrightness(100);

  // --- Pin Setup ---
  pinMode(scramPin, INPUT);
  pinMode(powerPin, INPUT);
  pinMode(electromagnetPin, INPUT);
  pinMode(forwardPin, INPUT);
  pinMode(backwardPin, INPUT);
  pinMode(rodPositionMinPin, INPUT);
  pinMode(rodPositionMaxPin, INPUT);
  pinMode(speedPin, INPUT);

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  pinMode(_dirPin, OUTPUT);
  pinMode(5, OUTPUT); 

  pinMode(positionSetPin, INPUT);
  pinMode(positionReadPin, INPUT);
  pinMode(rotaryKnobReadPin1, INPUT);
  pinMode(rotaryKnobReadPin2, INPUT);

  pinMode(CS_Pin, OUTPUT);
  digitalWrite(CS_Pin, HIGH);

  // --- Stepper Config ---
  stepper.setMaxSpeed(12800.0);
  stepper.setAcceleration(6400.0);
  stepper.setMinPulseWidth(5);

  // --- Serial Setup ---
  Serial.begin(115200);   
  Serial1.begin(115200);  
  Serial.setTimeout(10);  

  // --- Display Initialization ---
  display.begin();
  display.setRotation(1); 
  display.fillScreen(COLOR_BG);
  drawDiagnosticUI();

  // --- Ethernet Setup ---
  Ethernet.begin(mac, ip);
  SPI1.begin(); 
  
  SPI1.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  SPI.beginTransaction(SPISettings(14000000, MSBFIRST, SPI_MODE0));

  server.begin();
  commandServer.begin();

  Ethernet.setRetransmissionTimeout(50);
  Ethernet.setRetransmissionCount(2);
  ethernetLinkUp = (Ethernet.linkStatus() == LinkON);

  // --- Attach Ticker ---
  stepperTicker.attach(&updateMotor, 50us);
}

void loop() {
  pixels.fill(pixels.Color(137, 255, 0), 0, NUMPIXELS);
  pixels.show();

  // ======================== 1. READ ALL PHYSICAL INPUTS ========================
  bool currentScramReading = digitalRead(scramPin);
  bool currentPowerReading = digitalRead(powerPin);
  bool currentMagnetReading = digitalRead(electromagnetPin);
  bool currentForwardReading = digitalRead(forwardPin);
  bool currentBackwardReading = digitalRead(backwardPin);
  bool currentPosMinReading = digitalRead(rodPositionMinPin);
  bool currentPosMaxReading = digitalRead(rodPositionMaxPin);
  bool currentSpeedReading = digitalRead(speedPin);

  uint16_t positionSet = analogRead(positionSetPin);
  uint16_t positionRead = analogRead(positionReadPin);
  uint16_t rotaryKnob1Read = analogRead(rotaryKnobReadPin1);
  uint16_t rotaryKnob2Read = analogRead(rotaryKnobReadPin2);

  bool scramActive = (currentScramReading == LOW);
  bool powerActive = (currentPowerReading == LOW);
  bool magnetActive = (currentMagnetReading == LOW);
  bool forwardActive = (currentForwardReading == HIGH);
  bool backwardActive = (currentBackwardReading == HIGH);
  bool maxPositionActive = (currentPosMaxReading == HIGH);
  bool minPositionActive = (currentPosMinReading == HIGH);
  bool fast_Slow = (currentSpeedReading == LOW);

  // ======================== 2. DEBOUNCE LATCHED BUTTONS ========================
  if (currentScramReading == LOW && lastScramButtonReading == HIGH) {
    if ((millis() - lastDebounceTime) > debounceDelay) { scramToggledState = !scramToggledState; lastDebounceTime = millis(); }
  }
  lastScramButtonReading = currentScramReading;

  if (currentPowerReading == LOW && lastPowerButtonReading == HIGH) {
    if ((millis() - lastDebounceTime) > debounceDelay) { powerToggledState = !powerToggledState; lastDebounceTime = millis(); }
  }
  lastPowerButtonReading = currentPowerReading; 

  if (currentMagnetReading == LOW && lastMagnetButtonReading == HIGH) {
    if ((millis() - lastDebounceTime) > debounceDelay) { magnetToggledState = !magnetToggledState; lastDebounceTime = millis(); }
  }
  lastMagnetButtonReading = currentMagnetReading;

  if (currentForwardReading == LOW && lastForwardButtonReading == HIGH) {
    if ((millis() - lastDebounceTime) > debounceDelay) { forwardToggledState = !forwardToggledState; lastDebounceTime = millis(); }
  }
  lastForwardButtonReading = currentForwardReading; 

  if (currentBackwardReading == LOW && lastBackwardButtonReading == HIGH) {
    if ((millis() - lastDebounceTime) > debounceDelay) { backwardToggledState = !backwardToggledState; lastDebounceTime = millis(); }
  }
  lastBackwardButtonReading = currentBackwardReading; 

  if (currentPosMinReading == LOW && lastPosMinButtonReading == HIGH) {
    if ((millis() - lastDebounceTime) > debounceDelay) { posMinToggledState = !posMinToggledState; lastDebounceTime = millis(); }
  }
  lastPosMinButtonReading = currentPosMinReading; 

  if (currentPosMaxReading == LOW && lastPosMaxButtonReading == HIGH) {
    if ((millis() - lastDebounceTime) > debounceDelay) { posMaxToggledState = !posMaxToggledState; lastDebounceTime = millis(); }
  }
  lastPosMaxButtonReading = currentPosMaxReading; 

  if (currentSpeedReading == LOW && lastSpeedButtonReading == HIGH) {
    if ((millis() - lastDebounceTime) > debounceDelay) { speedToggledState = !speedToggledState; lastDebounceTime = millis(); }
  }
  lastSpeedButtonReading = currentSpeedReading;

  // ==================== 3. INCOMING USB SERIAL COMMANDS ====================
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n'); 
    command.trim(); 

    if (command.length() > 0) {
      if (command.equalsIgnoreCase("scram") || command.equalsIgnoreCase("s")) scramToggledState = !scramToggledState;
      else if (command.equalsIgnoreCase("power") || command.equalsIgnoreCase("p")) powerToggledState = !powerToggledState;
      else if (command.equalsIgnoreCase("magnet") || command.equalsIgnoreCase("m")) magnetToggledState = !magnetToggledState;
      else if (command.equalsIgnoreCase("forward") || command.equalsIgnoreCase("f")) forwardToggledState = !forwardToggledState;
      else if (command.equalsIgnoreCase("backward") || command.equalsIgnoreCase("b")) backwardToggledState = !backwardToggledState;
      else if (command.equalsIgnoreCase("min") || command.equalsIgnoreCase("minpos")) posMinToggledState = !posMinToggledState;
      else if (command.equalsIgnoreCase("max") || command.equalsIgnoreCase("maxpos")) posMaxToggledState = !posMaxToggledState;
      else if (command.equalsIgnoreCase("speed") || command.equalsIgnoreCase("sp")) speedToggledState = !speedToggledState;
    }
  }

  // ==================== 4. INCOMING HARDWARE SERIAL ====================
  static enum { IDLE, SAW_24, SAW_FF } serialState = IDLE;

  while (Serial1.available() > 0) {
    uint8_t incoming = Serial1.read();
    switch (serialState) {
      case IDLE: if (incoming == 0x24) serialState = SAW_24; break;
      case SAW_24: if (incoming == 0xFF) serialState = SAW_FF; else serialState = IDLE; break;
      case SAW_FF:
        uint8_t flipMask = incoming;
        if (flipMask & (1 << 0)) scramToggledState    = !scramToggledState;
        if (flipMask & (1 << 1)) powerToggledState    = !powerToggledState;
        if (flipMask & (1 << 2)) magnetToggledState   = !magnetToggledState;
        if (flipMask & (1 << 3)) forwardToggledState  = !forwardToggledState;
        if (flipMask & (1 << 4)) backwardToggledState = !backwardToggledState;
        if (flipMask & (1 << 5)) posMinToggledState   = !posMinToggledState;
        if (flipMask & (1 << 6)) posMaxToggledState   = !posMaxToggledState;
        if (flipMask & (1 << 7)) speedToggledState    = !speedToggledState;
        serialState = IDLE; 
        break;
    }
  }

  // ======================== 5. MOTOR MATH & DIRECTION ========================
  if (speedToggledState) stepper.setSpeed(10000.0); 
  else stepper.setSpeed(2000.0);  

  if (forwardActive) {
    digitalWrite(dirPin, LOW); 
    digitalWrite(_dirPin, HIGH);
    controlPin = true;
  } else if (backwardActive) {
    digitalWrite(dirPin, HIGH);
    digitalWrite(_dirPin, LOW);
    controlPin = true;
  } else {
    controlPin = false;
  }

  // ======================== 6. BUILD DATA PACKETS ========================
  uint8_t packet1 = 0;
  uint8_t packet2 = 0;

  if (forwardActive) packet1 |= (1 << 3); 
  if (backwardActive) packet1 |= (1 << 4); 
  if (minPositionActive) packet1 |= (1 << 5);
  if (maxPositionActive) packet1 |= (1 << 6); 

  if (scramToggledState)  packet1 |= (1 << 0);
  if (powerToggledState)  packet1 |= (1 << 1); 
  if (magnetToggledState) packet1 |= (1 << 2); 
  if (speedToggledState)  packet1 |= (1 << 7);
  if (controlPin)         packet2 |= (1 << 0); 

  // ==================== 7. SMART DISPLAY UPDATE ====================
  static unsigned long lastDisplayUpdate = 0;
  if (millis() - lastDisplayUpdate > 100) {
    lastDisplayUpdate = millis();

    // Group 1: Comms & Ethernet (Top Right)
    updateDigitalField(600, 60, 100, ethernetLinkUp, "LINK UP", "DOWN", old_link);

    // Group 2: Latched & Active Digital States (Left Column)
    updateDigitalField(140, 100, 120, scramToggledState, "ON", "OFF", old_scram);
    updateDigitalField(140, 140,120, powerToggledState, "ON", "OFF", old_power);
    updateDigitalField(140, 180,120, magnetToggledState, "ON", "OFF", old_magnet);
    updateDigitalField(140, 220,120, minPositionActive, "TRIPPED", "CLEAR", old_posMin);
    updateDigitalField(140, 260,120, maxPositionActive, "TRIPPED", "CLEAR", old_posMax);

    // Group 3: Motor & Motion States (Center Column)
    updateDigitalField(380, 100,120, controlPin, "RUNNING", "STOPPED", old_control);
    updateDigitalField(380, 140,120, forwardActive, "ACTIVE", "OFF", old_fwd);
    updateDigitalField(380, 180,120, backwardActive, "ACTIVE", "OFF", old_bwd);
    updateDigitalField(380, 220,120, speedToggledState, "FAST", "SLOW", old_speed);

    // Group 4: Analog Sensors & Data Packets (Right Column)
    updateNumericField(600, 100,120, String(positionSet), old_posSet);
    updateNumericField(600, 140,120, String(positionRead), old_posRead);
    updateNumericField(600, 180,120, String(rotaryKnob1Read), old_knob1);
    updateNumericField(600, 220,120, String(rotaryKnob2Read), old_knob2);
    updateNumericField(600, 260,120, "0x" + String(packet1, HEX), old_pkt1);
    updateNumericField(600, 300,120, "0x" + String(packet2, HEX), old_pkt2);
  }

  // ======================== 8. PERIODIC SERIAL PUSH ========================
  unsigned long now = millis();
  if (now - lastTxTime >= txIntervalMs) {
    lastTxTime = now;
    // Hardware TX
    Serial1.write(packet1); Serial1.write(packet2);
    Serial1.write(highByte(positionSet)); Serial1.write(lowByte(positionSet));
    Serial1.write(highByte(positionRead)); Serial1.write(lowByte(positionRead));
    Serial1.write(highByte(rotaryKnob1Read)); Serial1.write(lowByte(rotaryKnob1Read));
    Serial1.write(highByte(rotaryKnob2Read)); Serial1.write(lowByte(rotaryKnob2Read));
    Serial1.write(0b00100100);

    // USB Serial Debug
    Serial.write(packet1); Serial.write(packet2);
    Serial.write(highByte(positionSet)); Serial.write(lowByte(positionSet));
    Serial.write(highByte(positionRead)); Serial.write(lowByte(positionRead));
    Serial.write(highByte(rotaryKnob1Read)); Serial.write(lowByte(rotaryKnob1Read));
    Serial.write(highByte(rotaryKnob2Read)); Serial.write(lowByte(rotaryKnob2Read));
    Serial.write(0b00100100);
  }

  // ======================== 9. ETHERNET NON-BLOCKING TASKS ========================
  if (now - lastLinkCheck >= 500) {
    lastLinkCheck = now;
    ethernetLinkUp = (Ethernet.linkStatus() == LinkON);
  }

  // HTTP JSON Server (Port 80)
  EthernetClient client = server.available();
  if (client) {
    boolean currentLineIsBlank = true;
    while (client.connected()) {
      if (client.available()) {
        char c = client.read();
        if (c == '\n' && currentLineIsBlank) {
          client.println("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\nAccess-Control-Allow-Origin: *\r\n");
          StaticJsonDocument<384> doc;
          doc["scram"] = scramToggledState; doc["power"] = powerToggledState; doc["magnet"] = magnetToggledState;
          doc["forward"] = forwardActive; doc["backward"] = backwardActive; doc["fast_slow"] = fast_Slow;
          doc["control_active"] = controlPin; doc["position_set"] = positionSet; doc["position_read"] = positionRead;
          serializeJson(doc, client);
          client.println();
          break;
        }
        if (c == '\n') currentLineIsBlank = true;
        else if (c != '\r') currentLineIsBlank = false;
      }
    }
    delay(1);
    client.stop();
  }

  // Pi Command Server (Port 5005)
  EthernetClient cmdClient = commandServer.available();
  if (cmdClient) {
    String jsonStr = "";
    unsigned long timeout = millis() + 500; 
    while (cmdClient.connected() && millis() < timeout) {
      if (cmdClient.available()) jsonStr += (char)cmdClient.read();
    }
    cmdClient.stop(); 
    
    StaticJsonDocument<256> doc;
    DeserializationError err = deserializeJson(doc, jsonStr);
    if (!err) {
      if (doc.containsKey("scram"))   scramToggledState   = doc["scram"].as<bool>();
      if (doc.containsKey("power"))   powerToggledState   = doc["power"].as<bool>();
      if (doc.containsKey("magnet"))  magnetToggledState  = doc["magnet"].as<bool>();
    }
    cmdClient.println("{\"status\":\"ok\"}");
    cmdClient.stop();
  }
}

// ======================== GUI DRAWING FUNCTIONS ========================

void drawDiagnosticUI() {
  display.setTextColor(COLOR_HEADER); 
  display.setTextSize(2);
  
  display.setCursor(20, 20); 
  display.println("SYSTEM DIAGNOSTICS & TROUBLESHOOTING");
  display.drawFastHLine(20, 45, display.width() - 40, COLOR_HEADER);

  display.setTextColor(COLOR_TEXT);
  
  // Section Headers
  display.setCursor(20, 60);  display.print("NETWORK:");
  display.setCursor(140, 60); display.print(ip[0]); display.print("."); display.print(ip[1]); display.print("."); display.print(ip[2]); display.print("."); display.print(ip[3]);
  display.setCursor(480, 60); display.print("ETH LINK:");
  
  display.drawFastHLine(20, 85, display.width() - 40, 0x4208); // Dark grey divider

  // Column 1: Core Logic
  display.setCursor(20, 100); display.print("SCRAM:");
  display.setCursor(20, 140); display.print("POWER:");
  display.setCursor(20, 180); display.print("MAGNET:");
  display.setCursor(20, 220); display.print("MIN POS:");
  display.setCursor(20, 260); display.print("MAX POS:");

  // Column 2: Motor States
  display.setCursor(260, 100); display.print("MOTOR:");
  display.setCursor(260, 140); display.print("FWD CMD:");
  display.setCursor(260, 180); display.print("BWD CMD:");
  display.setCursor(260, 220); display.print("SPEED:");

  // Column 3: Analogs & Packets
  display.setCursor(480, 100); display.print("POS SET:");
  display.setCursor(480, 140); display.print("POS READ:");
  display.setCursor(480, 180); display.print("KNOB 1:");
  display.setCursor(480, 220); display.print("KNOB 2:");
  display.setCursor(480, 260); display.print("PACKET 1:");
  display.setCursor(480, 300); display.print("PACKET 2:");
}

void updateDigitalField(int x, int y, int width, bool state, String activeText, String inactiveText, String &oldValue) {
  String newValue = state ? activeText : inactiveText;
  if (newValue != oldValue) {
    display.fillRect(x, y, width, 16, COLOR_BG);
    display.setTextColor(state ? COLOR_ON : COLOR_OFF);
    display.setCursor(x, y);
    display.print(newValue);
    oldValue = newValue;
  }
}

void updateNumericField(int x, int y, int width, String newValue, String &oldValue) {
  if (newValue != oldValue) {
    display.fillRect(x, y, width, 16, COLOR_BG);
    display.setTextColor(COLOR_TEXT);
    display.setCursor(x, y);
    display.print(newValue);
    oldValue = newValue;
  }
}