//////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////
////////////// rc_control_motte by Martin Mittrenga //////////////////
//////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////

/*
  rc_control_motte
  Sender: TTGO LoRa32 V2.1.6 / ESP32
  Joystick KY-023:
    VRX -> GPIO34 (turn / differential thrust)
    VRY -> GPIO36 (total motor power)
    SW  -> GPIO13 (motor enable toggle, active LOW)
  Battery sense:
    GPIO35 via 100k / 100k divider from battery positive to GND.
  LoRa: SX1276, 868 MHz configuration (check local regulations).

  Packet format (12 bytes, little endian):
    0..1  magic 0x52 0x54 ("RT")
    2     protocol version
    3     destination (0xff = broadcast)
    4     sender (0xaa)
    5..6  sequence
    7..8  normalized turn axis, signed int16 (-1000..1000)
    9..10 throttle axis, uint16 (0..1000)
    11    flags bit 0 = motor enabled

  This is a prototype transmitter, not a flight-certified RC link.
*/

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <RadioLib.h>
#include "bitmaps.h"

//////////////////////////////////////////////////////////////////////
////////////////////// Board pins: TTGO LoRa32 V2.1.6 ////////////////
//////////////////////////////////////////////////////////////////////

static constexpr int PIN_LORA_SCK  = 5;
static constexpr int PIN_LORA_MISO = 19;
static constexpr int PIN_LORA_MOSI = 27;
static constexpr int PIN_LORA_CS   = 18;
static constexpr int PIN_LORA_RST  = 23;
static constexpr int PIN_LORA_DIO0 = 26;

static constexpr int PIN_OLED_SCL = 22;
static constexpr int PIN_OLED_SDA = 21;

static constexpr int JOY_X_PIN = 39;
static constexpr int JOY_Y_PIN = 36;
static constexpr int JOY_SW_PIN = 13;
static constexpr int BATTERY_PIN = 35;

//////////////////////////////////////////////////////////////////////
///////////////////////////// Funk ///////////////////////////////////
//////////////////////////////////////////////////////////////////////

static constexpr uint32_t LORA_FREQUENCY = 868000000UL;
static constexpr uint32_t LORA_BANDWIDTH = 125000UL;
static constexpr uint8_t LORA_SF = 7;
static constexpr uint8_t LORA_CR = 5;
static constexpr uint8_t LORA_SYNC_WORD = 0x12;
static constexpr int8_t LORA_TX_POWER_DBM = 10;
static constexpr uint16_t LORA_PREAMBLE = 8;

SX1276 radio = new Module(
  PIN_LORA_CS,
  PIN_LORA_DIO0,
  PIN_LORA_RST,
  RADIOLIB_NC
);

U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(
  U8G2_R0,
  U8X8_PIN_NONE,
  PIN_OLED_SCL,
  PIN_OLED_SDA
);

//////////////////////////////////////////////////////////////////////
//////////////////////////// Protokoll ///////////////////////////////
//////////////////////////////////////////////////////////////////////

static constexpr uint8_t PROTOCOL_VERSION = 1;
static constexpr uint8_t DESTINATION_ADDRESS = 0xff;
static constexpr uint8_t LOCAL_ADDRESS = 0xaa;
static constexpr size_t PACKET_SIZE = 12;

uint16_t sequenceNumber = 0;
uint32_t txCount = 0;
uint32_t txErrors = 0;

uint8_t packet[PACKET_SIZE];

//////////////////////////////////////////////////////////////////////
//////////////////////// Joystick / Eingaben /////////////////////////
//////////////////////////////////////////////////////////////////////

int rawJoyX = 2048;
int rawJoyY = 2048;
int16_t turnAxis = 0;       // -1000 .. +1000
uint16_t throttleAxis = 500; // 0 .. 1000
bool motorEnabled = false;

bool lastButtonReading = HIGH;
bool stableButtonState = HIGH;
uint32_t lastDebounceTime = 0;
static constexpr uint32_t DEBOUNCE_MS = 35;

// Calibration can be adjusted if your joystick does not center at ~2048.
static constexpr int ADC_MIN = 0;
static constexpr int ADC_MAX = 4095;
static constexpr int ADC_CENTER_X = 2048;
static constexpr int ADC_CENTER_Y = 2048;
static constexpr int JOYSTICK_DEADBAND = 90;

//////////////////////////////////////////////////////////////////////
////////////////////////// Batterie //////////////////////////////////
//////////////////////////////////////////////////////////////////////

float batteryVoltage = 0.0f;
int batteryPercent = 0;
uint32_t lastBatteryRead = 0;
bool batteryLowBlink = false;
uint32_t lastBatteryBlink = 0;

//////////////////////////////////////////////////////////////////////
//////////////////////////// Timing //////////////////////////////////
//////////////////////////////////////////////////////////////////////

uint32_t lastTransmit = 0;
uint32_t lastDisplay = 0;
static constexpr uint32_t TX_INTERVAL_MS = 100;     // nominal 10 Hz
static constexpr uint32_t DISPLAY_INTERVAL_MS = 150;
static constexpr uint32_t BATTERY_INTERVAL_MS = 2000;

//////////////////////////////////////////////////////////////////////
////////////////////////// Funkstatus ////////////////////////////////
//////////////////////////////////////////////////////////////////////

int lastRadioState = RADIOLIB_ERR_NONE;
int lastRSSI = -120;
bool radioReady = false;

//////////////////////////////////////////////////////////////////////
//////////////////////// Display / Bitmaps ///////////////////////////
//////////////////////////////////////////////////////////////////////

// Bitmap dimensions from the original display layout.
static constexpr uint8_t LOGO_WIDTH = 128;
static constexpr uint8_t LOGO_HEIGHT = 64;
static constexpr uint8_t LOAD_WIDTH = 50;
static constexpr uint8_t LOAD_HEIGHT = 50;
static constexpr uint8_t BATTERY_WIDTH = 29;
static constexpr uint8_t BATTERY_HEIGHT = 15;
static constexpr uint8_t SIGNAL_WIDTH = 21;
static constexpr uint8_t SIGNAL_HEIGHT = 18;
static constexpr uint8_t LINE_WIDTH = 2;
static constexpr uint8_t LINE_HEIGHT = 10;

//////////////////////////////////////////////////////////////////////
//////////////////////// Hilfsfunktionen /////////////////////////////
//////////////////////////////////////////////////////////////////////

static int clampInt(int value, int low, int high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

static int mapBatteryPercent(float voltage) {
  // Approximate Li-ion/LiPo resting-voltage curve; calibrate for the actual pack.
  struct Point { float v; int p; };
  static const Point curve[] = {
    {3.30f, 0}, {3.50f, 5}, {3.60f, 15}, {3.70f, 30},
    {3.75f, 40}, {3.80f, 50}, {3.90f, 70}, {4.00f, 85},
    {4.10f, 95}, {4.20f, 100}
  };

  if (voltage <= curve[0].v) return 0;
  if (voltage >= curve[9].v) return 100;

  for (size_t i = 1; i < sizeof(curve) / sizeof(curve[0]); ++i) {
    if (voltage <= curve[i].v) {
      const float fraction =
        (voltage - curve[i - 1].v) / (curve[i].v - curve[i - 1].v);
      return (int)(curve[i - 1].p +
                   fraction * (curve[i].p - curve[i - 1].p) + 0.5f);
    }
  }
  return 100;
}

static int readBatteryMillivolts() {
  // GPIO35 measures the midpoint of a 100k/100k divider.
  // analogReadMilliVolts() returns calibrated ADC millivolts.
  const uint32_t pinMilliVolts = analogReadMilliVolts(BATTERY_PIN);
  return (int)(pinMilliVolts * 2U);
}

static void updateBattery() {
  const uint32_t now = millis();
  if (now - lastBatteryRead < BATTERY_INTERVAL_MS && lastBatteryRead != 0) return;
  lastBatteryRead = now;

  batteryVoltage = readBatteryMillivolts() / 1000.0f;
  batteryPercent = mapBatteryPercent(batteryVoltage);
}

static int normalizeAxis(int raw, int center, bool invert = false) {
  int delta = raw - center;
  if (abs(delta) <= JOYSTICK_DEADBAND) delta = 0;

  int value;
  if (delta < 0) {
    value = map(delta, -center, -JOYSTICK_DEADBAND, -1000, 0);
  } else if (delta > 0) {
    value = map(delta, JOYSTICK_DEADBAND, ADC_MAX - center, 0, 1000);
  } else {
    value = 0;
  }

  value = clampInt(value, -1000, 1000);
  return invert ? -value : value;
}

static void readJoystick() {
  rawJoyX = analogRead(JOY_X_PIN);
  rawJoyY = analogRead(JOY_Y_PIN);

  // VRX: left/right steering. Sign convention: right is positive.
  turnAxis = (int16_t)normalizeAxis(rawJoyX, ADC_CENTER_X, false);

  // VRY: stick pushed forward is expected to increase power.
  // Many KY-023 modules report a lower ADC value when pushed forward.
  // This inversion maps the lower raw value to higher throttle.
  const int normalizedY = normalizeAxis(rawJoyY, ADC_CENTER_Y, true);
  throttleAxis = (uint16_t)clampInt((normalizedY + 1000) / 2, 0, 1000);

  // 0 throttle stick position maps to minimum 20% requested power.
  // Receiver may map throttleAxis 0..1000 to 20..100% as agreed.
}

static void updateButton() {
  const bool reading = digitalRead(JOY_SW_PIN);
  const uint32_t now = millis();

  if (reading != lastButtonReading) {
    lastDebounceTime = now;
    lastButtonReading = reading;
  }

  if ((now - lastDebounceTime) > DEBOUNCE_MS &&
      reading != stableButtonState) {
    stableButtonState = reading;

    if (stableButtonState == LOW) {
      motorEnabled = !motorEnabled;
      Serial.printf("Motor %s\n", motorEnabled ? "ENABLED" : "DISABLED");
    }
  }
}

static void buildPacket() {
  packet[0] = 0x52;
  packet[1] = 0x54;
  packet[2] = PROTOCOL_VERSION;
  packet[3] = DESTINATION_ADDRESS;
  packet[4] = LOCAL_ADDRESS;

  packet[5] = (uint8_t)(sequenceNumber & 0xFF);
  packet[6] = (uint8_t)(sequenceNumber >> 8);

  const uint16_t turnRaw = (uint16_t)turnAxis;
  packet[7] = (uint8_t)(turnRaw & 0xFF);
  packet[8] = (uint8_t)(turnRaw >> 8);

  packet[9] = (uint8_t)(throttleAxis & 0xFF);
  packet[10] = (uint8_t)(throttleAxis >> 8);

  packet[11] = motorEnabled ? 0x01 : 0x00;
}

//////////////////////////////////////////////////////////////////////
//////////////////////// Startanimation //////////////////////////////
//////////////////////////////////////////////////////////////////////

static void showLoadingAnimation() {
  const unsigned char* frames[] = {
    load1, load2, load3, load4, load5, load6, load7, load8
  };

  for (size_t i = 0; i < sizeof(frames) / sizeof(frames[0]); ++i) {
    u8g2.clearBuffer();
    u8g2.setDrawColor(1);
    u8g2.drawXBM(39, 7, LOAD_WIDTH, LOAD_HEIGHT, frames[i]);
    u8g2.setDrawColor(1);
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr(43, 62, "STARTING");
    u8g2.sendBuffer();
    delay(70);
  }
}

//////////////////////////////////////////////////////////////////////
//////////////////////// Displayfunktionen ///////////////////////////
//////////////////////////////////////////////////////////////////////

static void drawBatteryIcon() {
  const unsigned char* icon = battery4;
  if (batteryPercent <= 10) icon = battery0;
  else if (batteryPercent <= 25) icon = battery1;
  else if (batteryPercent <= 50) icon = battery2;
  else if (batteryPercent <= 75) icon = battery3;

  if (batteryPercent <= 10) {
    if (millis() - lastBatteryBlink > 500) {
      lastBatteryBlink = millis();
      batteryLowBlink = !batteryLowBlink;
    }
    if (!batteryLowBlink) icon = battery1;
  }
  u8g2.setDrawColor(0);
  u8g2.drawXBM(99, 0, BATTERY_WIDTH, BATTERY_HEIGHT, icon);
  u8g2.setDrawColor(1);
}

static void drawSignalIcon() {
  // Until a receiver response/telemetry protocol is implemented, show "no link".
  u8g2.setDrawColor(0);
  u8g2.drawXBM(104, 46, SIGNAL_WIDTH, SIGNAL_HEIGHT, signal0);
  u8g2.setDrawColor(1);
}

static void drawDisplay() {
  char buf[24];

  u8g2.clearBuffer();
  u8g2.setDrawColor(1);

  // Header: local address, mode, battery percentage and original separator bitmaps.
  u8g2.setFont(u8g2_font_6x13_tf);
  u8g2.drawStr(3, 12, "aa");
  u8g2.setDrawColor(1);
  u8g2.drawXBM(20, 3, LINE_WIDTH, LINE_HEIGHT, line1);
  u8g2.setDrawColor(1);
  u8g2.drawStr(29, 12, "tx");
  u8g2.setDrawColor(1);
  u8g2.drawXBM(51, 3, LINE_WIDTH, LINE_HEIGHT, line1);
  u8g2.setDrawColor(1);

  snprintf(buf, sizeof(buf), "%d%%", batteryPercent);
  u8g2.drawStr(67, 12, buf);
  drawBatteryIcon();

  // Joystick and motor state.
  u8g2.setFont(u8g2_font_6x10_tf);
  snprintf(buf, sizeof(buf), "TURN: %4d", turnAxis);
  u8g2.drawStr(3, 27, buf);

  snprintf(buf, sizeof(buf), "THR:  %4u", throttleAxis);
  u8g2.drawStr(3, 38, buf);

  snprintf(buf, sizeof(buf), "MOTOR: %s", motorEnabled ? "ON" : "OFF");
  u8g2.drawStr(3, 50, buf);

  snprintf(buf, sizeof(buf), "TX:%lu E:%lu",
           (unsigned long)txCount, (unsigned long)txErrors);
  u8g2.drawStr(3, 62, buf);

  drawSignalIcon();
  u8g2.sendBuffer();
}

//////////////////////////////////////////////////////////////////////
//////////////////////// LoRa-Initialisierung ////////////////////////
//////////////////////////////////////////////////////////////////////

static bool initializeRadio() {
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_CS);

  ConfigLoRa_t radioConfig = {};

  radioConfig.frequency       = LORA_FREQUENCY;
  radioConfig.bandwidth       = LORA_BANDWIDTH;
  radioConfig.spreadingFactor = LORA_SF;
  radioConfig.codingRate      = LORA_CR;
  radioConfig.syncWord        = LORA_SYNC_WORD;
  radioConfig.power           = LORA_TX_POWER_DBM;
  radioConfig.preambleLength  = LORA_PREAMBLE;

  const int16_t state = radio.begin(radioConfig);

  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("Radio init failed, code %d\n", state);
    lastRadioState = state;
    return false;
  }

  radio.setCRC(true);

  Serial.println("Radio initialized.");
  return true;
}

//////////////////////////////////////////////////////////////////////
//////////////////////// Datenübertragung ////////////////////////////
//////////////////////////////////////////////////////////////////////

static void transmitControlPacket() {
  buildPacket();

  const int16_t state = radio.transmit(packet, PACKET_SIZE);
  lastRadioState = state;

  if (state == RADIOLIB_ERR_NONE) {
    ++txCount;
  } else {
    ++txErrors;
    Serial.printf("TX error %d\n", state);
  }

  ++sequenceNumber;
}

//////////////////////////////////////////////////////////////////////
//////////////////////// Setup ///////////////////////////////////////
//////////////////////////////////////////////////////////////////////

void setup() {
  Serial.begin(115200);
  delay(150);

  pinMode(JOY_SW_PIN, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(JOY_X_PIN, ADC_11db);
  analogSetPinAttenuation(JOY_Y_PIN, ADC_11db);
  analogSetPinAttenuation(BATTERY_PIN, ADC_11db);

  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  u8g2.begin();
  u8g2.setContrast(255);

  showLoadingAnimation();

  updateBattery();
  readJoystick();

  radioReady = initializeRadio();

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  if (radioReady) {
    u8g2.drawStr(18, 30, "LORA READY");
  } else {
    u8g2.drawStr(18, 30, "LORA ERROR");
  }
  u8g2.sendBuffer();
  delay(700);

  Serial.println();
  Serial.println("rc_control_motte started");
  Serial.println("VRX=GPIO34, VRY=GPIO36, SW=GPIO13, BAT=GPIO35");
}

//////////////////////////////////////////////////////////////////////
//////////////////////// Hauptschleife ///////////////////////////////
//////////////////////////////////////////////////////////////////////

void loop() {
  readJoystick();
  updateButton();
  updateBattery();

  const uint32_t now = millis();

  if (radioReady && now - lastTransmit >= TX_INTERVAL_MS) {
    lastTransmit = now;
    transmitControlPacket();
  }

  if (now - lastDisplay >= DISPLAY_INTERVAL_MS) {
    lastDisplay = now;
    drawDisplay();
  }

  // Keep loop responsive; radio.transmit() itself is blocking for packet airtime.
  delay(1);
}

//////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////