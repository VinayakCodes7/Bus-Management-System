#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>

// ---------------- LCD ----------------
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ---------------- IR SENSORS ----------------
const int ENTRY_IR = 32;
const int EXIT_IR = 33;
const int IR_DETECTED = LOW;

// ---------------- FSR SENSORS ----------------
const int TOTAL_SEATS = 3;
const int FSR_PINS[TOTAL_SEATS] = {34, 35, 36};

// Hysteresis thresholds to prevent flickering/bouncing
const int FSR_HIGH_THRESHOLD = 1600; // Must exceed this to mark seat OCCUPIED
const int FSR_LOW_THRESHOLD  = 1300; // Must drop below this to mark seat EMPTY
 
bool seatOccupied[TOTAL_SEATS] = {false, false, false};

// ---------------- SERVO MOTORS ----------------
const int ENTRY_SERVO_PIN = 18;
const int EXIT_SERVO_PIN = 19;

Servo entryServo;
Servo exitServo;

const int GATE_OPEN_ANGLE = 90;
const int GATE_CLOSE_ANGLE = 0;

// ---------------- PASSENGER & SEAT SETTINGS ----------------
const int MAX_PASSENGERS = 3;
int passengerCount = 0;
int occupiedSeats = 0;
int emptySeats = TOTAL_SEATS;

// ---------------- GATE SETTINGS ----------------
bool entryGateIsOpen = true;
bool exitGateIsOpen = false;

unsigned long exitGateOpenTime = 0;
const unsigned long EXIT_GATE_DURATION = 2000;

// ---------------- IR DEBOUNCE ----------------
const unsigned long IR_DEBOUNCE_TIME = 80;

struct IRState {
  int stableState;
  int lastRawState;
  unsigned long lastChangeTime;
};

IRState entryIRState;
IRState exitIRState;

// ---------------- TIMING ----------------
unsigned long lastLCDUpdate = 0;
const unsigned long LCD_UPDATE_INTERVAL = 250;

unsigned long lastDebugPrint = 0;
const unsigned long DEBUG_PRINT_INTERVAL = 500;

// ---------------- BUS FULL MESSAGE ----------------
bool busFullMessageActive = false;
unsigned long busFullMessageStart = 0;
const unsigned long BUS_FULL_MESSAGE_DURATION = 3000;

// =================================================
// SETUP
// =================================================
void setup() {
  Serial.begin(115200);

  // LCD initialization
  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("BUS MANAGEMENT");
  lcd.setCursor(0, 1);
  lcd.print("SYSTEM STARTING!");
  delay(2000);

  // IR sensors
  pinMode(ENTRY_IR, INPUT);
  pinMode(EXIT_IR, INPUT);

  int entryInitial = digitalRead(ENTRY_IR);
  int exitInitial = digitalRead(EXIT_IR);

  entryIRState = {entryInitial, entryInitial, millis()};
  exitIRState  = {exitInitial, exitInitial, millis()};

  // Servo initialization
  entryServo.setPeriodHertz(50);
  exitServo.setPeriodHertz(50);
  entryServo.attach(ENTRY_SERVO_PIN, 500, 2400);
  exitServo.attach(EXIT_SERVO_PIN, 500, 2400);

  entryServo.write(GATE_OPEN_ANGLE);
  entryGateIsOpen = true;

  exitServo.write(GATE_CLOSE_ANGLE);
  exitGateIsOpen = false;

  // ADC resolution for FSR sensors
  analogReadResolution(12);

  lcd.clear();
  Serial.println("BUS MANAGEMENT SYSTEM STARTED");
}

// =================================================
// MAIN LOOP
// =================================================
void loop() {
  updatePassengerSystem();
  updateExitGate();
  updateFSRSensors();
  updateLCD();
  delay(10);
}

// =================================================
// IR SENSOR DEBOUNCE FUNCTION
// =================================================
bool detectObject(int pin, IRState &sensor) {
  int reading = digitalRead(pin);
  unsigned long currentTime = millis();

  if (reading != sensor.lastRawState) {
    sensor.lastRawState = reading;
    sensor.lastChangeTime = currentTime;
  }

  if (currentTime - sensor.lastChangeTime >= IR_DEBOUNCE_TIME) {
    if (reading != sensor.stableState) {
      sensor.stableState = reading;
      if (sensor.stableState == IR_DETECTED) {
        return true;
      }
    }
  }
  return false;
}

// =================================================
// PASSENGER COUNT AND ENTRY GATE
// =================================================
void updatePassengerSystem() {
  bool entryDetected = detectObject(ENTRY_IR, entryIRState);
  bool exitDetected  = detectObject(EXIT_IR, exitIRState);

  if (entryDetected && passengerCount < MAX_PASSENGERS) {
    passengerCount++;
    Serial.print("Passenger Entered: ");
    Serial.println(passengerCount);

    // Bus just became full -> show message for 3 seconds
    if (passengerCount == MAX_PASSENGERS) {
      busFullMessageActive = true;
      busFullMessageStart = millis();
      Serial.println("BUS IS FULL");
    }
  }

  if (exitDetected) {
    if (passengerCount > 0) {
      passengerCount--;
      Serial.print("Passenger Exited: ");
      Serial.println(passengerCount);

      // Only open the exit gate when a passenger was inside to exit
      exitServo.write(GATE_OPEN_ANGLE);
      exitGateIsOpen = true;
      exitGateOpenTime = millis();
    } else {
      Serial.println("EXIT IR TRIGGERED BUT BUS IS EMPTY - GATE UNCHANGED");
    }
  }

  if (passengerCount >= MAX_PASSENGERS) {
    if (entryGateIsOpen) {
      entryServo.write(GATE_CLOSE_ANGLE);
      entryGateIsOpen = false;
      Serial.println("ENTRY GATE CLOSED");
    }
  } else {
    if (!entryGateIsOpen) {
      entryServo.write(GATE_OPEN_ANGLE);
      entryGateIsOpen = true;
      Serial.println("ENTRY GATE OPENED");
    }
  }
}

// =================================================
// EXIT GATE AUTOMATIC CLOSING
// =================================================
void updateExitGate() {
  if (exitGateIsOpen && millis() - exitGateOpenTime >= EXIT_GATE_DURATION) {
    exitServo.write(GATE_CLOSE_ANGLE);
    exitGateIsOpen = false;
    Serial.println("EXIT GATE CLOSED");
  }
}

// =================================================
// FSR AVERAGING HELPER
// =================================================
int readFSRAverage(int pin) {
  long total = 0;
  const int samples = 10;
  for (int i = 0; i < samples; i++) {
    total += analogRead(pin);
  }
  return total / samples;
}

// =================================================
// FSR SEAT DETECTION (LINKED TO PASSENGER COUNT)
// =================================================
void updateFSRSensors() {
  int fsrValues[TOTAL_SEATS] = {0, 0, 0};

  // If no passengers are inside, ignore all FSRs
  if (passengerCount == 0) {
    for (int i = 0; i < TOTAL_SEATS; i++) {
      seatOccupied[i] = false;
    }
    occupiedSeats = 0;
    emptySeats = TOTAL_SEATS;
    return;
  }

  int detectedSeats = 0;

  for (int i = 0; i < TOTAL_SEATS; i++) {
    fsrValues[i] = readFSRAverage(FSR_PINS[i]);

    if (!seatOccupied[i] && fsrValues[i] > FSR_HIGH_THRESHOLD) {
      seatOccupied[i] = true;
    } else if (seatOccupied[i] && fsrValues[i] < FSR_LOW_THRESHOLD) {
      seatOccupied[i] = false;
    }

    if (seatOccupied[i]) {
      detectedSeats++;
    }
  }

  // Cap occupied seats to the number of passengers currently inside
  occupiedSeats = (detectedSeats > passengerCount) ? passengerCount : detectedSeats;
  emptySeats = TOTAL_SEATS - occupiedSeats;

  // Print raw averaged values to Serial Monitor for calibration
  if (millis() - lastDebugPrint >= DEBUG_PRINT_INTERVAL) {
    lastDebugPrint = millis();
    Serial.printf("Pass: %d | FSR1: %d | FSR2: %d | FSR3: %d | Occ: %d | Empty: %d\n",
                  passengerCount, fsrValues[0], fsrValues[1], fsrValues[2], occupiedSeats, emptySeats);
  }
}

// =================================================
// LCD DISPLAY
// =================================================
void updateLCD() {
  if (millis() - lastLCDUpdate < LCD_UPDATE_INTERVAL) return;
  lastLCDUpdate = millis();

  // Show "bus full" message for 3 seconds (non-blocking)
  if (busFullMessageActive) {
    if (millis() - busFullMessageStart < BUS_FULL_MESSAGE_DURATION) {
      lcd.setCursor(0, 0);
      lcd.print("THE BUS IS FULL ");
      lcd.setCursor(0, 1);
      lcd.print("GATE CLOSED...");
      return;
    }
    busFullMessageActive = false;  // time's up, resume normal display
  }

  char line1[17];
  char line2[17];

  snprintf(line1, sizeof(line1), "Passengers:%d/%d  ", passengerCount, MAX_PASSENGERS);
  snprintf(line2, sizeof(line2), "Occ:%d Empty:%d   ", occupiedSeats, emptySeats);

  lcd.setCursor(0, 0);
  lcd.print(line1);

  lcd.setCursor(0, 1);
  lcd.print(line2);
}