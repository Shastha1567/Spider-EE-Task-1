//Shastha Spider EE Task - Level 3
//Adding optical data transmission via LED using Thalassic Optical Protocol (TOP)
//Non-blocking state machine so OLED and matrix stay responsive during transmission

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Servo.h>
#include <MPU6050.h>
#include <LedControl.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

MPU6050 imu;
Servo drillServo;

LedControl lc = LedControl(51, 52, 53, 1);

#define JOY_X A0
#define JOY_Y A1
#define BTN_SELECT 2
#define BTN_BACK   3
#define STEP_PIN   8
#define DIR_PIN    7
#define SERVO_PIN  9
#define LED_R      4
#define LED_G      5
#define LED_B      6
#define BUZZER     10
#define OPTICAL_LED 11  // new LED for transmission

volatile bool selectPressed = false;
volatile bool backPressed   = false;

int menuIndex    = 0;
bool inDrillMode = false;
bool inViewMode  = false;
bool inSendMode  = false;

int depth        = 0;
int maxDepth     = 0;  // track deepest point reached
String direction = "Stationary";

#define MAX_DEPTH 8
unsigned long prev_time = 0;
bool isStuck = false;

float rockThreshold = 5.0;

#define MAX_HAZARDS 10
int hazardDepth[MAX_HAZARDS];
float hazardJerk[MAX_HAZARDS];
int hazardCount = 0;

int viewIndex = 0;
bool hazardMap[8] = {false};

int animFrame = 0;
unsigned long lastSpin = 0;

#define BTN_TEST 18

// TOP transmission state machine variables
bool transmitting   = false;
int txBitIndex      = 0;       // which bit we're currently sending
uint8_t txFrame[11];           // stores all 11 bits of the frame
unsigned long lastBitTime = 0;
#define BIT_DURATION 500       // each bit lasts 500ms so you can see it flash

int yieldScore = 0;

void onSelect() { selectPressed = true; }
void onBack()   { backPressed   = true; }

void setLED(int r, int g, int b) {
  analogWrite(LED_R, r);
  analogWrite(LED_G, g);
  analogWrite(LED_B, b);
}

void updateLED(float jerk) {
  int redVal  = constrain(map(jerk, 0, rockThreshold, 0, 255), 0, 255);
  int blueVal = constrain(map(jerk, 0, rockThreshold, 255, 0), 0, 255);
  setLED(redVal, 0, blueVal);
}

void logHazard(int d, float j) {
  if (hazardCount >= MAX_HAZARDS) return;
  hazardDepth[hazardCount] = d;
  hazardJerk[hazardCount]  = j;
  hazardCount++;
  if (d >= 0 && d < 8) hazardMap[d] = true;
}

// calculate yield score - depth reached minus penalty for each hazard hit
int calcYield() {
  int penalty = hazardCount * 5;
  int score   = map(maxDepth, 0, MAX_DEPTH, 0, 100) - penalty;
  return constrain(score, 0, 100);
}

// builds the 11-bit TOP frame and starts transmission
void startTransmission(uint8_t score) {
  // bit 0: start bit = 1 (LED ON)
  txFrame[0] = 1;

  // bits 1-8: score MSB first
  for (int i = 0; i < 8; i++) {
    txFrame[i + 1] = (score >> (7 - i)) & 0x01;
  }

  // bit 9: even parity - count 1s in data bits
  int oneCount = 0;
  for (int i = 1; i <= 8; i++) {
    if (txFrame[i] == 1) oneCount++;
  }
  // parity bit is 1 if count is odd, 0 if even
  txFrame[9] = (oneCount % 2 != 0) ? 1 : 0;

  // bit 10: stop bit = 0 (LED OFF)
  txFrame[10] = 0;

  txBitIndex  = 0;
  transmitting = true;
  lastBitTime  = millis();
}

// call this every loop - sends one bit at a time, non-blocking
void updateTransmission() {
  if (!transmitting) return;

  if (millis() - lastBitTime >= BIT_DURATION) {
    if (txBitIndex < 11) {
      digitalWrite(OPTICAL_LED, txFrame[txBitIndex]);
      txBitIndex++;
      lastBitTime = millis();
    } else {
      // done transmitting
      digitalWrite(OPTICAL_LED, LOW);
      transmitting = false;
    }
  }
}

void drawDrillOnMatrix(int drillRow) {
  lc.clearDisplay(0);

  for (int r = 0; r < 8; r++) {
    if (hazardMap[r]) {
      lc.setLed(0, r, 3, true);
      lc.setLed(0, r, 4, true);
    }
  }

  if (drillRow >= 0 && drillRow < 8) {
    int tipCol = 3 + (animFrame % 2);
    lc.setLed(0, drillRow, tipCol, true);
    if (drillRow > 0) {
      lc.setLed(0, drillRow - 1, 2, true);
      lc.setLed(0, drillRow - 1, 5, true);
    }
    if (drillRow > 1) {
      lc.setLed(0, drillRow - 2, 1, true);
      lc.setLed(0, drillRow - 2, 3, true);
      lc.setLed(0, drillRow - 2, 4, true);
      lc.setLed(0, drillRow - 2, 6, true);
    }
  }
}

void drawBarGraph() {
  lc.clearDisplay(0);
  for (int i = 0; i < hazardCount && i < 8; i++) {
    int barHeight = constrain(map(hazardJerk[i], 0, rockThreshold, 1, 8), 1, 8);
    for (int r = 7; r >= 8 - barHeight; r--) {
      lc.setLed(0, r, i, true);
    }
  }
}

void drawMenu() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("== MAIN MENU ==");
  display.println();

  if (menuIndex == 0) display.print("> ");
  else display.print("  ");
  display.println("1. Control Drill");

  if (menuIndex == 1) display.print("> ");
  else display.print("  ");
  display.println("2. View Readings");

  if (menuIndex == 2) display.print("> ");
  else display.print("  ");
  display.println("3. Send Data");

  display.display();
}

void drawTelemetry(int angle, float jerk) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("-- DRILL CONTROL --");
  display.setCursor(0, 14);
  display.print("Depth: ");
  display.println(depth);
  display.setCursor(0, 24);
  display.print("Tilt:  ");
  display.print(angle);
  display.println(" deg");
  display.setCursor(0, 34);
  display.print("Dir:   ");
  display.println(direction);
  display.setCursor(0, 44);
  display.print("Jerk:  ");
  display.println(jerk, 1);
  display.display();
}

void drawViewReadings() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("-- HAZARD LOG --");

  if (hazardCount == 0) {
    display.setCursor(0, 24);
    display.println("No hazards logged");
  } else {
    display.setCursor(0, 14);
    display.print("Entry ");
    display.print(viewIndex + 1);
    display.print("/");
    display.println(hazardCount);
    display.setCursor(0, 26);
    display.print("Depth: ");
    display.println(hazardDepth[viewIndex]);
    display.setCursor(0, 38);
    display.print("Jerk:  ");
    display.println(hazardJerk[viewIndex], 1);
  }
  display.display();
}

void drawSendScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("-- SEND DATA --");
  display.setCursor(0, 16);
  display.print("Yield Score: ");
  display.println(yieldScore);
  display.setCursor(0, 30);
  if (transmitting) {
    display.print("Transmitting...");
    display.setCursor(0, 42);
    display.print("Bit: ");
    display.print(txBitIndex);
    display.print("/11");
  } else {
    display.println("Transmission done!");
    display.setCursor(0, 42);
    display.println("Press BACK to exit");
  }
  display.display();
}

void rockHit(float jerk) {
  logHazard(depth, jerk);
  isStuck   = true;
  direction = "Stationary";

  digitalWrite(BUZZER, HIGH);
  setLED(255, 0, 0);

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 20);
  display.println("!! HARD ROCK HIT !!");
  display.setCursor(0, 36);
  display.println("Returning to menu...");
  display.display();

  unsigned long alertStart = millis();
  while (millis() - alertStart < 2000) {}

  digitalWrite(BUZZER, LOW);
  inDrillMode = false;
}

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);
  pinMode(BTN_SELECT, INPUT_PULLUP);
  pinMode(BTN_BACK,   INPUT_PULLUP);
  pinMode(BTN_TEST,   INPUT_PULLUP);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  pinMode(OPTICAL_LED, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(BTN_SELECT), onSelect, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_BACK),   onBack,   FALLING);

  drillServo.attach(SERVO_PIN);
  drillServo.write(90);

  Wire.begin();
  imu.initialize();

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.display();

  lc.shutdown(0, false);
  lc.setIntensity(0, 8);
  lc.clearDisplay(0);

  logHazard(3, 8.5);
  drawDrillOnMatrix(3);
  setLED(0, 0, 255);
}

void loop() {
  // always update transmission state machine first - keeps it non-blocking
  updateTransmission();

  // poll buttons directly - interrupts can be flaky in Wokwi
  if (digitalRead(BTN_SELECT) == LOW) selectPressed = true;
  if (digitalRead(BTN_BACK) == LOW) backPressed = true;

  int joyY = analogRead(JOY_Y);
  int joyX = analogRead(JOY_X);

  int angle = map(joyX, 0, 1023, 0, 180);
  drillServo.write(angle);

  int16_t gx, gy, gz;
  imu.getRotation(&gx, &gy, &gz);
  float gyroX = gx / 131.0;
  float gyroY = gy / 131.0;
  float jerk  = sqrt(gyroX * gyroX + gyroY * gyroY);

  if (digitalRead(BTN_TEST) == LOW && inDrillMode && !isStuck) {
    rockHit(25.0);
    return;
  }

  if (millis() - lastSpin > 200) {
    animFrame++;
    lastSpin = millis();
  }

  int matrixRow = constrain(depth, 0, 7);

  if (!inDrillMode && !inViewMode && !inSendMode) {
    // 3 menu options now
    if (joyY < 400) menuIndex = 0;
    if (joyY > 600 && joyY < 700) menuIndex = 1;
    if (joyY > 700) menuIndex = 2;

    drawMenu();
    drawDrillOnMatrix(matrixRow);

    if (selectPressed || digitalRead(BTN_SELECT) == LOW) {
      selectPressed = false;
      if (menuIndex == 0) inDrillMode = true;
      if (menuIndex == 1) {
        inViewMode = true;
        viewIndex  = 0;
        drawBarGraph();
      }
      if (menuIndex == 2) {
        inSendMode  = true;
        yieldScore  = calcYield();
        startTransmission((uint8_t)yieldScore);
      }
    }

  } else if (inViewMode) {
    if (joyY < 400 && viewIndex > 0) viewIndex--;
    if (joyY > 600 && viewIndex < hazardCount - 1) viewIndex++;

    drawViewReadings();
    drawBarGraph();

    if (backPressed) {
      backPressed = false;
      inViewMode  = false;
      lc.clearDisplay(0);
    }

  } else if (inSendMode) {
    // OLED keeps updating while LED transmits in background
    drawSendScreen();
    drawDrillOnMatrix(matrixRow);

    if (backPressed && !transmitting) {
      backPressed = false;
      inSendMode  = false;
    }

  } else {
    unsigned long now = millis();

    if (isStuck) {
      if (joyY > 600) {
        if (now - prev_time >= 3) {
          digitalWrite(DIR_PIN, LOW);
          digitalWrite(STEP_PIN, HIGH);
          delayMicroseconds(100);
          digitalWrite(STEP_PIN, LOW);
          if (depth > 0) depth--;
          prev_time = now;
          direction = "Upwards";
        }
        if (depth == 0) {
          isStuck   = false;
          setLED(0, 0, 255);
          direction = "Stationary";
        }
      } else {
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 24);
        display.println("WARNING: DRILL STUCK");
        display.setCursor(0, 36);
        display.println("Retract to continue");
        display.display();
      }
      drawDrillOnMatrix(constrain(depth, 0, 7));

    } else {
      updateLED(jerk);

      if (jerk >= rockThreshold) {
        rockHit(jerk);
        return;
      }

      if (joyY < 400) {
        if (depth < MAX_DEPTH - 1) {
          if (now - prev_time >= 3) {
            digitalWrite(DIR_PIN, HIGH);
            digitalWrite(STEP_PIN, HIGH);
            delayMicroseconds(100);
            digitalWrite(STEP_PIN, LOW);
            depth++;
            if (depth > maxDepth) maxDepth = depth;
            prev_time = now;
            direction = "Downwards";
          }
        }
      } else if (joyY > 600) {
        if (now - prev_time >= 3) {
          digitalWrite(DIR_PIN, LOW);
          digitalWrite(STEP_PIN, HIGH);
          delayMicroseconds(100);
          digitalWrite(STEP_PIN, LOW);
          if (depth > 0) depth--;
          prev_time = now;
          direction = "Upwards";
        }
      } else {
        direction = "Stationary";
      }

      drawTelemetry(angle, jerk);
      drawDrillOnMatrix(constrain(depth, 0, 7));
    }

    if (backPressed) {
      backPressed = false;
      inDrillMode = false;
      direction   = "Stationary";
      lc.clearDisplay(0);
    }
  }
}

//Level 3 complete! Yield score + TOP optical transmission, fully non-blocking
//-Shastha Rekha B
