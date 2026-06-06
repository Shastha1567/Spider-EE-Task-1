//Shastha Spider EE Task - Level 2
//Adding dot matrix hazard mapping and memory logging to the drill system
//MAX7219 shows drill position and hazard map, OLED gets a new "View Readings" menu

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

// DIN=51, CLK=52, CS=53, 1 device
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

volatile bool selectPressed = false;
volatile bool backPressed   = false;

int menuIndex    = 0;
bool inDrillMode = false;
bool inViewMode  = false;

int depth        = 0;
String direction = "Stationary";

#define MAX_DEPTH 8

unsigned long prev_time = 0;
bool isStuck = false;

// threshold low enough that tilting MPU6050 slightly triggers it
float rockThreshold = 5.0;

#define MAX_HAZARDS 10
int hazardDepth[MAX_HAZARDS];
float hazardJerk[MAX_HAZARDS];
int hazardCount = 0;

int viewIndex = 0;
bool hazardMap[8] = {false};

int animFrame = 0;
unsigned long lastSpin = 0;

// Button to manually trigger rock hit for testing
#define BTN_TEST 18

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

  // pre-load one test hazard so view readings always has data
  logHazard(3, 8.5);

  drawDrillOnMatrix(3);
  setLED(0, 0, 255);
}

void loop() {
  int joyY = analogRead(JOY_Y);
  int joyX = analogRead(JOY_X);

  int angle = map(joyX, 0, 1023, 0, 180);
  drillServo.write(angle);

  int16_t gx, gy, gz;
  imu.getRotation(&gx, &gy, &gz);
  float gyroX = gx / 131.0;
  float gyroY = gy / 131.0;
  float jerk  = sqrt(gyroX * gyroX + gyroY * gyroY);

  // manual rock hit trigger - press button on pin 18 to simulate
  if (digitalRead(BTN_TEST) == LOW && inDrillMode && !isStuck) {
    rockHit(25.0);
    return;
  }

  if (millis() - lastSpin > 200) {
    animFrame++;
    lastSpin = millis();
  }

  int matrixRow = constrain(depth, 0, 7);

  if (!inDrillMode && !inViewMode) {
    if (joyY < 400) menuIndex = 0;
    if (joyY > 600) menuIndex = 1;

    drawMenu();
    drawDrillOnMatrix(matrixRow);

    if (selectPressed || joyY > 700) {
      selectPressed = false;
      if (menuIndex == 0) inDrillMode = true;
      if (menuIndex == 1) {
        inViewMode = true;
        viewIndex  = 0;
        drawBarGraph();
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

//Level 2 complete! Dot matrix hazard map + memory logging + view readings menu
//-Shastha Rekha B
