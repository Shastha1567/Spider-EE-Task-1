//Shastha Spider EE Task - Level 1

//The idea and trick here is...

//The Jerk formula sqrt(gx² + gy²) combines X and Y rotation into one single number,
//representing total vibration intensity. Think of it like Pythagoras Theorem,
//you're finding the "length" of a 2D vibration vector.

//Building on level 0, now adding seismic feedback and safety interlocks!
//MPU6050 detects rock hardness through vibration, RGB LED shows drill heat
//inclusion of all modules below :)
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Servo.h>
#include <MPU6050.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

MPU6050 imu;
Servo drillServo;

//Here are our Pin definitions :)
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

//The Button interrupt flags
volatile bool selectPressed = false;
volatile bool backPressed   = false;

//Menu and mode tracking
int menuIndex    = 0;
bool inDrillMode = false;

//Depth and direction
int depth        = 0;
String direction = "Stationary";

//Stepper timing -> here 3ms between steps works well
unsigned long prev_time = 0;

// Safety interlock - true when drill is jammed in rock
bool drillJammed = false;

// Jerk threshold -> since anything above 150 is considered hard rock...
float jerkLimit = 150.0;

void onSelect() { selectPressed = true; }
void onBack()   { backPressed   = true; }

//This Sets the RGB LED color(simple code learned from UDEMY)
void setLED(int r, int g, int b) {
  analogWrite(LED_R, r);
  analogWrite(LED_G, g);
  analogWrite(LED_B, b);
}

//Logic->Low jerk = blue (cool), high jerk = red (hot rock!)
void updateLED(float jerk) {
  int redVal  = constrain(map(jerk, 0, jerkLimit, 0, 255), 0, 255);
  int blueVal = constrain(map(jerk, 0, jerkLimit, 255, 0), 0, 255);
  setLED(redVal, 0, blueVal);
}

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);
  pinMode(BTN_SELECT, INPUT_PULLUP);
  pinMode(BTN_BACK,   INPUT_PULLUP);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_G, OUTPUT);
  pinMode(LED_B, OUTPUT);
  pinMode(BUZZER, OUTPUT);

  //Here I had to use interrupts so, delay() is banned
  attachInterrupt(digitalPinToInterrupt(BTN_SELECT), onSelect, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_BACK),   onBack,   FALLING);

  drillServo.attach(SERVO_PIN);
  drillServo.write(90);

  Wire.begin();
  imu.initialize();

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.display();

  //If this start with blue LED - all clear
  setLED(0, 0, 255);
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

void triggerHardRockAlert() {
  drillJammed = true;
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

  //millis based wait instead of delay()
  unsigned long alertStart = millis();
  while (millis() - alertStart < 2000) {}

  digitalWrite(BUZZER, LOW);
  inDrillMode = false;
}

void loop() {
  int joyY = analogRead(JOY_Y);
  int joyX = analogRead(JOY_X);

  //maps 0-1023 joystick range to servo degrees
  int angle = map(joyX, 0, 1023, 0, 180);
  drillServo.write(angle);

  // read gyroscope from MPU6050
  int16_t gx, gy, gz;
  imu.getRotation(&gx, &gy, &gz);

  // scale raw values down - raw gyro output is huge
  float gyroX = gx / 131.0;
  float gyroY = gy / 131.0;

  // jerk formula from the task sheet
  float jerk = sqrt(gyroX * gyroX + gyroY * gyroY);

  if (!inDrillMode) {
    drawMenu();

    if (selectPressed || joyY > 700) {
      selectPressed = false;
      if (menuIndex == 0) inDrillMode = true;
    }

  } else {
    unsigned long now = millis();

    if (drillJammed) {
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
          drillJammed = false;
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

    } else {
      updateLED(jerk);

      if (jerk >= jerkLimit) {
        triggerHardRockAlert();
        return;
      }

      if (joyY < 400) {
        if (now - prev_time >= 3) {
          digitalWrite(DIR_PIN, HIGH);
          digitalWrite(STEP_PIN, HIGH);
          delayMicroseconds(100);
          digitalWrite(STEP_PIN, LOW);
          depth++;
          prev_time = now;
          direction = "Downwards";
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
    }

    if (backPressed) {
      backPressed = false;
      inDrillMode = false;
      direction   = "Stationary";
    }
  }
}

//Level 1 complete! Jerk detection + RGB heat map + safety interlock
//-Shastha Rekha B
