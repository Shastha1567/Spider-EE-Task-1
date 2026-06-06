//Shastha Spider EE Task
//In this task I'm building a menu-driven drill control system :)

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Servo.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

Servo drillServo;

// Here's the basic pin definitions
#define JOY_X A0
#define JOY_Y A1
#define BTN_SELECT 2
#define BTN_BACK   3
#define STEP_PIN   8
#define DIR_PIN    7
#define SERVO_PIN  9

// Menu state
volatile bool selectPressed = false;
volatile bool backPressed   = false;

int menuIndex    = 0;
bool inDrillMode = false;

// TIme for some depth tracking
int depth   = 0;
String direction = "Stationary";

// Timing for non blocking stepper
unsigned long prev_time = 0;

// ms between steps is 3!!! Very Important!!!

void onSelect() { selectPressed = true; }
void onBack()   { backPressed   = true; }

void setup() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);
  pinMode(BTN_SELECT, INPUT_PULLUP);
  pinMode(BTN_BACK,   INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(BTN_SELECT), onSelect, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_BACK),   onBack,   FALLING);

  drillServo.attach(SERVO_PIN);
  drillServo.write(90);

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.display();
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

void drawTelemetry(int angle) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.println("-- DRILL CONTROL --");
  display.setCursor(0, 16);
  
  display.print("Depth: ");
  display.println(depth);
  display.setCursor(0, 28);
  
  display.print("Tilt:  ");
  display.print(angle);
  display.println(" deg");

  display.setCursor(0, 40);
  display.print("Dir:   ");
  display.println(direction);
  display.display();
}

void loop() {
  //To control Joystic with the VRx/joyX(Horizontal) and VRy/joyY(Vertical)
  int joyY = analogRead(JOY_Y);
  int joyX = analogRead(JOY_X);

  // Here we Map X axis to servo angle
  int angle = map(joyX, 0, 1023, 0, 180);
  drillServo.write(angle);

  if (!inDrillMode) {
    // This makes it navigate menu with joystick Y
    if (joyY < 400) menuIndex = 0;

    drawMenu();

    if (selectPressed) {
      selectPressed = false;
      if (menuIndex == 0) inDrillMode = true;
    }

  } else {
    // Enter, Drill control mode! :)
    unsigned long now = millis();

    if (joyY < 400) {
      // Descend
      if (now - prev_time >=3) {
        digitalWrite(DIR_PIN, HIGH);
        digitalWrite(STEP_PIN, HIGH);
        delayMicroseconds(100);
        digitalWrite(STEP_PIN, LOW);
        depth++;
        prev_time = now;
        direction = "Downwards";
      }
    } else if (joyY > 600) {
      // Retract
      if (now - prev_time >=3) {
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

//All This looping is to ensure I don't run into errors by wiring problems and also 
//helps me to control the joystick accurately :)
    drawTelemetry(angle);

    if (backPressed) {
      backPressed  = false;
      inDrillMode  = false;
      direction    = "Stationary";
    }
  }
}


//End of Task! This was a fun and enriching learning experience looking forward to the rest of my tasks!
//Thank You :)
//-Shastha Rekha B