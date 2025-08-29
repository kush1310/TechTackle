#include <QTRSensors.h>

#define PWMA 9
#define AIN2 2
#define AIN1 3
#define BIN1 5
#define BIN2 6
#define PWMB 10
const int STBY = 4;

#define KP  1.5
#define KI  0.0002
#define KD  0.2

#define MAX_SPEED 180 
#define BASE_SPEED 150

#define BTN_CALIB 7
#define BTN_START 8
#define BTN_PAUSE 12

const unsigned long debounceDelay = 50;
unsigned long lastDebounceTimeCalib = 0;
unsigned long lastDebounceTimeStart = 0;
unsigned long lastDebounceTimePause = 0;

bool lastCalibButtonState = HIGH;
bool lastStartButtonState = HIGH;
bool lastPauseButtonState = HIGH;

QTRSensors qtr;
const uint8_t SensorCount = 8;
uint16_t sensorValues[SensorCount];

int lastError = 0;
float integral = 0;

unsigned long lastUpdateTime = 0;
const unsigned long updateInterval = 5;

int prevLeftSpeed = -1;
int prevRightSpeed = -1;

bool sharpTurnMode = false;
int lastTurnDir = 0; 
unsigned long sharpTurnStartTime = 0;
const unsigned long sharpTurnTimeout = 150;

bool robotRunning = false;
bool paused = false;

void setup() {
  pinMode(AIN2, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  pinMode(13, OUTPUT);

  pinMode(BTN_CALIB, INPUT_PULLUP);
  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_PAUSE, INPUT_PULLUP);

  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){ A0, A1, A2, A3, A4, A5, A6, A7 }, SensorCount);

  Serial.begin(115200);
  Serial.println("Press calibration button to calibrate sensors...");
}

void loop() {
  handleButtons();

  if (!robotRunning || paused) {
    setMotors(0, 0);
    return;
  }

  unsigned long currentTime = millis();
  if (currentTime - lastUpdateTime >= updateInterval) {
    lastUpdateTime = currentTime;

    uint16_t position = qtr.readLineBlack(sensorValues);
    int error = position - 3500;

    bool allLeft = (sensorValues[0] > 800 && sensorValues[1] > 800);
    bool allRight = (sensorValues[6] > 800 && sensorValues[7] > 800);
    bool lineLost = true;
    for (int i = 0; i < SensorCount; i++) {
      if (sensorValues[i] > 200) { lineLost = false; break; }
    }

    if (lineLost) {
      if (lastTurnDir == -1) setMotors(-90, 90);
      else if (lastTurnDir == 1) setMotors(90, -90);
      return;
    }

    if (allLeft && !sharpTurnMode) {
      sharpTurnMode = true;
      sharpTurnStartTime = currentTime;
      lastTurnDir = -1;
    } 
    else if (allRight && !sharpTurnMode) {
      sharpTurnMode = true;
      sharpTurnStartTime = currentTime;
      lastTurnDir = 1;
    }

    if (sharpTurnMode) {
      if ((error > -400 && error < 400) || (currentTime - sharpTurnStartTime > sharpTurnTimeout)) {
        sharpTurnMode = false;
      } else {
        if (lastTurnDir == -1) setMotors(-90, 90);
        else setMotors(90, -90);//80,-80
        return;
      }
    }

    int derivative = error - lastError;
    integral += error;
    integral = constrain(integral, -10000, 10000);

    float motorSpeedChange = error * KP + integral * KI + derivative * KD;
    int leftMotorSpeed = BASE_SPEED + motorSpeedChange;
    int rightMotorSpeed = BASE_SPEED - motorSpeedChange;

    leftMotorSpeed = constrain(leftMotorSpeed, 0, MAX_SPEED);
    rightMotorSpeed = constrain(rightMotorSpeed, 0, MAX_SPEED);

    setMotors(leftMotorSpeed, rightMotorSpeed);
    lastError = error;
  }
}

void handleButtons() {
  bool calibReading = digitalRead(BTN_CALIB);
  if (calibReading != lastCalibButtonState) lastDebounceTimeCalib = millis();
  if ((millis() - lastDebounceTimeCalib) > debounceDelay) {
    if (calibReading == LOW) {
      Serial.println("Calibrating sensors...");
      autoCalibrate();
      digitalWrite(13, HIGH);
      delay(500);
      digitalWrite(13, LOW);
      Serial.println("Calibration complete!");
    }
  }
  lastCalibButtonState = calibReading;

  bool startReading = digitalRead(BTN_START);
  if (startReading != lastStartButtonState) lastDebounceTimeStart = millis();
  if ((millis() - lastDebounceTimeStart) > debounceDelay) {
    if (startReading == LOW) {
      robotRunning = true;
      paused = false;
      Serial.println("Robot started!");
    }
  }
  lastStartButtonState = startReading;

  bool pauseReading = digitalRead(BTN_PAUSE);
  if (pauseReading != lastPauseButtonState) lastDebounceTimePause = millis();
  if ((millis() - lastDebounceTimePause) > debounceDelay) {
    if (pauseReading == LOW) {
      paused = !paused;
      if (paused) {
        setMotors(0, 0);
        Serial.println("Robot paused!");
      } else {
        Serial.println("Robot resumed!");
      }
    }
  }
  lastPauseButtonState = pauseReading;
}

void autoCalibrate() {
  for (int i = 0; i < 4; i++) { 
    unsigned long spinStart = millis();
    while (millis() - spinStart < 800) { 
      setMotors(120, -120);//80,-80
      qtr.calibrate();
    }
    delay(200);
    spinStart = millis();
    while (millis() - spinStart < 800) {
      setMotors(-120, 120);//-80,80
      qtr.calibrate();
    }
    delay(200);
  }
  setMotors(0, 0);
}

void setMotors(int leftSpeed, int rightSpeed) {
  if (leftSpeed == prevLeftSpeed && rightSpeed == prevRightSpeed) return;
  prevLeftSpeed = leftSpeed;
  prevRightSpeed = rightSpeed;

  if (leftSpeed >= 0) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); }
  else { digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH); leftSpeed = -leftSpeed; }

  if (rightSpeed >= 0) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); }
  else { digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH); rightSpeed = -rightSpeed; }

  analogWrite(PWMB, rightSpeed);
  analogWrite(PWMA, leftSpeed);
}