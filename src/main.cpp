#include <Arduino.h>
#include <HardwareSerial.h>
#include <PS4Controller.h>

namespace {

constexpr int PIN_STBY = 25;
constexpr int PIN_AIN1 = 26;
constexpr int PIN_AIN2 = 32;
constexpr int PIN_PWMA = 33;

constexpr int PWM_CHANNEL = 0;
constexpr int PWM_FREQ = 20000;
constexpr int PWM_RESOLUTION = 8;
constexpr int PWM_MAX = 255;
constexpr int MIN_DRIVE_SPEED = 70;

constexpr int SERVO_TX_PIN = 16;
constexpr uint8_t SERVO_ID = 1;
constexpr uint16_t SERVO_MOVE_TIME_MS = 120;
constexpr int SERVO_MIN_ANGLE = 90;
constexpr int SERVO_CENTER_ANGLE = 120;
constexpr int SERVO_MAX_ANGLE = 150;

constexpr int MOTOR_DEADZONE = 18;
constexpr int SERVO_DEADZONE = 12;
constexpr unsigned long SERVO_UPDATE_INTERVAL_MS = 40;
constexpr unsigned long STATUS_INTERVAL_MS = 500;

// The controller is currently paired to this Mac Bluetooth address.
constexpr char PS4_BT_MAC[] = "2C:CA:16:22:DE:1E";

HardwareSerial ServoSerial(2);

int currentServoAngle = -1;
int targetServoAngle = SERVO_CENTER_ANGLE;
unsigned long lastServoUpdateMs = 0;
unsigned long lastStatusPrintMs = 0;
bool ps4WasConnected = false;

int clampInt(int value, int minValue, int maxValue) {
  if (value < minValue) {
    return minValue;
  }
  if (value > maxValue) {
    return maxValue;
  }
  return value;
}

int applyDeadzone(int value, int deadzone) {
  if (abs(value) < deadzone) {
    return 0;
  }
  return value;
}

uint16_t angleToServoPosition(int angle) {
  return static_cast<uint16_t>(map(angle, 0, 240, 0, 1000));
}

void sendServoPositionCommand(uint8_t id, uint16_t position, uint16_t timeMs) {
  uint8_t cmd[10];
  cmd[0] = 0x55;
  cmd[1] = 0x55;
  cmd[2] = id;
  cmd[3] = 7;
  cmd[4] = 0x01;
  cmd[5] = position & 0xFF;
  cmd[6] = (position >> 8) & 0xFF;
  cmd[7] = timeMs & 0xFF;
  cmd[8] = (timeMs >> 8) & 0xFF;

  uint8_t checksum = 0;
  for (int i = 2; i < 9; ++i) {
    checksum += cmd[i];
  }
  cmd[9] = ~checksum;

  ServoSerial.write(cmd, sizeof(cmd));
  ServoSerial.flush();
}

void moveServoToAngle(int angle) {
  const int clampedAngle = clampInt(angle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
  if (clampedAngle == currentServoAngle) {
    return;
  }

  sendServoPositionCommand(
      SERVO_ID,
      angleToServoPosition(clampedAngle),
      SERVO_MOVE_TIME_MS);

  currentServoAngle = clampedAngle;
  Serial.print("Servo angle -> ");
  Serial.println(currentServoAngle);
}

void motorStop() {
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  ledcWrite(PWM_CHANNEL, 0);
}

void motorForward(uint8_t speed) {
  digitalWrite(PIN_AIN1, HIGH);
  digitalWrite(PIN_AIN2, LOW);
  ledcWrite(PWM_CHANNEL, speed);
}

void motorReverse(uint8_t speed) {
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, HIGH);
  ledcWrite(PWM_CHANNEL, speed);
}

void driveMotorFromStick(int stickY) {
  const int filtered = applyDeadzone(-stickY, MOTOR_DEADZONE);
  if (filtered == 0) {
    motorStop();
    return;
  }

  const uint8_t speed = static_cast<uint8_t>(clampInt(
      map(abs(filtered), MOTOR_DEADZONE, 128, MIN_DRIVE_SPEED, PWM_MAX),
      0,
      PWM_MAX));

  if (filtered > 0) {
    motorForward(speed);
  } else {
    motorReverse(speed);
  }
}

void updateServoTargetFromStick(int stickX) {
  const int filtered = applyDeadzone(stickX, SERVO_DEADZONE);
  if (filtered == 0) {
    targetServoAngle = SERVO_CENTER_ANGLE;
    return;
  }

  targetServoAngle = clampInt(
      map(
          filtered,
          -128,
          127,
          SERVO_MIN_ANGLE,
          SERVO_MAX_ANGLE),
      SERVO_MIN_ANGLE,
      SERVO_MAX_ANGLE);
}

void printControllerStatus() {
  Serial.print("LStickY=");
  Serial.print(PS4.LStickY());
  Serial.print(" RStickX=");
  Serial.print(PS4.RStickX());
  Serial.print(" ServoTarget=");
  Serial.print(targetServoAngle);
  Serial.print(" L2=");
  Serial.print(PS4.L2Value());
  Serial.print(" R2=");
  Serial.print(PS4.R2Value());
  Serial.print(" Battery=");
  Serial.println(PS4.Battery());
}

void handlePs4Control() {
  const bool connected = PS4.isConnected();

  if (!connected) {
    if (ps4WasConnected) {
      Serial.println("PS4 disconnected, stopping motor.");
      motorStop();
      targetServoAngle = SERVO_CENTER_ANGLE;
      moveServoToAngle(targetServoAngle);
      ps4WasConnected = false;
    }
    return;
  }

  if (!ps4WasConnected) {
    Serial.println("PS4 connected.");
    ps4WasConnected = true;
  }

  driveMotorFromStick(PS4.LStickY());
  updateServoTargetFromStick(PS4.RStickX());

  if (PS4.L1()) {
    targetServoAngle = SERVO_MIN_ANGLE;
  }
  if (PS4.R1()) {
    targetServoAngle = SERVO_MAX_ANGLE;
  }
  if (PS4.Up()) {
    targetServoAngle = clampInt(targetServoAngle + 1, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
  }
  if (PS4.Down()) {
    targetServoAngle = clampInt(targetServoAngle - 1, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
  }
  if (PS4.Cross()) {
    motorStop();
    targetServoAngle = SERVO_CENTER_ANGLE;
  }
  if (PS4.Square()) {
    targetServoAngle = SERVO_CENTER_ANGLE;
  }

  const unsigned long now = millis();
  if (now - lastServoUpdateMs >= SERVO_UPDATE_INTERVAL_MS) {
    moveServoToAngle(targetServoAngle);
    lastServoUpdateMs = now;
  }

  if (now - lastStatusPrintMs >= STATUS_INTERVAL_MS) {
    printControllerStatus();
    lastStatusPrintMs = now;
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);

  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_PWMA, PWM_CHANNEL);

  digitalWrite(PIN_STBY, HIGH);
  motorStop();

  ServoSerial.begin(115200, SERIAL_8N1, -1, SERVO_TX_PIN);
  moveServoToAngle(SERVO_CENTER_ANGLE);

  PS4.begin(PS4_BT_MAC);

  Serial.println();
  Serial.println("PS4 motor + servo control ready");
  Serial.print("Controller host BT MAC: ");
  Serial.println(PS4_BT_MAC);
  Serial.println("Left stick Y  -> motor forward/reverse");
  Serial.println("Right stick X -> front wheel steering");
  Serial.println("Cross         -> emergency stop + center steering");
  Serial.println("Square        -> center steering");
  Serial.println("L1/R1         -> full left/full right steering");
}

void loop() {
  handlePs4Control();
  delay(10);
}
