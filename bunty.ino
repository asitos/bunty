#include <Servo.h>

// ---------- Pins ----------
const uint8_t ENA = 5, IN1 = 7, IN2 = 8;
const uint8_t ENB = 6, IN3 = 12, IN4 = 13;
const uint8_t SERVO_PIN = 11;
const uint8_t TRIG_PIN = 9, ECHO_PIN = 10;

// ---------- Tuning ----------
const int CRUISE_SPEED = 200;  // 0-255
const int MIN_SPEED = 160;     // slowest speed when approaching
const int TURN_SPEED = 200;
const int LEFT_TRIM = 55;  // % of speed, lower the faster side
const int RIGHT_TRIM = 99;

const int STOP_DIST_CM = 25;  // stop and avoid
const int SLOW_DIST_CM = 50;  // start slowing down
const int MAX_DIST_CM = 200;

const int SERVO_FRONT = 90, SERVO_LEFT = 160, SERVO_RIGHT = 20;
const unsigned long SERVO_SETTLE_MS = 450;
const unsigned long BACKUP_MS = 350;
const unsigned long TURN_90_MS = 1000;  // calibrate on your floor

// ---------- Ultrasonic settings ----------
const float TEMP_C = 25.0;                  // room temperature
const unsigned long PING_INTERVAL_MS = 50;  // 50 ms avoids echo overlap
const unsigned long ECHO_TIMEOUT_US = 25000UL;
const uint8_t SAMPLES = 5;

struct Ultrasonic {
  enum State { IDLE,
               WAIT_RISE,
               WAIT_FALL };
  State state = IDLE;
  unsigned long tTrig = 0, tEcho = 0, lastPing = 0;
  int buf[SAMPLES];
  uint8_t idx = 0, fresh = 0;
  int cm = MAX_DIST_CM;  // filtered distance
  float cmPerUs = 0;

  void begin() {
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    digitalWrite(TRIG_PIN, LOW);
    // speed of sound in m/s, then cm per microsecond (one way)
    cmPerUs = (331.3f + 0.606f * TEMP_C) / 10000.0f / 2.0f;
    flush();
  }

  // Throw away old data. ready() is true again after SAMPLES new readings.
  void flush() {
    for (uint8_t i = 0; i < SAMPLES; i++) buf[i] = MAX_DIST_CM;
    fresh = 0;
  }
  bool ready() const {
    return fresh >= SAMPLES;
  }

  void push(int v) {
    buf[idx] = v;
    idx = (idx + 1) % SAMPLES;
    if (fresh < SAMPLES) fresh++;
    cm = median();
  }

  int median() {
    int t[SAMPLES];
    memcpy(t, buf, sizeof(t));
    for (uint8_t i = 1; i < SAMPLES; i++) {  // insertion sort
      int k = t[i];
      int j = i - 1;
      while (j >= 0 && t[j] > k) {
        t[j + 1] = t[j];
        j--;
      }
      t[j + 1] = k;
    }
    return t[SAMPLES / 2];
  }

  void update() {
    unsigned long now = micros();
    switch (state) {
      case IDLE:
        if (!digitalRead(ECHO_PIN) && millis() - lastPing >= PING_INTERVAL_MS) {
          digitalWrite(TRIG_PIN, HIGH);
          delayMicroseconds(10);
          digitalWrite(TRIG_PIN, LOW);
          tTrig = micros();
          lastPing = millis();
          state = WAIT_RISE;
        }
        break;

      case WAIT_RISE:
        if (digitalRead(ECHO_PIN)) {
          tEcho = now;
          state = WAIT_FALL;
        } else if (now - tTrig > 6000UL) {
          push(MAX_DIST_CM);
          state = IDLE;
        }
        break;

      case WAIT_FALL:
        if (!digitalRead(ECHO_PIN)) {
          int d = (int)((now - tEcho) * cmPerUs);
          push(constrain(d, 2, MAX_DIST_CM));
          state = IDLE;
        } else if (now - tEcho > ECHO_TIMEOUT_US) {
          push(MAX_DIST_CM);
          state = IDLE;
        }
        break;
    }
  }
} sensor;

enum Mode : uint8_t { DRIVE,
                      BACKUP,
                      SCAN_LEFT,
                      SCAN_RIGHT,
                      TURN };

void setMotor(uint8_t en, uint8_t a, uint8_t b, int speed) {
  if (speed > 0) {
    digitalWrite(a, HIGH);
    digitalWrite(b, LOW);
  } else if (speed < 0) {
    digitalWrite(a, LOW);
    digitalWrite(b, HIGH);
  } else {
    digitalWrite(a, LOW);
    digitalWrite(b, LOW);
  }
  analogWrite(en, constrain(abs(speed), 0, 255));
}

void drive(int l, int r) {
  setMotor(ENA, IN1, IN2, (long)l * LEFT_TRIM / 100);
  setMotor(ENB, IN3, IN4, (long)r * RIGHT_TRIM / 100);
}

void stopRobot() {
  drive(0, 0);
}
void forward(int s) {
  drive(s, s);
}
void backward() {
  drive(-CRUISE_SPEED, -CRUISE_SPEED);
}
void spinLeft() {
  setMotor(ENA, IN1, IN2, -TURN_SPEED);
  setMotor(ENB, IN3, IN4, TURN_SPEED);
}
void spinRight() {
  setMotor(ENA, IN1, IN2, TURN_SPEED);
  setMotor(ENB, IN3, IN4, -TURN_SPEED);
}

Mode mode = DRIVE;
unsigned long tMode = 0, turnTime = 0, lastAvoid = 0;
bool settled = false, turnLeft = false;
int leftDist = 0, rightDist = 0;
Servo scanServo;

void enter(Mode m) {
  mode = m;
  tMode = millis();
  settled = false;
}

bool freshReadingReady() {
  if (!settled) {
    if (millis() - tMode >= SERVO_SETTLE_MS) {
      sensor.flush();
      settled = true;
    }
    return false;
  }
  return sensor.ready();
}

void decideTurn() {
  unsigned long now = millis();
  bool stuck = (now - lastAvoid) < 2500;  // hit again soon = corner
  lastAvoid = now;

  if (leftDist < STOP_DIST_CM && rightDist < STOP_DIST_CM) {
    turnLeft = false;
    turnTime = TURN_90_MS * 2;  // dead end: U-turn
  } else {
    turnLeft = leftDist > rightDist;
    turnTime = TURN_90_MS;
  }
  if (stuck) turnTime += TURN_90_MS / 2;  // escape corners
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  sensor.begin();
  scanServo.attach(SERVO_PIN);
  scanServo.write(SERVO_FRONT);
  stopRobot();
  delay(2000);  // time to place the robot down
  sensor.flush();
  enter(DRIVE);
}

void loop() {
  sensor.update();  // keep the sensor running every pass

  switch (mode) {
    case DRIVE:
      {
        if (!sensor.ready()) {
          stopRobot();
          break;
        }  // wait for valid data
        int d = sensor.cm;
        if (d < STOP_DIST_CM) {
          stopRobot();
          enter(BACKUP);
        } else {
          int speed = (d >= SLOW_DIST_CM) ? CRUISE_SPEED
                                          : map(d, STOP_DIST_CM, SLOW_DIST_CM, MIN_SPEED, CRUISE_SPEED);
          forward(speed);
        }
        break;
      }

    case BACKUP:
      backward();
      if (millis() - tMode >= BACKUP_MS) {
        stopRobot();
        scanServo.write(SERVO_LEFT);
        enter(SCAN_LEFT);
      }
      break;

    case SCAN_LEFT:
      if (freshReadingReady()) {
        leftDist = sensor.cm;
        scanServo.write(SERVO_RIGHT);
        enter(SCAN_RIGHT);
      }
      break;

    case SCAN_RIGHT:
      if (freshReadingReady()) {
        rightDist = sensor.cm;
        scanServo.write(SERVO_FRONT);
        decideTurn();
        if (turnLeft) spinLeft();
        else spinRight();
        enter(TURN);
      }
      break;

    case TURN:
      if (millis() - tMode >= turnTime) {
        stopRobot();
        sensor.flush();  // forget side readings
        enter(DRIVE);
      }
      break;
  }
}
