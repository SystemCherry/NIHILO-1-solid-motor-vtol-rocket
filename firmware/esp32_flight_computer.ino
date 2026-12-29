#include <Wire.h>
#include <ESP32Servo.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>

const int PIN_SERVO_PX = 13;
const int PIN_SERVO_NX = 12;
const int PIN_SERVO_PY = 14;
const int PIN_SERVO_NY = 27;

const int PIN_PYRO_EJECT = 25;
const int PIN_PYRO_LAND  = 26;
const int PIN_BUZZER     = 33;
const int PIN_LED        = 2;

Servo vanePX, vaneNX, vanePY, vaneNY;
Adafruit_MPU6050 mpu;
Adafruit_BMP280  bmp;

enum FlightState {
  IDLE,
  LAUNCH,
  COAST_EJECT,
  DESCENT,
  LANDING_BURN,
  LANDED
};
FlightState state = IDLE;

const float LAUNCH_ACCEL_THRESHOLD  = 18.0;
const float BURNOUT_ACCEL_THRESHOLD = 12.0;
const float LANDED_VEL_THRESHOLD    = 0.6;
const float LANDED_ALT_THRESHOLD    = 0.8;

const float EXPECTED_LANDING_ACCEL = 4.0;
const float IGNITION_SAFETY_MARGIN = 1.15;

const float SERVO_CENTER_PX  = 90.0;
const float SERVO_CENTER_NX  = 90.0;
const float SERVO_CENTER_PY  = 90.0;
const float SERVO_CENTER_NY  = 90.0;
const float MAX_VANE_DEFLECT = 25.0;

float Kp_att = 1.2, Kd_att = 0.35;
float Kp_rol = 0.6, Kd_rol = 0.15;
float Kp_vel = 6.0;

float groundPressure = 1013.25;
float altitude = 0.0, prevAltitude = 0.0, vertVel = 0.0;
float pitch = 0.0, yaw = 0.0, roll = 0.0;
unsigned long lastLoopUs = 0;
unsigned long stateStartMs = 0;
unsigned long ejectFiredMs = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  pinMode(PIN_PYRO_EJECT, OUTPUT); digitalWrite(PIN_PYRO_EJECT, LOW);
  pinMode(PIN_PYRO_LAND,  OUTPUT); digitalWrite(PIN_PYRO_LAND,  LOW);
  pinMode(PIN_BUZZER,     OUTPUT); digitalWrite(PIN_BUZZER,     LOW);
  pinMode(PIN_LED,        OUTPUT); digitalWrite(PIN_LED,        LOW);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  vanePX.setPeriodHertz(50); vanePX.attach(PIN_SERVO_PX, 500, 2400);
  vaneNX.setPeriodHertz(50); vaneNX.attach(PIN_SERVO_NX, 500, 2400);
  vanePY.setPeriodHertz(50); vanePY.attach(PIN_SERVO_PY, 500, 2400);
  vaneNY.setPeriodHertz(50); vaneNY.attach(PIN_SERVO_NY, 500, 2400);
  setVanes(0, 0, 0, 0);

  if (!mpu.begin()) {
    Serial.println("ERROR: MPU6050 not found");
    while (1) { tone(PIN_BUZZER, 1000, 200); delay(500); }
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

  if (!bmp.begin(0x76) && !bmp.begin(0x77)) {
    Serial.println("ERROR: BMP280 not found");
    while (1) { tone(PIN_BUZZER, 1500, 200); delay(500); }
  }

  float pSum = 0;
  for (int i = 0; i < 50; i++) {
    pSum += bmp.readPressure() / 100.0;
    delay(20);
  }
  groundPressure = pSum / 50.0;

  Serial.println("READY");
  tone(PIN_BUZZER, 2000, 300);
  lastLoopUs = micros();
  stateStartMs = millis();
}

void loop() {
  unsigned long nowUs = micros();
  float dt = (nowUs - lastLoopUs) / 1e6;
  if (dt < 0.01) return;
  lastLoopUs = nowUs;

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float rawAlt = bmp.readAltitude(groundPressure);
  altitude = 0.85 * altitude + 0.15 * rawAlt;
  float rawVel = (altitude - prevAltitude) / dt;
  vertVel = 0.80 * vertVel + 0.20 * rawVel;
  prevAltitude = altitude;

  float gx = g.gyro.x * 57.2958;
  float gy = g.gyro.y * 57.2958;
  float gz = g.gyro.z * 57.2958;

  if (state != IDLE && state != LANDED) {
    pitch += gx * dt;
    yaw   += gy * dt;
    roll  += gz * dt;
  }

  float totalAccel = sqrt(a.acceleration.x * a.acceleration.x +
                          a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z);

  switch (state) {
    case IDLE:
      setVanes(0, 0, 0, 0);
      if (totalAccel > LAUNCH_ACCEL_THRESHOLD) {
        pitch = yaw = roll = 0.0;
        changeState(LAUNCH);
      }
      break;

    case LAUNCH:
      runAttitudeControl(gx, gy, gz, 0.0);
      if ((millis() - stateStartMs) > 400 && totalAccel < BURNOUT_ACCEL_THRESHOLD) {
        changeState(COAST_EJECT);
        digitalWrite(PIN_PYRO_EJECT, HIGH);
        ejectFiredMs = millis();
      }
      break;

    case COAST_EJECT:
      setVanes(0, 0, 0, 0);
      if (millis() - ejectFiredMs > 500) digitalWrite(PIN_PYRO_EJECT, LOW);
      if (vertVel < -0.5) changeState(DESCENT);
      break;

    case DESCENT: {
      setVanes(0, 0, 0, 0);
      float stopDist = (vertVel * vertVel) / (2.0 * EXPECTED_LANDING_ACCEL);
      if (altitude <= stopDist * IGNITION_SAFETY_MARGIN && altitude > 1.0) {
        changeState(LANDING_BURN);
        digitalWrite(PIN_PYRO_LAND, HIGH);
      }
      break;
    }

    case LANDING_BURN: {
      if ((millis() - stateStartMs) > 600) digitalWrite(PIN_PYRO_LAND, LOW);
      float targetVel = -sqrt(max(0.0f, 2.0f * (EXPECTED_LANDING_ACCEL * 0.7f) * max(0.0f, altitude)));
      targetVel = min(targetVel, -0.5f);
      float pinch = constrain(Kp_vel * (vertVel - targetVel), 0.0, 15.0);
      runAttitudeControl(gx, gy, gz, pinch);

      if (altitude < LANDED_ALT_THRESHOLD && abs(vertVel) < LANDED_VEL_THRESHOLD &&
          (millis() - stateStartMs) > 1000) {
        changeState(LANDED);
      }
      break;
    }

    case LANDED:
      setVanes(0, 0, 0, 0);
      digitalWrite(PIN_PYRO_EJECT, LOW);
      digitalWrite(PIN_PYRO_LAND,  LOW);
      digitalWrite(PIN_LED, (millis() / 500) % 2);
      break;
  }

  Serial.print(millis()); Serial.print(",");
  Serial.print(state);    Serial.print(",");
  Serial.print(altitude); Serial.print(",");
  Serial.print(vertVel);  Serial.print(",");
  Serial.print(pitch);    Serial.print(",");
  Serial.println(yaw);
}

void runAttitudeControl(float gx, float gy, float gz, float pinchDeg) {
  float pitchCmd = -(Kp_att * pitch + Kd_att * gx);
  float yawCmd   = -(Kp_att * yaw   + Kd_att * gy);
  float rollCmd  = -(Kp_rol * roll  + Kd_rol * gz);

  setVanes(
    yawCmd   + rollCmd + pinchDeg,
    -yawCmd  + rollCmd + pinchDeg,
    pitchCmd + rollCmd + pinchDeg,
    -pitchCmd + rollCmd + pinchDeg
  );
}

void setVanes(float dPX, float dNX, float dPY, float dNY) {
  vanePX.write(constrain(SERVO_CENTER_PX + dPX, SERVO_CENTER_PX - MAX_VANE_DEFLECT, SERVO_CENTER_PX + MAX_VANE_DEFLECT));
  vaneNX.write(constrain(SERVO_CENTER_NX + dNX, SERVO_CENTER_NX - MAX_VANE_DEFLECT, SERVO_CENTER_NX + MAX_VANE_DEFLECT));
  vanePY.write(constrain(SERVO_CENTER_PY + dPY, SERVO_CENTER_PY - MAX_VANE_DEFLECT, SERVO_CENTER_PY + MAX_VANE_DEFLECT));
  vaneNY.write(constrain(SERVO_CENTER_NY + dNY, SERVO_CENTER_NY - MAX_VANE_DEFLECT, SERVO_CENTER_NY + MAX_VANE_DEFLECT));
}

void changeState(FlightState next) {
  state = next;
  stateStartMs = millis();
  Serial.print("STATE -> "); Serial.println(next);
}
