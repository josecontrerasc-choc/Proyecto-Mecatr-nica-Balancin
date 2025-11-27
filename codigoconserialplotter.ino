#include <AccelStepper.h>
#include <Wire.h>
#include <PID_v1.h>
#include <math.h>

// ====================================================================
// 1. CONFIGURACIÓN GENERAL
// ====================================================================
const int ADXL345 = 0x53;
const float SCALE_FACTOR = 250.0;

const unsigned long CAL_TIME_MS = 3000;
float angle_offset = 0.0;

// ====================================================================
// 2. PINES MOTORES
// ====================================================================
const int MI_DIR_PIN = 8;
const int MI_STP_PIN = 9;
const int MI_EN_PIN = 10;

const int MD_DIR_PIN = 5;
const int MD_STP_PIN = 6;
const int MD_EN_PIN = 7;

AccelStepper motorL(AccelStepper::DRIVER, MI_STP_PIN, MI_DIR_PIN);
AccelStepper motorR(AccelStepper::DRIVER, MD_STP_PIN, MD_DIR_PIN);

// ====================================================================
// 3. AJUSTES DE MOVIMIENTO (1 RPS Máximo)
// ====================================================================

// 1 RPS = 1600 pasos/s → 1600/250 loops ≈ 6.4 pasos/loop
const float DIST_FACTOR = 0.064;   // ⭐ NUEVO

#define MOTOR_L_POLARITY +1
#define MOTOR_R_POLARITY -1  // invertido

// relación ángulo → pasos
const float K_ANGLE = 0.8;   // ⭐ NUEVO (pasos por grado)

const long MIN_MOVE_STEPS = 1;

const float ANGLE_LIMIT_FORWARD  = 12;
const float ANGLE_LIMIT_BACKWARD = -10;
const float ANGLE_BOOST_START    = 7.0;

const unsigned long RECOVERY_TIME_MS = 5000;

// ====================================================================
// 4. PID
// ====================================================================
double Kp = 3.5;
double Ki = 0.0;
double Kd = 0.18;

double Input, Output, Setpoint;

PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

// ====================================================================
// 5. SENSORES
// ====================================================================
float readAngleRaw() {
  int16_t X_out, Y_out, Z_out;

  Wire.beginTransmission(ADXL345);
  Wire.write(0x32);
  Wire.endTransmission(false);
  Wire.requestFrom(ADXL345, 6, true);

  X_out = (Wire.read() | Wire.read() << 8);
  Y_out = (Wire.read() | Wire.read() << 8);
  Z_out = (Wire.read() | Wire.read() << 8);

  float Xg = X_out / SCALE_FACTOR;
  float Yg = Y_out / SCALE_FACTOR;
  float Zg = Z_out / SCALE_FACTOR;

  float angleRad = atan2(Zg, Yg);
  return angleRad * 180.0 / PI;
}

void calibrateAngle() {
  Serial.println("Calibrando ángulo por 3 segundos...");
  unsigned long t0 = millis();

  float sum = 0;
  long count = 0;

  while (millis() - t0 < CAL_TIME_MS) {
    sum += readAngleRaw();
    count++;
    delay(5);
  }

  angle_offset = sum / count;

  Serial.print("Offset calibrado: ");
  Serial.println(angle_offset);
}

// ====================================================================
// 6. MOTORES
// ====================================================================
void moveBalanced(long steps) {
  long Ls = steps * MOTOR_L_POLARITY;
  long Rs = steps * MOTOR_R_POLARITY;

  motorL.move(Ls);
  motorR.move(Rs);

  while (motorL.distanceToGo() != 0 || motorR.distanceToGo() != 0) {
    motorL.run();
    motorR.run();
  }
}

// ====================================================================
// 7. RECUPERACIÓN
// ====================================================================
void attemptRecovery(float angle) {
  Serial.println("⚠ Intentando recuperar...");

  unsigned long t0 = millis();

  while (millis() - t0 < RECOVERY_TIME_MS) {

    float ang = readAngleRaw() - angle_offset;

    if (ang < ANGLE_LIMIT_FORWARD && ang > ANGLE_LIMIT_BACKWARD) {
      Serial.println("✔ Recuperado");
      return;
    }

    long corr = 60;
    if (ang > 0) corr = -60;

    moveBalanced(corr);
  }

  Serial.println("❌ No se pudo recuperar. Drivers OFF");
  digitalWrite(MI_EN_PIN, HIGH);
  digitalWrite(MD_EN_PIN, HIGH);
}

// ====================================================================
// 8. SETUP
// ====================================================================
void setup() {
  Serial.begin(9600);
  Wire.begin();

  pinMode(MI_EN_PIN, OUTPUT);
  pinMode(MD_EN_PIN, OUTPUT);
  digitalWrite(MI_EN_PIN, LOW);
  digitalWrite(MD_EN_PIN, LOW);

  motorL.setMaxSpeed(1600);
  motorR.setMaxSpeed(1600);
  motorL.setAcceleration(3000);
  motorR.setAcceleration(3000);

  calibrateAngle();

  Setpoint = 0.0;
  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(-100, 100);

  Serial.println("Sistema listo.");
}

// ====================================================================
// 9. LOOP PRINCIPAL
// ====================================================================
void loop() {

  float raw = readAngleRaw();
  float angle = raw - angle_offset;
  Input = angle;

  if (angle > ANGLE_LIMIT_FORWARD || angle < ANGLE_LIMIT_BACKWARD) {
    attemptRecovery(angle);
    return;
  }

  myPID.Compute();

  double out = Output;

  // BOOST suave
  if (fabs(angle) > ANGLE_BOOST_START) {
    float maxA = (angle > 0 ? ANGLE_LIMIT_FORWARD : fabs(ANGLE_LIMIT_BACKWARD));
    float rng = maxA - ANGLE_BOOST_START;
    float lvl = (fabs(angle) - ANGLE_BOOST_START) / rng;
    out *= (1.0 + lvl * 0.4);
  }

  // ⭐ NUEVO: pasos desde el ángulo
  long stepsAngle = K_ANGLE * angle;

  // ⭐ NUEVO: pasos desde PID → 1 RPS máximo
  long stepsPID = (long)(out * DIST_FACTOR);

  long steps = stepsAngle + stepsPID;

  if (abs(steps) < MIN_MOVE_STEPS) steps = 0;

  if (steps != 0)
    moveBalanced(steps);

  Serial.print(angle);
  Serial.print(",");
  Serial.println(Output);
}
