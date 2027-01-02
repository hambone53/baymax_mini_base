/* BenchTest - check motors, encoders, IR sensors and gyro from the Serial Monitor.
 *
 * Load this before the main firmware. It has no speed control, no edge avoidance and no ROS, so a motor
 * only turns when you ask it to. Keep the wheels off the ground, except for the turn test (t).
 *
 * Serial Monitor: 115200 baud. Commands:
 *   1  right side forward      2  right side backward
 *   3  left side forward       4  left side backward
 *   t  turn test, on the floor: turns left in place while power steps up, and prints what moves
 *   s  show the sensors        +/-  change motor power
 *   anything else stops the motors
 *
 * Each run lasts 2 seconds. Pins match BaymaxMini_1_0.
 */
#include <SabertoothSimplified.h>
#define ENCODER_USE_INTERRUPTS
#include <Encoder.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

#define RUN_MS      2000
#define POWER_STEP  5
#define MAX_POWER   60      //out of 127
#define MIN_COUNTS  200     //fewer than this in a run means the encoder saw nothing useful

//Turn test: hold each power for a moment, step up, and stop once the robot is clearly turning
#define TURN_FIRST_POWER  30
#define TURN_LAST_POWER   110
#define TURN_POWER_STEP   10
#define TURN_STEP_MS      700
#define TURN_SAMPLE_MS    100
#define TURN_ENOUGH_DPS   60

SabertoothSimplified ST;
Encoder rightEncoder(2, 4);
Encoder leftEncoder(3, 5);
Adafruit_BNO055 bno = Adafruit_BNO055();

int power = 25;
bool imuFound = false;
bool showSensors = false;
int runMotor = 0;           //0 = stopped, 1 = right, 2 = left
int runDirection = 1;
unsigned long runStartMs = 0;
unsigned long lastSensorMs = 0;

void stopMotors()
{
  ST.motor(1, 0);
  ST.motor(2, 0);
}

void startRun(int motor, int direction)
{
  rightEncoder.write(0);
  leftEncoder.write(0);
  runMotor = motor;
  runDirection = direction;
  runStartMs = millis();
  Serial.print(motor == 1 ? F("RIGHT ") : F("LEFT "));
  Serial.println(direction > 0 ? F("forward...") : F("backward..."));
  ST.motor(motor, direction * power);
}

void finishRun()
{
  stopMotors();
  long right = rightEncoder.read();
  long left = leftEncoder.read();
  long driven = (runMotor == 1 ? right : left) * runDirection;
  long other = runMotor == 1 ? left : right;

  Serial.print(F("  encoder counts: right "));
  Serial.print(right);
  Serial.print(F(", left "));
  Serial.println(left);

  if (driven > MIN_COUNTS)
    Serial.println(F("  OK: encoder direction matches"));
  else if (driven < -MIN_COUNTS)
    Serial.println(F("  PROBLEM: encoder counts the wrong way. Do not load the main firmware yet."));
  else if (abs(other) > MIN_COUNTS)
    Serial.println(F("  PROBLEM: the other side's encoder moved. Left and right are swapped."));
  else
    Serial.println(F("  PROBLEM: no encoder movement. If the wheel turned, check the encoder. If not, check the motor."));
  runMotor = 0;
}

//Power is fixed within each step, so any pulsing here is not caused by speed control
void turnTest()
{
  if (!imuFound) { Serial.println(F("turn test needs the IMU")); return; }
  Serial.println(F("TURN TEST, left. Any key stops. Columns: power, turn rate deg/s, right and left counts per 0.1 s"));
  for (int p = TURN_FIRST_POWER; p <= TURN_LAST_POWER; p += TURN_POWER_STEP)
  {
    ST.motor(1, p);
    ST.motor(2, -p);
    float total = 0;
    int samples = 0;
    for (unsigned long start = millis(); millis() - start < TURN_STEP_MS; )
    {
      rightEncoder.write(0);
      leftEncoder.write(0);
      for (unsigned long sample = millis(); millis() - sample < TURN_SAMPLE_MS; )
      {
        if (Serial.available())
        {
          stopMotors();
          while (Serial.available()) Serial.read();
          Serial.println(F("  stopped early"));
          return;
        }
      }
      float rate = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE).z();
      if (Wire.getWireTimeoutFlag())
      {
        stopMotors();
        Wire.clearWireTimeoutFlag();
        Serial.println(F("  PROBLEM: the IMU stopped answering, so the motors were stopped"));
        return;
      }
      total += rate;
      samples++;
      Serial.print(p);
      Serial.print('\t');
      Serial.print(rate, 0);
      Serial.print('\t');
      Serial.print(rightEncoder.read());
      Serial.print('\t');
      Serial.println(leftEncoder.read());
    }
    if (total / samples > TURN_ENOUGH_DPS) break;
  }
  stopMotors();
  Serial.println(F("  turn test done"));
}

void printIR(int pin)
{
  int raw = analogRead(pin);
  if (raw < 4) { Serial.print(F("no reading")); return; }
  float cm = 6787.0 / (raw - 3.0) - 4.0;    //same formula as the main firmware
  Serial.print(cm, 0);
  Serial.print(cm > 0 && cm < 15 ? F(" cm (ok)") : F(" cm (too far, main firmware will not drive)"));
}

void printSensors()
{
  Serial.print(F("front IR "));
  printIR(0);
  Serial.print(F(" | rear IR "));
  printIR(1);
  Serial.print(F(" | turn rate "));
  if (imuFound)
  {
    Serial.print(bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE).z(), 0);
    Serial.print(F(" deg/s"));
  }
  else
    Serial.print(F("NO IMU"));
  Serial.print(F(" | encoders right "));
  Serial.print(rightEncoder.read());
  Serial.print(F(" left "));
  Serial.println(leftEncoder.read());
}

void setup()
{
  SabertoothTXPinSerial.begin(19200);
  stopMotors();
  Serial.begin(115200);
  Serial.println(F("BenchTest. Wheels off the ground."));
  imuFound = bno.begin(bno.OPERATION_MODE_IMUPLUS);
  Wire.setWireTimeout(10000, true);           //noise on the IMU wires must not hang the Mega with a motor running
  Serial.println(imuFound ? F("IMU found") : F("PROBLEM: IMU not found. The main firmware will not start without it."));
  Serial.println(F("1/2 right fwd/back, 3/4 left fwd/back, t turn test on the floor, s sensors, +/- power, anything else stops"));
}

void loop()
{
  if (Serial.available())
  {
    char c = Serial.read();
    if (c == '\n' || c == '\r') return;     //sent by the Serial Monitor after each command

    if (runMotor) Serial.println(F("  stopped early"));
    runMotor = 0;
    stopMotors();
    bool wasShowing = showSensors;
    showSensors = false;

    if (c == '1') startRun(1, 1);
    else if (c == '2') startRun(1, -1);
    else if (c == '3') startRun(2, 1);
    else if (c == '4') startRun(2, -1);
    else if (c == 't')
    {
      delay(20);                              //let the line ending arrive, then ignore it
      while (Serial.available()) Serial.read();
      turnTest();
    }
    else if (c == 's') showSensors = !wasShowing;
    else if (c == '+' || c == '-')
    {
      power = constrain(power + (c == '+' ? POWER_STEP : -POWER_STEP), POWER_STEP, MAX_POWER);
      Serial.print(F("power "));
      Serial.print(power);
      Serial.println(F(" of 127"));
    }
    else Serial.println(F("stopped"));
  }

  if (runMotor && millis() - runStartMs >= RUN_MS) finishRun();

  if (showSensors && millis() - lastSensorMs >= 300)
  {
    lastSensorMs = millis();
    printSensors();
  }
}
