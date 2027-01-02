/* PC test for the drive math. From the repo root:
 *
 *   g++ -std=c++11 -DARDUINO=100 -Itests/stub -Ilibraries/Arduino_PID -IBaymaxMini_1_0 \
 *       tests/drive_math_test.cpp libraries/Arduino_PID/PID_v1.cpp -o /tmp/drive_math_test && /tmp/drive_math_test
 *
 * The robot model is a rough guess (see Robot below). It checks signs, limits and basic stability.
 * It does not replace tuning on the real robot.
 */
#include <math.h>
#include <stdio.h>
#include "DriveMath.h"
#include "PID_v1.h"

static unsigned long g_now = 0;
unsigned long millis() { return g_now; }

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)

//Same gains and track width as MotorControl.ino
struct Robot
{
  double vR, vL, outR, outL, setR, setL;
  float integral, yaw;
  PID right, left;

  Robot() : vR(0), vL(0), outR(0), outL(0), setR(0), setL(0), integral(0), yaw(0),
            right(&vR, &outR, &setR, BASE_DRIVE_PGAIN, BASE_DRIVE_IGAIN, 0, DIRECT), left(&vL, &outL, &setL, BASE_DRIVE_PGAIN, BASE_DRIVE_IGAIN, 0, DIRECT)
  {
    PID *pids[] = { &right, &left };
    for (PID *pid : pids) { pid->SetOutputLimits(-80, 80); pid->SetSampleTime(40); pid->SetMode(AUTOMATIC); }
  }

  //Wheel: 1.25 m/s at full command, 0.15 s lag, 10 counts of friction
  static double wheel(double v, int cmd)
  {
    double drive = fabs((double)cmd) <= 10 ? 0 : (cmd > 0 ? cmd - 10 : cmd + 10);
    return v + (drive / 117.0 * 1.25 - v) * 0.04 / 0.15;
  }

  //slip: how much of the wheel speed difference becomes turning
  void run(float lin, float ang, double seconds, double slip, int gyroSign = 1, float drift = 0)
  {
    for (int i = 0; i < seconds / 0.04; i++)
    {
      g_now += 40;
      float cmd = YawRateControl(lin, ang, gyroSign * yaw, 0.04, integral);
      setR = lin + cmd * 0.125;
      setL = lin - cmd * 0.125;
      right.Compute();
      left.Compute();
      vR = wheel(vR, CombineSaberCmd(outR, FeedForwardCmd(setR)));
      vL = wheel(vL, CombineSaberCmd(outL, FeedForwardCmd(setL)));
      yaw = (vR - vL) / 0.25 * slip + drift;
    }
  }
};

int main()
{
  //Timeout, including across the millis() rollover
  CHECK(!CmdVelTimedOut(1500, 1000));
  CHECK(CmdVelTimedOut(1501, 1000));
  CHECK(!CmdVelTimedOut(100, (unsigned long)-100));
  CHECK(CmdVelTimedOut(500, (unsigned long)-100));

  //Distance counts travel in any direction, not only along x
  CHECK(fabs(DistanceM(0, -0.25) - 0.25) < 0.001);
  CHECK(fabs(DistanceM(0.3, 0.4) - 0.5) < 0.001);

  //The old code sent -120 for the first of these
  CHECK(CombineSaberCmd(80, 56) == 120);
  CHECK(CombineSaberCmd(-80, -56) == -120);
  CHECK(CombineSaberCmd(10, -30) == -20);

  CHECK(fabs(RampToward(0, 0.3, 0.024) - 0.024) < 1e-6);
  CHECK(fabs(RampToward(0.1, -0.3, 0.024) - 0.076) < 1e-6);
  CHECK(fabs(RampToward(0.29, 0.3, 0.024) - 0.3) < 1e-6);

  //Feedforward keeps the sign of the command and has no jump at zero
  CHECK(FeedForwardCmd(0) == 0);
  CHECK(fabs(FeedForwardCmd(0.001)) < 1);
  CHECK(fabs(FeedForwardCmd(0.2) - 16 - SABER_CMD_DEAD_ZONE) < 0.01);
  CHECK(fabs(FeedForwardCmd(-0.2) + 16 + SABER_CMD_DEAD_ZONE) < 0.01);

  //A stop command gives exactly zero and clears the integral, even if the robot is being turned by hand
  float integral = 0.5;
  CHECK(YawRateControl(0, 0, 2, 0.04, integral) == 0 && integral == 0);

  //Turn rate is reached with and without wheel slip, including slow turns the old 0.2 m/s minimum distorted
  double slips[] = { 1.0, 0.6 };
  float yaws[] = { 0.3, 1.0, -1.0 };
  for (double slip : slips)
    for (float w : yaws)
    {
      Robot r;
      r.run(0.2, w, 8, slip);
      printf("slip %.1f  commanded %+.2f rad/s  got %+.2f\n", slip, w, r.yaw);
      CHECK(fabs(r.yaw - w) < 0.05);
      r.run(0, 0, 3, slip);
      CHECK(fabs(r.vR) < 0.02 && fabs(r.vL) < 0.02);
    }

  //Drives straight against a steady pull to one side
  Robot pull;
  pull.run(0.3, 0, 8, 0.6, 1, 0.2);
  CHECK(fabs(pull.yaw) < 0.03);

  //A backwards gyro makes the robot veer, but only up to the trim limit
  Robot backwards;
  backwards.run(0.3, 0, 20, 1.0, -1, 0.05);
  printf("backwards gyro: veers at %+.2f rad/s\n", backwards.yaw);
  CHECK(fabs(backwards.yaw) < YAW_RATE_MAX_TRIM + 0.1);

  printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures != 0;
}
