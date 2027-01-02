#ifndef DRIVE_MATH_H
#define DRIVE_MATH_H

//Drive control math with no Arduino dependencies, so tests/drive_math_test.cpp can run it on a PC.

#include <stdint.h>
#include <math.h>

//Stop if no cmd_vel message arrives for this long. The sender must repeat its command faster than this.
#define CMD_VEL_TIMEOUT_MS          500

//Motor command limits, in SabertoothSimplified units (-127 to 127)
#define FEED_FWD_PERCENT            0.8
#define SABER_CMD_DEAD_ZONE         14
#define MAX_SABER_CMD               120

//Below this wheel speed the dead zone offset is scaled down, so it doesn't jump as a wheel changes direction
#define DEAD_ZONE_BLEND_MS          0.05

//Wheel speed loops
#define BASE_DRIVE_PGAIN            120.0
#define BASE_DRIVE_IGAIN            500.0
#define BASE_DRIVE_DGAIN            0.0

//How fast the commanded speed may change, so the robot pulls away smoothly. Stopping is not limited.
#define MAX_LINEAR_ACCEL            0.6     //m/s per second
#define MAX_ANGULAR_ACCEL           3.0     //rad/s per second

//Share of each new encoder reading used in the speed estimate. An encoder gives about 180 counts per reading at
//0.3 m/s, so it needs little smoothing, and more smoothing delays the speed loops until they overshoot.
#define VELOCITY_FILTER_GAIN        0.5

//Turn rate loop. Set both gains to 0 to turn it off. The trim limit bounds what a bad gyro can do.
#define YAW_RATE_PGAIN              0.5
#define YAW_RATE_IGAIN              1.0
#define YAW_RATE_MAX_TRIM           0.8     //rad/s

#define ZERO_CMD                    0.0001

inline float ClampFloat( float Value, float Limit )
{
  if (Value > Limit) return Limit;
  if (Value < -Limit) return -Limit;
  return Value;
}

//Move from Current toward Target by at most MaxStep
inline float RampToward( float Current, float Target, float MaxStep )
{
  return Current + ClampFloat(Target - Current, MaxStep);
}

inline bool IsZeroCmd( float Cmd )
{
  return (Cmd > -ZERO_CMD) && (Cmd < ZERO_CMD);
}

inline float DistanceM( float dX, float dY )
{
  return sqrt(dX * dX + dY * dY);
}

//Unsigned subtraction keeps this correct when millis() rolls over
inline bool CmdVelTimedOut( unsigned long NowMs, unsigned long LastCmdMs )
{
  return (NowMs - LastCmdMs) > CMD_VEL_TIMEOUT_MS;
}

//Feedforward for a wheel speed in m/s, with an offset to overcome the drive's dead zone
inline float FeedForwardCmd( float WheelVelocityMs )
{
  float Offset = ClampFloat(WheelVelocityMs / DEAD_ZONE_BLEND_MS, 1.0) * SABER_CMD_DEAD_ZONE;
  return FEED_FWD_PERCENT * (WheelVelocityMs * 100) + Offset;
}

//Add and limit in float. Narrowing to int8_t before limiting can wrap and reverse the motor.
inline int8_t CombineSaberCmd( float PidCmd, float FeedFwdCmd )
{
  return (int8_t)ClampFloat(PidCmd + FeedFwdCmd, MAX_SABER_CMD);
}

//Returns the turn rate to send to the wheels so the measured rate follows the commanded one.
//Integral is owned by the caller and is cleared whenever the robot is commanded to stop.
inline float YawRateControl( float LinearCmdMs, float YawCmd, float YawMeasured, float DtSec, float &Integral )
{
  if (IsZeroCmd(LinearCmdMs) && IsZeroCmd(YawCmd))
  {
    Integral = 0;
    return 0;
  }

  float Error = YawCmd - YawMeasured;
  Integral = ClampFloat(Integral + YAW_RATE_IGAIN * Error * DtSec, YAW_RATE_MAX_TRIM);
  return YawCmd + ClampFloat(YAW_RATE_PGAIN * Error + Integral, YAW_RATE_MAX_TRIM);
}

#endif
