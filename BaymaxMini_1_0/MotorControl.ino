#include <Arduino.h>

/*********************************************************
*  Motor control software to drive front end and calculate position and velocity
*  information from quad encoders.
*
*  By: Ryan Hamor
*  Data: 1/5/2016
***********************************************************/

//Includes
#include "DriveMath.h"

//Define constant motor hardware parameters
#define ENCODER_PPR                 400
#define MOTOR_GEAR_RATION           30
#define ENCODER_PULSE_PER_METER     30641
#define WHEEL_BASE_IN_M             0.250
#define WHEEL_RADIUS_M              0.060
#define BASE_DRIVE_MAX              80.0
#define BASE_DRIVE_MIN              -80.0
#define BASE_DRIVE_TS_MS            40

/***********************************************************************************************
*
*  initMotorControl()
*
*  Description: Function to initialize motor control PID Loops and other misc
*
***********************************************************************************************/
void initMotorControl()
{
  //Setup the PID parameters for the right and left drives
  g_RightSidePID.SetMode(MANUAL);
  g_RightSidePID.SetOutputLimits(BASE_DRIVE_MIN, BASE_DRIVE_MAX);
  g_RightSidePID.SetTunings(BASE_DRIVE_PGAIN, BASE_DRIVE_IGAIN, BASE_DRIVE_DGAIN);
  g_RightSidePID.SetSampleTime(BASE_DRIVE_TS_MS);

  g_LeftSidePID.SetMode(MANUAL);
  g_LeftSidePID.SetOutputLimits(BASE_DRIVE_MIN, BASE_DRIVE_MAX);
  g_LeftSidePID.SetTunings(BASE_DRIVE_PGAIN, BASE_DRIVE_IGAIN, BASE_DRIVE_DGAIN);
  g_LeftSidePID.SetSampleTime(BASE_DRIVE_TS_MS);

}

void readEncoderTest()
{

  //Serial.print("Right Wheel Position: ");Serial.print(rightFrontWheelEncoder.read());
 //Serial.print("\tLeft Wheel Position: ");Serial.println(leftFrontWheelEncoder.read());

}

void calculateVelAndPos(unsigned long tasktime)
{

  //Use the measured time, because a late task has collected more counts than its nominal interval suggests.
  //The scheduler runs missed tasks back to back, so skip those and let the counts build up for the next one.
  static unsigned long LastUs = 0;
  unsigned long NowUs = micros();
  float f32_tasktime = (NowUs - LastUs) / 1000000.0;
  if (f32_tasktime < tasktime / 2000.0) return;
  LastUs = NowUs;

  float leftEncoderCnts = (float)leftFrontWheelEncoder.read();
  float rightEncoderCnts = (float)rightFrontWheelEncoder.read();

  (void) calcPosition(leftEncoderCnts, rightEncoderCnts);

  //Filtered speeds from the last reading
  static float leftFiltered_RPM = 0;
  static float rightFiltered_RPM = 0;

  //Calc M-method velocities. Note: we have zeroed out encoder reads each time so no need to subtract.
  leftMotor_RPM = (60 * leftEncoderCnts) / (ENCODER_PPR * f32_tasktime);
  rightMotor_RPM = (60 * rightEncoderCnts) / (ENCODER_PPR * f32_tasktime);

  //Smooth lightly
  leftFiltered_RPM += VELOCITY_FILTER_GAIN * (leftMotor_RPM - leftFiltered_RPM);
  rightFiltered_RPM += VELOCITY_FILTER_GAIN * (rightMotor_RPM - rightFiltered_RPM);

  leftMotor_RPM = leftFiltered_RPM;
  rightMotor_RPM = rightFiltered_RPM;

  g_rightVelocity_ms = (double)((rightMotor_RPM * ENCODER_PPR) / 60) / ENCODER_PULSE_PER_METER;
  g_leftVelocity_ms = (double)((leftMotor_RPM * ENCODER_PPR) / 60) / ENCODER_PULSE_PER_METER;

  (void) updateXYVelocityEstimate();

  //Reset Encoders for next read
  rightFrontWheelEncoder.write(0);
  leftFrontWheelEncoder.write(0);

}

/*********************************************************************************************
*
* Description: This function updates an estimated x and y for the base unit.
*
*********************************************************************************************/
void calcPosition(float leftCnts, float rightCnts)
{
  float leftMeters = leftCnts/ENCODER_PULSE_PER_METER;
  float rightMeters = rightCnts/ENCODER_PULSE_PER_METER;
  float avgMeters = (leftMeters + rightMeters) * 0.5;

  g_xPos_m += avgMeters * cos(g_theta_rad);
  g_yPos_m += avgMeters * sin(g_theta_rad);
}

/*********************************************************************************************
*
* Description: This function updates an estimated x and y velocity for the base unit.
*
*********************************************************************************************/
void updateXYVelocityEstimate()
{
  float avgVelocityMS = (g_rightVelocity_ms + g_leftVelocity_ms) * 0.5;

  g_xVel_ms = avgVelocityMS * cos(g_theta_rad);
  g_yVel_ms = avgVelocityMS * sin(g_theta_rad);
  
}

/*********************************************************************************************
*
* DriveControl_Step
*
* Desc: This function when called computes the new base drive commands for left and right drives.
*
**********************************************************************************************/
void DriveControl_Step()
{

  static float YawRateIntegral = 0;
  static float LinearCmd = 0;
  static float AngularCmd = 0;

  //IMU lost, or commanded to stop: no power at all, and forget what the speed loops had built up. Otherwise a wheel nudged
  //by hand, or the tail of the last stop, leaves a small command that never goes away and a wheel can creep.
  if ( g_ImuFailed || ( IsZeroCmd( g_LinearVelocityChecked ) && IsZeroCmd( g_AngularVelocityChecked ) ) )
  {
    YawRateIntegral = 0;
    LinearCmd = 0;
    AngularCmd = 0;
    g_LeftSidePID.SetMode(MANUAL);
    g_RightSidePID.SetMode(MANUAL);
    g_leftDriveSaberCmd = 0;
    g_rightDriveSaberCmd = 0;
    g_leftDriveVelocityCmd_ms = 0;
    g_rightDriveVelocityCmd_ms = 0;
    g_LeftDriveFeedFwdCmd = 0;
    g_RightDriveFeedFwdCmd = 0;
    ST.motor(1, 0);
    ST.motor(2, 0);
    return;
  }

  //Switching back from manual starts the speed loops from zero
  g_LeftSidePID.SetMode(AUTOMATIC);
  g_RightSidePID.SetMode(AUTOMATIC);

  LinearCmd = RampToward( LinearCmd, g_LinearVelocityChecked, MAX_LINEAR_ACCEL * BASE_DRIVE_TS_MS / 1000.0 );
  AngularCmd = RampToward( AngularCmd, g_AngularVelocityChecked, MAX_ANGULAR_ACCEL * BASE_DRIVE_TS_MS / 1000.0 );

  //Trim the commanded turn rate using the gyro
  float YawRateCmd = YawRateControl( LinearCmd, AngularCmd, g_vTheta_rad_sec,
                                     BASE_DRIVE_TS_MS / 1000.0, YawRateIntegral );

  //Compute new setpoints
  g_rightDriveVelocityCmd_ms = (LinearCmd + YawRateCmd * WHEEL_BASE_IN_M / 2.0); // WHEEL_RADIUS_M;
  g_leftDriveVelocityCmd_ms = (LinearCmd - YawRateCmd * WHEEL_BASE_IN_M / 2.0); // WHEEL_RADIUS_M;

  //Compute feedforward command
  g_RightDriveFeedFwdCmd = FeedForwardCmd( g_rightDriveVelocityCmd_ms );
  g_LeftDriveFeedFwdCmd = FeedForwardCmd( g_leftDriveVelocityCmd_ms );

  g_LeftSidePID.Compute();
  g_RightSidePID.Compute();

  int8_t RightMotorCmd = CombineSaberCmd( g_rightDriveSaberCmd, g_RightDriveFeedFwdCmd );
  int8_t LeftMotorCmd = CombineSaberCmd( g_leftDriveSaberCmd, g_LeftDriveFeedFwdCmd );

  //Output Final Commands to Saber motor controller
  ST.motor(1, RightMotorCmd);
  ST.motor(2, LeftMotorCmd);

}
