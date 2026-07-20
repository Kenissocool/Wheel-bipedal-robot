/*
 * pid.h
 *
 *  Created on: Oct 15, 2025
 *      Author: USER
 */

#ifndef INC_PID_H_
#define INC_PID_H_

#include <stdint.h> 

#define PI_VEL_LPF_ALPHA 0.2        // Low-pass filter for PI output
#define PI_WHEEL_INPUT_LIMIT 260.0        // Maximum input RPM
#define PI_WHEEL_OUTPUT_MAX 330.0         // Maximum output
#define PI_WHEEL_OUTPUT_MIN -330.0        // Minimum output
#define PI_WHEEL_INTEGRAL_MAX 10000.0      // Integral windup limit
#define PI_WHEEL_INTEGRAL_MIN -10000.0     // Integral windup limit

#define PI_ROBOT_INPUT_LIMIT 500.0
#define PI_ROBOT_OUTPUT_MAX 20.0		// degree (tilt setpoint limit)
#define PI_ROBOT_OUTPUT_MIN -20.0		// degree (tilt setpoint limit)
#define PI_ROBOT_OUTPUT_SCALE 0.001		// scale factor on PID_robot() output (was hardcoded 0.05)
#define PI_ROBOT_INTEGRAL_MAX 10000.0      // Integral windup limit
#define PI_ROBOT_INTEGRAL_MIN -10000.0     // Integral windup limit

#define BALANCE_INTEGRAL_MAX 250.0          // Balance integral windup limit (very small)
#define BALANCE_INTEGRAL_MIN -250.0         // Balance integral windup limit (very small)


#define PD_LEG_POS_MAX   0.07     // Maximum input RPM
#define PD_LEG_POS_MIN   0.15      // Maximum output

/* Leg leveling PID limits */
#define LEG_LEVEL_DELTA_H_MAX   0.030    // max height compensation ±30mm
#define LEG_LEVEL_INTEGRAL_MAX  500.0    // integral windup limit
#define LEG_LEVEL_INTEGRAL_MIN -500.0

/* Balance PID gains (tunable) */
extern volatile double Balance_Kp;
extern volatile double Balance_Kd;
extern volatile double Balance_Ki;

/* Leg leveling PID gains (tunable at runtime) */
extern volatile double Leg_Level_Kp;
extern volatile double Leg_Level_Ki;
extern volatile double Leg_Level_Kd;

/* Function prototypes */
int16_t Balance_PID(float Angle_setpoint, float Angle, float Gyro, double *integral_error);
double PI_each_wheel(double target_rpm, double acc_rpm, double kp, double ki, double *integral_error);
double PID_robot(double target_rpm, double current_rpm, double kp, double ki, double kd, double *integral_error, double *previous_error);

/**
 * @brief  Leg leveling PID: reads IMU roll and outputs delta_h to keep robot level.
 * @param  roll_angle   Current roll angle in degrees (positive = tilted right)
 * @param  roll_gyro    Current roll angular velocity in deg/s
 * @param  integral_err Pointer to persistent integral accumulator
 * @param  prev_err     Pointer to persistent previous error (for derivative)
 * @retval delta_h in meters: hL += delta_h, hR -= delta_h
 */
double Leg_Level_PID(float roll_angle, float roll_gyro, double *integral_err, double *prev_err);

#endif /* INC_PID_H_ */
