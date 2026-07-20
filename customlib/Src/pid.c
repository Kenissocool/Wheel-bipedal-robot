/*
 * pid.c
 *
 *  Created on: Oct 15, 2025
 *      Author: USER
 */

#include "pid.h"
#include <stdint.h>

/* Balance PID controller gains */
volatile double Balance_Kp = 190.0;  // Proportional gain (tunable)  //500
volatile double Balance_Kd = 8.0;   // Derivative gain (tunable) //10
volatile double Balance_Ki = 5.0;   // Integral gain (tunable)

int16_t Balance_PID(float Angle_setpoint, float Angle, float Gyro, double *integral_error)
{
    float Angle_bias, Gyro_bias;
    int balance;
    
    // Calculate errors
    Angle_bias = Angle_setpoint - Angle;
    Gyro_bias = 0.0f - Gyro;
    
    // Accumulate integral error
    *integral_error += (double)Angle_bias;
    
    // Clamp integral to prevent windup (very small limits for balance)
    if (*integral_error > BALANCE_INTEGRAL_MAX) *integral_error = BALANCE_INTEGRAL_MAX;
    if (*integral_error < BALANCE_INTEGRAL_MIN) *integral_error = BALANCE_INTEGRAL_MIN;
    
    // Calculate PID output
    balance = (int)(-Balance_Kp * Angle_bias - Balance_Kd * Gyro_bias - Balance_Ki * (*integral_error));

    return (int16_t)balance;
}

double PI_each_wheel(double target_rpm, double acc_rpm, double kp, double ki, double *integral_error)
{
    double out_min = PI_WHEEL_OUTPUT_MIN;
    double out_max = PI_WHEEL_OUTPUT_MAX;

    double error = 0;
    double output = 0;

    if(target_rpm == 0){
        output = 0;
        error = 0;
        *integral_error = 0;  // Reset integral when target is zero
    }
    else{
        // Limit input target RPM
        if (target_rpm > PI_WHEEL_INPUT_LIMIT) target_rpm = PI_WHEEL_INPUT_LIMIT;
        if (target_rpm < -PI_WHEEL_INPUT_LIMIT) target_rpm = -PI_WHEEL_INPUT_LIMIT;

        // Calculate error
        error = target_rpm - acc_rpm;

        // Accumulate integral error
        *integral_error += error;

        // Clamp integral to prevent windup
        if (*integral_error > PI_WHEEL_INTEGRAL_MAX) *integral_error = PI_WHEEL_INTEGRAL_MAX;
        if (*integral_error < PI_WHEEL_INTEGRAL_MIN) *integral_error = PI_WHEEL_INTEGRAL_MIN;

        // Calculate PI output
        output = (kp * error) + (ki * (*integral_error));

        // Clamp output
        if (output > out_max) {
            output = out_max;
        }
        if (output < out_min) {
            output = out_min;

        }
    }

    // static double output_PI_filtered = 0.0;
    // output_PI_filtered = PI_VEL_LPF_ALPHA * output + (1.0 - PI_VEL_LPF_ALPHA) * output_PI_filtered;

    // return output_PI_filtered;  // Return filtered output
     return output;  // Uncomment this and comment above line for unfiltered output

}

double PID_robot(double target_rpm, double current_rpm, double kp, double ki, double kd, double *integral_error, double *previous_error)
{
    double out_min = PI_ROBOT_OUTPUT_MIN;
    double out_max = PI_ROBOT_OUTPUT_MAX;

    double error = 0;
    double derivative = 0;
    double output = 0;

//    if(target_rpm == 0){
//        output = 0;
//        error = 0;
//        *integral_error = 0;  // Reset integral when target is zero
//        *previous_error = 0;  // Reset previous error when target is zero
//    }
//    else{
        // Limit input target RPM
        if (target_rpm > PI_ROBOT_INPUT_LIMIT) target_rpm = PI_ROBOT_INPUT_LIMIT;
        if (target_rpm < -PI_ROBOT_INPUT_LIMIT) target_rpm = -PI_ROBOT_INPUT_LIMIT;

        // Calculate error
        error = target_rpm - current_rpm;

        // Accumulate integral error
        *integral_error += error;

        // Clamp integral to prevent windup
        if (*integral_error > PI_ROBOT_INTEGRAL_MAX) *integral_error = PI_ROBOT_INTEGRAL_MAX;
        if (*integral_error < PI_ROBOT_INTEGRAL_MIN) *integral_error = PI_ROBOT_INTEGRAL_MIN;

        // Calculate derivative
        derivative = error - (*previous_error);
        *previous_error = error;  // Store current error for next iteration

        // Calculate PID output
        output = (kp * error) + (ki * (*integral_error)) + (kd * derivative);
        output = output * PI_ROBOT_OUTPUT_SCALE;

        // Clamp output
        if (output > out_max) {
            output = out_max;
        }
        if (output < out_min) {
            output = out_min;

//       }
    }

    // static double output_PI_filtered = 0.0;
    // output_PI_filtered = PI_VEL_LPF_ALPHA * output + (1.0 - PI_VEL_LPF_ALPHA) * output_PI_filtered;

    // return output_PI_filtered;  // Return filtered output
     return output;  // Uncomment this and comment above line for unfiltered output
}
/* Leg leveling PID gains (tunable at runtime via CubeMonitor / Bluetooth) */
//volatile double Leg_Level_Kp = 0.005;   // roll degrees -> meters height compensation
//volatile double Leg_Level_Ki = 0.0003;
//volatile double Leg_Level_Kd = 0.00005;
//h_slew_rate 0.001
volatile double Leg_Level_Kp = 0.000;  //0.0002 // roll degrees -> meters height compensation
volatile double Leg_Level_Ki = 0.000; //0.0001
volatile double Leg_Level_Kd = 0.0;

double Leg_Level_PID(float roll_angle, float roll_gyro, double *integral_err, double *prev_err)
{
    // Error = 0 - roll_angle (we want roll = 0)
    double error = 0.0 - (double)roll_angle;

    // Integral
    *integral_err += error;
    if (*integral_err > LEG_LEVEL_INTEGRAL_MAX) *integral_err = LEG_LEVEL_INTEGRAL_MAX;
    if (*integral_err < LEG_LEVEL_INTEGRAL_MIN) *integral_err = LEG_LEVEL_INTEGRAL_MIN;

    // Derivative (use gyro for cleaner D-term)
    double derivative = 0.0 - (double)roll_gyro;

    // PID output = delta_h (meters)
    double delta_h = Leg_Level_Kp * error
                   + Leg_Level_Ki * (*integral_err)
                   + Leg_Level_Kd * derivative;

    *prev_err = error;

    // Clamp delta_h
    if (delta_h > LEG_LEVEL_DELTA_H_MAX)  delta_h = LEG_LEVEL_DELTA_H_MAX;
    if (delta_h < -LEG_LEVEL_DELTA_H_MAX) delta_h = -LEG_LEVEL_DELTA_H_MAX;

    return delta_h;
}
