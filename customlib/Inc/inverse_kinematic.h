/*
 * inverse_kinematic.h
 *
 *  Created on: Dec 24, 2025
 *      Author: USER
 */

#ifndef INC_INVERSE_KINEMATIC_H_
#define INC_INVERSE_KINEMATIC_H_

#include <math.h>

// Global Variables for Robot State
extern volatile float Ll;
extern volatile float Lr;
extern double hL;
extern double hR;
extern double deg_dynamixel_L;
extern double deg_dynamixel_R;
extern double deg_dynamixel;

// Servo Calculation Wrapper (float internally, double interface for Dynamixel)
double compute_servo_deg_from_hR(double hR);
double compute_servo_deg_from_hL(double hL);

#endif /* INC_INVERSE_KINEMATIC_H_ */
