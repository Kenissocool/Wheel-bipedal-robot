/*
 * utility.h
 *
 *  Created on: Dec 1, 2025
 *      Author: krian
 */

#ifndef INC_UTILITY_H_
#define INC_UTILITY_H_

/* utility.h */

#include <math.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Math Helpers (double)
double rad2deg(double x);
double deg2rad(double x);
double clip(double x, double lo, double hi);
double acos_safe(double x);

// Math Helpers (float — uses hardware FPU on STM32F4)
float rad2degf_safe(float x);
float clipf_safe(float x, float lo, float hi);
float acosf_safe(float x);

// Other helpers
uint32_t deg_to_ticks(double deg);



#endif /* INC_UTILITY_H_ */
