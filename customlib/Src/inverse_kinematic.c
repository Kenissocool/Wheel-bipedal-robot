/*
 * inverse_kinematic.c
 *
 *  Created on: Dec 24, 2025
 *      Author: USER
 *
 *  Optimized: double -> float (hardware FPU), brute-force -> bisection
 */

#include "inverse_kinematic.h"
#include "utility.h"

// Define Variables
volatile float Ll = 0.0;
volatile float Lr = 0.1;  // Starting leg length (0.1 - 0.15 range)
double hL = 0.136;
double hR = 0.136;
double deg_dynamixel_L = 0.0;
double deg_dynamixel_R = 0.0;
double deg_dynamixel = 0.0;

/* Five-bar linkage constants (meters) */
#define IK_L1  0.10f
#define IK_L2  0.084f
#define IK_L3  0.0425f
#define IK_L4  0.10f
#define IK_L5  0.108f
#define IK_R   0.036f

/* Bisection iterations: 20 iterations on float gives ~1e-6 m precision */
#define IK_BISECT_N  20

// IK step 1: height -> theta_tL
static float theta_tL_from_hL_f(float h) {
    float d = h - IK_R;
    float num = IK_L1*IK_L1 + IK_L4*IK_L4 - d*d;
    float den = 2.0f * IK_L1 * IK_L4;
    return acosf_safe(num / den);
}

// IK step 2: evaluate f(L) = PI - acos(a1) - acos(a2) - theta_tL
//   f(L) = 0 at the correct link length
static float ik_residual(float L, float theta_tL) {
    float a1 = clipf_safe((IK_L1*IK_L1 + L*L - IK_L2*IK_L2) / (2.0f*IK_L1*L), -1.0f, 1.0f);
    float a2 = clipf_safe((IK_L3*IK_L3 + L*L - IK_L5*IK_L5) / (2.0f*IK_L3*L), -1.0f, 1.0f);
    return (float)M_PI - acosf(a1) - acosf(a2) - theta_tL;
}

// IK step 2: bisection search for LkL (was brute-force 600 iterations)
static float LkL_from_theta_tL_f(float theta_tL) {
    float lo = fabsf(IK_L1 - IK_L2);
    float tmp = fabsf(IK_L3 - IK_L1);
    if (tmp > lo) lo = tmp;

    float hi = IK_L1 + IK_L2;
    tmp = IK_L3 + IK_L1;
    if (tmp < hi) hi = tmp;

    if (lo >= hi) return 0.0f;

    /* Evaluate at lo to determine which side the root is on */
    float f_lo = ik_residual(lo, theta_tL);

    for (int i = 0; i < IK_BISECT_N; i++) {
        float mid = (lo + hi) * 0.5f;
        float f_mid = ik_residual(mid, theta_tL);
        if ((f_mid > 0.0f) == (f_lo > 0.0f))
            lo = mid;   /* same sign as lo → root is in [mid, hi] */
        else
            hi = mid;   /* different sign → root is in [lo, mid] */
    }
    return (lo + hi) * 0.5f;
}

// IK step 3: LkL -> knee angle
static float theta_kL_from_LkL_f(float LkL) {
    float num = IK_L1*IK_L1 + IK_L2*IK_L2 - LkL*LkL;
    float den = 2.0f * IK_L1 * IK_L2;
    return acosf_safe(num / den);
}

double compute_servo_deg_from_hR(double hR_d) {
    float h   = (float)hR_d;
    float t   = theta_tL_from_hL_f(h);
    float lk  = LkL_from_theta_tL_f(t);
    float tk  = theta_kL_from_LkL_f(lk);
    float deg = -(- 180.0f - rad2degf_safe(tk) + 45.3f);
    return deg_dynamixel_R = (double)deg;
}

double compute_servo_deg_from_hL(double hL_d) {
    float h   = (float)hL_d;
    float t   = theta_tL_from_hL_f(h);
    float lk  = LkL_from_theta_tL_f(t);
    float tk  = theta_kL_from_LkL_f(lk);
    float deg = ( 180.0f - rad2degf_safe(tk) + 45.3f);
    return deg_dynamixel_L = (double)deg;
}
