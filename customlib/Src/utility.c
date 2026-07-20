
#include "utility.h"

double rad2deg(double x){ return x * (180.0 / M_PI); }
double deg2rad(double x){ return x * (M_PI / 180.0); }

double clip(double x, double lo, double hi) {
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

double acos_safe(double x) {
    return acos(clip(x, -1.0, 1.0));
}

float rad2degf_safe(float x){ return x * (180.0f / (float)M_PI); }

float clipf_safe(float x, float lo, float hi) {
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

float acosf_safe(float x) {
    return acosf(clipf_safe(x, -1.0f, 1.0f));
}

uint32_t deg_to_ticks(double deg) {
    double t = deg * 4096.0 / 360.0;
    if (t < 0) t = 0;
    if (t > 4095) t = 4095;
    return (uint32_t)llround(t);
}
