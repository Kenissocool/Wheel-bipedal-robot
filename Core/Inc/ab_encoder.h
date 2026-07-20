#ifndef __AB_ENCODER_H__
#define __AB_ENCODER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "tim.h"

// Configure these to match AS5047P ABI resolution.
// AS5047P can be configured for different pulses-per-revolution (PPR) on A/B.
// Quadrature decoding produces 4 counts per pulse.
// Example: 1024 PPR => 4096 counts/rev.
#ifndef ABENC_LEFT_COUNTS_PER_REV
#define ABENC_LEFT_COUNTS_PER_REV   (4096.0f)
#endif
#ifndef ABENC_RIGHT_COUNTS_PER_REV
#define ABENC_RIGHT_COUNTS_PER_REV  (4096.0f)
#endif

// RPM sign mapping (+1 or -1). Useful when encoder direction is reversed relative to your convention.
#ifndef ABENC_LEFT_RPM_SIGN
#define ABENC_LEFT_RPM_SIGN   (1.0f)
#endif
#ifndef ABENC_RIGHT_RPM_SIGN
#define ABENC_RIGHT_RPM_SIGN  (-1.0f)
#endif

// Low-pass filter time constant for RPM (seconds).
// Filter is: y += alpha * (x - y), alpha = dt / (tau + dt)
#ifndef ABENC_RPM_LPF_TAU_S
#define ABENC_RPM_LPF_TAU_S (0.05f)
#endif

// Default alpha for RPM low-pass filter.
// - Set to a value in [0..1] to force a fixed alpha.
// - Set to a negative value to auto-compute alpha from ABENC_RPM_LPF_TAU_S and dt.
#ifndef ABENC_RPM_LPF_ALPHA_DEFAULT
#define ABENC_RPM_LPF_ALPHA_DEFAULT (0.1f)
#endif

/** Start TIM1 (left) and TIM2 (right) in encoder mode. */
void ABEncoder_Init(void);

/** Optional: reset both counters to 0. */
void ABEncoder_Reset(void);

// CubeMonitor-friendly mirrors (updated by ABEncoder_UpdateMirrors).
extern volatile uint16_t abenc_left_count_u16;
extern volatile uint32_t abenc_right_count_u32;

/** Update mirror variables for monitoring tools. */
void ABEncoder_UpdateMirrors(void);

/** Raw counter values. */
uint16_t ABEncoder_LeftCountU16(void);
uint32_t ABEncoder_RightCountU32(void);

/** Signed delta since last call (handles wrap). */
int16_t ABEncoder_LeftDelta(void);
int32_t ABEncoder_RightDelta(void);

/** Position in mechanical turns (revolutions). */
float ABEncoder_LeftTurns(void);
float ABEncoder_RightTurns(void);

/**
 * @brief Update RPM estimates.
 * @param dt_seconds Time delta since last update (seconds). Caller supplies dt (e.g., from TIM4).
 */
void ABEncoder_UpdateRPM(float dt_seconds);

/** Latest RPM estimates (CubeMonitor/Live Expressions friendly). */
extern volatile float abenc_left_rpm_f;
extern volatile float abenc_right_rpm_f;

/** Low-pass filtered RPM estimates. */
extern volatile float abenc_left_rpm_lpf_f;
extern volatile float abenc_right_rpm_lpf_f;

/**
 * @brief RPM low-pass filter alpha (0..1). If <0 or >1, code auto-computes from tau+dt.
 *        This is volatile so you can tune it from CubeMonitor/Live Expressions.
 */
extern volatile float abenc_rpm_lpf_alpha_f;

/** Read latest RPM estimates. */
float ABEncoder_LeftRPM(void);
float ABEncoder_RightRPM(void);

/** Read low-pass filtered RPM estimates. */
float ABEncoder_LeftRPMFiltered(void);
float ABEncoder_RightRPMFiltered(void);

/** Set RPM LPF alpha (clamped to [0..1]). */
void ABEncoder_SetRPMFilterAlpha(float alpha);

#ifdef __cplusplus
}
#endif

#endif /* __AB_ENCODER_H__ */
