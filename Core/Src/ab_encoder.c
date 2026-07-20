#include "ab_encoder.h"

static uint16_t left_last = 0;
static uint32_t right_last = 0;

static uint16_t left_rpm_last = 0;
static uint32_t right_rpm_last = 0;

static int32_t ABEncoder_Delta_U32(uint32_t now, uint32_t last, uint32_t arr)
{
  if (arr == 0xFFFFU)
  {
    int16_t d16 = (int16_t)((uint16_t)now - (uint16_t)last);
    return (int32_t)d16;
  }

  if (arr == 0xFFFFFFFFU)
  {
    return (int32_t)(now - last); // wrap-safe for full 32-bit counter
  }

  // Generic modulo-(arr+1) signed delta.
  // Assumes the true delta between samples is small compared to (arr+1).
  uint64_t mod = (uint64_t)arr + 1ULL;
  uint64_t diff = (now >= last) ? (uint64_t)(now - last) : (mod - (uint64_t)(last - now));
  if (diff > (mod / 2ULL))
  {
    return (int32_t)(diff - mod);
  }
  return (int32_t)diff;
}

volatile uint16_t abenc_left_count_u16 = 0;
volatile uint32_t abenc_right_count_u32 = 0;

volatile float abenc_left_rpm_f = 0.0f;
volatile float abenc_right_rpm_f = 0.0f;

volatile float abenc_left_rpm_lpf_f = 0.0f;
volatile float abenc_right_rpm_lpf_f = 0.0f;

volatile float abenc_rpm_lpf_alpha_f = ABENC_RPM_LPF_ALPHA_DEFAULT;

void ABEncoder_Init(void)
{
  (void)HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  (void)HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

  left_last = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  right_last = (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);

  left_rpm_last = left_last;
  right_rpm_last = right_last;

  abenc_left_count_u16 = left_last;
  abenc_right_count_u32 = right_last;

  abenc_left_rpm_f = 0.0f;
  abenc_right_rpm_f = 0.0f;

  abenc_left_rpm_lpf_f = 0.0f;
  abenc_right_rpm_lpf_f = 0.0f;

  abenc_rpm_lpf_alpha_f = ABENC_RPM_LPF_ALPHA_DEFAULT;
}

void ABEncoder_Reset(void)
{
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_SET_COUNTER(&htim2, 0U);
  left_last = 0U;
  right_last = 0U;

  left_rpm_last = 0U;
  right_rpm_last = 0U;

  abenc_left_count_u16 = 0U;
  abenc_right_count_u32 = 0U;

  abenc_left_rpm_f = 0.0f;
  abenc_right_rpm_f = 0.0f;

  abenc_left_rpm_lpf_f = 0.0f;
  abenc_right_rpm_lpf_f = 0.0f;

  abenc_rpm_lpf_alpha_f = ABENC_RPM_LPF_ALPHA_DEFAULT;
}

void ABEncoder_UpdateMirrors(void)
{
  abenc_left_count_u16 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  abenc_right_count_u32 = (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);
}

uint16_t ABEncoder_LeftCountU16(void)
{
  return (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
}

uint32_t ABEncoder_RightCountU32(void)
{
  return (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);
}

int16_t ABEncoder_LeftDelta(void)
{
  uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  int16_t delta = (int16_t)(now - left_last); // wrap-safe in 16-bit
  left_last = now;
  return delta;
}

int32_t ABEncoder_RightDelta(void)
{
  uint32_t now = (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);
  uint32_t arr = (uint32_t)__HAL_TIM_GET_AUTORELOAD(&htim2);
  int32_t delta = ABEncoder_Delta_U32(now, right_last, arr);
  right_last = now;
  return delta;
}

float ABEncoder_LeftTurns(void)
{
  return ((float)ABEncoder_LeftCountU16()) / ABENC_LEFT_COUNTS_PER_REV;
}

float ABEncoder_RightTurns(void)
{
  return ((float)ABEncoder_RightCountU32()) / ABENC_RIGHT_COUNTS_PER_REV;
}

void ABEncoder_UpdateRPM(float dt_seconds)
{
  if (dt_seconds <= 0.0f)
  {
    return;
  }

  // Use user-set alpha if valid; otherwise auto-compute from tau+dt.
  // NOTE: the (alpha >= 0 && alpha <= 1) check also rejects NaN.
  float alpha = abenc_rpm_lpf_alpha_f;
  if (!(alpha >= 0.0f && alpha <= 1.0f))
  {
    float tau = ABENC_RPM_LPF_TAU_S;
    if (tau > 0.0f)
    {
      alpha = dt_seconds / (tau + dt_seconds);
    }
    else
    {
      alpha = 1.0f;
    }

    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
  }

  uint16_t left_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  int16_t left_delta = (int16_t)(left_now - left_rpm_last);
  left_rpm_last = left_now;

  uint32_t right_now = (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);
  uint32_t right_arr = (uint32_t)__HAL_TIM_GET_AUTORELOAD(&htim2);
  int32_t right_delta = ABEncoder_Delta_U32(right_now, right_rpm_last, right_arr);
  right_rpm_last = right_now;

  float left_rps = ((float)left_delta / ABENC_LEFT_COUNTS_PER_REV) / dt_seconds;
  float right_rps = ((float)right_delta / ABENC_RIGHT_COUNTS_PER_REV) / dt_seconds;

  // Raw RPM
  abenc_left_rpm_f = left_rps * 60.0f  * ABENC_LEFT_RPM_SIGN/2;
  abenc_right_rpm_f = right_rps * 60.0f * ABENC_RIGHT_RPM_SIGN/2;

  // Low-pass filtered RPM
  abenc_left_rpm_lpf_f += alpha * (abenc_left_rpm_f - abenc_left_rpm_lpf_f);
  abenc_right_rpm_lpf_f += alpha * (abenc_right_rpm_f - abenc_right_rpm_lpf_f);
}

float ABEncoder_LeftRPM(void)
{
  return abenc_left_rpm_f;
}

float ABEncoder_RightRPM(void)
{
  return abenc_right_rpm_f;
}

float ABEncoder_LeftRPMFiltered(void)
{
  return abenc_left_rpm_lpf_f;
}

float ABEncoder_RightRPMFiltered(void)
{
  return abenc_right_rpm_lpf_f;
}

void ABEncoder_SetRPMFilterAlpha(float alpha)
{
  if (alpha < 0.0f) alpha = 0.0f;
  if (alpha > 1.0f) alpha = 1.0f;
  abenc_rpm_lpf_alpha_f = alpha;
}
