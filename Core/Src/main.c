/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "utility.h"
#include "inverse_kinematic.h"
#include "Dynamixel.h"
#include "odrive_function_code.h"
#include "ab_encoder.h"
#include <math.h>
#include <string.h>
#include "bno055_stm32.h"
#include "pid.h"
#include "ws2812.h"
#include "bluetooth.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
BNO055_Sensors_t BNO055; // ประกาศตัวแปรของ BNO055
BT_TxData_t bt_tx;       // ข้อมูล Bluetooth ที่ส่งออก (Telemetry)
BT_RxData_t bt_rx;       // ข้อมูล Bluetooth ที่รับเข้า (Commands)
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SELF_NODE_ID       	 0 // This controller's node ID (same as ODrive)
#define LEFT_ODRIVE_ID   	 0x010
#define RIGHT_ODRIVE_ID   	 0x018

#define ODRIVE_COUNT         2U

// ODrive CANSimple expects SET_INPUT_VEL in turns/second (rev/s).
// If the value you tune/monitor is in RPM, keep this as 1.
// If you already work in turns/s, set this to 0.
#define VELOCITY_COMMAND_IS_RPM 1

// Direction mapping (command sign -> motor direction).
// Many robots mount the right motor mirrored, so one side needs a sign flip to make
// +velocity move the robot forward. If negative velocity "doesn't reverse" for a motor,
// this is usually the reason.
// Set to +1.0f if that motor should follow the command sign directly.
// Set to -1.0f if that motor must be inverted.
#define LEFT_ODRIVE_DIR  (1.0f)
#define RIGHT_ODRIVE_DIR (-1.0f)

#if VELOCITY_COMMAND_IS_RPM
  #define ODRIVE_INPUT_VEL_SCALE (1.0f / 60.0f)   // rpm -> rev/s
#else
  #define ODRIVE_INPUT_VEL_SCALE (1.0f)           // already rev/s
#endif

// Control loop rates:
// - TIM3 interrupt runs at ODRIVE_TX_HZ (drives CAN transmit).
// - Balance PID update runs at PID_LOOP_HZ (every Nth TIM3 tick).
  // NOTE: Keep ODRIVE_TX_HZ in sync with TIM3 Prescaler/Period in Core/Src/tim.c and CubeMX.
#define ODRIVE_TX_HZ               (1000U)
#define PID_LOOP_HZ                (200U)
#if ((ODRIVE_TX_HZ % PID_LOOP_HZ) != 0U)
  #error "ODRIVE_TX_HZ must be an integer multiple of PID_LOOP_HZ"
#endif
#define PID_TICKS_PER_UPDATE       (ODRIVE_TX_HZ / PID_LOOP_HZ)

// Slow-task scheduling base (runs in main loop when a PID tick is pending).
#define CONTROL_LOOP_HZ            (PID_LOOP_HZ)
#define DYNAMIXEL_UPDATE_HZ        (100U)

// Outer-loop robot velocity PID (cascade into angle PID)
#define ROBOT_VEL_PID_HZ           (20U)
#define CONTROL_TICKS_PER_ROBOT_VEL_PID (CONTROL_LOOP_HZ / ROBOT_VEL_PID_HZ)
#if ((CONTROL_LOOP_HZ % ROBOT_VEL_PID_HZ) != 0U)
  #error "CONTROL_LOOP_HZ must be divisible by ROBOT_VEL_PID_HZ"
#endif

// Update AB encoder RPM using TIM4 (configured as 1 MHz free-running counter).
// 10 ms gives stable RPM with low CPU cost.
#define ABENC_RPM_UPDATE_US        (10000U)
#define CONTROL_TICKS_PER_DYNAMIXEL_UPDATE (CONTROL_LOOP_HZ / DYNAMIXEL_UPDATE_HZ)

// Robot drive kinematics (used only for command/telemetry unit conversion)
// NOTE: The robot velocity PID still runs in RPM internally; we only convert user commands.
// Set these to match your hardware.
#ifndef ROBOT_WHEEL_RADIUS_M
#define ROBOT_WHEEL_RADIUS_M           (0.037f)  // wheel radius in meters
#endif

// Ratio between the RPM measured/commanded by the controller and the wheel RPM.
// - If AB encoders measure wheel rotation directly: set to 1.0
// - If AB encoders measure motor shaft RPM with a gearbox: set to (motor_rpm / wheel_rpm)
#ifndef ROBOT_DRIVE_RPM_PER_WHEEL_RPM
#define ROBOT_DRIVE_RPM_PER_WHEEL_RPM  (1.0f)
#endif

// Distance between the left and right wheel contact patches (meters).
// Used to convert yaw rate (deg/s) into differential wheel RPM.
#ifndef ROBOT_TRACK_WIDTH_M
#define ROBOT_TRACK_WIDTH_M            (0.171f)
#endif

// WS2812 LED strip/panel length
#define WS2812_LED_COUNT             (50U)

// Set to 0 to disable WS2812 (no TIM8 PWM+DMA start, no updates).
#define ENABLE_WS2812                (1U)

// UART3 binary telemetry enable. Set to 0 to temporarily disable CSV logging.
#define UART3_TELEM_ENABLE           (0U)

// Bluetooth telemetry rate (Hz). Keep ≤ 50 to avoid flooding 115200 baud UART.
// 150 bytes/pkt × 30 Hz = 4500 B/s (39% of 11520 B/s capacity → safe)
#define BT_TELEMETRY_HZ              (30U)
#define BT_TELEMETRY_INTERVAL_MS     (1000U / BT_TELEMETRY_HZ)

/* Flags set by TIM4 ISR, consumed by main loop (keeps TX out of ISR) */
static volatile uint8_t bt_telem_flag  = 0;
static volatile uint8_t bt_hello_flag  = 0;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
ws2812_handleTypeDef ws2812; // WS2812 handler (TIM8 PWM + DMA)

// Live-adjustable WS2812 color (0..255 each channel).
// Change these values in Live Expressions / CubeMonitor to update the strip.
volatile uint8_t ws2812_r = 75U;
volatile uint8_t ws2812_g = 0U;
volatile uint8_t ws2812_b = 130U;

static void ws2812_set_all(ws2812_handleTypeDef *strip, uint8_t r, uint8_t g, uint8_t b)
{
  if ((strip == NULL) || (strip->led == NULL) || (strip->leds == 0U))
  {
    return;
  }

  // DMA callbacks read strip->led in interrupt context.
  // Update the full array atomically to avoid one refresh containing mixed old/new colors.
  __disable_irq();
  for (uint16_t i = 0; i < strip->leds; i++)
  {
    strip->led[3U * i + RL] = r;
    strip->led[3U * i + GL] = g;
    strip->led[3U * i + BL] = b;
  }
  strip->is_dirty = 1U;
  __enable_irq();
}

// TIM3 tick counter for control loop timing.
// Using a counter (not a 0/1 flag) prevents missing ticks when the main loop is busy.
volatile uint32_t control_tick_count = 0;
volatile uint8_t robot_pi_counter = 0;    // Counter for robot velocity PI cycles

// CubeMonitor-friendly: divider used to compute AB encoder RPM at 200 Hz from the 1 kHz TIM3 tick.
// Counts 0..4 and resets to 0 when RPM is updated.
volatile uint8_t abenc_rpm_div_u8 = 0;

// Sensor data variables
float angle = 0.0f;                       // Current tilt angle from MPU6050
float gyro_rate_x = 0.0f;                   // Current angular velocity from MPU6050
float gyro_rate_y = 0.0f;                   // Roll angular velocity for leg leveling

volatile double roll = 0;
volatile double pitch = 0;
volatile double yaw = 0;
volatile double imu_offset = 1.8;  // 1.4 when monitor

// dynamixel
static double current_deg_L = 159.0;  // เริ่มต้นที่ 160 องศา
static double current_deg_R = 196.0;  // เริ่มต้นที่ 195 องศา
static double current_deg_Lmax = 131.0;  // ค่า max
static double current_deg_Rmax = 224.0;  // ค่า max
static double step_size = 0.09;       // ขนาดการเปลี่ยนแปลงต่อรอบ
//volatile double hL = 0.136;              // ความสูงซ้าย (เมตร) — TIM3 เขียน, TIM5 อ่าน
//volatile double hR = 0.136;              // ความสูงขวา (เมตร) — TIM3 เขียน, TIM5 อ่าน
volatile double hL_mm = 0.0;            // ความสูงซ้ายในหน่วย mm
volatile double hR_mm = 0.0;            // ความสูงขวาในหน่วย mm
static uint8_t motor_state = 0;       // 0 = ไป max, 1 = ไป min

// ODrive CAN Handle
ODrive_CAN_Handle_t odrive_can;

static const uint8_t odrive_node_ids[ODRIVE_COUNT] = { LEFT_ODRIVE_ID, RIGHT_ODRIVE_ID };

static int8_t ODrive_IndexFromNodeId(uint8_t node_id)
{
  for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
  {
    if (odrive_node_ids[i] == node_id)
    {
      return (int8_t)i;
    }
  }
  return -1;
}

// ODrive data structures for received messages (per node)
ODrive_Version_t odrive_version[ODRIVE_COUNT];
ODrive_Heartbeat_t odrive_heartbeat[ODRIVE_COUNT];
volatile uint32_t odrive_heartbeat_last_update_ms[ODRIVE_COUNT] = {0};
ODrive_EncoderEstimates_t odrive_encoder[ODRIVE_COUNT];
ODrive_Temperature_t odrive_temperature[ODRIVE_COUNT];
ODrive_Torques_t odrive_torques[ODRIVE_COUNT];
ODrive_Powers_t odrive_powers[ODRIVE_COUNT];
ODrive_Error_t odrive_error[ODRIVE_COUNT];

// Control variables
float target_position = 0.0f;
float target_velocity = 0.0f;
float target_torque = 0.0f;
uint8_t odrive_enabled = 0;

 // Divider for scheduling Dynamixel updates at a fraction of the control loop rate

// Timer-based velocity control
uint32_t velocity_timer_counter = 0;
volatile float velocity_command = 0.0f;
// 1=send velocity command as usual, 0=force transmitted velocity command to 0
volatile uint8_t vel_command_enable = 1;
// ARISE test selector (set from debugger / CubeMonitor):
// 0 -> stop wheel command + set leg length to 0.15
// 1 -> normal wheel command + set leg length to 0.10
volatile uint8_t arise_test = 1;
float torque_command = 0.0f;
uint8_t velocity_control_enabled = 0;

// Velocity gain control (accessible by STM32CubeMonitor)
float vel_gain = 0.2f;  // Default velocity proportional gain
float vel_integrator_gain = 2.0f;  // Default velocity integrator gain
uint8_t update_gains = 0;  // Set to 1 to update gains

// Leg length control (adjustable in STM32CubeMonitor: 0.1 to 0.15)
volatile float lr_control = 0.1f;         // Set this to desired Lr value
volatile uint8_t lr_auto_adjust = 0;     // 0=manual, 1=auto-increase, 2=auto-decrease
volatile float lr_step = 0.0001f;         // Increment per adjustment

// (Leg servo now runs in TIM5 ISR at 200 Hz)

// ===== Leg Leveling (IMU roll -> differential leg height) =====
volatile uint8_t  leg_level_enable = 1;       // 1=enable leg leveling, 0=disable (manual hL/hR)
volatile double   h_target = 0.136;           // Target height (meters), adjustable at runtime
volatile double   leg_level_delta_h = 0.0;    // Debug: current delta_h output
static   double   leg_level_integral = 0.0;   // PID integral accumulator
static   double   leg_level_prev_err = 0.0;   // PID previous error
//float offset_Leg = -3.25f;
float offset_Leg = -1.2f;
// Height limits for safety (from inverse kinematics valid range)
#define H_MIN  0.106   // minimum safe height (Lr=0.07 + R=0.036)
#define H_MAX  0.186   // maximum safe height (Lr=0.15 + R=0.036)

// Slew rate limiter: max height change per Dynamixel tick (100Hz)
// 0.0005 m/tick = 0.5mm/tick = 50mm/s max servo speed
//volatile double h_slew_rate = 0.005;

// Decay: multiplier per tick to pull delta_h back toward 0
// 0.998 @ 100Hz = ~0.82/s -> reaches 0 in ~5s on flat ground
//volatile double leg_level_decay = 0.998;

// Dynamixel servo feedback (watchable in STM32CubeMonitor)
extern int16_t dxl_present_current;      // Servo ID1 current (mA)
extern int16_t dxl_present_current_id2;  // Servo ID2 current (mA)
extern int32_t dxl_present_position;     // Servo ID1 position (raw)
extern int32_t dxl_present_position_id2; // Servo ID2 position (raw)
extern int32_t dxl_present_velocity;     // Servo ID1 velocity (raw)
extern int32_t dxl_present_velocity_id2; // Servo ID2 velocity (raw)

// Leg length bounds
#define LR_MIN 0.10f
#define LR_MAX 0.15f

// General parameter k (adjustable in live expressions)
float k = 1.0f;

// Global CAN RX variables
CAN_RxHeaderTypeDef rx_header;
uint8_t rx_data[8];

typedef struct
{
  uint32_t std_id;
  uint8_t dlc;
  uint8_t data[8];
} can_rx_frame_t;

// CAN RX queue (single producer: ISR, single consumer: main loop)
#define CAN_RX_QUEUE_LEN  64U
static can_rx_frame_t can_rx_q[CAN_RX_QUEUE_LEN];
static volatile uint16_t can_rx_q_head = 0;
static volatile uint16_t can_rx_q_tail = 0;
static volatile uint32_t can_rx_q_dropped = 0;

// Debug mirrors (watch in Live Expressions / CubeMonitor)
volatile uint32_t can1_error_irq_count = 0;
static volatile uint8_t can1_recover_requested = 0;

volatile uint32_t can1_last_error = 0;
volatile uint32_t can1_tx_free_level = 0;
volatile uint32_t can1_rx_fifo0_level = 0;
volatile uint32_t can1_state_u32 = 0;

volatile uint32_t odrive_hb_age_ms[ODRIVE_COUNT] = {0};
volatile uint8_t odrive_ready_u8[ODRIVE_COUNT] = {0};

// Debug: last ODrive velocity command actually transmitted (rev/s after scaling+direction)
volatile float odrive_last_tx_vel_cmd[ODRIVE_COUNT] = {0};
volatile uint32_t odrive_last_tx_ms[ODRIVE_COUNT] = {0};
volatile uint32_t odrive_tx_ok_count[ODRIVE_COUNT] = {0};
volatile uint32_t odrive_tx_busy_count[ODRIVE_COUNT] = {0};
volatile uint32_t odrive_tx_err_count[ODRIVE_COUNT] = {0};

// Encoder values (per node)
volatile float encoder_position[ODRIVE_COUNT] = {0};
volatile float encoder_velocity[ODRIVE_COUNT] = {0};
volatile float encoder_velocity_filtered[ODRIVE_COUNT] = {0};
volatile uint32_t encoder_last_update_ms[ODRIVE_COUNT] = {0};

#define ODRIVE_ENCODER_STALE_MS 200U
#define ODRIVE_HEARTBEAT_STALE_MS 500U

// Low pass filter for velocity
float velocity_filter_alpha = 0.1f;  // Filter coefficient (0.1 = heavy filtering, 0.9 = light filtering)

// Control outputs
volatile int16_t balance_output = 0;      // Balance PD controller output
volatile double balance_integral_error = 0.0;  // Balance PID integral accumulator

// User command: target robot forward velocity in m/s.
// Internally, the robot velocity PID continues to operate in RPM (see robot_target_velocity_rpm).
volatile double robot_target_velocity = 0.0;   // Targwet robot velocity (m/s)
volatile double robot_target_velocity_rpm = 0.0; // Derived target in drive RPM (for PID/debug)
volatile double robot_current_velocity = 0.0;  // Current robot velocity from encoders (drive RPM)
volatile double robot_current_velocity_mps = 0.0; // Current robot velocity converted to m/s (debug)
// Float mirror of robot_current_velocity_mps for safe cross-context (ISR -> main) reads.
// 64-bit double writes from an ISR can tear if read in thread context.
volatile float robot_current_velocity_mps_f32 = 0.0f;
volatile double robot_velocity_kp = 50.0;   //30    // Robot velocity PID proportional gain //1 //0.01
volatile double robot_velocity_ki = 12.0;    //5  // Robot velocity PID integral gain//0.05 //0.03
volatile double robot_velocity_kd = 8;     //0 // Robot velocity PID derivative gain
volatile double robot_velocity_integral_error = 0.0; // Robot velocity integral accumulator
volatile double robot_velocity_previous_error = 0.0; // Robot velocity previous error for derivative
volatile double robot_velocity_output = 0.0;   // Robot velocity PID output

// Cascade limits / tuning (Live Expressions friendly)
volatile float balance_to_rpm_scale = 0.1f;          // balance_output -> velocity_command (RPM) scale
volatile float velocity_command_limit_rpm = 200.0f;  // clamp velocity command (RPM)

// Differential (turn-in-place) command.
// Units: drive RPM that will be added to left wheel and subtracted from right wheel.
// Example: set robot_target_velocity=0 and robot_turn_command_rpm=80 to rotate in place.
volatile float robot_turn_command_rpm = 0.0f;
// With ROBOT_WHEEL_RADIUS_M=0.037 and ROBOT_TRACK_WIDTH_M=0.18, 360 deg/s needs ~146 RPM.
volatile float turn_command_limit_rpm = 160.0f;

// Yaw-rate command (deg/s). Converted into differential wheel RPM using wheel radius + track width.
// Command over Bluetooth: $Y,<deg_per_sec>
volatile float robot_yaw_rate_cmd_deg_s = 0.0f;
volatile float yaw_rate_limit_deg_s = 360.0f;

// Track width as a live-adjustable variable (meters). Initialize from ROBOT_TRACK_WIDTH_M.
volatile float robot_track_width_m = (float)ROBOT_TRACK_WIDTH_M;

static inline float clamp_f32(float x, float lo, float hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static inline float Robot_YawRateDegS_ToTurnRpm(float yaw_deg_s)
{
  const float r = (float)ROBOT_WHEEL_RADIUS_M;
  float track = robot_track_width_m;
  if (track < 0.01f) track = 0.01f;

  const float yaw_limited = clamp_f32(yaw_deg_s, -yaw_rate_limit_deg_s, yaw_rate_limit_deg_s);
  const float w = yaw_limited * ((float)M_PI / 180.0f); // rad/s

  // In-place rotation: left = +turn_rpm, right = -turn_rpm.
  const float v = w * (track * 0.5f); // m/s (magnitude at each wheel)
  const float wheel_rpm = (v * 60.0f) / (2.0f * (float)M_PI * r);
  return wheel_rpm * (float)ROBOT_DRIVE_RPM_PER_WHEEL_RPM;
}

// ---------------- UART3 telemetry (binary frame) ----------------
// User-requested minimal payload (no sync/ver/len/tick/seq fields).
// Includes:
// - angle + angular velocity
// - robot position from AB encoders
// - robot velocity (m/s)
// - base command before differential drive
// CRC allows the host to resync by scanning for valid frames.
typedef struct __attribute__((packed))
{
  float angle_deg;      // tilt angle (deg)
  float gyro_x_rps;     // gyro X (rad/s)
  float robot_pos_m;    // robot forward position (m), derived from AB encoders
  float vel_mps;        // robot forward velocity (m/s)
  float cmd_base_rpm;   // base command before differential drive (RPM)
  float target_vel_mps; // target robot forward velocity (m/s)
  float hL_mm;          // left leg position (mm)
  float hR_mm;          // right leg position (mm)
  float roll_deg;       // IMU roll angle (deg)
  uint16_t crc16;       // CRC-16/CCITT-FALSE over bytes [0..sizeof-3]
} uart3_telem_v2_t;

static uint16_t crc16_ccitt_false(const uint8_t *data, uint32_t len)
{
  uint16_t crc = 0xFFFFU;
  for (uint32_t i = 0; i < len; i++)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8U; b++)
    {
      if ((crc & 0x8000U) != 0U)
      {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      }
      else
      {
        crc <<= 1;
      }
    }
  }
  return crc;
}

static inline int32_t ab_delta_u32(uint32_t now, uint32_t last, uint32_t arr)
{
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);
float ODrive_ReadEncoderPosition(void);
float ODrive_ReadEncoderVelocity(void);
void ODrive_SetVelocityGain(float vel_gain, float vel_integrator_gain);
static inline void Control_FastISR(void);

static void CAN1_RecoverIfNeeded(void);
static void CAN1_ProcessRxQueue(void);
static void Robot_TestArise_Update(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void swapimuaxis(){
    //roll = -z pitch = -y heading = x
	double angle_x = BNO055.Euler.X;
    double angle_y = BNO055.Euler.Y;
    double angle_z = BNO055.Euler.Z;

    double gyro_x  = BNO055.Gyro.X;
    double gyro_y  = BNO055.Gyro.Y;
//    double gyro_z  = BNO055.Gyro.Z;

    roll = angle_y;
    pitch = angle_z;
    yaw = -angle_x;

    gyro_rate_x = gyro_x;
    gyro_rate_y = gyro_y;
}

void Control_loop();

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_TIM9_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

#if (ENABLE_WS2812 != 0U)
  // WS2812: TIM8_CH1 + DMA2_Stream2 configured by CubeMX.
  // Send a solid dim purple at startup (easy sanity check).
  (void)ws2812_init(&ws2812, &htim8, TIM_CHANNEL_1, (uint16_t)WS2812_LED_COUNT);
  (void)zeroLedValues(&ws2812);
  ws2812_set_all(&ws2812, ws2812_r, ws2812_g, ws2812_b);
#endif

  BNO055_Init_t cfg = {0};
  cfg.Unit_Sel = UNIT_ORI_ANDROID | UNIT_TEMP_CELCIUS | UNIT_EUL_RAD | UNIT_GYRO_RPS | UNIT_ACC_MG;
  cfg.Axis = DEFAULT_AXIS_REMAP;
  cfg.Axis_sign = DEFAULT_AXIS_SIGN;
  cfg.Mode = BNO055_NORMAL_MODE;
  cfg.OP_Modes = NDOF;
  cfg.Clock_Source = CLOCK_INTERNAL;
  cfg.ACC_Range = Range_16G;
  BNO055_Init(cfg);
  BNO055_Sensors_t data;




  // Initialize ODrive CAN communication
  if (ODrive_CAN_Init(&odrive_can, &hcan1, SELF_NODE_ID) != HAL_OK)
  {
    Error_Handler();
  }

  // Configure CAN filter
  if (ODrive_CAN_ConfigFilter(&odrive_can) != HAL_OK)
  {
    Error_Handler();
  }

  // Start CAN
  if (ODrive_CAN_Start(&odrive_can) != HAL_OK)
  {
    Error_Handler();
  }

  // Enable CAN RX interrupt
  if (HAL_CAN_ActivateNotification(&hcan1,
                                  CAN_IT_RX_FIFO0_MSG_PENDING |
                                  CAN_IT_ERROR |
                                  CAN_IT_BUSOFF |
                                  CAN_IT_LAST_ERROR_CODE |
                                  CAN_IT_ERROR_WARNING |
                                  CAN_IT_ERROR_PASSIVE) != HAL_OK)

  {
    Error_Handler();
  }

  // Initialize ODrive sequence
//  ODrive_Demo_InitSequence();

  // Start TIM3 fast tick (1 kHz) — drives ODrive TX, encoder, and IMU
  HAL_TIM_Base_Start_IT(&htim3);

  // Start AB encoders on TIM1/TIM2
  ABEncoder_Init();

  //Ll = 0.1; Lr = 0.1;

  // Initialize Bluetooth (HC-06 on USART2)
  BT_Init(&huart2);

  // UART3 DMA TX sanity check (PB10=TX, 115200 8N1)
  {
    static const uint8_t msg[] = "UART3 DMA TX ready\r\n";
    (void)UART3_Send_DMA(msg, (uint16_t)(sizeof(msg) - 1U));
  }

  // Dynamixel init: build read packets + Torque ON (blocking at startup)
  DXL_Init();
  DXL_Queue_Init();
  send_pkt(pkt_1, 13);      // Torque ON ID1
  send_pkt(pkt_1_id2, 13);  // Torque ON ID2

  // TIM5: Leg servo at 200 Hz (non-blocking DXL_QueuePkt in ISR)
  HAL_TIM_Base_Start_IT(&htim5);

  // TIM4: Bluetooth processing at 1 kHz (raw TX bypasses HAL lock)
  HAL_TIM_Base_Start_IT(&htim4);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t loop_count = 0;
  while (1)
  {
	  Robot_TestArise_Update();
	  uint32_t now = 0;
    // Run Control_loop() once per pending TIM3 tick.
    // If the loop cannot keep up, ticks will accumulate (and you can observe it).
    if (control_tick_count > 0U)
    {
      control_tick_count--;

      Control_loop();

    }
    else {
      __NOP();
    }

    // Leg servo is driven by TIM5 ISR at 200 Hz (blocking send_pkt)

    now = uwTick;

    // UART3 DMA TX telemetry (200 Hz): minimal payload requested by user
#if (UART3_TELEM_ENABLE != 0U)
    {
      static uint32_t last_telem_ms = 0U;
      static uart3_telem_v2_t pkt;

      // Robot position accumulator from AB encoders (meters)
      static uint8_t ab_inited = 0U;
      static uint16_t ab_left_last = 0U;
      static uint32_t ab_right_last = 0U;
      static float robot_pos_m = 0.0f;

      if ((uint32_t)(now - last_telem_ms) >= 5U)
      {
        if (UART3_IsTxBusy() == 0U)
        {
          last_telem_ms = now;

          // Initialize AB position tracking on first use.
          if (ab_inited == 0U)
          {
            ab_left_last = ABEncoder_LeftCountU16();
            ab_right_last = ABEncoder_RightCountU32();
            ab_inited = 1U;
          }

          // Compute signed delta counts since last packet.
          uint16_t left_now = ABEncoder_LeftCountU16();
          int16_t left_delta = (int16_t)(left_now - ab_left_last); // wrap-safe in 16-bit
          ab_left_last = left_now;

          uint32_t right_now = ABEncoder_RightCountU32();
          uint32_t right_arr = (uint32_t)__HAL_TIM_GET_AUTORELOAD(&htim2);
          int32_t right_delta = ab_delta_u32(right_now, ab_right_last, right_arr);
          ab_right_last = right_now;

          // Convert delta counts -> delta meters.
          const float wheel_circ_m = 2.0f * (float)M_PI * (float)ROBOT_WHEEL_RADIUS_M;
          float left_d_turns = ((float)left_delta) / ABENC_LEFT_COUNTS_PER_REV;
          float right_d_turns = ((float)right_delta) / ABENC_RIGHT_COUNTS_PER_REV;

          // Apply the same sign convention used for RPM so both wheels are forward-positive.
          left_d_turns *= (float)ABENC_LEFT_RPM_SIGN;
          right_d_turns *= (float)ABENC_RIGHT_RPM_SIGN;

          float left_d_m = left_d_turns * wheel_circ_m;
          float right_d_m = right_d_turns * wheel_circ_m;
          robot_pos_m += 0.5f * (left_d_m + right_d_m);

          // Base command used before differential drive
          float base_cmd_rpm = velocity_command;

          pkt.angle_deg = angle;
          pkt.gyro_x_rps = gyro_rate_x;
          pkt.robot_pos_m = robot_pos_m;
          pkt.vel_mps = robot_current_velocity_mps_f32;
          pkt.cmd_base_rpm = base_cmd_rpm;
          pkt.target_vel_mps = (float)robot_target_velocity;
          pkt.hL_mm = (float)hL_mm;
          pkt.hR_mm = (float)hR_mm;
          pkt.roll_deg = (float)roll;
          pkt.crc16 = crc16_ccitt_false((const uint8_t*)&pkt, (uint32_t)sizeof(pkt) - 2U);

          (void)UART3_Send_DMA((const uint8_t*)&pkt, (uint16_t)sizeof(pkt));
        }
      }
    }
#endif /* UART3_TELEM_ENABLE */

#if (ENABLE_WS2812 != 0U)
    // Apply WS2812 color whenever the live variable changes.
    {
      static uint8_t last_r = 0xFFU;
      static uint8_t last_g = 0xFFU;
      static uint8_t last_b = 0xFFU;

      uint8_t r = ws2812_r;
      uint8_t g = ws2812_g;
      uint8_t b = ws2812_b;

      if ((ws2812.led != NULL) && ((r != last_r) || (g != last_g) || (b != last_b)))
      {
        ws2812_set_all(&ws2812, r, g, b);
        last_r = r;
        last_g = g;
        last_b = b;
      }
    }
#endif

    // BT telemetry + heartbeat now sent directly from TIM4 ISR

    //++loop_count;

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

static void Robot_TestArise_Update(void)
{
  if (arise_test == 0U)
  {
    // Stage 1: stop wheels and extend legs.
    vel_command_enable = 0U;
    velocity_command = 0.0f;
    robot_target_velocity = 0.0;
    robot_turn_command_rpm = 0.0f;
    robot_yaw_rate_cmd_deg_s = 0.0f;
    robot_velocity_integral_error = 0.0f;
    lr_control = lr_control;
  }
  else if (arise_test == 1U)
  {
    // Stage 2: restore wheel command and retract legs.
    vel_command_enable = 1U;
    lr_control = 0.1f;
  }
}

static void DelayMs_GetTick(uint32_t ms)
{
  uint32_t start = HAL_GetTick();
  while ((HAL_GetTick() - start) < ms)
  {
    __NOP();
  }
}

static bool ODrive_IsAxisClosedLoopReady(uint8_t idx)
{
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - odrive_heartbeat_last_update_ms[idx]) > ODRIVE_HEARTBEAT_STALE_MS)
  {
    return false;
  }

  return (odrive_heartbeat[idx].axis_state == (uint8_t)ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL) &&
         (odrive_heartbeat[idx].axis_error == 0U);
}

static bool ODrive_WaitForClosedLoopReady(uint8_t idx, uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  while ((HAL_GetTick() - start) < timeout_ms)
  {
    // Nudge the ODrive to reply quickly (even if it already streams heartbeats)
    (void)ODrive_RequestHeartbeat(&odrive_can, odrive_node_ids[idx]);

    if (ODrive_IsAxisClosedLoopReady(idx))
    {
      return true;
    }

    DelayMs_GetTick(20);
  }
  return false;
}

static void CAN1_RecoverIfNeeded(void)
{
  static uint32_t last_recover_ms = 0;
  const uint32_t recover_min_interval_ms = 100;
  uint32_t now = HAL_GetTick();

  HAL_CAN_StateTypeDef state = HAL_CAN_GetState(&hcan1);
  uint32_t err = HAL_CAN_GetError(&hcan1);

  bool need_recover = false;

  // Recover on bus-off / error state.
  // HAL reports bus-off via HAL_CAN_ERROR_BOF and state HAL_CAN_STATE_ERROR.
  // Also recover on RX FIFO overrun (drops frames and can leave feedback "stuck" until traffic resumes).
  if ((state == HAL_CAN_STATE_ERROR) ||
      ((err & HAL_CAN_ERROR_BOF) != 0U) ||
      ((err & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_RX_FOV1)) != 0U))
  {
    need_recover = true;
  }

  if (can1_recover_requested != 0U)
  {
    need_recover = true;
  }

  if (!need_recover)
  {
    return;
  }

  if ((uint32_t)(now - last_recover_ms) < recover_min_interval_ms)
  {
    return;
  }

  last_recover_ms = now;
  can1_recover_requested = 0U;

  // Prevent CAN traffic from TIM3 ISR while we re-init CAN.
  velocity_control_enabled = 0;
  odrive_enabled = 0;
  HAL_TIM_Base_Stop_IT(&htim3);

  // Best-effort stop/deinit; ignore failures.
  (void)HAL_CAN_Stop(&hcan1);
  (void)HAL_CAN_DeInit(&hcan1);

  // Re-init CAN using CubeMX-generated init.
  MX_CAN1_Init();

  // Re-init ODrive CAN wrapper + filters + start + RX notifications.
  (void)ODrive_CAN_Init(&odrive_can, &hcan1, SELF_NODE_ID);
  (void)ODrive_CAN_ConfigFilter(&odrive_can);
  (void)ODrive_CAN_Start(&odrive_can);
  (void)HAL_CAN_ActivateNotification(&hcan1,
                                    CAN_IT_RX_FIFO0_MSG_PENDING |
                                    CAN_IT_ERROR |
                                    CAN_IT_BUSOFF |
                                    CAN_IT_LAST_ERROR_CODE |
                                    CAN_IT_ERROR_WARNING |
                                    CAN_IT_ERROR_PASSIVE);

  for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
  {
    odrive_heartbeat_last_update_ms[i] = 0;
    encoder_last_update_ms[i] = 0;
  }

  // Resume control ISR; deferred enable logic will re-arm the axes when motion is requested.
  HAL_TIM_Base_Start_IT(&htim3);
}

/**
  * @brief  TIM3 Period Elapsed Callback - Velocity Control
  * @param  htim: TIM handle pointer
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

  if (htim->Instance == TIM3)
  {
    // TIM3 is configured for ODRIVE_TX_HZ (1 kHz).
	    // Drive Dynamixel non-blocking TX queue (1 ms tick)
	  DXL_Tick1ms();
    Control_FastISR();

    // Encoder sampling (was TIM4, 1 kHz) — every tick
    ABEncoder_UpdateMirrors();
    {
      if (++abenc_rpm_div_u8 >= 5U)
      {
        abenc_rpm_div_u8 = 0;
        ABEncoder_UpdateRPM(0.005f);
      }
    }

     //IMU read (was TIM5, 200 Hz) — every 5 ticks
    {
      static uint8_t imu_div = 0;
      if (++imu_div >= 5U)
      {
        imu_div = 0;
        ReadData(&BNO055, (BNO055_Sensor_Type)(SENSOR_EULER | SENSOR_GYRO));
        float imu_off = (float)imu_offset;
        angle = (float)(BNO055.Euler.Z - imu_off);
        gyro_rate_x = (float)(-(BNO055.Gyro.X));
        gyro_rate_y = (float)(BNO055.Gyro.Y);
        roll = (double)(-(BNO055.Euler.Y + offset_Leg));

        /* Compute hL_mm / hR_mm here so they update at same rate as IMU */
        {
          double h_base = (double)Lr + 0.036;
          if (leg_level_enable)
          {
            leg_level_delta_h = Leg_Level_PID((float)(roll), gyro_rate_y,
                                              &leg_level_integral, &leg_level_prev_err);
            hL = h_base + leg_level_delta_h;
            hR = h_base - leg_level_delta_h;
          }
          else
          {
            hL = h_base;
            hR = h_base;
          }
          hL_mm = hL * 1000.0;
          hR_mm = hR * 1000.0;
        }
      }
    }
  }




  if (htim->Instance == TIM5)
  {
    // Leg servo control at 100 Hz — Lr update + IK + DXL queue
    // (hL_mm / hR_mm are now computed in TIM3 alongside IMU read at 200 Hz)

    // Auto-oscillate leg length (Lr) between LR_MIN and LR_MAX
    if (lr_auto_adjust == 1)
    {
      Lr += lr_step;
      if (Lr >= LR_MAX) { Lr = LR_MAX; lr_auto_adjust = 2; }
    }
    else if (lr_auto_adjust == 2)
    {
      Lr -= lr_step;
      if (Lr <= LR_MIN) { Lr = LR_MIN; lr_auto_adjust = 1; }
    }
    else
    {
      if (lr_control < LR_MIN) lr_control = LR_MIN;
      if (lr_control > LR_MAX) lr_control = LR_MAX;

      Lr = lr_control;
      
    }

    send_pkt(pkt_1, 13);      // Torque ON ID1
    send_pkt(pkt_1_id2, 13);  // Torque ON ID2

    // Servo IK uses hL/hR (already updated by TIM3)
    deg_dynamixel_L = compute_servo_deg_from_hL(hL);
    deg_dynamixel_R = compute_servo_deg_from_hR(hR);

    // Non-blocking send goal-position packets (IT-based queue)
    {
      size_t pkt_len_L = build_write_goal_id1(deg_dynamixel_L, pkt_3);
      DXL_QueuePkt(pkt_3, (uint16_t)pkt_len_L);

      size_t pkt_len_R = build_write_goal_id2(deg_dynamixel_R, pkt_3_id2);
      DXL_QueuePkt(pkt_3_id2, (uint16_t)pkt_len_R);
    }
  }

  /* ---------- TIM4 — Bluetooth processing (1 kHz tick) ---------- */
  if (htim->Instance == TIM4)
  {
    static uint32_t bt_telem_div = 0;
    static uint32_t bt_hello_div = 0;

    /* --- Command parsing (every tick) --- */
    {
      BT_Command_t bt_cmd;
      while (BT_Process(&bt_cmd))
      {
        switch (bt_cmd.type)
        {
          case BT_CMD_SET_VELOCITY:
            robot_target_velocity = (double)bt_cmd.params[0];
            bt_rx.velocity = bt_cmd.params[0];
            BT_SendString("OK:V\r\n");
            break;
          case BT_CMD_SET_TURN:
            robot_turn_command_rpm = bt_cmd.params[0];
            bt_rx.turn_rpm = bt_cmd.params[0];
            BT_SendString("OK:W\r\n");
            break;
          case BT_CMD_SET_YAW_RATE:
            robot_yaw_rate_cmd_deg_s = bt_cmd.params[0];
            bt_rx.yaw_rate = bt_cmd.params[0];
            BT_SendString("OK:Y\r\n");
            break;
          case BT_CMD_SET_BALANCE_PID:
            Balance_Kp = (double)bt_cmd.params[0];
            Balance_Ki = (double)bt_cmd.params[1];
            Balance_Kd = (double)bt_cmd.params[2];
            bt_rx.balance_kp = bt_cmd.params[0];
            bt_rx.balance_ki = bt_cmd.params[1];
            bt_rx.balance_kd = bt_cmd.params[2];
            BT_SendString("OK:P\r\n");
            break;
          case BT_CMD_SET_VEL_PID:
            robot_velocity_kp = (double)bt_cmd.params[0];
            robot_velocity_ki = (double)bt_cmd.params[1];
            robot_velocity_kd = (double)bt_cmd.params[2];
            bt_rx.vel_kp = bt_cmd.params[0];
            bt_rx.vel_ki = bt_cmd.params[1];
            bt_rx.vel_kd = bt_cmd.params[2];
            BT_SendString("OK:R\r\n");
            break;
          case BT_CMD_SET_IMU_OFFSET:
            imu_offset = (double)bt_cmd.params[0];
            bt_rx.imu_offset = bt_cmd.params[0];
            BT_SendString("OK:O\r\n");
            break;
          case BT_CMD_ENABLE:
            if ((int)bt_cmd.params[0] == 1)
            {
              velocity_control_enabled = 1;
              odrive_enabled = 1;
              bt_rx.enable = 1;
              BT_SendString("OK:E1\r\n");
            }
            else
            {
              velocity_control_enabled = 0;
              odrive_enabled = 0;
              robot_target_velocity = 0.0;
              robot_turn_command_rpm = 0.0f;
              robot_yaw_rate_cmd_deg_s = 0.0f;
              bt_rx.enable = 0;
              bt_rx.velocity = 0.0f;
              bt_rx.turn_rpm = 0.0f;
              bt_rx.yaw_rate = 0.0f;
              BT_SendString("OK:E0\r\n");
            }
            break;
          case BT_CMD_SET_LQR_GAINS:
            bt_rx.lqr_gains[0] = bt_cmd.params[0];
            bt_rx.lqr_gains[1] = bt_cmd.params[1];
            bt_rx.lqr_gains[2] = bt_cmd.params[2];
            bt_rx.lqr_gains[3] = bt_cmd.params[3];
            BT_SendString("OK:K\r\n");
            break;
          case BT_CMD_SET_HEIGHT:
            lr_control = bt_cmd.params[0];
            bt_rx.height = bt_cmd.params[0];
            BT_SendString("OK:H\r\n");
            break;
          case BT_CMD_SET_LEG_LEVEL_PID:
            Leg_Level_Kp = (double)bt_cmd.params[0];
            Leg_Level_Ki = (double)bt_cmd.params[1];
            Leg_Level_Kd = (double)bt_cmd.params[2];
            bt_rx.leg_kp = bt_cmd.params[0];
            bt_rx.leg_ki = bt_cmd.params[1];
            bt_rx.leg_kd = bt_cmd.params[2];
            BT_SendString("OK:L\r\n");
            break;
          case BT_CMD_SET_LEG_OFFSET:
            offset_Leg = bt_cmd.params[0];
            bt_rx.leg_offset = bt_cmd.params[0];
            BT_SendString("OK:G\r\n");
            break;
          case BT_CMD_SET_LED_COLOR:
            ws2812_r = (uint8_t)bt_cmd.params[0];
            ws2812_g = (uint8_t)bt_cmd.params[1];
            ws2812_b = (uint8_t)bt_cmd.params[2];
            BT_SendString("OK:C\r\n");
            break;
          default:
            break;
        }
      }
    }

    /* --- Telemetry (~30 Hz) — send directly from ISR --- */
    if (++bt_telem_div >= (1000U / BT_TELEMETRY_HZ))
    {
      bt_telem_div = 0;
      bt_tx.angle       = angle;
      bt_tx.gyro        = gyro_rate_x;
      bt_tx.imu_off     = (float)imu_offset;
      bt_tx.vel_output  = (float)robot_velocity_output;
      bt_tx.balance_out = (float)balance_output;
      bt_tx.height      = lr_control;
      bt_tx.imu_roll    = (float)roll;
      bt_tx.target_vel  = (float)robot_target_velocity;
      bt_tx.bal_kp      = (float)Balance_Kp;
      bt_tx.bal_ki      = (float)Balance_Ki;
      bt_tx.bal_kd      = (float)Balance_Kd;
      bt_tx.vel_kp      = (float)robot_velocity_kp;
      bt_tx.vel_ki      = (float)robot_velocity_ki;
      bt_tx.vel_kd      = (float)robot_velocity_kd;
      bt_tx.leg_kp      = (float)Leg_Level_Kp;
      bt_tx.leg_ki      = (float)Leg_Level_Ki;
      bt_tx.leg_kd      = (float)Leg_Level_Kd;
      bt_tx.leg_offset  = offset_Leg;
      bt_tx.turn_rpm    = robot_turn_command_rpm;
      bt_tx.yaw_rate    = robot_yaw_rate_cmd_deg_s;
      bt_tx.hL_mm       = (float)hL_mm;
      bt_tx.hR_mm       = (float)hR_mm;
      bt_tx.ws2812_r    = ws2812_r;
      bt_tx.ws2812_g    = ws2812_g;
      bt_tx.ws2812_b    = ws2812_b;
      BT_SendTelemetry(&bt_tx);
    }

    /* --- Heartbeat (1 Hz) — send directly from ISR --- */
    if (++bt_hello_div >= 1000U)
    {

      bt_hello_div = 0;
      //BT_SendString("HELLO\r\n");

    }

  }

}

void HAL_TIM_PWM_PulseFinishedHalfCpltCallback(TIM_HandleTypeDef *htim)
{
#if (ENABLE_WS2812 != 0U)
  if (htim->Instance == TIM8)
  {
    ws2812_update_buffer(&ws2812, &ws2812.dma_buffer[0]);
  }
#else
  (void)htim;
#endif
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
#if (ENABLE_WS2812 != 0U)
  if (htim->Instance == TIM8)
  {
    ws2812_update_buffer(&ws2812, &ws2812.dma_buffer[BUFFER_SIZE]);
  }
#else
  (void)htim;
#endif
}


/**
  * @brief  ODrive initialization sequence
  * @retval None
  */
void ODrive_Demo_InitSequence(void)
{
  // Wait for ODrive to start up
  DelayMs_GetTick(2000);

  for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
  {
    // Request version information
    ODrive_RequestVersion(&odrive_can, odrive_node_ids[i]);
    DelayMs_GetTick(100);

    // Clear any errors
    ODrive_ClearErrors(&odrive_can, odrive_node_ids[i], 0);
    DelayMs_GetTick(100);

    // Set control mode to velocity control with passthrough input
    ODrive_SetControllerMode(&odrive_can, odrive_node_ids[i],
                            ODRIVE_CONTROL_MODE_VELOCITY_CONTROL,
                            ODRIVE_INPUT_MODE_PASSTHROUGH);
    DelayMs_GetTick(100);

    // Set reasonable limits
    ODrive_SetLimits(&odrive_can, odrive_node_ids[i], 10.0f, 20.0f); // 10 rev/s, 20A
    DelayMs_GetTick(100);

    // Enable ODrive axis (this will start calibration if needed)
    ODrive_SetAxisState(&odrive_can, odrive_node_ids[i], ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL);

    // Wait until calibration completes and axis actually enters closed-loop
    // (ODrive may take multiple seconds here if it needs full calibration)
    if (!ODrive_WaitForClosedLoopReady(i, 20000))
    {
      // Leave control disabled if ODrive didn't become ready
      odrive_enabled = 0;
      velocity_control_enabled = 0;
      return;
    }
  }

  // Enable velocity control via timer interrupt
  odrive_enabled = 1;
  velocity_control_enabled = 1;
}

/**
  * @brief  Get current encoder position
  * @retval Current encoder position in turns

  * @brief  ODrive control loop
  * @retval None
  */
void ODrive_Demo_ControlLoop(void)
{
  static uint32_t last_control_time = 0;
  static float position_command = 0.0f;
  static uint8_t demo_state = 0;

  // Run control loop at 10 Hz
  if (HAL_GetTick() - last_control_time >= 100)
  {
    switch (demo_state)
    {
      case 0: // Idle state - set axis to closed loop
        if (!odrive_enabled)
        {
          for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
          {
            ODrive_SetAxisState(&odrive_can, odrive_node_ids[i], ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL);
          }
          odrive_enabled = 1;
        }
        demo_state = 1;
        break;

      case 1: // Position control demo
        position_command += 0.1f; // Increment position
        if (position_command > 5.0f) {
          position_command = -5.0f;
        }
        for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
        {
          ODrive_SetInputPos(&odrive_can, odrive_node_ids[i], position_command, 0, 0);
        }
        break;

      default:
        demo_state = 0;
        break;
    }



    last_control_time = HAL_GetTick();
  }
}

/**
  * @brief  Request data from ODrive periodically
  * @retval None
  */
void ODrive_Demo_RequestData(void)
{
  static uint32_t last_request_time = 0;
  static uint8_t request_counter = 0;

  // Request different data types in sequence every 500ms
  if (HAL_GetTick() - last_request_time >= 500)
  {
    switch (request_counter % 6)
    {
      case 0:
        for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
        {
          ODrive_RequestHeartbeat(&odrive_can, odrive_node_ids[i]);
        }
        break;
      case 1:
        // Encoder estimates disabled
        break;
      case 2:
        for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
        {
          ODrive_RequestTemperature(&odrive_can, odrive_node_ids[i]);
        }
        break;
      case 3:
        // Reserved
        break;
      case 4:
        for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
        {
          ODrive_RequestTorques(&odrive_can, odrive_node_ids[i]);
        }
        break;
      case 5:
        for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
        {
          ODrive_RequestPowers(&odrive_can, odrive_node_ids[i]);
        }
        break;
    }

    request_counter++;
    last_request_time = HAL_GetTick();
  }
}

/**
  * @brief  Send commands to ODrive
  * @retval None
  */
void ODrive_Demo_SendCommands(void)
{
  // This function can be used to send periodic commands
  // Currently handled in ODrive_Demo_ControlLoop
}

/**
  * @brief  CAN RX callback for handling ODrive responses
  * @param  hcan: CAN handle pointer
  * @retval None
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  // Keep ISR short: read frames and enqueue them for main-loop parsing.
  CAN_RxHeaderTypeDef hdr;
  uint8_t data[8];

  while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
  {
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
    {
      break;
    }

    uint16_t head = can_rx_q_head;
    uint16_t next_head = (uint16_t)((head + 1U) % CAN_RX_QUEUE_LEN);

    if (next_head == can_rx_q_tail)
    {
      // Queue full: drop the frame, but keep draining FIFO to avoid overrun.
      can_rx_q_dropped++;
      continue;
    }

    can_rx_q[head].std_id = hdr.StdId;
    can_rx_q[head].dlc = hdr.DLC;
    memcpy(can_rx_q[head].data, data, 8);
    __DMB();
    can_rx_q_head = next_head;
  }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
  if ((hcan == NULL) || (hcan->Instance != CAN1))
  {
    return;
  }

  can1_error_irq_count++;
  can1_last_error = HAL_CAN_GetError(hcan);
  can1_state_u32 = (uint32_t)HAL_CAN_GetState(hcan);
  can1_recover_requested = 1U;
}

static void CAN1_ProcessRxQueue(void)
{
  // Drain queued CAN frames and parse in thread context (not ISR).
  while (can_rx_q_tail != can_rx_q_head)
  {
    __DMB();
    const can_rx_frame_t frame = can_rx_q[can_rx_q_tail];
    can_rx_q_tail = (uint16_t)((can_rx_q_tail + 1U) % CAN_RX_QUEUE_LEN);

    // Copy to ODrive CAN handle for consistency
    memcpy((uint8_t*)odrive_can.rx_data, (uint8_t*)frame.data, 8);

    uint8_t node_id = ODrive_GetNodeIDFromCANID(frame.std_id);
    ODrive_CAN_CommandID_t cmd_id = ODrive_GetCmdIDFromCANID(frame.std_id);

    int8_t idx = ODrive_IndexFromNodeId(node_id);
    if (idx < 0)
    {
      continue;
    }

    switch (cmd_id)
    {
      case ODRIVE_CMD_GET_VERSION:
        ODrive_ParseVersion((uint8_t*)frame.data, &odrive_version[idx]);
        break;
      case ODRIVE_CMD_HEARTBEAT:
        ODrive_ParseHeartbeat((uint8_t*)frame.data, &odrive_heartbeat[idx]);
        odrive_heartbeat_last_update_ms[idx] = HAL_GetTick();
        break;
      case ODRIVE_CMD_GET_ERROR:
        ODrive_ParseError((uint8_t*)frame.data, &odrive_error[idx]);
        break;
      case ODRIVE_CMD_GET_ENCODER_ESTIMATES:
        ODrive_ParseEncoderEstimates((uint8_t*)frame.data, &odrive_encoder[idx]);
        encoder_position[idx] = odrive_encoder[idx].pos_estimate;
        encoder_velocity[idx] = odrive_encoder[idx].vel_estimate;
        encoder_velocity_filtered[idx] = velocity_filter_alpha * encoder_velocity[idx] +
            (1.0f - velocity_filter_alpha) * encoder_velocity_filtered[idx];
        encoder_last_update_ms[idx] = HAL_GetTick();
        break;
      case ODRIVE_CMD_GET_TEMPERATURE:
        ODrive_ParseTemperature((uint8_t*)frame.data, &odrive_temperature[idx]);
        break;
      case ODRIVE_CMD_GET_TORQUES:
        ODrive_ParseTorques((uint8_t*)frame.data, &odrive_torques[idx]);
        break;
      case ODRIVE_CMD_GET_POWERS:
        ODrive_ParsePowers((uint8_t*)frame.data, &odrive_powers[idx]);
        break;
      default:
        break;
    }
  }
}

/**
  * @brief  Read current encoder position
  * @retval Current encoder position in turns
  */
float ODrive_ReadEncoderPosition(void)
{
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - encoder_last_update_ms[0]) > ODRIVE_ENCODER_STALE_MS)
  {
    return 0.0f;
  }
  return encoder_position[0];
}

/**
  * @brief  Read current encoder velocity (filtered)
  * @retval Current filtered encoder velocity in turns/s
  */
float ODrive_ReadEncoderVelocity(void)
{
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - encoder_last_update_ms[0]) > ODRIVE_ENCODER_STALE_MS)
  {
    return 0.0f;
  }
  return encoder_velocity_filtered[0];
}

/**
  * @brief  Set velocity controller gains
  * @param  vel_gain: Velocity proportional gain
  * @param  vel_integrator_gain: Velocity integrator gain
  * @retval None
  */
void ODrive_SetVelocityGain(float vel_gain, float vel_integrator_gain)
{
  for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
  {
    ODrive_SetVelGains(&odrive_can, odrive_node_ids[i], vel_gain, vel_integrator_gain);
  }
}

/**
  * @brief  Read raw encoder velocity (unfiltered)
  * @retval Current raw encoder velocity in turns/s
  */
float ODrive_ReadEncoderVelocityRaw(void)
{
  uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - encoder_last_update_ms[0]) > ODRIVE_ENCODER_STALE_MS)
  {
    return 0.0f;
  }
  return encoder_velocity[0];
}

/**
  * @brief  Set velocity filter coefficient
  * @param  alpha: Filter coefficient (0.0 = heavy filtering, 1.0 = no filtering)
  * @retval None
  */
void ODrive_SetVelocityFilter(float alpha)
{
  if (alpha >= 0.0f && alpha <= 1.0f)
  {
    velocity_filter_alpha = alpha;
  }
}

static inline double Robot_DriveRpmToMps(double drive_rpm)
{
  const double r = (double)ROBOT_WHEEL_RADIUS_M;
  const double gear = (double)ROBOT_DRIVE_RPM_PER_WHEEL_RPM;
  if (r <= 0.0 || gear <= 0.0)
  {
    return 0.0;
  }

  // wheel_rpm = drive_rpm / gear
  // v = wheel_rpm * (2*pi*r) / 60
  return (drive_rpm / gear) * (2.0 * (double)M_PI * r) / 60.0;
}

static inline double Robot_MpsToDriveRpm(double v_mps)
{
  const double r = (double)ROBOT_WHEEL_RADIUS_M;
  const double gear = (double)ROBOT_DRIVE_RPM_PER_WHEEL_RPM;
  if (r <= 0.0 || gear <= 0.0)
  {
    return 0.0;
  }

  // wheel_rpm = v * 60 / (2*pi*r)
  // drive_rpm = wheel_rpm * gear
  return (v_mps * 60.0 / (2.0 * (double)M_PI * r)) * gear;
}


static inline void Control_FastISR(void)
{
  // Fast ISR runs at ODRIVE_TX_HZ.
  // - Update balance PID at PID_LOOP_HZ.
  // - Update robot velocity PID (outer loop) at ROBOT_VEL_PID_HZ (runs on PID ticks, not every ODRIVE tick).
  // - Transmit ODrive velocity command at ODRIVE_TX_HZ.
  // IMPORTANT: Do not do any blocking I/O here (no I2C, no UART, no delays).

  static uint8_t pid_tick_div = 0;
  pid_tick_div++;

  // PID update (every PID_TICKS_PER_UPDATE ticks)
  if (pid_tick_div >= (uint8_t)PID_TICKS_PER_UPDATE)
  {
    pid_tick_div = 0;

    // Robot velocity PID (outer loop) executed on PID ticks.
    // Feeds the balance PID angle setpoint via robot_velocity_output.
    {
      static uint16_t vel_pid_div = 0;
      vel_pid_div++;
      if (vel_pid_div >= (uint16_t)CONTROL_TICKS_PER_ROBOT_VEL_PID)
      {
        vel_pid_div = 0;

        // Use AB encoder RPM as feedback (low-pass filtered, already signed per ABENC_*_RPM_SIGN)
        double left_rpm = (double)ABEncoder_LeftRPMFiltered();
        double right_rpm = (double)ABEncoder_RightRPMFiltered();
        robot_current_velocity = 0.5 * (left_rpm + right_rpm);

        // Telemetry: robot forward velocity in m/s (derived from drive RPM).
        robot_current_velocity_mps = Robot_DriveRpmToMps(robot_current_velocity);
        robot_current_velocity_mps_f32 = (float)robot_current_velocity_mps;

        // Convert commanded m/s -> internal drive RPM setpoint for the existing PID.
        robot_target_velocity_rpm = Robot_MpsToDriveRpm(robot_target_velocity);

        robot_velocity_output = PID_robot(robot_target_velocity_rpm,
                                          robot_current_velocity,
                                          robot_velocity_kp,
                                          robot_velocity_ki,
                                          robot_velocity_kd,
                                          (double*)&robot_velocity_integral_error,
                                          (double*)&robot_velocity_previous_error);

      }
    }

    // Safety cut-out: disable if tilted beyond ±45 degrees
    if (angle > 50.0f || angle < -50.0f)
    {
      balance_output = 0;
      velocity_command = 0.0f;
    }
    else
    {
      balance_output = Balance_PID(robot_velocity_output, angle, gyro_rate_x, (double*)&balance_integral_error);

      // Drive wheels from balance controller output.
      // velocity_command is in RPM when VELOCITY_COMMAND_IS_RPM=1.
      float cmd_rpm = (float)balance_output * balance_to_rpm_scale;
      if (cmd_rpm > velocity_command_limit_rpm) cmd_rpm = velocity_command_limit_rpm;
      if (cmd_rpm < -velocity_command_limit_rpm) cmd_rpm = -velocity_command_limit_rpm;

      velocity_command = cmd_rpm;
 

    }

    // One pending slow-loop tick per PID update.
    if (control_tick_count < 1000000U)
    {
      control_tick_count++;
    }
  }

  // Transmit velocity command to ODrive every ISR tick (ODRIVE_TX_HZ, faster than PID_LOOP_HZ).
  // Non-blocking; skip if BUSY.
  if (velocity_control_enabled && odrive_enabled)
  {
    HAL_StatusTypeDef can_status = ODrive_CAN_CheckBusStatus(&odrive_can);
    if (can_status == HAL_OK)
    {
      // Compute per-wheel RPM from base + turn commands.
      float base_rpm = velocity_command;
      float turn_rpm = robot_turn_command_rpm + Robot_YawRateDegS_ToTurnRpm(robot_yaw_rate_cmd_deg_s);
      turn_rpm = clamp_f32(turn_rpm, -turn_command_limit_rpm, turn_command_limit_rpm);

      // Combine into per-wheel RPM command (robot frame).
      float left_rpm = base_rpm + turn_rpm;
      float right_rpm = base_rpm - turn_rpm;

      // Clamp each wheel to the same safety limit used for base motion.
      left_rpm = clamp_f32(left_rpm, -velocity_command_limit_rpm, velocity_command_limit_rpm);
      right_rpm = clamp_f32(right_rpm, -velocity_command_limit_rpm, velocity_command_limit_rpm);

      // Axis-specific wheel RPM to transmit.
      float wheel_rpm = 0.0f;

      if (angle > 50.0f || angle < -50.0f)  // tilted too much, cut velocity
      {
        left_rpm = 0.0f;
        right_rpm = 0.0f;
      }

      // Round-robin the axes to reduce CAN bandwidth:
      // - Still runs at ODRIVE_TX_HZ overall
      // - Per-axis update rate becomes ODRIVE_TX_HZ / ODRIVE_COUNT
      static uint8_t tx_axis_rr = 0;
      uint8_t i = tx_axis_rr;
      bool advance_rr = true;

      if (ODrive_IsAxisClosedLoopReady(i))
      {
        wheel_rpm = (i == 0U) ? left_rpm : right_rpm;
        float vel_cmd = wheel_rpm * ODRIVE_INPUT_VEL_SCALE;
        float dir = (i == 0U) ? LEFT_ODRIVE_DIR : RIGHT_ODRIVE_DIR;
        vel_cmd *= dir;

        if (!vel_command_enable)
        {
          vel_cmd = 0.0f;
        }

        HAL_StatusTypeDef st = ODrive_SetInputVel(&odrive_can, odrive_node_ids[i], vel_cmd, torque_command);
        if (st == HAL_OK)
        {
          odrive_last_tx_vel_cmd[i] = vel_cmd;
          odrive_last_tx_ms[i] = HAL_GetTick();
          odrive_tx_ok_count[i]++;
        }
        else if (st == HAL_BUSY)
        {
          odrive_tx_busy_count[i]++;
          // Mailboxes were full; retry the same axis next tick so we don't
          // systematically starve one side when BUSY happens intermittently.
          advance_rr = false;
        }
        else
        {
          odrive_tx_err_count[i]++;
        }
      }

      if (advance_rr)
      {
        tx_axis_rr++;
        if (tx_axis_rr >= ODRIVE_COUNT)
        {
          tx_axis_rr = 0;
        }
      }
    }
  }

}


void Control_loop(){
  // Slow tasks only (run in main loop when a TIM3 tick is pending).
  // Fast balance PID and ODrive velocity command are executed in the TIM3 ISR.

  // Robot velocity PID is executed in the TIM3 ISR (Control_FastISR) so it stays deterministic.

  {
    // Drain CAN RX queue early so heartbeats/errors stay up to date without doing work in ISR.
    CAN1_ProcessRxQueue();

    // CAN health snapshot
    can1_last_error = HAL_CAN_GetError(&hcan1);
    can1_tx_free_level = HAL_CAN_GetTxMailboxesFreeLevel(&hcan1);
    can1_rx_fifo0_level = HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0);
    can1_state_u32 = (uint32_t)HAL_CAN_GetState(&hcan1);

    // ODrive readiness snapshot
    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
    {
      odrive_hb_age_ms[i] = (uint32_t)(now - odrive_heartbeat_last_update_ms[i]);
      odrive_ready_u8[i] = ODrive_IsAxisClosedLoopReady(i) ? 1U : 0U;
    }
  }

  CAN1_RecoverIfNeeded();
  // Check CAN bus status; do not skip the whole control loop on HAL_BUSY
  HAL_StatusTypeDef can_status = ODrive_CAN_CheckBusStatus(&odrive_can);
  if (can_status == HAL_ERROR)
  {
    return;
  }

  // If the ODrive isn't configured to stream heartbeats periodically,
  // we must poll heartbeats ourselves or ODrive_IsAxisClosedLoopReady() will stay false.
  // Poll at 10 Hz to keep the state fresh without loading the bus.
  {
    static uint32_t last_hb_poll_ms = 0;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_hb_poll_ms) >= 100U)
    {
      last_hb_poll_ms = now;
      if (can_status == HAL_OK)
      {
        for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
        {
          (void)ODrive_RequestHeartbeat(&odrive_can, odrive_node_ids[i]);
        }
      }
    }
  }

  // Deferred ODrive enable:
  // If you comment out ODrive_Demo_InitSequence(), the ODrive will stay IDLE and ignore velocity commands.
  // This logic sends the minimal setup only when we actually request non-zero motion.
  {
    static uint32_t last_enable_attempt_ms = 0;
    const float vel_enable_threshold = 0.05f;   // turns/s (ODrive units)
    const uint32_t enable_retry_period_ms = 500;
    uint32_t now = HAL_GetTick();

    // Consider both forward (base) and turn (differential) commands when deciding if we should
    // bring the ODrive into closed-loop.
    float base_rpm = velocity_command;
    float turn_rpm = robot_turn_command_rpm + Robot_YawRateDegS_ToTurnRpm(robot_yaw_rate_cmd_deg_s);
    turn_rpm = clamp_f32(turn_rpm, -turn_command_limit_rpm, turn_command_limit_rpm);
    float left_rpm = base_rpm + turn_rpm;
    float right_rpm = base_rpm - turn_rpm;
    float max_abs_rpm = fmaxf(fabsf(left_rpm), fabsf(right_rpm));
    float odrive_vel_request = max_abs_rpm * ODRIVE_INPUT_VEL_SCALE;

    bool want_motion = (fabsf(odrive_vel_request) > vel_enable_threshold);
    if (want_motion && (can_status == HAL_OK) && ((uint32_t)(now - last_enable_attempt_ms) >= enable_retry_period_ms))
    {
      for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
      {
        if (ODrive_IsAxisClosedLoopReady(i))
        {
          continue;
        }

        // Minimal bring-up: clear errors, set controller mode, set limits, request closed-loop.
        (void)ODrive_ClearErrors(&odrive_can, odrive_node_ids[i], 0);
        (void)ODrive_SetControllerMode(&odrive_can, odrive_node_ids[i],
                                       ODRIVE_CONTROL_MODE_VELOCITY_CONTROL,
                                       ODRIVE_INPUT_MODE_PASSTHROUGH);
        (void)ODrive_SetLimits(&odrive_can, odrive_node_ids[i], 10.0f, 20.0f);
        (void)ODrive_SetAxisState(&odrive_can, odrive_node_ids[i], ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL);
        (void)ODrive_RequestHeartbeat(&odrive_can, odrive_node_ids[i]);
      }

      // Allow the rest of the control code to run once we're actively trying to move.
      odrive_enabled = 1;
      velocity_control_enabled = 1;
      last_enable_attempt_ms = now;
    }
  }

  // Check if gains need to be updated
  if (update_gains && odrive_enabled)
  {
    for (uint8_t i = 0; i < ODRIVE_COUNT; i++)
    {
      ODrive_SetVelGains(&odrive_can, odrive_node_ids[i], vel_gain, vel_integrator_gain);
    }
    update_gains = 0;  // Reset flag
  }
 // BT command processing + telemetry moved to main loop (throttled)
}



/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
    __NOP();
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
