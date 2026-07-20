#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define BT_RX_BUF_SIZE   256
#define BT_TX_BUF_SIZE   384
#define BT_CMD_MAX_LEN   128

/* ──────────────────────────────────────────────
 *  RX — ข้อมูลที่รับจาก Bluetooth (คำสั่ง)
 * ────────────────────────────────────────────── */

typedef enum {
  BT_CMD_NONE = 0,
  BT_CMD_SET_LQR_GAINS,    // $K,k1,k2,k3,k4
  BT_CMD_SET_VELOCITY,      // $V,velocity
  BT_CMD_ENABLE,            // $E,0 or $E,1
  BT_CMD_SET_HEIGHT,        // $H,height  (lr_control)
  BT_CMD_SET_IMU_OFFSET,    // $O,offset
  BT_CMD_SET_BALANCE_PID,   // $P,kp,ki,kd
  BT_CMD_SET_VEL_PID,       // $R,kp,ki,kd
  BT_CMD_SET_TURN,          // $W,rpm
  BT_CMD_SET_YAW_RATE,      // $Y,deg_per_sec
  BT_CMD_SET_LEG_LEVEL_PID, // $L,kp,ki,kd
  BT_CMD_SET_LEG_OFFSET,    // $G,offset
  BT_CMD_SET_LED_COLOR,     // $C,r,g,b (0-255 each)
} BT_CmdType_t;

typedef struct {
  BT_CmdType_t type;
  float params[4];
} BT_Command_t;

typedef struct {
  float velocity;           // $V  — ความเร็วเป้าหมาย
  float turn_rpm;           // $W  — คำสั่งเลี้ยว (RPM)
  float yaw_rate;           // $Y  — อัตราหมุน yaw (deg/s)
  float imu_offset;         // $O  — ออฟเซ็ต IMU
  float height;             // $H  — ความสูง (lr_control)
  float leg_offset;         // $G  — ออฟเซ็ตขา
  int   enable;             // $E  — เปิด/ปิดระบบ (0 or 1)
  float lqr_gains[4];      // $K  — LQR gains (k1-k4)
  float balance_kp;         // $P  — Balance PID
  float balance_ki;
  float balance_kd;
  float vel_kp;             // $R  — Velocity PID
  float vel_ki;
  float vel_kd;
  float leg_kp;             // $L  — Leg Level PID
  float leg_ki;
  float leg_kd;
} BT_RxData_t;

/* ──────────────────────────────────────────────
 *  TX — ข้อมูลที่ส่งออกทาง Bluetooth (Telemetry)
 * ────────────────────────────────────────────── */

typedef struct {
  float angle;              // มุม pitch จาก IMU
  float gyro;               // อัตราการหมุน gyro X
  float imu_off;            // ค่าออฟเซ็ต IMU
  float vel_output;         // เอาต์พุตความเร็ว
  float balance_out;        // เอาต์พุตตัวควบคุมทรงตัว
  float height;             // ค่า lr_control
  float imu_roll;           // มุม roll จาก IMU
  float target_vel;         // ความเร็วเป้าหมาย
  float bal_kp;             // Balance PID gains
  float bal_ki;
  float bal_kd;
  float vel_kp;             // Velocity PID gains
  float vel_ki;
  float vel_kd;
  float leg_kp;             // Leg Level PID gains
  float leg_ki;
  float leg_kd;
  float leg_offset;         // ออฟเซ็ตขา
  float turn_rpm;           // คำสั่งเลี้ยว
  float yaw_rate;           // อัตราหมุน yaw
  float hL_mm;              // ความสูงขาซ้าย (mm)
  float hR_mm;              // ความสูงขาขวา (mm)
  uint8_t ws2812_r;         // WS2812 LED red (0-255)
  uint8_t ws2812_g;         // WS2812 LED green (0-255)
  uint8_t ws2812_b;         // WS2812 LED blue (0-255)
} BT_TxData_t;

/* ──────────────────────────────────────────────
 *  Functions
 * ────────────────────────────────────────────── */

void BT_Init(UART_HandleTypeDef *huart);
void BT_RxCallback(void);
void BT_ErrorCallback(void);
bool BT_Process(BT_Command_t *cmd);

void BT_SendTelemetry(const BT_TxData_t *tx);
void BT_SendString(const char *str);

#endif /* BLUETOOTH_H */
