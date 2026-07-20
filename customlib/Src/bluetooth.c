#include "bluetooth.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static UART_HandleTypeDef *bt_huart = NULL;

/* RX ring buffer */
static volatile uint8_t rx_ring[BT_RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;

/* Single-byte buffer for interrupt RX */
static uint8_t rx_byte;

/* Line buffer for assembling a complete command */
static char cmd_line[BT_CMD_MAX_LEN];
static uint16_t cmd_idx = 0;

/* TX buffer for formatted output */
static char tx_buf[BT_TX_BUF_SIZE];

/*
 * Raw polling TX — writes directly to USART data register.
 * Does NOT touch HAL lock, so interrupt-driven RX on the same
 * UART handle continues to work even when called from an ISR.
 */
static void BT_SendRaw(const uint8_t *data, uint16_t len)
{
  USART_TypeDef *uart = bt_huart->Instance;
  for (uint16_t i = 0; i < len; i++)
  {
    while (!(uart->SR & USART_SR_TXE)) {}
    uart->DR = data[i];
  }
  while (!(uart->SR & USART_SR_TC)) {}
}

static void BT_SetBaudRate(uint32_t baud)
{
  HAL_UART_DeInit(bt_huart);
  bt_huart->Init.BaudRate = baud;
  HAL_UART_Init(bt_huart);
}

void BT_Init(UART_HandleTypeDef *huart)
{
  bt_huart = huart;
  rx_head = 0;
  rx_tail = 0;
  cmd_idx = 0;

  /*
   * HC-06 default baud rate = 9600.
   * ขั้นตอน: เริ่มที่ 9600 -> ส่ง AT+BAUD8 -> HC-06 เปลี่ยนเป็น 115200
   *          -> re-init UART เป็น 115200
   *
   * หมายเหตุ: HC-06 ไม่ต้องการ \r\n ต่อท้าย AT command
   *          ถ้า HC-06 เป็น 115200 อยู่แล้ว คำสั่งนี้จะไม่มีผลเสีย (แค่ส่งขยะที่ 9600)
   */
  BT_SetBaudRate(9600);
  HAL_Delay(100);

  /* ส่ง AT+BAUD8 เพื่อตั้ง HC-06 เป็น 115200 */
  const char *at_cmd = "AT+BAUD8";
  HAL_UART_Transmit(bt_huart, (uint8_t *)at_cmd, (uint16_t)strlen(at_cmd), 200);
  HAL_Delay(500);  /* รอ HC-06 ตอบ OK115200 และ apply */

  /* เปลี่ยน UART เป็น 115200 ให้ตรงกับ HC-06 */
  BT_SetBaudRate(115200);
  HAL_Delay(100);

  /* Enable USART2 interrupt in NVIC (in case CubeMX didn't) */
  HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  /* Start receiving one byte at a time via interrupt */
  HAL_UART_Receive_IT(bt_huart, &rx_byte, 1);
}

void BT_RxCallback(void)
{
  
  /* Push received byte into ring buffer */
  uint16_t next = (rx_head + 1) % BT_RX_BUF_SIZE;
  if (next != rx_tail)

  {

    rx_ring[rx_head] = rx_byte;
    rx_head = next;

  }

  /* Re-arm for the next byte */
  HAL_UART_Receive_IT(bt_huart, &rx_byte, 1);

}

void BT_ErrorCallback(void)
{
  uint32_t err = bt_huart->ErrorCode;

  /* Clear error flags (ORE, FE, NE, PE) */
  __HAL_UART_CLEAR_OREFLAG(bt_huart);
  __HAL_UART_CLEAR_FEFLAG(bt_huart);
  __HAL_UART_CLEAR_NEFLAG(bt_huart);
  __HAL_UART_CLEAR_PEFLAG(bt_huart);

  /* Re-arm receive so UART doesn't stay locked */
  HAL_UART_Receive_IT(bt_huart, &rx_byte, 1);

  /* Report error back via BT */
  if (err & HAL_UART_ERROR_ORE)
    BT_SendString("$ERR,ORE\r\n");
  else if (err & HAL_UART_ERROR_FE)
    BT_SendString("$ERR,FE\r\n");
  else if (err & HAL_UART_ERROR_NE)
    BT_SendString("$ERR,NE\r\n");
  else if (err & HAL_UART_ERROR_PE)
    BT_SendString("$ERR,PE\r\n");
}

static bool RingBuf_Pop(uint8_t *out)
{
  if (rx_tail == rx_head)
    return false;
  *out = rx_ring[rx_tail];
  rx_tail = (rx_tail + 1) % BT_RX_BUF_SIZE;
  return true;
}

/* ใช้ atof() + strtok แทน sscanf %f เพราะ newlib-nano ไม่รองรับ sscanf %f */
static const char *next_tok(const char *str, const char **saveptr)
{
  if (str != NULL) *saveptr = str;
  if (*saveptr == NULL || **saveptr == '\0') return NULL;

  const char *start = *saveptr;
  while (**saveptr != ',' && **saveptr != '\0') (*saveptr)++;
  if (**saveptr == ',') (*saveptr)++;
  return start;
}

static bool ParseCommand(const char *line, BT_Command_t *cmd)
{
  cmd->type = BT_CMD_NONE;
  cmd->params[0] = cmd->params[1] = cmd->params[2] = cmd->params[3] = 0.0f;

  if (line[0] != '$')
    return false;

  if (line[2] != ',')
    return false;

  const char *payload = &line[3];
  const char *saveptr = NULL;
  const char *tok;

  switch (line[1])
  {
    case 'K': /* $K,k1,k2,k3,k4 */
    {
      tok = next_tok(payload, &saveptr);
      if (!tok) break;
      cmd->params[0] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[1] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[2] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[3] = (float)atof(tok);
      cmd->type = BT_CMD_SET_LQR_GAINS;
      return true;
    }
    case 'V': /* $V,velocity */
      cmd->type = BT_CMD_SET_VELOCITY;
      cmd->params[0] = (float)atof(payload);
      return true;

    case 'E': /* $E,0 or $E,1 */
      cmd->type = BT_CMD_ENABLE;
      cmd->params[0] = (float)atoi(payload);
      return true;

    case 'H': /* $H,height  (lr_control) */
      cmd->type = BT_CMD_SET_HEIGHT;
      cmd->params[0] = (float)atof(payload);
      return true;
    case 'O': /* $O,offset */
      cmd->type = BT_CMD_SET_IMU_OFFSET;
      cmd->params[0] = (float)atof(payload);
      return true;

    case 'P': /* $P,kp,ki,kd  (Balance PID gains) */
    {
      tok = next_tok(payload, &saveptr);
      if (!tok) break;
      cmd->params[0] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[1] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[2] = (float)atof(tok);
      cmd->type = BT_CMD_SET_BALANCE_PID;
      return true;
    }
    case 'R': /* $R,kp,ki,kd  (Robot velocity PID gains) */
    {
      tok = next_tok(payload, &saveptr);
      if (!tok) break;
      cmd->params[0] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[1] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[2] = (float)atof(tok);
      cmd->type = BT_CMD_SET_VEL_PID;
      return true;
    }
    case 'W': /* $W,rpm  (Turn command in RPM) */
    {
      tok = next_tok(payload, &saveptr);
      if (!tok) break;
      cmd->params[0] = (float)atof(tok);
      cmd->type = BT_CMD_SET_TURN;
      return true;
    }
    case 'Y': /* $Y,deg_per_sec  (Yaw-rate command) */
    {
      tok = next_tok(payload, &saveptr);
      if (!tok) break;
      cmd->params[0] = (float)atof(tok);
      cmd->type = BT_CMD_SET_YAW_RATE;
      return true;
    }
    case 'L': /* $L,kp,ki,kd  (Leg Level PID gains) */
    {
      tok = next_tok(payload, &saveptr);
      if (!tok) break;
      cmd->params[0] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[1] = (float)atof(tok);
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[2] = (float)atof(tok);
      cmd->type = BT_CMD_SET_LEG_LEVEL_PID;
      return true;
    }
    case 'G': /* $G,offset  (Leg roll offset) */
    {
      tok = next_tok(payload, &saveptr);
      if (!tok) break;
      cmd->params[0] = (float)atof(tok);
      cmd->type = BT_CMD_SET_LEG_OFFSET;
      return true;
    }

    case 'C': /* $C,r,g,b  (LED color RGB 0-255) */
    {
      tok = next_tok(payload, &saveptr);
      if (!tok) break;
      cmd->params[0] = (float)atoi(tok);  /* Red */
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[1] = (float)atoi(tok);  /* Green */
      tok = next_tok(NULL, &saveptr);
      if (!tok) break;
      cmd->params[2] = (float)atoi(tok);  /* Blue */
      cmd->type = BT_CMD_SET_LED_COLOR;
      return true;
    }

    default:
      break;
  }
  return false;
}

bool BT_Process(BT_Command_t *cmd)
{
  uint8_t ch;
  while (RingBuf_Pop(&ch))
  {
    if (ch == '\n' || ch == '\r')
    {
      if (cmd_idx > 0)
      {
        cmd_line[cmd_idx] = '\0';
        cmd_idx = 0;
        if (ParseCommand(cmd_line, cmd))
          return true;
      }
      continue;
    }

    if (cmd_idx < BT_CMD_MAX_LEN - 1)
    {
      cmd_line[cmd_idx++] = (char)ch;
    }
    else
    {
      /* Line too long, discard */
      cmd_idx = 0;
    }
  }

  cmd->type = BT_CMD_NONE;
  return false;
}

/* newlib-nano (--specs=nano.specs) ไม่รองรับ %f โดย default
 * แปลง float เป็น integer เอง เพื่อไม่ต้องแก้ linker flags */
static int float_to_str(char *buf, int buf_size, float val, int decimals)
{
  int neg = 0;
  if (val < 0.0f) { neg = 1; val = -val; }

  /* scale ตาม จำนวนทศนิยม */
  float scale = 1.0f;
  for (int i = 0; i < decimals; i++) scale *= 10.0f;

  int32_t scaled = (int32_t)(val * scale + 0.5f);
  int32_t int_part = scaled;
  for (int i = 0; i < decimals; i++) int_part /= 10;
  int32_t frac_part = scaled;
  for (int i = 0; i < decimals; i++) frac_part -= int_part * (int32_t)(scale / 1);
  if (frac_part < 0) frac_part = -frac_part;

  /* สร้าง format string สำหรับ frac: %0Xd */
  char fmt[16];
  snprintf(fmt, sizeof(fmt), "%%s%%ld.%%0%dld", decimals);

  return snprintf(buf, buf_size, fmt,
                  neg ? "-" : "", (long)int_part, (long)frac_part);
}

/* $T — all telemetry (23 fields) */
void BT_SendTelemetry(const BT_TxData_t *tx)
{
  if (bt_huart == NULL || tx == NULL)
    return;

  /* State fields */
  char s0[12], s1[12], s2[12], s3[12], s4[12], s5[12], s6[12], s7[12];
  float_to_str(s0, sizeof(s0), tx->angle,       3);
  float_to_str(s1, sizeof(s1), tx->gyro,        3);
  float_to_str(s2, sizeof(s2), tx->imu_off,     3);
  float_to_str(s3, sizeof(s3), tx->vel_output,  4);
  float_to_str(s4, sizeof(s4), tx->balance_out, 1);
  float_to_str(s5, sizeof(s5), tx->height,      4);
  float_to_str(s6, sizeof(s6), tx->imu_roll,    3);
  float_to_str(s7, sizeof(s7), tx->hL_mm - tx->hR_mm, 4);

  /* Gains & settings fields */
  char g0[12], g1[12], g2[12], g3[12], g4[12], g5[12], g6[12];
  char g7[12], g8[12], g9[12], g10[12], g11[12], g12[12];
  char g13[12], g14[12];
  float_to_str(g0,  sizeof(g0),  tx->target_vel,  3);
  float_to_str(g1,  sizeof(g1),  tx->bal_kp,      3);
  float_to_str(g2,  sizeof(g2),  tx->bal_ki,      3);
  float_to_str(g3,  sizeof(g3),  tx->bal_kd,      3);
  float_to_str(g4,  sizeof(g4),  tx->vel_kp,      3);
  float_to_str(g5,  sizeof(g5),  tx->vel_ki,      3);
  float_to_str(g6,  sizeof(g6),  tx->vel_kd,      3);
  float_to_str(g7,  sizeof(g7),  tx->leg_kp,      4);
  float_to_str(g8,  sizeof(g8),  tx->leg_ki,      4);
  float_to_str(g9,  sizeof(g9),  tx->leg_kd,      4);
  float_to_str(g10, sizeof(g10), tx->leg_offset,  3);
  float_to_str(g11, sizeof(g11), tx->turn_rpm,    2);
  float_to_str(g12, sizeof(g12), tx->yaw_rate,    2);
  float_to_str(g13, sizeof(g13), tx->hL_mm,       2);
  float_to_str(g14, sizeof(g14), tx->hR_mm,       2);

  int len = snprintf(tx_buf, BT_TX_BUF_SIZE,
                     "$T,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\r\n",
                     s0, s1, s2, s3, s4, s5, s6, s7,
                     g0, g1, g2, g3, g4, g5, g6,
                     g7, g8, g9, g10, g11, g12, g13, g14);

  if (len > 0 && len < BT_TX_BUF_SIZE)
  {
    BT_SendRaw((uint8_t *)tx_buf, (uint16_t)len);
  }
}

void BT_SendString(const char *str)
{
  if (bt_huart == NULL || str == NULL)
    return;

  uint16_t len = (uint16_t)strlen(str);
  if (len > 0)
  {
    BT_SendRaw((uint8_t *)str, len);
  }
}
