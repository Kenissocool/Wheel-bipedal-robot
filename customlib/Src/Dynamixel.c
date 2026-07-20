/*
 * dxl_protocol.c
 *
 *  Created on: Dec 1, 2025
 *      Author: krian
 */
/* dxl_protocol.c */
#include "Dynamixel.h"
#include "usart.h"
#include "utility.h"
#include <stdio.h>

// --- Variables ---
int32_t dxl_present_position = 0;
int32_t dxl_present_velocity = 0;
int16_t dxl_present_current  = 0;
float pos_deg = 0;
float cur_mA = 0;

int32_t dxl_present_position_id2 = 0;
int32_t dxl_present_velocity_id2 = 0;
int16_t dxl_present_current_id2  = 0;
float pos_deg_id2 = 0;
float cur_mA_id2 = 0;

uint8_t pkt_3[32];
uint8_t pkt_3_id2[32];

// --- Packets Definitions (Not static anymore to be seen by main) ---
const uint8_t pkt_1[] = {0xFF,0xFF,0xFD,0x00,0x01,0x06,0x00,0x03,0x40,0x00,0x01,0xDB,0x66}; // ID 1 Torque ON
const uint8_t change_baud_id1_9600[] = {0xFF,0xFF,0xFD,0x00,0x01,0x06,0x00,0x03,0x08,0x00,0x00,0x8F,0xE6};
const uint8_t pkt_2[] = {0xFF,0xFF,0xFD,0x00,0x01,0x06,0x00,0x03,0x41,0x00,0x01,0xCC,0xE6}; // ID 1 LED ON
const uint8_t pkt_5[] = {0xFF,0xFF,0xFD,0x00,0x01,0x06,0x00,0x03,0x41,0x00,0x00,0xC9,0x66}; // ID 1 LED OFF

const uint8_t change_baud_id2_9600[] = {0xFF,0xFF,0xFD,0x00,0x02,0x06,0x00,0x03,0x08,0x00,0x00,0xBF,0xE5};
const uint8_t pkt_1_id2[] = {0xFF,0xFF,0xFD,0x00,0x02,0x06,0x00,0x03,0x40,0x00,0x01,0xEB,0x65}; // ID 2 Torque ON
const uint8_t pkt_2_id2[] = {0xFF,0xFF,0xFD,0x00,0x02,0x06,0x00,0x03,0x41,0x00,0x01,0xFC,0xE5}; // ID 2 LED ON
const uint8_t pkt_5_id2[] = {0xFF,0xFF,0xFD,0x00,0x02,0x06,0x00,0x03,0x41,0x00,0x00,0xDB,0x65}; // ID 2 LED OFF

// --- Combined READ packets ---
// Read addr 0x007E (Present Current), length 10 bytes → gets Current(2) + Velocity(4) + Position(4)
// Built once at init for zero runtime overhead
static uint8_t READ_PVC_ID1[14];
static uint8_t READ_PVC_ID2[14];

static uint8_t dxl_rx_buf[32];
static uint8_t dxl_rx_buf_id2[32];

// --- Implementations ---

uint16_t crc16_buypass(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0x0000;
    const uint16_t poly = 0x8005;
    for (uint16_t j = 0; j < len; j++) {
        crc ^= (uint16_t)data[j] << 8;
        for (uint8_t i = 0; i < 8; i++) {
            if (crc & 0x8000) crc = (crc << 1) ^ poly;
            else crc <<= 1;
        }
    }
    return crc;
}

// Build a Dynamixel Protocol 2.0 Read packet
static size_t build_read_packet(uint8_t id, uint16_t addr, uint16_t data_len, uint8_t *out) {
    uint8_t *p = out;
    *p++ = 0xFF; *p++ = 0xFF; *p++ = 0xFD; *p++ = 0x00;
    *p++ = id;
    *p++ = 0x07; *p++ = 0x00;
    *p++ = 0x02;  // Read instruction
    *p++ = (uint8_t)(addr & 0xFF); *p++ = (uint8_t)(addr >> 8);
    *p++ = (uint8_t)(data_len & 0xFF); *p++ = (uint8_t)(data_len >> 8);
    uint16_t crc = crc16_buypass(out, (uint16_t)(p - out));
    *p++ = (uint8_t)(crc & 0xFF); *p++ = (uint8_t)(crc >> 8);
    return (size_t)(p - out);
}

// Call once at startup to pre-build combined read packets
void DXL_Init(void) {
    build_read_packet(0x01, 0x007E, 10, READ_PVC_ID1);  // ID1: cur+vel+pos
    build_read_packet(0x02, 0x007E, 10, READ_PVC_ID2);  // ID2: cur+vel+pos
}

size_t build_write_goal_id1(double deg, uint8_t *out) {
    const uint8_t id = 0x01;
    const uint16_t addr = 0x0074;
    uint32_t value = deg_to_ticks(deg);
    uint8_t *p = out;

    *p++ = 0xFF; *p++ = 0xFF; *p++ = 0xFD; *p++ = 0x00;
    *p++ = id;
    *p++ = 0x09; *p++ = 0x00;
    *p++ = 0x03;
    *p++ = (uint8_t)(addr & 0xFF); *p++ = (uint8_t)(addr >> 8);
    *p++ = (uint8_t)(value & 0xFF);
    *p++ = (uint8_t)((value >> 8) & 0xFF);
    *p++ = (uint8_t)((value >> 16) & 0xFF);
    *p++ = (uint8_t)((value >> 24) & 0xFF);

    uint16_t used = (uint16_t)(p - out);
    uint16_t crc = crc16_buypass(out, used);
    *p++ = (uint8_t)(crc & 0xFF); *p++ = (uint8_t)(crc >> 8);
    return (size_t)(p - out);
}

size_t build_write_goal_id2(double deg, uint8_t *out) {
    const uint8_t id = 0x02;
    const uint16_t addr = 0x0074;
    uint32_t value = deg_to_ticks(deg);
    uint8_t *p = out;

    *p++ = 0xFF; *p++ = 0xFF; *p++ = 0xFD; *p++ = 0x00;
    *p++ = id;
    *p++ = 0x09; *p++ = 0x00;
    *p++ = 0x03;
    *p++ = (uint8_t)(addr & 0xFF); *p++ = (uint8_t)(addr >> 8);
    *p++ = (uint8_t)(value & 0xFF);
    *p++ = (uint8_t)((value >> 8) & 0xFF);
    *p++ = (uint8_t)((value >> 16) & 0xFF);
    *p++ = (uint8_t)((value >> 24) & 0xFF);

    uint16_t used = (uint16_t)(p - out);
    uint16_t crc = crc16_buypass(out, used);
    *p++ = (uint8_t)(crc & 0xFF); *p++ = (uint8_t)(crc >> 8);
    return (size_t)(p - out);
}

// --- Low-level UART ---

void dxl_flush_rx(void) {
    uint8_t dummy;
    while (HAL_UART_Receive(&huart1, &dummy, 1, 0) == HAL_OK) {}
}

void send_pkt(const uint8_t *p, uint16_t len) {
    DXL_QueuePkt(p, len);
}

HAL_StatusTypeDef dxl_uart_send(const uint8_t *p, uint16_t n) {
    dxl_flush_rx();
    return HAL_UART_Transmit(&huart1, (uint8_t*)p, n, 2);
}

// Read status packet: header(7) + payload(len) in 2 calls, with CRC validation
// Response for 10-byte read = 21 bytes total: header(7) + instr(1) + err(1) + data(10) + crc(2)
static HAL_StatusTypeDef dxl_read_status(uint8_t *buf, uint16_t *rx_len, uint32_t timeout_ms) {
    if (HAL_UART_Receive(&huart1, buf, 7, timeout_ms) != HAL_OK) return HAL_TIMEOUT;

    if (buf[0] != 0xFF || buf[1] != 0xFF || buf[2] != 0xFD || buf[3] != 0x00)
        return HAL_ERROR;

    uint16_t len = (uint16_t)buf[5] | ((uint16_t)buf[6] << 8);
    if (len < 4 || len > 64 - 7) return HAL_ERROR;

    if (HAL_UART_Receive(&huart1, &buf[7], len, timeout_ms) != HAL_OK) return HAL_TIMEOUT;

    uint16_t total = 7 + len;
    uint16_t crc_recv = (uint16_t)buf[total - 2] | ((uint16_t)buf[total - 1] << 8);
    uint16_t crc_calc = crc16_buypass(buf, total - 2);
    if (crc_recv != crc_calc) return HAL_ERROR;

    if (buf[8] != 0x00) return HAL_ERROR;

    *rx_len = total;
    return HAL_OK;
}

// --- Helpers ---

static inline int32_t le_u32_to_s32(const uint8_t *p) {
    return (int32_t)( (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24) );
}
static inline int16_t le_u16_to_s16(const uint8_t *p) {
    return (int16_t)( (uint16_t)p[0] | ((uint16_t)p[1]<<8) );
}

static inline float dxl_pos_to_deg(int32_t pos_ticks) { return (float)pos_ticks * (360.0f / 4096.0f); }
static inline float dxl_cur_to_mA(int16_t cur_raw) { return (float)cur_raw * 2.69f; }

// --- Combined PVC Read: 1 transaction per servo instead of 3 ---
// Response data layout at buf[9]: current(2) + velocity(4) + position(4)

void DXL_ReadPVC_Once(void) {
    uint16_t rlen;

    // ID1: read current + velocity + position in one shot
    if (dxl_uart_send(READ_PVC_ID1, 14) == HAL_OK && dxl_read_status(dxl_rx_buf, &rlen, 3) == HAL_OK) {
        dxl_present_current  = le_u16_to_s16(&dxl_rx_buf[9]);
        cur_mA               = dxl_cur_to_mA(dxl_present_current);
        dxl_present_velocity = le_u32_to_s32(&dxl_rx_buf[11]);
        dxl_present_position = le_u32_to_s32(&dxl_rx_buf[15]);
        pos_deg              = dxl_pos_to_deg(dxl_present_position);
    }

    // ID2: read current + velocity + position in one shot
    if (dxl_uart_send(READ_PVC_ID2, 14) == HAL_OK && dxl_read_status(dxl_rx_buf_id2, &rlen, 3) == HAL_OK) {
        dxl_present_current_id2  = le_u16_to_s16(&dxl_rx_buf_id2[9]);
        cur_mA_id2               = dxl_cur_to_mA(dxl_present_current_id2);
        dxl_present_velocity_id2 = le_u32_to_s32(&dxl_rx_buf_id2[11]);
        dxl_present_position_id2 = le_u32_to_s32(&dxl_rx_buf_id2[15]);
        pos_deg_id2              = dxl_pos_to_deg(dxl_present_position_id2);
    }
}

void DXL_ReadPVC_Loop(uint32_t ms) {
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < ms) {
        DXL_ReadPVC_Once();
    }
}

// ===========================================================================
//  Non-blocking IT TX queue (adapted from working DMA queue project)
//  TX-only: send packets, don't try to RX servo responses in ISR.
//  Uses HAL_UART_Transmit_IT (no DMA stream needed for USART1).
// ===========================================================================
#define DXL_Q_SIZE    8
#define DXL_Q_PKT_MAX 32

typedef struct {
    uint8_t buf[DXL_Q_PKT_MAX];
    uint16_t len;
} DXL_QPkt;

static DXL_QPkt  dxl_q_ring[DXL_Q_SIZE];
static volatile uint8_t dxl_q_head = 0;   // next write slot
static volatile uint8_t dxl_q_tail = 0;   // next send slot
static volatile uint8_t dxl_q_busy = 0;   // IT TX in progress
static volatile uint8_t dxl_q_wait = 0;   // 1-ms countdown for status response gap
static volatile uint8_t dxl_q_busy_ms = 0; // watchdog: ms since dxl_q_busy was set

// Scratch buffer — IT reads from here (queue slot may be reused)
static uint8_t dxl_it_buf[DXL_Q_PKT_MAX];

void DXL_Queue_Init(void) {
    dxl_q_head = 0;
    dxl_q_tail = 0;
    dxl_q_busy = 0;
    dxl_q_wait = 0;
    dxl_q_busy_ms = 0;
}

void DXL_QueuePkt(const uint8_t *data, uint16_t len) {
    uint8_t next = (dxl_q_head + 1U) % DXL_Q_SIZE;
    if (next == dxl_q_tail) return;   // queue full — drop
    for (uint16_t i = 0; i < len && i < DXL_Q_PKT_MAX; i++)
        dxl_q_ring[dxl_q_head].buf[i] = data[i];
    dxl_q_ring[dxl_q_head].len = len;
    dxl_q_head = next;
}

uint8_t DXL_QueueBusy(void) {
    return (dxl_q_head != dxl_q_tail) || dxl_q_busy || dxl_q_wait;
}

// Start IT TX for the front packet (internal)
static void dxl_q_start_next(void) {
    if (dxl_q_tail == dxl_q_head) return; // empty
    DXL_QPkt *p = &dxl_q_ring[dxl_q_tail];
    // Copy to scratch buffer so queue slot can be reused
    for (uint16_t i = 0; i < p->len; i++)
        dxl_it_buf[i] = p->buf[i];
    uint16_t len = p->len;
    dxl_q_tail = (dxl_q_tail + 1U) % DXL_Q_SIZE;
    dxl_q_busy = 1;
    dxl_q_busy_ms = 0;
    // Flush any pending RX bytes & clear error flags before TX
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    if (HAL_UART_Transmit_IT(&huart1, dxl_it_buf, len) != HAL_OK) {
        // UART busy or error — force abort and reset so queue doesn't stall
        HAL_UART_AbortTransmit(&huart1);
        dxl_q_busy = 0;
    }
}

// Called from HAL_UART_TxCpltCallback when USART1 IT TX finishes
void DXL_TxCpltHandler(void) {
    dxl_q_busy = 0;
    dxl_q_busy_ms = 0;
    // Wait 1 ms for Dynamixel status response before sending next packet
    dxl_q_wait = 1;
}

// Called from HAL_UART_ErrorCallback when USART1 gets an error
void DXL_ErrorHandler(void) {
    HAL_UART_AbortTransmit(&huart1);
    dxl_q_busy = 0;
    dxl_q_busy_ms = 0;
    dxl_q_wait = 1;  // small gap before retry
}

// Call every 1 ms from TIM3 ISR to drive the queue
void DXL_Tick1ms(void) {
    if (dxl_q_busy) {
        dxl_q_busy_ms++;
        // Watchdog: if IT TX hasn't completed in 5 ms, something went wrong
        if (dxl_q_busy_ms >= 5) {
            HAL_UART_AbortTransmit(&huart1);
            dxl_q_busy = 0;
            dxl_q_busy_ms = 0;
            dxl_q_wait = 1;
        }
        return;
    }

    if (dxl_q_wait > 0) {
        dxl_q_wait--;
        if (dxl_q_wait == 0) {
            // Status response period is over — flush RX and send next
            __HAL_UART_CLEAR_OREFLAG(&huart1);
            // Drain RX data register
            volatile uint32_t dummy;
            while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE))
                dummy = (uint32_t)huart1.Instance->DR;
            (void)dummy;
            dxl_q_start_next();
        }
        return;
    }

    // Not busy, no wait, try start next
    if (dxl_q_tail != dxl_q_head)
        dxl_q_start_next();
}
