/*
 * dxl_protocol.h
 *
 *  Created on: Dec 1, 2025
 *      Author: krian
 */

#ifndef DYNAMIXEL_H_
#define DYNAMIXEL_H_

/* dxl_protocol.h */
//#ifndef __DXL_PROTOCOL_H
//#define __DXL_PROTOCOL_H

#include "main.h"

// --- Packets (Export to main) ---
extern const uint8_t pkt_1[];
extern const uint8_t pkt_2[];
extern const uint8_t pkt_5[];

extern const uint8_t pkt_1_id2[];
extern const uint8_t pkt_2_id2[];
extern const uint8_t pkt_5_id2[];

extern uint8_t pkt_3[32];
extern uint8_t pkt_3_id2[32];

// --- Status Variables ---
extern int32_t dxl_present_position;
extern int32_t dxl_present_velocity;
extern int16_t dxl_present_current;
extern float pos_deg;
extern float cur_mA;

extern int32_t dxl_present_position_id2;
extern int32_t dxl_present_velocity_id2;
extern int16_t dxl_present_current_id2;
extern float pos_deg_id2;
extern float cur_mA_id2;

// --- Functions ---
uint16_t crc16_buypass(const uint8_t *data, uint16_t len);

size_t build_write_goal_id1(double deg, uint8_t *out);
size_t build_write_goal_id2(double deg, uint8_t *out);

void send_pkt(const uint8_t *p, uint16_t len);
HAL_StatusTypeDef dxl_uart_send(const uint8_t *p, uint16_t n);

void dxl_flush_rx(void);
void DXL_Init(void);           // call once at startup before using read
void DXL_ReadPVC_Once(void);
void DXL_ReadPVC_Loop(uint32_t ms);

// Non-blocking TX queue (IT-based, TX-only)
void DXL_Queue_Init(void);
void DXL_QueuePkt(const uint8_t *data, uint16_t len);
uint8_t DXL_QueueBusy(void);
void DXL_TxCpltHandler(void);
void DXL_ErrorHandler(void);
void DXL_Tick1ms(void);

//#endif /* __DXL_PROTOCOL_H */


#endif /* INC_DXL_PROTOCOL_H_ */
