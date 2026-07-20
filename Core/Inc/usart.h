/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

extern UART_HandleTypeDef huart1;

extern UART_HandleTypeDef huart2;

extern UART_HandleTypeDef huart3;

extern DMA_HandleTypeDef hdma_usart3_tx;

/* USER CODE BEGIN Private defines */

/* UART3 DMA TX debug counters (watch in debugger/CubeMonitor) */
extern volatile uint32_t uart3_dma_tx_started;
extern volatile uint32_t uart3_dma_tx_completed;
extern volatile uint32_t uart3_dma_tx_error;
extern volatile uint32_t uart3_dma_tx_last_status;

/* Deeper UART3 DMA TX debug (register snapshots) */
extern volatile uint32_t uart3_dma1_stream3_irq_count;
extern volatile uint32_t uart3_dma_s3_cr;
extern volatile uint32_t uart3_dma_s3_ndtr;
extern volatile uint32_t uart3_dma_s3_par;
extern volatile uint32_t uart3_dma_s3_m0ar;
extern volatile uint32_t uart3_dma_lisr;
extern volatile uint32_t uart3_dma_lisr_irq_entry;
extern volatile uint32_t uart3_usart3_cr3;
extern volatile uint32_t uart3_usart3_cr1;
extern volatile uint32_t uart3_usart3_sr;

/* USER CODE END Private defines */

void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
void MX_USART3_UART_Init(void);

/* USER CODE BEGIN Prototypes */

/**
 * @brief Non-blocking DMA transmit on USART3.
 * @note  The data buffer must remain valid until the TX complete callback fires.
 * @retval HAL_OK on start, HAL_BUSY if a previous TX is still ongoing, or error.
 */
HAL_StatusTypeDef UART3_Send_DMA(const uint8_t *data, uint16_t len);

/** @brief Returns 1 if USART3 DMA TX is busy, else 0. */
uint8_t UART3_IsTxBusy(void);

/** @brief To be called from HAL_UART_TxCpltCallback when huart==&huart3. */
void UART3_TxCpltCallback(void);

/** @brief To be called from HAL_UART_ErrorCallback when huart==&huart3. */
void UART3_ErrorCallback(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

