/**
 ******************************************************************************
 * @file           : ws2812.h
 * @brief          : Ws2812 library header
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2022 - 2026 Lars Boegild Thomsen <lbthomsen@gmail.com>
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#ifndef __WS2812_H
#define __WS2812_H

#include "main.h"

// DMA buffer sizing:
// - WS2812 needs 24 bits per LED (8 bits each for G,R,B on-wire).
// - This driver uses a double-buffered DMA scheme (half/full callbacks).
// - Increasing the chunk size reduces interrupt rate and CPU load.
#define WS2812_BITS_PER_LED          24U
#define WS2812_LEDS_PER_DMA_CHUNK    8U

// Buffer allocated will be twice this (double buffer)
#define BUFFER_SIZE                  (WS2812_BITS_PER_LED * WS2812_LEDS_PER_DMA_CHUNK)

#if ((BUFFER_SIZE % WS2812_BITS_PER_LED) != 0U)
#error "BUFFER_SIZE must be a multiple of 24 (WS2812_BITS_PER_LED)"
#endif

// LED on/off counts.  PWM timer is running 125 counts.  LED_CNT need to be set to the total counts in the PWM.
#define LED_OFF 75 * LED_CNT / 300  // Roughly 25 %
#define LED_ON 150 * LED_CNT / 300   // Roughly 50 %
#define LED_RESET_CYCLES 10        // Full 24-bit cycles

// Color channel order on the wire differs between LED variants.
// If your test shows red and green are swapped, use GRB (common WS2812 order).
// Order below is GRB on the wire, while API stays setLedValues(..., r, g, b).
#define GL 0 // Green
#define RL 1 // Red
#define BL 2 // Blue

typedef enum {
    WS2812_Ok,
    WS2812_Err,
    WS2812_Mem
} ws2812_resultTypeDef;

// Statemachine states
typedef enum {
    LED_RES = 0,    // Reset latch cycle
    LED_IDL = 1,    // Idle doing nothing except waiting for is_dirty
    LED_DAT = 2     // Transferring led data - one led at the time
} ws2812_stateTypeDef;

typedef struct {
    TIM_HandleTypeDef *timer;               // Timer running the PWM - MUST run at 800 kHz
    uint32_t channel;                       // Timer channel
    uint16_t dma_buffer[BUFFER_SIZE * 2];   // Fixed size DMA buffer
    uint16_t leds;                          // Number of LEDs on the string
    uint8_t *led;                           // Dynamically allocated array of LED RGB values
    ws2812_stateTypeDef led_state;          // LED Transfer state machine
    uint16_t led_cnt;                       // Counts through the leds starting from zero up to "leds"
    uint8_t res_cnt;                        // Counts reset cycles when in reset state
    uint8_t is_dirty;                       // Indicates to the call back that the led color values have been updated
    uint8_t zero_halves;                    // Counts halves send during reset
    uint32_t dma_cbs;                       // Just used for statistics
    uint32_t dat_cbs;                       // Also used for statistics
} ws2812_handleTypeDef;

ws2812_resultTypeDef ws2812_init(ws2812_handleTypeDef *ws2812, TIM_HandleTypeDef *timer, uint32_t channel, uint16_t leds);

void ws2812_update_buffer(ws2812_handleTypeDef *ws2812, uint16_t *dma_buffer_pointer);

// Set all led values to zero
ws2812_resultTypeDef zeroLedValues(ws2812_handleTypeDef *ws2812);

// Set a single led value
ws2812_resultTypeDef setLedValue(ws2812_handleTypeDef *ws2812, uint16_t led, uint8_t color, uint8_t value);

// Set values of all 3 leds
ws2812_resultTypeDef setLedValues(ws2812_handleTypeDef *ws2812, uint16_t led, uint8_t r, uint8_t g, uint8_t b);

#endif // _WS2812_H
/*
 * vim: ts=4 nowrap
 */
