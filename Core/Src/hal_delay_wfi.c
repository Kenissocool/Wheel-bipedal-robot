/*
 * hal_delay_wfi.c
 *
 * Overrides the weak HAL_Delay() implementation with a low-power friendly
 * version that sleeps between SysTick interrupts.
 */

#include "main.h"

void HAL_Delay(uint32_t Delay)
{
	uint32_t tickstart = HAL_GetTick();
	while ((HAL_GetTick() - tickstart) < Delay)
	{
		__NOP();
	}
}


