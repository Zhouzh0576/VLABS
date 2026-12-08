/**
 * @file    delay.h
 * @brief   SysTick 毫秒延时 + 毫秒计数（不依赖标准库，只用 CMSIS）
 */
#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f10x.h"

void     delay_init(void);
void     delay_ms(uint32_t ms);
void     delay_us_loop(uint32_t us);
uint32_t millis(void);          /* 上电以来经过的毫秒数 */

#endif
