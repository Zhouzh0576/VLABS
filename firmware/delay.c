/**
 * @file    delay.c
 * @brief   SysTick 毫秒延时与毫秒计数
 */
#include "delay.h"

static volatile uint32_t s_ms_ticks = 0;

void SysTick_Handler(void)
{
    s_ms_ticks++;
}

void delay_init(void)
{
    /* SystemCoreClock 由 system_stm32f10x.c 提供（通常 72MHz） */
    SysTick_Config(SystemCoreClock / 1000U);
    s_ms_ticks = 0;
}

uint32_t millis(void)
{
    return s_ms_ticks;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = s_ms_ticks;
    while ((s_ms_ticks - start) < ms) {
        /* 等待中断累加 */
    }
}

void delay_us_loop(uint32_t us)
{
    volatile uint32_t n = us * 8U;
    while (n--) {
        __NOP();
    }
}
