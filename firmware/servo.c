/**
 * @file    servo.c
 * @brief   SG90 舵机驱动实现：TIM2 产生 50Hz PWM，1us 分辨率
 *
 * 原理：
 *   72MHz / (PSC+1=72) = 1MHz 计数 → 1 个计数 = 1us
 *   ARR = 19999 → 周期 20000us = 20ms → 50Hz
 *   CCR = 500~2500 → 高电平 0.5~2.5ms → 舵机 0~180°
 */
#include "servo.h"

void servo_init(void)
{
    /* 1. 开时钟：GPIOA + TIM2 */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    /* 2. PA0 / PA1 配置为复用推挽输出 50MHz（CNF=10, MODE=11 → 0xB） */
    GPIOA->CRL &= ~(0xFFU);          /* 清 PA0、PA1 的 8 个配置位 */
    GPIOA->CRL |=  (0xBBU);          /* PA0=0xB, PA1=0xB */

    /* 3. 时基：1MHz 计数，20ms 周期 */
    TIM2->PSC = 71U;
    TIM2->ARR = 19999U;

    /* 4. 两路都先回中位，避免上电乱转 */
    TIM2->CCR1 = SERVO_MID_US;
    TIM2->CCR2 = SERVO_MID_US;

    /* 5. 通道 1/2 设为 PWM 模式 1，并使能预装载 */
    TIM2->CCMR1 = (6U << 4)  | (1U << 3)      /* OC1M=110 PWM1, OC1PE=1 */
                | (6U << 12) | (1U << 11);    /* OC2M=110 PWM1, OC2PE=1 */

    /* 6. 使能两路输出比较 */
    TIM2->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;

    /* 7. 自动重装载预装载 + 启动计数 */
    TIM2->CR1 |= TIM_CR1_ARPE | TIM_CR1_CEN;
}

void servo_set_us(uint8_t ch, uint16_t us)
{
    if (us < SERVO_MIN_US) us = SERVO_MIN_US;
    if (us > SERVO_MAX_US) us = SERVO_MAX_US;

    if (ch == 1U) {
        TIM2->CCR1 = us;
    } else if (ch == 2U) {
        TIM2->CCR2 = us;
    }
}

void servo_set_angle(uint8_t ch, float deg)
{
    if (deg < 0.0f)   deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;

    /* 0°→500us, 180°→2500us，线性映射，每度约 11.1us */
    uint16_t us = (uint16_t)(SERVO_MIN_US + deg * (SERVO_MAX_US - SERVO_MIN_US) / 180.0f);
    servo_set_us(ch, us);
}
