/**
 * @file    servo.h
 * @brief   SG90 舵机驱动（TIM2 通道1/2，PA0/PA1，50Hz）
 *
 * 接线：
 *   舵机1 信号（橙/黄） → PA0
 *   舵机2 信号（橙/黄） → PA1
 *   舵机 电源（红）      → 独立 5V 电源正极（不要接板子 5V）
 *   舵机 地（棕/黑）     → 5V 电源负极 + 板子 GND（必须共地）
 */
#ifndef __SERVO_H
#define __SERVO_H

#include "stm32f10x.h"

#define SERVO_MIN_US   500U     /* 0°   对应 0.5ms 高电平 */
#define SERVO_MAX_US   2500U    /* 180° 对应 2.5ms 高电平 */
#define SERVO_MID_US   1500U    /* 90°  对应 1.5ms 高电平 */

void servo_init(void);
void servo_set_us(uint8_t ch, uint16_t us);       /* ch: 1=PA0, 2=PA1 */
void servo_set_angle(uint8_t ch, float deg);      /* 0~180 度 */

#endif
