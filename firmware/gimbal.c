/**
 * @file    gimbal.c
 * @brief   云台抽象层实现：对称坐标系（0°=机械中位）与限幅
 *
 * 命令角 -45~+45  →  舵机角 45~135（加 90 偏移）
 * 脉宽范围 1.0ms ~ 2.0ms，全程在 0.5~2.5ms 安全区内部。
 */
#include "gimbal.h"

static float s_yaw   = GIMBAL_CENTER_Y;
static float s_pitch = GIMBAL_CENTER_P;

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 命令角 → 舵机角 */
static float to_servo(float deg)
{
    return deg + GIMBAL_OFFSET;
}

void gimbal_init(void)
{
    servo_init();
    gimbal_center();
}

void gimbal_center(void)
{
    gimbal_set(GIMBAL_CENTER_Y, GIMBAL_CENTER_P);
}

void gimbal_set(float yaw_deg, float pitch_deg)
{
    s_yaw   = clampf(yaw_deg,   YAW_MIN,   YAW_MAX);
    s_pitch = clampf(pitch_deg, PITCH_MIN, PITCH_MAX);

    servo_set_angle(1, to_servo(s_yaw));      /* A0 偏航 */
    servo_set_angle(2, to_servo(s_pitch));    /* A1 俯仰 */
}

float gimbal_get_yaw(void)   { return s_yaw; }
float gimbal_get_pitch(void) { return s_pitch; }
