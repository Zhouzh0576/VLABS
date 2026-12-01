/**
 * @file    gimbal.h
 * @brief   浜岃嚜鐢卞害浜戝彴鎶借薄灞傦細瀵圭О鍧愭爣绯?+ 闄愬箙
 *
 * 閫氶亾绾﹀畾锛堟湰椤圭洰瀹炴祴纭畾锛夛細
 *   A0 / TIM2_CH1 / PA0  鈫?鍋忚埅锛堝乏鍙筹級
 *   A1 / TIM2_CH2 / PA1  鈫?淇话锛堜笂涓嬶級
 *
 * 鍧愭爣绯伙紙瀵圭О锛夛細
 *   鍛戒护瑙?0掳  = 鑸垫満 90掳 = 1.5ms = 鏈烘涓偣锛堜簯鍙版鍓嶆柟/姘村钩锛? *   鍛戒护瑙掕礋鍊?= 鑸垫満瑙掑害鍑忓皬锛?.5ms 浠ヤ笅锛? *   鍛戒护瑙掓鍊?= 鑸垫満瑙掑害澧炲ぇ锛?.5ms 浠ヤ笂锛? *   鎹㈢畻锛氳埖鏈鸿 = 90 + 鍛戒护瑙? *
 * 琛岀▼锛? *   鍛戒护瑙?-45掳 ~ +45掳  鈫? 鑸垫満 45掳 ~ 135掳锛堣剦瀹?1.0ms ~ 2.0ms锛? *   涓ょ閮界暀鏈変綑閲忥紝涓嶄細椤跺埌鑸垫満琛岀▼鏋侀檺
 */
#ifndef __GIMBAL_H
#define __GIMBAL_H

#include "servo.h"

/* 鍛戒护瑙掕寖鍥达紙瀵圭О锛?*/
#define GIMBAL_MIN_DEG    (-50.0f)
#define GIMBAL_MAX_DEG    ( 50.0f)

/* 鍛戒护瑙?鈫?鑸垫満瑙掞細鑸垫満瑙?= 90 + 鍛戒护瑙?*/
#define GIMBAL_OFFSET     (90.0f)

#define YAW_MIN           GIMBAL_MIN_DEG
#define YAW_MAX           GIMBAL_MAX_DEG
#define PITCH_MIN         GIMBAL_MIN_DEG
#define PITCH_MAX         GIMBAL_MAX_DEG

/* 闆剁偣 = 鏈烘涓綅 */
#define GIMBAL_CENTER_Y   0.0f
#define GIMBAL_CENTER_P   0.0f

void  gimbal_init(void);
void  gimbal_center(void);
void  gimbal_set(float yaw_deg, float pitch_deg);
float gimbal_get_yaw(void);
float gimbal_get_pitch(void);

#endif

