#ifndef __TASK_UPPER_PARSER_H__
#define __TASK_UPPER_PARSER_H__

#include "bsp_can.h"
#include "cmsis_os.h"
#include <stdint.h>

#define MOTOR_NUM 6

// 4340 限幅
#define P_MIN_4340 -12.5f
#define P_MAX_4340 12.5f
#define V_MIN_4340 -30.0f
#define V_MAX_4340 30.0f
#define KP_MIN_4340 0.0f
#define KP_MAX_4340 500.0f
#define KD_MIN_4340 0.0f
#define KD_MAX_4340 5.0f
#define T_MIN_4340 -28.0f
#define T_MAX_4340 28.0f

// el05 限幅
#define P_MIN_el05 -12.57f
#define P_MAX_el05 12.57f
#define V_MIN_el05 -50.0f
#define V_MAX_el05 50.0f
#define KP_MIN_el05 0.0f
#define KP_MAX_el05 500.0f
#define KD_MIN_el05 0.0f
#define KD_MAX_el05 5.0f
#define T_MIN_el05 -6.0f
#define T_MAX_el05 6.0f

typedef struct {
  float target_pos;
  float target_vel;
  float kp;
  float kd;
  float tff;
} motor_ctrl;

extern motor_ctrl motors[MOTOR_NUM];
float uint2float(int value, float min, float max, int bits);
uint16_t float2uint(float value, float min, float max, int bits);

#endif /* __TASK_UPPER_PARSER_H */
