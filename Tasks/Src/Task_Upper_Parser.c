// 上层数据解析
#include "Task_Upper_Parser.h"
#include "Task_Motor_Ctrl.h"
#include "bsp_can.h"
#include "projdefs.h"
#include <stddef.h>

motor_ctrl motors[MOTOR_NUM];

float uint2float(int value, float min, float max, int bits) {
  float span = max - min;
  return value * span / ((1 << bits) - 1) + min;
}

uint16_t float2uint(float value, float min, float max, int bits) {
  float span = max - min;
  float offset = min;
  if (value < min)
    value = min;
  if (value > max)
    value = max;
  return (uint16_t)((value - offset) * ((1 << bits) - 1) / span);
}

void Upper_parser(void *argument) {

  /* USER CODE BEGIN Upper_parser */
  can_msg_t msg;
  /* Infinite loop */
  for (;;) {
    if (xQueueReceive(QueueUpperDataHandle, &msg, portMAX_DELAY) == pdPASS) {
      if (msg.id == 0x0A) {
        // 电机正常控制
            for (size_t motor_index = 0; motor_index < MOTOR_NUM; motor_index++) {
          uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tff_tmp;

          // 按照上位机封包格式反向解析
          // pos: 16 bits
          pos_tmp =
              (msg.data[motor_index * 8] << 8) | msg.data[motor_index * 8 + 1];
          // vel: 12 bits
          vel_tmp = (msg.data[motor_index * 8 + 2] << 4) |
                    (msg.data[motor_index * 8 + 3] >> 4);
          // kp: 12 bits
          kp_tmp = ((msg.data[motor_index * 8 + 3] & 0x0F) << 8) |
                   msg.data[motor_index * 8 + 4];
          // kd: 12 bits
          kd_tmp = (msg.data[motor_index * 8 + 5] << 4) |
                   (msg.data[motor_index * 8 + 6] >> 4);
          // tff: 12 bits
          tff_tmp = ((msg.data[motor_index * 8 + 6] & 0x0F) << 8) |
                    msg.data[motor_index * 8 + 7];

          if (motor_index >= 0 && motor_index < MOTOR_NUM) {
            motors[motor_index].target_pos =
                uint2float(pos_tmp, P_MIN_4340, P_MAX_4340, 16);
            motors[motor_index].target_vel =
                uint2float(vel_tmp, V_MIN_4340, V_MAX_4340, 12);
            motors[motor_index].kp =
                uint2float(kp_tmp, KP_MIN_4340, KP_MAX_4340, 12);
            motors[motor_index].kd =
                uint2float(kd_tmp, KD_MIN_4340, KD_MAX_4340, 12);
            motors[motor_index].tff =
                uint2float(tff_tmp, T_MIN_4340, T_MAX_4340, 12);
          }
        }
      } else if (msg.id == 0x0B) {
        if (msg.data[0] == 0xFF && msg.data[7] == 0xFE) {
          // 使能电机
          enable_motors();
        } else if (msg.data[0] == 0xFF && msg.data[7] == 0xFD) {
          // 失能电机
          disable_motors();
        }
      }
    }
    // osDelay(1);
  }
  /* USER CODE END Upper_parser */
}