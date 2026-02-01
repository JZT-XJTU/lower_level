#ifndef __TASK_STATE_REPORT_H__
#define __TASK_STATE_REPORT_H__

#include "Task_Upper_Parser.h"
#include "cmsis_os.h"
#include "fdcan.h"
#include "bsp_can.h"

typedef struct {
  uint8_t motor_id;
  float now_pos;
  float now_vel;
  float now_torque;
} motor_state;

#endif /* __TASK_STATE_REPORT_H__ */
