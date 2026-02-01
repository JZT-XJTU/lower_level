#ifndef __TASK_MOTOR_CTRL_H__
#define __TASK_MOTOR_CTRL_H__

#include "Task_Upper_Parser.h"
#include "Driver_dji.h"
#include "bsp_can.h"
#include "Task_State_Report.h"
#include "cmsis_os.h"
#include "Driver_4340.h"
#include "fdcan.h"
#include "Debug.h"
#include "Driver_el05.h"
#include "Driver_AK80.h"

#define gear_ratio_gripper_roll 1
#define gear_ratio_vacuum_roll 1

void app_init(void);
void enable_motors(void);
void disable_motors(void);
void arm_pos_init(void);



#endif /* __TASK_MOTOR_CTRL_H__ */
