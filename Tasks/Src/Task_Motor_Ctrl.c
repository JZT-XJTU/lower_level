// 电机控制
#include "Task_Motor_Ctrl.h"
#include "Driver_AK80.h"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "portmacro.h"
#include <math.h>
#include <stddef.h>

// --- 初始化函数 ---(在StartDefaultTask中调用)
void app_init(void) {
  // 电机pid初始化
  Pid_parameter_init();
  // 串口调试初始化
  Debug_Init();
}

// 使能电机
void enable_motors(void) {
  for (size_t i = 0; i < MOTOR_NUM; i++) {
    motors[i].target_pos = 0.0f;
    motors[i].target_vel = 0.0f;
    motors[i].kp = 0.0f;
    motors[i].kd = 0.0f;
    motors[i].tff = 0.0f;
  }
  Recontrol_dji_motor();
  El05_init(&El05motor);
  Enable_4340_Motor();
  mit_ak80_enable();
  // osDelay(10);
}

// 失能电机
void disable_motors(void) {
  Discontrol_dji_motor();
  El05_disable(&El05motor, 1);
  osDelay(1);
  El05_disable(&El05motor, 2);
  osDelay(1);
  Disable_4340_motor();
  mit_ak80_disable();
}

void arm_pos_init(void) {
  Change_dji_loc(0, 0);
  Change_dji_loc(1, 0);
  mit_ak80_ctrl(&hfdcan3, 0x01, 0, 0, 5, 1, 0);
  osDelay(1);
  Change_El05_loc(&El05motor, 1, 0, 0, 0, 5, 1);
  osDelay(1);
  Change_El05_loc(&El05motor, 2, 0, 0, 0, 5, 1);
  osDelay(1);
  MIT_CtrlMotor(&hfdcan3, 0x02, 0, 0, 5, 1, 0);
  osDelay(1);
  MIT_CtrlMotor(&hfdcan3, 0x03, 0, 0, 5, 1, 0);
  // osDelay(1);
}

void all_motor_ctrl(motor_ctrl motor[MOTOR_NUM]) {
  Change_dji_loc(0, motor[5].target_pos * 8192 * gear_ratio_gripper_roll);
  Change_dji_loc(1, motor[6].target_pos * 8192 * gear_ratio_vacuum_roll);
  mit_ak80_ctrl(&hfdcan3, 0x01, motor[0].target_pos, motor[0].target_vel,
                motor[0].kp, motor[0].kd, motor[0].tff);
  osDelay(1);
  Change_El05_loc(&El05motor, 1, motor[3].tff, motor[3].target_pos,
                  motor[3].target_vel, motor[3].kp, motor[3].kd);
  osDelay(1);
  Change_El05_loc(&El05motor, 2, motor[4].tff, motor[4].target_pos,
                  motor[4].target_vel, motor[4].kp, motor[4].kd);
  osDelay(1);
  MIT_CtrlMotor(&hfdcan3, 0x02, motor[1].target_pos, motor[1].target_vel,
                motor[1].kp, motor[1].kd, motor[1].tff);
  osDelay(1);
  MIT_CtrlMotor(&hfdcan3, 0x03, motor[2].target_pos, motor[2].target_vel,
                motor[2].kp, motor[2].kd, motor[2].tff);
  // osDelay(1);
}

void MotorDataDispatch(void *argument) {
  can_msg_t msg;
  motor_state motor_st;
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  for (;;) {
    if (xQueueReceive(QueueMotorRxHandle, &msg, portMAX_DELAY)) {
      if (msg.id >= 0x201 && msg.id <= 0x208) {
        uint8_t i = msg.id - 0x201;
        uint8_t data_temp[8];
        for (size_t j = 0; j < 8; j++) {
          data_temp[j] = msg.data[j];
        }
        Dji_3508_motor_get_info(i, data_temp);
        float ratio =
            (i == 0) ? gear_ratio_gripper_roll : gear_ratio_vacuum_roll;
        motor_st.motor_id = i + 5;
        motor_st.now_pos =
            Get_dji_information(i).total_angle / (8192.0f * ratio);
        motor_st.now_vel = Get_dji_information(i).speed_rpm * 2 * M_PI / 60.0f;
        // motor_st.now_torque = Get_dji_information(i).given_current;
        motor_st.now_torque = 0;
      } else if (msg.id == 0x22 || msg.id == 0x23) {
        // dm4340
        dm_4340_status status_4340;
        dm_4340_update(&status_4340, msg.data);
        switch (msg.id) {
        case 0x22:
          motor_st.motor_id = 1;
          motor_st.now_pos = status_4340.position;
          motor_st.now_vel = status_4340.velocity;
          motor_st.now_torque = status_4340.torque;
          break;
        case 0x23:
          motor_st.motor_id = 2;
          motor_st.now_pos = status_4340.position;
          motor_st.now_vel = status_4340.velocity;
          motor_st.now_torque = status_4340.torque;
          break;
        default:
          break;
        }
      } else if ((msg.id & 0xFF) == 0xFD || (msg.id & 0xFF) == 0xFE) {
        // El05
        El05_motor_measure_t el05_status;
        Get_El05_motor_measure_t(msg.data, &el05_status);
        uint8_t el05_motor_id = (msg.id >> 8) & 0xFF;
        // printf("El05 ID: %d\r\n", el05_motor_id);
        switch (el05_motor_id) {
        case 0x01:
          motor_st.motor_id = 3;
          motor_st.now_pos = el05_status.angle_rad;
          motor_st.now_vel = el05_status.speed_rad_s;
          motor_st.now_torque = el05_status.torque_nm;
          break;
        case 0x02:
          motor_st.motor_id = 4;
          motor_st.now_pos = el05_status.angle_rad;
          motor_st.now_vel = el05_status.speed_rad_s;
          motor_st.now_torque = el05_status.torque_nm;
          break;
        default:
          break;
        }
      } else if (msg.id == 0x01) {
        // AK80-8
        ak80_status_t ak80_status;
        ak80_update(&ak80_status, msg.data);
        motor_st.motor_id = 0;
        motor_st.now_pos = ak80_status.position;
        motor_st.now_vel = ak80_status.velocity;
        motor_st.now_torque = ak80_status.torque;
      } else {
      }
      if (QueueMotorCtrlHandle != NULL) {
        xQueueSendFromISR(QueueMotorCtrlHandle, &motor_st,
                          &xHigherPriorityTaskWoken);
      }
    }
  }
}

void Motor_ctrl(void *argument) {
  /* USER CODE BEGIN Task_Motor */
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(1); // 1ms 控制周期
  /* Infinite loop */
  for (;;) {
    // 控制频率1000Hz
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
    all_motor_ctrl(motors);
    Dji_3508_first_motor_control(2);
    // osDelay(1);
  }
  /* USER CODE END Task_Motor */
}