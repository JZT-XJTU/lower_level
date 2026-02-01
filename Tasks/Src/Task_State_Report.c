// 电机状态反馈
#include "Task_State_Report.h"
#include "portmacro.h"
#include "projdefs.h"
#include "stm32g4xx_hal_fdcan.h"
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

// static void pack_data(uint8_t data[MOTOR_NUM * 5], motor_t motors[MOTOR_NUM])
// {
//   for (size_t motor_index = 0; motor_index < MOTOR_NUM; motor_index++) {
//     int pos_tmp, vel_tmp, tor_tmp;
//     pos_tmp =
//         float2uint(motors[motor_index].now_pos, P_MIN_4340, P_MAX_4340, 16);
//     vel_tmp =
//         float2uint(motors[motor_index].now_vel, V_MIN_4340, V_MAX_4340, 12);
//     tor_tmp =
//         float2uint(motors[motor_index].now_torque, T_MIN_4340, T_MAX_4340,
//         12);

//     data[motor_index * 5] = (pos_tmp >> 8);
//     data[motor_index * 5 + 1] = pos_tmp;
//     data[motor_index * 5 + 2] = (vel_tmp >> 4);
//     data[motor_index * 5 + 3] = (((vel_tmp & 0xF) << 4) | (tor_tmp >> 8));
//     data[motor_index * 5 + 4] = tor_tmp;
//   }
// }

static void pack_data_single(uint8_t data[8], motor_state motor) {
  int pos_tmp, vel_tmp, tor_tmp;
  pos_tmp = float2uint(motor.now_pos, P_MIN_4340, P_MAX_4340, 16);
  vel_tmp = float2uint(motor.now_vel, V_MIN_4340, V_MAX_4340, 12);
  tor_tmp = float2uint(motor.now_torque, T_MIN_4340, T_MAX_4340, 12);

  data[0] = 0xAB; // 自定义帧头
  data[1] = (pos_tmp >> 8);
  data[2] = pos_tmp;
  data[3] = (vel_tmp >> 4);
  data[4] = (((vel_tmp & 0xF) << 4) | (tor_tmp >> 8));
  data[5] = tor_tmp;
  // 填充剩余字节为0
  for (int i = 6; i < 8; i++) {
    data[i] = 0;
  }
}

void State_report(void *argument) {
  /* USER CODE BEGIN State_report */
  uint8_t tx_data[8];
  static motor_state motor_st;
  memset(tx_data, 0, 8 * sizeof(uint8_t));
  FDCAN_TxHeaderTypeDef tx_header;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.Identifier = 0x200;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = FDCAN_DLC_BYTES_8;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  tx_header.FDFormat = FDCAN_FD_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0;
  /* Infinite loop */
  for (;;) {
    if (xQueueReceive(QueueMotorCtrlHandle, &motor_st, portMAX_DELAY) ==
        pdPASS) {
      pack_data_single(tx_data, motor_st);
      tx_header.Identifier =
          0x200 + (motor_st.motor_id & 0xFF); // 根据电机ID设置报文ID
      FDCAN_HandleTypeDef *hfdcan =
          &hfdcan1; // 假设使用FDCAN1发送，可以根据需要修改
      if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data) !=
          HAL_OK) {
        // 发送失败处理
        // printf("state no,sb\n");
      }
    }
    // osDelay(1);
  }
  /* USER CODE END State_report */
}