#include "Driver_4340.h"
#include "Driver_dji.h"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "stm32g4xx_hal_fdcan.h"
#include <stdint.h>
// 所需函数:数据处理状态更新、发送控制命令函数、电机使能和失能、uint和float相互转换函数

static uint8_t Data_Enable[8] = {0xFF, 0xFF, 0xFF, 0xFF,
                                 0xFF, 0xFF, 0xFF, 0xFC};
static uint8_t Data_Failure[8] = {0xFF, 0xFF, 0xFF, 0xFF,
                                  0xFF, 0xFF, 0xFF, 0xFD};
static uint8_t Data_Save_zero[8] = {0xFF, 0xFF, 0xFF, 0xFF,
                                    0xFF, 0xFF, 0xFF, 0xFE};

/**
 * @brief  将无符号整数转换为浮点数
 * @param  x_int     	输入的整数值
 * @param  x_min      最小值
 * @param  x_max    	最大值
 * @param  bits      	数据位数
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits) {
  /// 将无符号整数转换为浮点数，给定范围和位数 ///
  float span = x_max - x_min;
  float offset = x_min;
  return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/**
 * @brief  将浮点数转换为无符号整数
 * @param  x     			输入的浮点数值
 * @param  x_min      最小值
 * @param  x_max    	最大值
 * @param  bits      	数据位数
 */
int float_to_uint(float x, float x_min, float x_max, int bits) {
  /// 将浮点数转换为无符号整数，给定范围和位数 ///
  float span = x_max - x_min;
  float offset = x_min;
  return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

// 电机使能
void Enable_4340_Motor(void) {
#if M_4340_mode == 0
  bsp_can_send_fd_msg(&hfdcan3, 0x02, Data_Enable, 8, CAN_ID_STD);
  // HAL_Delay(10);
  // osDelay(1);
  bsp_can_send_fd_msg(&hfdcan3, 0x03, Data_Enable, 8, CAN_ID_STD);
  // HAL_Delay(10);
// bsp_can_send_fd_msg(&hfdcan3,0x04,Data_Enable,8,CAN_ID_STD);
// HAL_Delay(10);
#elif M_4340_mode == 1
  bsp_can_send_fd_msg(&hfdcan3, 0x102, Data_Enable, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x103, Data_Enable, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x104, Data_Enable, 8, CAN_ID_STD);
  // HAL_Delay(10);
#elif M_4340_mode == 2
  bsp_can_send_fd_msg(&hfdcan3, 0x202, Data_Enable, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x203, Data_Enable, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x204, Data_Enable, 8, CAN_ID_STD);
  // HAL_Delay(10);
#endif
}

void Disable_4340_motor(void) {
#if M_4340_mode == 0
  bsp_can_send_fd_msg(&hfdcan3, 0x02, Data_Failure, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x03, Data_Failure, 8, CAN_ID_STD);
  // HAL_Delay(10);
// bsp_can_send_fd_msg(&hfdcan3,0x04,Data_Failure,8,CAN_ID_STD);
// HAL_Delay(10);
#elif M_4340_mode == 1
  bsp_can_send_fd_msg(&hfdcan3, 0x102, Data_Failure, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x103, Data_Failure, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x104, Data_Failure, 8, CAN_ID_STD);
  // HAL_Delay(10);
#elif M_4340_mode == 2
  bsp_can_send_fd_msg(&hfdcan3, 0x202, Data_Failure, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x203, Data_Failure, 8, CAN_ID_STD);
  // HAL_Delay(10);
  bsp_can_send_fd_msg(&hfdcan3, 0x204, Data_Failure, 8, CAN_ID_STD);
  // HAL_Delay(10);
#endif
}

void Save_zero_4340_motor(void) {
  bsp_can_send_fd_msg(&hfdcan3, 0x01, Data_Save_zero, 8, CAN_ID_STD);
  bsp_can_send_fd_msg(&hfdcan3, 0x02, Data_Save_zero, 8, CAN_ID_STD);
}

/**
 * @brief  MIT模式电机控制
 * @param  hcan   CAN句柄
 * @param  ID     电机ID
 * @param  _pos   位置目标值
 * @param  _vel   速度目标值
 * @param  _KP    位置比例系数
 * @param  _KD    位置微分系数
 * @param  _torq  转矩目标值
 */
void MIT_CtrlMotor(FDCAN_HandleTypeDef *hfdcan, uint16_t id, float _pos,
                   float _vel, float _KP, float _KD, float _torq) {
  static FDCAN_TxHeaderTypeDef Tx_Header;
  static uint8_t Tx_Data[8];
  uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
  pos_tmp = float_to_uint(_pos, P_MIN_4340, P_MAX_4340, 16);
  vel_tmp = float_to_uint(_vel, V_MIN_4340, V_MAX_4340, 12);
  kp_tmp = float_to_uint(_KP, KP_MIN_4340, KP_MAX_4340, 12);
  kd_tmp = float_to_uint(_KD, KD_MIN_4340, KD_MAX_4340, 12);
  tor_tmp = float_to_uint(_torq, T_MIN_4340, T_MAX_4340, 12);
  Tx_Header.Identifier = id;
  Tx_Header.IdType = FDCAN_STANDARD_ID;
  Tx_Header.TxFrameType = FDCAN_DATA_FRAME;
  Tx_Header.DataLength = FDCAN_DLC_BYTES_8;
  Tx_Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Tx_Header.BitRateSwitch = FDCAN_BRS_OFF;
  Tx_Header.FDFormat = FDCAN_CLASSIC_CAN;
  Tx_Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  Tx_Header.MessageMarker = 0;

  Tx_Data[0] = (pos_tmp >> 8);
  Tx_Data[1] = pos_tmp;
  Tx_Data[2] = (vel_tmp >> 4);
  Tx_Data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
  Tx_Data[4] = kp_tmp;
  Tx_Data[5] = (kd_tmp >> 4);
  Tx_Data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
  Tx_Data[7] = tor_tmp;

  // 发送CAN消息
  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data) != HAL_OK) {
    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data) != HAL_OK) {
      HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data);
    }
  }
}

/**
 * @brief  位置速度模式控制电机
 * @param  hcan   CAN句柄
 * @param  ID     电机ID
 * @param  _pos   位置目标值
 * @param  _vel   速度目标值
 */
void PosSpeed_CtrlMotor(FDCAN_HandleTypeDef *hfdcan, uint16_t id, float _pos,
                        float _vel) {
  static FDCAN_TxHeaderTypeDef Tx_Header;
  static uint8_t Tx_Data[8];
  uint8_t *pbuf, *vbuf;
  pbuf = (uint8_t *)&_pos;
  vbuf = (uint8_t *)&_vel;

  Tx_Header.Identifier = id;
  Tx_Header.IdType = FDCAN_STANDARD_ID;
  Tx_Header.TxFrameType = FDCAN_DATA_FRAME;
  Tx_Header.DataLength = FDCAN_DLC_BYTES_8;
  Tx_Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Tx_Header.BitRateSwitch = FDCAN_BRS_OFF;
  Tx_Header.FDFormat = FDCAN_CLASSIC_CAN;
  Tx_Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  Tx_Header.MessageMarker = 0;

  Tx_Data[0] = *pbuf;
  ;
  Tx_Data[1] = *(pbuf + 1);
  Tx_Data[2] = *(pbuf + 2);
  Tx_Data[3] = *(pbuf + 3);
  Tx_Data[4] = *vbuf;
  Tx_Data[5] = *(vbuf + 1);
  Tx_Data[6] = *(vbuf + 2);
  Tx_Data[7] = *(vbuf + 3);

  // 发送CAN消息
  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data) != HAL_OK) //
  {
    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data) != HAL_OK) {
      HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data);
    }
  }
}

/**
 * @brief  速度模式控制电机
 * @param  hcan   CAN句柄
 * @param  ID     电机ID
 * @param  _vel   速度目标值
 */
void Speed_CtrlMotor(FDCAN_HandleTypeDef *hfdcan, uint16_t id, float _vel) {
  static FDCAN_TxHeaderTypeDef Tx_Header;
  static uint8_t Tx_Data[8];
  uint8_t *vbuf;
  vbuf = (uint8_t *)&_vel;

  Tx_Header.Identifier = id;
  Tx_Header.IdType = FDCAN_STANDARD_ID;
  Tx_Header.TxFrameType = FDCAN_DATA_FRAME;
  Tx_Header.DataLength = FDCAN_DLC_BYTES_8;
  Tx_Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Tx_Header.BitRateSwitch = FDCAN_BRS_OFF;
  Tx_Header.FDFormat = FDCAN_CLASSIC_CAN;
  Tx_Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  Tx_Header.MessageMarker = 0;

  Tx_Data[0] = *vbuf;
  Tx_Data[1] = *(vbuf + 1);
  Tx_Data[2] = *(vbuf + 2);
  Tx_Data[3] = *(vbuf + 3);

  // 发送CAN消息
  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data) != HAL_OK) //
  {
    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data) != HAL_OK) {
      HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data);
    }
  }
}

void dm_4340_update(dm_4340_status *status_4340, uint8_t *rx_data) {
  status_4340->id = rx_data[0] & 0x0F;
  status_4340->error_code = rx_data[0] >> 4;
  // 2. 解析位置 POS (D[1]高8位, D[2]低8位) - 16位
  uint16_t pos_raw = (rx_data[1] << 8) | rx_data[2];
  status_4340->position = uint_to_float(pos_raw, P_MIN_4340, P_MAX_4340, 16);

  // 3. 解析速度 VEL (D[3]为高8位, D[4]前4位为低4位) - 12位
  uint16_t vel_raw = (rx_data[3] << 4) | (rx_data[4] >> 4);
  status_4340->velocity = uint_to_float(vel_raw, V_MIN_4340, V_MAX_4340, 12);

  // 4. 解析扭矩 T (D[4]后4位为高4位, D[5]为低8位) - 12位
  uint16_t torque_raw = ((rx_data[4] & 0x0F) << 8) | rx_data[5];
  status_4340->torque = uint_to_float(torque_raw, T_MIN_4340, T_MAX_4340, 12);
  // 5. 解析温度 (D[6], D[7]) - 8位有符号或无符号，协议标注单位为℃
  status_4340->temp_mos = (int8_t)rx_data[6];
  status_4340->temp_rotor = (int8_t)rx_data[7];
}