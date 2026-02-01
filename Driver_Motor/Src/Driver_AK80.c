#include "Driver_AK80.h"
#include "stm32g4xx_hal_fdcan.h"

// 所需函数:数据处理状态更新、发送控制命令函数、电机使能和失能、uint和float相互转换函数

static uint8_t Data_Enable[8] = {0xFF, 0xFF, 0xFF, 0xFF,
                                 0xFF, 0xFF, 0xFF, 0xFC};
static uint8_t Data_Failure[8] = {0xFF, 0xFF, 0xFF, 0xFF,
                                  0xFF, 0xFF, 0xFF, 0xFD};
static uint8_t Data_Save_zero[8] = {0xFF, 0xFF, 0xFF, 0xFF,
                                    0xFF, 0xFF, 0xFF, 0xFE};

static int float_to_uint(float x, float x_min, float x_max, unsigned int bits) {
  /// Converts a float to an unsigned int, given range and number of bits ///
  float span = x_max - x_min;
  if (x < x_min)
    x = x_min;
  else if (x > x_max)
    x = x_max;
  return (int)((x - x_min) * ((float)((1 << bits) / span)));
}

static float uint_to_float(int x_int, float x_min, float x_max, int bits) {
  /// converts unsigned int to float, given range and number of bits ///
  float span = x_max - x_min;
  float offset = x_min;
  return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

void mit_ak80_enable(void) {
  bsp_can_send_fd_msg(&hfdcan3, 0x01, Data_Enable, 8, CAN_ID_STD);
}

void mit_ak80_disable(void) {
  bsp_can_send_fd_msg(&hfdcan3, 0x01, Data_Failure, 8, CAN_ID_STD);
}

void mit_ak80_save_zero(void) {
  bsp_can_send_fd_msg(&hfdcan3, 0x01, Data_Save_zero, 8, CAN_ID_STD);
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
void mit_ak80_ctrl(FDCAN_HandleTypeDef *hfdcan, uint16_t id, float p_des,
                   float v_des, float kp, float kd, float t_ff) {
  static FDCAN_TxHeaderTypeDef Tx_Header;
  static uint8_t Tx_Data[8];
  p_des = fminf(fmaxf(AK80_P_MIN, p_des), AK80_P_MAX);
  v_des = fminf(fmaxf(AK80_V_MIN, v_des), AK80_V_MAX);
  kp = fminf(fmaxf(AK80_KP_MIN, kp), AK80_KP_MAX);
  kd = fminf(fmaxf(AK80_KD_MIN, kd), AK80_KD_MAX);
  t_ff = fminf(fmaxf(AK80_T_MIN, t_ff), AK80_T_MAX);
  uint16_t p_tmp, v_tmp, kp_tmp, kd_tmp, t_tmp;
  p_tmp = float_to_uint(p_des, AK80_P_MIN, AK80_P_MAX, 16);
  v_tmp = float_to_uint(v_des, AK80_V_MIN, AK80_V_MAX, 12);
  kp_tmp = float_to_uint(kp, AK80_KP_MIN, AK80_KP_MAX, 12);
  kd_tmp = float_to_uint(kd, AK80_KD_MIN, AK80_KD_MAX, 12);
  t_tmp = float_to_uint(t_ff, AK80_T_MIN, AK80_T_MAX, 12);

  Tx_Header.Identifier = id;
  Tx_Header.IdType = FDCAN_STANDARD_ID;
  Tx_Header.TxFrameType = FDCAN_DATA_FRAME;
  Tx_Header.DataLength = FDCAN_DLC_BYTES_8;
  Tx_Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  Tx_Header.BitRateSwitch = FDCAN_BRS_OFF;
  Tx_Header.FDFormat = FDCAN_CLASSIC_CAN;
  Tx_Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  Tx_Header.MessageMarker = 0;

  Tx_Data[0] = p_tmp >> 8;
  Tx_Data[1] = p_tmp & 0xFF;
  Tx_Data[2] = v_tmp >> 4;
  Tx_Data[3] = ((v_tmp & 0xF) << 4) | (kp_tmp >> 8);
  Tx_Data[4] = kp_tmp & 0xFF;
  Tx_Data[5] = kd_tmp >> 4;
  Tx_Data[6] = ((kd_tmp & 0xF) << 4) | (t_tmp >> 8);
  Tx_Data[7] = t_tmp & 0xFF;

  if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data) != HAL_OK) {
    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data) != HAL_OK) {
      HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx_Header, Tx_Data);
    }
  }
}

void ak80_update(ak80_status_t *status_ak80, uint8_t *rx_data) {
  status_ak80->id = rx_data[0];
  int p_tmp = rx_data[1] << 8 | rx_data[2];
  int v_tmp = (rx_data[3] << 4) | (rx_data[4] >> 4);
  int t_tmp = ((rx_data[4] & 0xF) << 8) | rx_data[5];
  int temp_tmp = rx_data[6];

  status_ak80->position = uint_to_float(p_tmp, AK80_P_MIN, AK80_P_MAX, 16);
  status_ak80->velocity = uint_to_float(v_tmp, AK80_V_MIN, AK80_V_MAX, 12);
  status_ak80->torque = uint_to_float(t_tmp, AK80_T_MIN, AK80_T_MAX, 12);
  status_ak80->temp_mos = (float)temp_tmp;
}
