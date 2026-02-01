#include "bsp_can.h"
#include "cmsis_os.h"
#include "stm32g4xx.h"
#include <stdio.h>
#include <string.h>
#include "task.h"

void FDCAN1_RxFilter_Config(void) {
  FDCAN_FilterTypeDef sFilterConfig;
  /* Configure Rx filter */
  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x00000000;
  sFilterConfig.FilterID2 = 0X1FFFFFFF;
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
    Error_Handler();
  }

  if (HAL_FDCAN_ConfigGlobalFilter(
          &hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
          FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) // ???????????
  {
    Error_Handler(); // ???????????
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                     0) != HAL_OK) // ????FIFO0?ж?
  {
    Error_Handler(); // ???????????
  }

  HAL_FDCAN_Start(&hfdcan1);
}

void FDCAN2_RxFilter_Config(void) {
  FDCAN_FilterTypeDef sFilterConfig;
  /* Configure Rx filter */
  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  sFilterConfig.FilterID1 = 0x00000000;
  sFilterConfig.FilterID2 = 0X1FFFFFFF;
  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK) {
    Error_Handler();
  }

  if (HAL_FDCAN_ConfigGlobalFilter(
          &hfdcan2, FDCAN_ACCEPT_IN_RX_FIFO1, FDCAN_ACCEPT_IN_RX_FIFO1,
          FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) // ???????????
  {
    Error_Handler(); // ???????????
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE,
                                     0) != HAL_OK) // ????FIFO1?ж?
  {
    Error_Handler(); // ???????????
  }

  HAL_FDCAN_Start(&hfdcan2);
}

void FDCAN3_RxFilter_Config(void) {
  FDCAN_FilterTypeDef sFilterConfig;
  /* Configure Rx filter */
  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  sFilterConfig.FilterID1 = 0x00000000;
  sFilterConfig.FilterID2 = 0X1FFFFFFF;
  if (HAL_FDCAN_ConfigFilter(&hfdcan3, &sFilterConfig) != HAL_OK) {
    Error_Handler();
  }

  if (HAL_FDCAN_ConfigGlobalFilter(
          &hfdcan3, FDCAN_ACCEPT_IN_RX_FIFO1, FDCAN_ACCEPT_IN_RX_FIFO1,
          FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) // ???????????
  {
    Error_Handler(); // ???????????
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE,
                                     0) != HAL_OK) // ????FIFO1?ж?
  {
    Error_Handler(); // ???????????
  }

  HAL_FDCAN_Start(&hfdcan3);
}

// --- 发送 FDCAN 帧 ---(应该是接收，要改)
// 适用于 底盘通信 (如果底盘用了 CAN FD 加速)
/**
 * @brief 发送 FDCAN 帧 (CAN FD)
 * @param hfdcan 指向 FDCAN 句柄
 * @param id 帧 ID
 * @param Txdata 指向数据缓冲区
 * @param len 数据长度 (最大 64 字节)
 * @return 0 成功，1 失败
 */
void bsp_can_send_fd_msg(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t *Txdata, uint8_t len, CAN_Id_Type_e id_type) {

    FDCAN_TxHeaderTypeDef TxMessage;

    TxMessage.Identifier 			= id;					/* 设置发送帧消息的ID */

    if(id_type)
        TxMessage.IdType			= FDCAN_EXTENDED_ID;	/* 扩展ID */
    else
        TxMessage.IdType			= FDCAN_STANDARD_ID;	/* 标准ID */

    TxMessage.TxFrameType 			= FDCAN_DATA_FRAME;		/* 数据帧 */
    TxMessage.DataLength 			= len;					/* 设置数据长度 */
    TxMessage.ErrorStateIndicator 	= FDCAN_ESI_ACTIVE;		/* 设置错误状态指 */
    TxMessage.BitRateSwitch 		= FDCAN_BRS_OFF;		/* 关闭可变波特率 */
    TxMessage.FDFormat 				= FDCAN_CLASSIC_CAN;	/* FDCAN格式 */
    TxMessage.TxEventFifoControl 	= FDCAN_NO_TX_EVENTS;	/* 用于发送事件FIFO控制, 无发送事件*/
    TxMessage.MessageMarker 		= 0;					/* 用于复制到TX EVENT FIFO的消息Maker来识别消息状态，范围0-0xFF */

    // 增加等待 FIFO 空闲的逻辑，防止发送过快导致 HAL_ERROR
    while (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0);

    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxMessage, Txdata) != HAL_OK) {
        printf("no,sb\n");
    }
}

// --- 内部工具：将 FDCAN 的 DLC 枚举转换为实际字节长度 ---
/**
 * @brief 将 FDCAN 的 DLC 枚举转换为实际字节长度
 * @param dlc FDCAN_DLC_BYTES_xxx 枚举值
 * @return 实际字节长度
 */
static uint8_t FDCAN_DlcToBytes(uint32_t dlc) {
  switch (dlc) {
  case FDCAN_DLC_BYTES_0:
    return 0;
  case FDCAN_DLC_BYTES_1:
    return 1;
  case FDCAN_DLC_BYTES_2:
    return 2;
  case FDCAN_DLC_BYTES_3:
    return 3;
  case FDCAN_DLC_BYTES_4:
    return 4;
  case FDCAN_DLC_BYTES_5:
    return 5;
  case FDCAN_DLC_BYTES_6:
    return 6;
  case FDCAN_DLC_BYTES_7:
    return 7;
  case FDCAN_DLC_BYTES_8:
    return 8;
  case FDCAN_DLC_BYTES_12:
    return 12;
  case FDCAN_DLC_BYTES_16:
    return 16;
  case FDCAN_DLC_BYTES_20:
    return 20;
  case FDCAN_DLC_BYTES_24:
    return 24;
  case FDCAN_DLC_BYTES_32:
    return 32;
  case FDCAN_DLC_BYTES_48:
    return 48;
  case FDCAN_DLC_BYTES_64:
    return 64;
  default:
    return 8; // 默认防错
  }
}

// --- 通用接收处理函数 ---
/**
 * @brief 处理接收到的 FDCAN 消息
 * @param hfdcan 指向 FDCAN 句柄
 * @param fifo 指定从哪个 FIFO 读取 (FDCAN_RX_FIFO0 或 FDCAN_RX_FIFO1)
 */
static void Process_Rx_Message(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo) {
  FDCAN_RxHeaderTypeDef RxHeader;
  uint8_t RxData[64]; // 临时缓冲区，最大支持64字节
  can_msg_t msg;
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;

  // 循环读取，直到 FIFO 为空 (防止高频数据堆积)
  while (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &RxHeader, RxData) == HAL_OK) {
    // 1. 记录基本信息
    msg.id = RxHeader.Identifier;
    msg.hfdcan = hfdcan; // 关键！记录了数据是从哪个 CAN 口来的
    msg.len = FDCAN_DlcToBytes(RxHeader.DataLength);

    if (msg.len > 0) {
      memcpy(msg.data, RxData, msg.len);
    }

    if ((msg.id == 0x0A || msg.id == 0x0B) &&
        QueueUpperDataHandle != NULL) {

      // 2. 将消息发送到 FreeRTOS 队列（非阻塞）
      xQueueSendFromISR(QueueUpperDataHandle, &msg, &xHigherPriorityTaskWoken);
    } else if (QueueMotorRxHandle != NULL) {
      xQueueSendFromISR(QueueMotorRxHandle, &msg, &xHigherPriorityTaskWoken);
    }
  }

  // 如果唤醒了高优先级任务（如 Dispatch 任务），进行上下文切换
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

// FIFO0
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs) {
  // 仅处理新消息中断
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET) {
    Process_Rx_Message(hfdcan, FDCAN_RX_FIFO0);
  }
}
// FIFO1
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo1ITs) {
  // 仅处理新消息中断
  if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != RESET) {
    Process_Rx_Message(hfdcan, FDCAN_RX_FIFO1);
  }
}

/**
 * @brief FDCAN 错误状态回调函数
 * @param hfdcan 指向 FDCAN 句柄
 * @param ErrorStatusITs 错误状态中断标志
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan,
                                   uint32_t ErrorStatusITs) {
  //__HAL_FDCAN_CLEAR_FLAG(hfdcan, FDCAN_FLAG_BUS_OFF);
  if (hfdcan->Instance == FDCAN1) {
    MX_FDCAN1_Init();
  } else if (hfdcan->Instance == FDCAN2) {
    MX_FDCAN2_Init();
  } else if (hfdcan->Instance == FDCAN3) {
    MX_FDCAN3_Init();
  } else {
  }
}