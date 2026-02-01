#ifndef __BSP_CAN_H__
#define __BSP_CAN_H__

#include "fdcan.h"
#include <string.h>
#include "cmsis_os.h"
#include "queue.h"

void FDCAN1_RxFilter_Config(void);
void FDCAN2_RxFilter_Config(void);
void FDCAN3_RxFilter_Config(void);


extern osMessageQueueId_t QueueUpperDataHandle;
extern osMessageQueueId_t QueueMotorCtrlHandle;
extern osMessageQueueId_t QueueMotorRxHandle;


// FDCAN 最大负载是 64 字节
typedef struct {
    uint32_t id;       // 电机id
    uint8_t  len;      // 数据长度
    uint8_t  data[64]; // 支持 FDCAN 长帧
    FDCAN_HandleTypeDef *hfdcan; // 标记数据来自哪个CAN口(可选，方便调试)
} can_msg_t;

// FDCAN 类型
typedef enum
{
    CAN_ID_STD = 0,
    CAN_ID_EXT = 1
} CAN_Id_Type_e;

void bsp_can_send_fd_msg(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t *Txdata, uint8_t len, CAN_Id_Type_e id_type);

#endif/* EOF */
