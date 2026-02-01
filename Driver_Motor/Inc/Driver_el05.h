#ifndef __DRIVER_EL05_H__
#define __DRIVER_EL05_H__

#include "Task_Upper_Parser.h"
#include "fdcan.h"
#include "bsp_can.h"
#include <stdint.h>


#define Master_id 0xFD
#define motor_default_id 0x7F

/*拓展帧通信相关宏定义begin*/
#define LZ_Motion_ctrl 0x1 //通信类型1：运控模式电机控制指令
#define LZ_Enable 0x3 //通信类型3：电机使能运行
#define LZ_Reset 0x4 //通信类型4：电机停止运行
#define LZ_Set_zero 0x6 //通信类型6：设置电机机械零位
#define LZ_Set_CAN_ID 0x7 //通信类型7：设置电机CAN_ID
#define LZ_Single_para_wirte 0x12 //通信类型18：单个参数写入（掉电丢失）

typedef enum{
    motion_ctrl = 0x0, //运控模式
    PP = 0x1, //位置模式（PP）
    spped = 0x2, //速度模式
    cuurent = 0x3, //电流模式
    CSP = 0x5, //位置模式（CSP）
}LinZu_runmode_e;


typedef struct{
    float angle_rad;      // 角度 rad
    float speed_rad_s;    // 角速度 rad/s
    float torque_nm;      // 力矩 Nm
    float temperature;    // 温度 ℃
    uint16_t error_code;
}El05_motor_measure_t;

typedef struct{
    uint8_t id;
    float torque;
    float MechPosition;
    float speed;
    float kp;
    float kd;
    LinZu_runmode_e runmode;
    El05_motor_measure_t data;
    uint64_t identifycode_64;
}typeEl05motor;
// 定义一个结构体，用于在中断和任务之间传递电机反馈数据
typedef struct
{
    uint32_t response_id;          // 回复帧ID
    uint8_t  rx_data[8];        // 原始CAN数据
    FDCAN_HandleTypeDef* hcan;  // 指示报文来自哪个 CAN 口
} Motor_Rx_Queue_t;


/*外部接口函数*/
void El05_enable(typeEl05motor *self,uint8_t id);
void Change_El05_loc(typeEl05motor *self, uint8_t id,float torque,float loc,float speed,float kp,float kd);
void El05_disable(typeEl05motor *self,uint8_t id);
void Change_El05_runmode(typeEl05motor *self, LinZu_runmode_e runmode);
void Write_El05_single_ref(typeEl05motor *self, float ref, uint16_t index);
void Set_El05_zero(typeEl05motor *self);
void Change_El05_CANID(typeEl05motor *self, uint8_t newid);
void El05_init(typeEl05motor *self);
void Change_El05_torque_limit(typeEl05motor *self, float torque_limit);
void Get_El05_motor_measure_t(uint8_t *rx_data, El05_motor_measure_t *status);
void decode_param_frame(uint8_t *data, uint16_t *index, uint8_t *ref_int, float *ref_float);

extern typeEl05motor El05motor;

#endif /* __DRIVER_EL05_H__ */
