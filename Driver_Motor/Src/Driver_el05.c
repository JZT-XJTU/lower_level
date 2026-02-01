//
// Created by Auqusrius on 2026/1/19.
//

#include "Driver_el05.h"
#include "Task_Upper_Parser.h"
#include "bsp_can.h"
#include "fdcan.h"
#include <stdint.h>
#include <stdio.h>

typeEl05motor El05motor;

/*内部变量与函数*/
static float uint16_to_float(uint16_t raw, float min, float max) {
  return ((float)raw / 65535.0f) * (max - min) + min;
}

static int float_to_uint(float x, float x_min, float x_max, int bits) {
  float span = x_max - x_min;
  float offset = x_min;
  // if(x>x_max)x=x_max;
  // else if(x<x_min)x=x_min;
  return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

/*
 * 电机使能运行帧（通信类型3）
 * */
static void motor_enable(uint8_t id, uint16_t master_id) {
  // 神秘数字看不懂
  uint32_t Extid = LZ_Enable << 24 | master_id << 8 | id;
  uint8_t temp[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  bsp_can_send_fd_msg(&hfdcan3, Extid, temp, 8, CAN_ID_EXT);
}

/*
 * 电机停止运行帧（通信类型3）
 * */
static void motor_reset(uint8_t id, uint16_t master_id) {
  // 神秘数字看不懂
  uint32_t Extid = LZ_Reset << 24 | master_id << 8 | id;
  uint8_t temp[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  bsp_can_send_fd_msg(&hfdcan3, Extid, temp, 8, CAN_ID_EXT);
}

/*
 * 运控模式电机控制指令（通信类型1）
 * 将t_ff设为0，v_set设为1，Kd设为1，p_set设为0，Kp设为0，电机外部不
 * 加载，电机即会以1rad/s速度运行，如果外部加载，则需要将kd调大来抵御外部负
 * 载
 *
 * 将t_ff设为0，v_set设为0，Kd设为1，p_set设为5，Kp设为1，电机外部不
 * 加载，电机即会运行到目标位置5，kp加大，维持目标位置的力变大，kd为阻尼，如
 * 果没有kd，电机到目标位置会摇摆
 */
static void motor_controlmode(uint8_t id, float torque, float MechPosition,
                              float speed, float kp, float kd) {
  /*拓展帧头拼接*/
  uint32_t Extid;
  uint16_t torque_data = float_to_uint(torque, T_MIN_el05, T_MAX_el05, 16);
  Extid = LZ_Motion_ctrl << 24 | torque_data << 8 | id;
  // printf("El05 Control ID: %d\r\n", id);
  /*8位数据拼接*/
  uint8_t temp[8];
  temp[0] = float_to_uint(MechPosition, P_MIN_el05, P_MAX_el05, 16) >> 8;
  temp[1] = float_to_uint(MechPosition, P_MIN_el05, P_MAX_el05, 16);
  temp[2] = float_to_uint(speed, V_MIN_el05, V_MAX_el05, 16) >> 8;
  temp[3] = float_to_uint(speed, V_MIN_el05, V_MAX_el05, 16);
  temp[4] = float_to_uint(kp, KP_MIN_el05, KP_MAX_el05, 16) >> 8;
  temp[5] = float_to_uint(kp, KP_MIN_el05, KP_MAX_el05, 16);
  temp[6] = float_to_uint(kd, KD_MIN_el05, KD_MAX_el05, 16) >> 8;
  temp[7] = float_to_uint(kd, KD_MIN_el05, KD_MAX_el05, 16);
  /*发送*/
  bsp_can_send_fd_msg(&hfdcan3, Extid, temp, 8, CAN_ID_EXT);
  // printf("el\n");
}

/*
 * 电机模式参数写入命令（通信类型18，运行模式切换）
 */
static void motor_modechange(uint8_t id, uint16_t master_id, uint8_t runmode,
                             uint16_t index) {
  /*拓展帧头拼接*/
  uint32_t Extid = LZ_Single_para_wirte << 24 | master_id << 8 | id;

  /*8位数据拼接*/
  uint8_t temp[8];
  for (uint8_t i = 0; i < 8; i++) {
    temp[i] = 0;
  }
  memcpy(&temp[0], &index, 2);
  memcpy(&temp[4], &runmode, 1);
  /*发送*/
  bsp_can_send_fd_msg(&hfdcan3, Extid, temp, 8, CAN_ID_EXT);
}

/*
 * 电机模式参数写入命令（通信类型18，控制参数写入）
 */
static void motor_write(uint8_t id, uint16_t master_id, float ref,
                        uint16_t index) {
  /*拓展帧头拼接*/
  uint32_t Extid = LZ_Single_para_wirte << 24 | master_id << 8 | id;

  /*8位数据拼接*/
  uint8_t temp[8];
  for (uint8_t i = 0; i < 8; i++) {
    temp[i] = 0;
  }
  memcpy(&temp[0], &index, 2);
  memcpy(&temp[4], &ref, 4);
  /*发送*/
  bsp_can_send_fd_msg(&hfdcan3, Extid, temp, 8, CAN_ID_EXT);
}

/*
 * 通信类型6：设置电机机械零位
 */
static void motor_set_zero_pos(uint8_t id, uint16_t master_id) {
  /*拓展帧头拼接*/
  uint32_t Extid = LZ_Set_zero << 24 | master_id << 8 | id;

  /*8位数据拼接*/
  uint8_t temp[8];
  temp[0] = 1;
  for (uint8_t i = 1; i < 8; i++) {
    temp[i] = 0;
  }
  /*发送*/
  bsp_can_send_fd_msg(&hfdcan3, Extid, temp, 8, CAN_ID_EXT);
}

/*
 * 通信类型7：设置电机CAN_ID
 * 慎用吧
 */
static void motor_change_CANID(uint8_t id_now, uint16_t master_id,
                               uint8_t id_new) {
  /*拓展帧头拼接*/
  uint32_t Extid = LZ_Set_CAN_ID << 24 | id_new << 16 | master_id << 8 | id_now;

  /*8位数据拼接*/
  uint8_t temp[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  /*发送*/
  bsp_can_send_fd_msg(&hfdcan3, Extid, temp, 8, CAN_ID_EXT);
}

/***************************************************封装begin*************************************************************************/
/*
 * 使能灵足电机
 */
void El05_enable(typeEl05motor *self, uint8_t id) {
  motor_enable(id, Master_id);
}
/*
 * 改变灵足电机位置
 */
void Change_El05_loc(typeEl05motor *self, uint8_t id, float torque, float loc,
                     float speed, float kp, float kd) {
  // self->id = id;
  self->MechPosition = loc;
  self->torque = torque;
  self->speed = speed;
  self->kp = kp;
  self->kd = kd;
  motor_controlmode(id, self->torque, self->MechPosition, self->speed, self->kp,
                    self->kd);
}
/*
 * 失能灵足电机
 */
void El05_disable(typeEl05motor *self, uint8_t id) {
  motor_reset(id, Master_id);
}
/*
 * 修改灵足电机运动模式
 */
void Change_El05_runmode(typeEl05motor *self, LinZu_runmode_e runmode) {
  motor_modechange(self->id, Master_id, runmode, 0X7005);
}
/*
 * 修改灵足电机转矩限幅：0~6N/m
 */
void Change_El05_torque_limit(typeEl05motor *self, float torque_limit) {
  motor_write(self->id, Master_id, torque_limit, 0x700B);
}
/*
 * 修改灵足电机单个参数
 */
void Write_El05_single_ref(typeEl05motor *self, float ref, uint16_t index) {
  motor_write(self->id, Master_id, ref, index);
}

/*
 * 修改灵足电机机械零位
 * 应该是将当前位置设为零位
 */
void Set_El05_zero(typeEl05motor *self) {
  motor_set_zero_pos(self->id, Master_id);
}

void Change_El05_CANID(typeEl05motor *self, uint8_t newid) {
  motor_change_CANID(self->id, Master_id, newid);
  self->id = newid;
}

void El05_init(typeEl05motor *self) {
  // self->id = motor_default_id;
  self->MechPosition = 0;
  self->runmode = 0x0; // 运控模式
  self->kd = 1;
  self->kp = 5;
  self->speed = 0;
  self->torque = 0;
  // El05_enable(self, self->id);
  // Change_El05_loc(self, self->id, self->torque, self->MechPosition, self->speed, self->kp, self->kd);
  El05_enable(self, 1);
  El05_enable(self, 2);
  // osDelay(1);
  Change_El05_loc(self, 1, self->torque, self->MechPosition, self->speed,
                  self->kp, self->kd);
  // osDelay(1);
  Change_El05_loc(self, 2, self->torque, self->MechPosition, self->speed,
                  self->kp, self->kd);
}

void Get_El05_motor_measure_t(uint8_t *rx_data, El05_motor_measure_t *status) {
  uint16_t raw_angle;
  uint16_t raw_speed;
  uint16_t raw_torque;
  uint16_t raw_temp;

  /* 大端拼接 */
  raw_angle = ((uint16_t)rx_data[0] << 8) | rx_data[1];
  raw_speed = ((uint16_t)rx_data[2] << 8) | rx_data[3];
  raw_torque = ((uint16_t)rx_data[4] << 8) | rx_data[5];
  raw_temp = ((uint16_t)rx_data[6] << 8) | rx_data[7];

  /* 物理量解算 */
  status->angle_rad = uint16_to_float(raw_angle, P_MIN_el05, P_MAX_el05);
  status->speed_rad_s = uint16_to_float(raw_speed, V_MIN_el05, V_MAX_el05);
  status->torque_nm = uint16_to_float(raw_torque, T_MIN_el05, T_MAX_el05);
  status->temperature = raw_temp / 10.0f;
}

void decode_param_frame(uint8_t *data, uint16_t *index, uint8_t *ref_int,
                        float *ref_float) {
  /* ---------- index ---------- */
  if (index != NULL) {
    *index = ((uint16_t)data[0] << 8) | data[1];
  }

  /* ---------- 1 字节参数 ---------- */
  if (ref_int != NULL) {
    *ref_int = data[4]; // 小端，最低字节
  }

  /* ---------- float 参数（4 字节，小端） ---------- */
  if (ref_float != NULL) {
    uint32_t tmp = ((uint32_t)data[4]) | ((uint32_t)data[5] << 8) |
                   ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);

    memcpy(ref_float, &tmp, sizeof(float));
  }
}