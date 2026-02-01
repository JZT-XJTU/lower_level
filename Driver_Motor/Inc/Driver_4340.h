#ifndef __DRIVER_4340_H__
#define __DRIVER_4340_H__

#include "Task_Upper_Parser.h"
#include "fdcan.h"

#define M_4340_mode 0

typedef struct {
  uint8_t id;
  uint8_t error_code;
  float position;
  float velocity;
  float torque;
  int8_t temp_mos;
  int8_t temp_rotor;
} dm_4340_status;

float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x, float x_min, float x_max, int bits);
void Enable_4340_Motor(void);
void Disable_4340_motor(void);
void MIT_CtrlMotor(FDCAN_HandleTypeDef *hfdcan, uint16_t id, float _pos,
                   float _vel, float _KP, float _KD, float _torq);
void PosSpeed_CtrlMotor(FDCAN_HandleTypeDef *hfdcan, uint16_t id, float _pos,
                        float _vel);
void Speed_CtrlMotor(FDCAN_HandleTypeDef *hfdcan, uint16_t id, float _vel);
void dm_4340_update(dm_4340_status *status_4340, uint8_t *rx_data);

#endif /* __DRIVER_4340_H__ */
