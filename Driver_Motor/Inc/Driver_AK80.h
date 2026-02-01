#ifndef __DRIVER_AK80_H__
#define __DRIVER_AK80_H__

#include "bsp_can.h"
#include "fdcan.h"
#include <math.h>

#define AK80_P_MIN -12.5
#define AK80_P_MAX 12.5
#define AK80_V_MIN -30.0
#define AK80_V_MAX 30.0
#define AK80_T_MIN -18.0
#define AK80_T_MAX 18.0
#define AK80_KP_MIN 0.0
#define AK80_KP_MAX 500.0
#define AK80_KD_MIN 0.0
#define AK80_KD_MAX 5.0

typedef struct {
  uint8_t id;
  float position;
  float velocity;
  float torque;
  float temp_mos;
} ak80_status_t;

void mit_ak80_enable(void);
void mit_ak80_disable(void);
void mit_ak80_save_zero(void);
void mit_ak80_ctrl(FDCAN_HandleTypeDef *hfdcan, uint16_t id, float p_des,
                   float v_des, float kp, float kd, float t_ff);
void ak80_update(ak80_status_t *status_ak80, uint8_t *rx_data);

#endif /* __DRIVER_AK80_H__ */
