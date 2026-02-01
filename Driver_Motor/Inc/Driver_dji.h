#ifndef __DRIVER_DJI__
#define __DRIVER_DJI__

#include "main.h"
#include "pid.h"
#include "fdcan.h"
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include "cmsis_os.h"
#include "Task_Upper_Parser.h"

#define SPEED_MODE 0
#define LOC_MODE 1

/**********************************************
依赖文件：basic.c中的数学函数
					pid.c中的pid参数及pid计算
					can_database.c中的回调
**********************************************/

#include "main.h"
#define SPEED_MODE 0
#define LOC_MODE 1

typedef struct{
		uint16_t angle;
		int16_t speed_rpm;
		int16_t given_current;
		uint8_t temperate;
		int16_t last_angle;
		uint16_t	offset_angle;
		int32_t		round_cnt;
		int32_t		total_angle;
		uint16_t	fited_angle;
		uint32_t	msg_cnt;
		uint16_t  first  ; //用于判断电调是否为第一次发送信号
} motor_measure_t;

/* CAN send and receive ID */
typedef enum{
	 CAN_FIRST_FOUR_MOTOR_ALL_ID = 0x200,//dji系列电机号
	 CAN_LAST_FOUR_MOTOR_ALL_ID = 0x1FF,
	
	 CAN_3508_M1_ID = 0x201,
	 CAN_3508_M2_ID = 0x202,
	 CAN_3508_M3_ID = 0x203,
	 CAN_3508_M4_ID = 0x204,
	 CAN_3508_M5_ID = 0x205,
	 CAN_3508_M6_ID = 0x206,
	 CAN_3508_M7_ID = 0x207,
	 CAN_3508_M8_ID = 0x208,
} can_msg_id_e;

/**************USER_begin**************/
//extern int set_loc_s[9];
void Dji_3508_first_four_motor_control(int i,uint8_t rx_data[8]);//使用can3
void Dji_3508_last_four_motor_control(int i,uint8_t rx_data[8]);//使用can1

void Dji_3508_first_motor_control(int i);//使用can2，此处can2可同时控制前四号电机和后四号电机，且可控制9号电机，用6号代替（i=5，灯闪六下）
void Dji_3508_last_motor_control(int i,uint8_t rx_data[8]);

void Change_dji_speed(int motor_id,int target_spd);
void Change_dji_loc(int motor_id,int target_loc);
void Dji_3508_motor_get_info(int i,uint8_t rx_data[8]);
motor_measure_t Get_dji_information(int motor_id);
void Discontrol_dji_motor(void);
void Recontrol_dji_motor(void);

/**************USER_end**************/

#endif /* __DRIVER_DJI__ */
