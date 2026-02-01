#ifndef __DEBUG_H__
#define __DEBUG_H__

#include "cmsis_os.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include "Driver_dji.h"
#include "Driver_4340.h"
#include "Driver_el05.h"
#include "Task_Upper_Parser.h"

void Debug_Init(void);

#endif /* __DEBUG_H__ */
