/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_can.h"
#include "Task_State_Report.h"
#include "Task_Motor_Ctrl.h"
#include "bsp_dwt.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityLow1,
  .stack_size = 512 * 4
};
/* Definitions for TaskMotor */
osThreadId_t TaskMotorHandle;
const osThreadAttr_t TaskMotor_attributes = {
  .name = "TaskMotor",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for TaskStateReport */
osThreadId_t TaskStateReportHandle;
const osThreadAttr_t TaskStateReport_attributes = {
  .name = "TaskStateReport",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for TaskVac_grip */
osThreadId_t TaskVac_gripHandle;
const osThreadAttr_t TaskVac_grip_attributes = {
  .name = "TaskVac_grip",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for TaskUpperParser */
osThreadId_t TaskUpperParserHandle;
const osThreadAttr_t TaskUpperParser_attributes = {
  .name = "TaskUpperParser",
  .priority = (osPriority_t) osPriorityLow1,
  .stack_size = 512 * 4
};
/* Definitions for TaskDispatch */
osThreadId_t TaskDispatchHandle;
const osThreadAttr_t TaskDispatch_attributes = {
  .name = "TaskDispatch",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 512 * 4
};
/* Definitions for QueueUpperData */
osMessageQueueId_t QueueUpperDataHandle;
const osMessageQueueAttr_t QueueUpperData_attributes = {
  .name = "QueueUpperData"
};
/* Definitions for QueueMotorCtrl */
osMessageQueueId_t QueueMotorCtrlHandle;
const osMessageQueueAttr_t QueueMotorCtrl_attributes = {
  .name = "QueueMotorCtrl"
};
/* Definitions for QueueMotorRx */
osMessageQueueId_t QueueMotorRxHandle;
const osMessageQueueAttr_t QueueMotorRx_attributes = {
  .name = "QueueMotorRx"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Motor_ctrl(void *argument);
void State_report(void *argument);
void Task_vac_grip(void *argument);
void Upper_parser(void *argument);
void MotorDataDispatch(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of QueueUpperData */
  QueueUpperDataHandle = osMessageQueueNew (64, sizeof(can_msg_t), &QueueUpperData_attributes);

  /* creation of QueueMotorCtrl */
  QueueMotorCtrlHandle = osMessageQueueNew (64, sizeof(motor_state), &QueueMotorCtrl_attributes);

  /* creation of QueueMotorRx */
  QueueMotorRxHandle = osMessageQueueNew (64, sizeof(can_msg_t), &QueueMotorRx_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of TaskMotor */
  TaskMotorHandle = osThreadNew(Motor_ctrl, NULL, &TaskMotor_attributes);

  /* creation of TaskStateReport */
  TaskStateReportHandle = osThreadNew(State_report, NULL, &TaskStateReport_attributes);

  /* creation of TaskVac_grip */
  TaskVac_gripHandle = osThreadNew(Task_vac_grip, NULL, &TaskVac_grip_attributes);

  /* creation of TaskUpperParser */
  TaskUpperParserHandle = osThreadNew(Upper_parser, NULL, &TaskUpperParser_attributes);

  /* creation of TaskDispatch */
  TaskDispatchHandle = osThreadNew(MotorDataDispatch, NULL, &TaskDispatch_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
__weak void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  app_init();
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Motor_ctrl */
/**
* @brief Function implementing the TaskMotor thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Motor_ctrl */
__weak void Motor_ctrl(void *argument)
{
  /* USER CODE BEGIN Motor_ctrl */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Motor_ctrl */
}

/* USER CODE BEGIN Header_State_report */
/**
* @brief Function implementing the TaskStateReport thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_State_report */
__weak void State_report(void *argument)
{
  /* USER CODE BEGIN State_report */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END State_report */
}

/* USER CODE BEGIN Header_Task_vac_grip */
/**
* @brief Function implementing the TaskVac_grip thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_vac_grip */
__weak void Task_vac_grip(void *argument)
{
  /* USER CODE BEGIN Task_vac_grip */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Task_vac_grip */
}

/* USER CODE BEGIN Header_Upper_parser */
/**
* @brief Function implementing the TaskUpperParser thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Upper_parser */
__weak void Upper_parser(void *argument)
{
  /* USER CODE BEGIN Upper_parser */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Upper_parser */
}

/* USER CODE BEGIN Header_MotorDataDispatch */
/**
* @brief Function implementing the TaskDispatch thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_MotorDataDispatch */
__weak void MotorDataDispatch(void *argument)
{
  /* USER CODE BEGIN MotorDataDispatch */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END MotorDataDispatch */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

