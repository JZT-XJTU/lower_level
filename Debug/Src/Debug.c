#include "Debug.h"
#include "Driver_dji.h"
#include "Task_Motor_Ctrl.h"
#include "Task_Upper_Parser.h"
#include "cmsis_os2.h"
#include <stdint.h>
#include <stdio.h>

uint8_t Lpuart1_buffer[128];

void Debug_Init(void) {
  // 初始化调试相关的设置
  HAL_UARTEx_ReceiveToIdle_DMA(&hlpuart1, Lpuart1_buffer,
                               sizeof(Lpuart1_buffer));
  __HAL_DMA_DISABLE_IT(hlpuart1.hdmarx, DMA_IT_HT);
}

// 重定向printf
int __io_putchar(int ch) {
  HAL_UART_Transmit(&hlpuart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

static void process_received_data(uint8_t *data, uint32_t length) {
  uint32_t start_index = 0; // 默认为0，表示从第一个字符开始

  uint32_t i = 0;
  for (i = start_index; i < length; i++) {
    static double need_data = 0;
    static int ifneg = 0;       // 判断负数
    static float ifdecimal = 0; // 判断小数点

    if (data[i] == '-') {
      ifneg = 1;
    } else if (data[i] >= '0' && data[i] <= '9' && ifdecimal == 0) {
      need_data = need_data * 10 + (data[i] - '0');
    } else if (data[i] == '.') {
      ifdecimal = 0.1; // 小数点标记
    } else if (data[i] >= '0' && data[i] <= '9' && ifdecimal != 0) {
      need_data += (data[i] - '0') * ifdecimal; // 小数部分的处理
      ifdecimal /= 10;                          // 每次小数部分的精度减小
    } else {
      // 此时数据已经解析完成,开始准备操作
      need_data = (ifneg == 0) ? need_data : -need_data;
      switch (data[i]) {
      case 'x':
        Change_dji_loc(0, (int32_t)need_data);
        Change_dji_loc(1, (int32_t)need_data);
        break;
      case 'y':
        for(size_t i = 0;i<MOTOR_NUM;i++){
          motors[i].target_pos = need_data;
          motors[i].kp = 5;
          motors[i].kd = 1;
        }
        break;
      case 'z':
        Change_El05_CANID(&El05motor, 0x02);
        break;
      case 'e':
        enable_motors();
        printf("enable\n");
        break;
      case 'd':
        disable_motors();
        printf("disable\n");
        break;
      default:
        printf("Unknown data[i]:%c\n", data[i]);
        break;
      }

      // 重置变量以准备处理下一个命令
      ifneg = 0;
      ifdecimal = 0;
      need_data = 0;
    }
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if (huart->Instance == LPUART1) {
    // 在这里处理接收到的数据
    // Size 参数表示接收到的数据长度
    // 你可以根据需要处理数据，例如存储、解析等
    process_received_data(Lpuart1_buffer, Size);
    memset(Lpuart1_buffer, 0, sizeof(Lpuart1_buffer));
    // 处理完后，重新启动 DMA 接收
    HAL_UARTEx_ReceiveToIdle_DMA(huart, Lpuart1_buffer, sizeof(Lpuart1_buffer));
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
  }
}
