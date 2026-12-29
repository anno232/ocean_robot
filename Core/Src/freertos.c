/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "bsp_fdcan.h"
#include "dm_motor_ctrl.h"
#include "bsp_dji.h"
#include "bsp_matlab_ctrl.h"
#include "PID_MODEL_SYSTEM.h"
#include "controller.h"
#include "stp23l.h"
#include "lcd.h"
#include "pic.h"
#include "app_laser.h"
#include "bsp_encoder.h"
#include "usbd_cdc_if.h"
#include "pi_usb.h"
#include "app_mcu_protocol.h"
#include "robot_action.h"
#include "ws2812.h"
#include "filter.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define USER_KEY_DEBOUNCE_MS 30U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern uint16_t adc_val[1];

// Keil Watch 修改：0 遥控模式，1 自动模式
volatile ctrl_mode_e control_mode = CTRL_MODE_AUTO;

uint32_t stack_space;

uint8_t test_encoder = 0;
uint8_t initial_id = 0;
uint8_t id = 0x02;

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for uiTask */
osThreadId_t uiTaskHandle;
const osThreadAttr_t uiTask_attributes = {
  .name = "uiTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
extern void StartUiTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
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

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of uiTask */
  uiTaskHandle = osThreadNew(StartUiTask, NULL, &uiTask_attributes);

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
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  GPIO_PinState key_raw = HAL_GPIO_ReadPin(USER_KEY_GPIO_Port, USER_KEY_Pin);
  GPIO_PinState key_stable = key_raw;
  uint32_t key_changed_tick = HAL_GetTick();
  ctrl_mode_e led_mode = CTRL_MODE_STOP; // 上电首次循环刷新模式灯

  /* Infinite loop */
  for(;;)
  {
  GPIO_PinState key = HAL_GPIO_ReadPin(USER_KEY_GPIO_Port, USER_KEY_Pin);
  uint32_t now = HAL_GetTick();

  /* PA15 按下为低电平，按下和松开均消抖，只在按下时切换。 */
  if (key != key_raw) {
      key_raw = key;
      key_changed_tick = now;
  } else if (key != key_stable && (uint32_t)(now - key_changed_tick) >= USER_KEY_DEBOUNCE_MS) {
      key_stable = key;
      if (key_stable == GPIO_PIN_RESET) {
          control_mode = (control_mode == CTRL_MODE_MANUAL) ? CTRL_MODE_AUTO : CTRL_MODE_MANUAL;
      }
  }

  laser_process();
  all_data_update();  // 两种模式都更新实际反馈
  app_mcu_protocol_allow_motion(control_mode == CTRL_MODE_AUTO);
  pi_usb_process();   // 查询和周期上传使用本轮采集结果

  if (control_mode == CTRL_MODE_MANUAL) {
      speed_control();  // 用现有遥控器映射设置电机速度
  } else {
      robot_action_debug_process();
      robot_target_update();
      app_mcu_protocol_update();
  }
    
    if(test_encoder == 1){
      encoder_set_zero(&hfdcan2, &encoder[0][0]);
      test_encoder = 0;
    }
     if(test_encoder == 2){
      encoder_set_zero(&hfdcan2, &encoder[0][1]);
      test_encoder = 0;
    }
    if(test_encoder == 3){
      encoder_set_zero(&hfdcan2, &encoder[0][2]);
      test_encoder = 0;
    }

		// LCD_ShowIntNum(10, 30, adc_val[0], 5, LIGHTGREEN, BLACK, 16);

    // LCD_ShowString(5, 40, (uint8_t *)"M5 Torque:", WHITE, BLACK, 16, 0);
    // LCD_ShowFloatNum(100, 40, motor[Motor5].para.tor, 7, 2, WHITE, BLACK, 16);

    // LCD_ShowString(5, 60, (uint8_t *)"M5 OutPos:", WHITE, BLACK, 16, 0);
    // LCD_ShowFloatNum(100, 60, motor[Motor5].turns.output_total_position, 8, 2, WHITE, BLACK, 16);
  
 
    //   LCD_ShowString(5, 190, (uint8_t *)"Encoder:", WHITE, BLACK, 16, 0);
    //   LCD_ShowIntNum(100, 190, encoder[0][0].ecd_abs, 4, WHITE, BLACK, 16);
    // }

    
    /* WS2812 会保持颜色，仅模式变化时发送。 */
    if (led_mode != control_mode) {
      led_mode = control_mode;
      if (led_mode == CTRL_MODE_MANUAL) {
        WS2812_Ctrl(20U, 0U, 0U);
      } else if (led_mode == CTRL_MODE_AUTO) {
        WS2812_Ctrl(0U, 18U, 0U);
      } else {
        WS2812_Ctrl(0U, 0U, 0U);
      }
    }


    stack_space = osThreadGetStackSpace(defaultTaskHandle);

    osDelay(5);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

