/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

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
#include "ws2812.h"
#include "filter.h"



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

/* USER CODE BEGIN PV */

int32_t spd_dji = 0;
int32_t spd_dji2 = 0;


uint16_t adc_val[1];

static uint32_t ws_color_tick = 0U;
static uint8_t ws_color_index = 0U;
static uint32_t adc_filter_tick = 0;



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
	if (htim->Instance == TIM3) {

    //  speed_control();
		
		//   // read_all_motor_data(&motor[Motor1]);
		
		// // if(motor[Motor1].tmp.read_flag == 0)
      // speed_control();   //暂时覆盖掉
      dm_motor_ctrl_send(&hfdcan1, &motor[Motor1]);
      dm_motor_ctrl_send(&hfdcan1, &motor[Motor2]);
      dm_motor_ctrl_send(&hfdcan1, &motor[Motor3]);
      dm_motor_ctrl_send(&hfdcan1, &motor[Motor4]);     
			dm_motor_ctrl_send(&hfdcan1, &motor[Motor5]);
      dm_motor_ctrl_send(&hfdcan1, &motor[Motor6]);
      dm_motor_ctrl_send(&hfdcan1, &motor[Motor7]);
      dm_motor_ctrl_send(&hfdcan1, &motor[Motor8]); 
      dm_motor_ctrl_send(&hfdcan3, &motor[Motor9]);
      dm_motor_ctrl_send(&hfdcan3, &motor[Motor10]);
      dm_motor_ctrl_send(&hfdcan3, &motor[Motor11]);
      dm_motor_ctrl_send(&hfdcan3, &motor[Motor12]);
			dm_motor_ctrl_send(&hfdcan3, &motor[Motor13]);
      dm_motor_ctrl_send(&hfdcan3, &motor[Motor14]);
      dm_motor_ctrl_send(&hfdcan3, &motor[Motor15]);
      dm_motor_ctrl_send(&hfdcan3, &motor[Motor16]);

      dm_motor_ctrl_send(&hfdcan3, &motor[Motor17]);
    //  motor_dji[1][0].target = spd_dji;
    //  motor_dji[1][1].target = spd_dji2;
      matlab_motor_inport_update();
      PID_MODEL_SYSTEM_step();
      matlab_motor_outport_update();
      
      fdcan_send_dji(&hfdcan2, motor_dji[1][0].current_set, motor_dji[1][1].current_set, motor_dji[1][2].current_set, 0, FRONT);

    // static uint32_t lidar_query_cnt = 0;
    // if (++lidar_query_cnt >= 100) {          /* 1kHz / 100 = 10Hz */
    // lidar_query_cnt = 0;
    // STP23L_SendGetDistance(&huart10);    /* main.c 已 include stp23l.h */
    // }

    /* 每 100ms 读一次编码器 */
    static uint32_t enc_query_cnt = 0;
    if (++enc_query_cnt >= 100) {
        enc_query_cnt = 0;
        encoder_read(&hfdcan2, &encoder[0][0]);
    }
	}
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  MX_UART5_Init();
  MX_FDCAN1_Init();
  MX_UART7_Init();
  MX_USART10_UART_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  MX_SPI6_Init();
  /* USER CODE BEGIN 2 */

  dbus_uart_init();
  pi_usb_init();

	power(1);

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, 1);//开启对外5v  使用激光请务必接电池
	HAL_Delay(1000);
	bsp_fdcan_set_baud(&hfdcan1, CAN_FD_BRS, CAN_BR_4M);
  bsp_fdcan_set_baud(&hfdcan2, CAN_CLASS, CAN_BR_1M);// fdcan2
  bsp_fdcan_set_baud(&hfdcan3, CAN_FD_BRS, CAN_BR_5M);

	bsp_can_init();
	dm_motor_init();

  lidar_init();//激光初始化
  encoder_init(&encoder[0][0], CAN_ID_ENCODER_test);// Single-turn encoder: ID 0x01, 1024 counts/rev
  
  HAL_Delay(5);
	LCD_Init();//LCD初始化 240*280 记住了分辨率是240*280
  HAL_Delay(5);
	LCD_Fill(0,0,LCD_W, LCD_H,BLACK);	
  HAL_Delay(5);
	
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_val,1);	// 读取ADC按键键值

  PID_MODEL_SYSTEM_initialize();
  matlab_motor_para_init(&hfdcan2,CAN_ID_DJI_M0,VEL,10,3,0.01,20,0,0,0,10,0,0,0,20);
  matlab_motor_para_init(&hfdcan2,CAN_ID_DJI_M1,VEL,10,3,0.01,20,0,0,0,10,0,0,0,20);
  matlab_motor_para_init(&hfdcan2,CAN_ID_DJI_M2,VEL,10,3,0.01,20,0,0,0,10,0,0,0,20);
	HAL_Delay(10);

  


  // write_motor_data(motor[Motor9].id, 10, spd_mode, 0, 0, 0);
  // write_motor_data(motor[Motor10].id, 10, spd_mode, 0, 0, 0);

// //	write_motor_data(motor[Motor1].id, 35, CAN_BR_5M, 0, 0, 0);
// //	HAL_Delay(100);
// 	 //read_motor_data(motor[Motor1].id, RID_CAN_BR); 
// 	// dm_motor_disable(&hfdcan1, &motor[Motor1]);
// 	// HAL_Delay(100);
 	// save_motor_data(motor[Motor9].id, 10);
  // HAL_Delay(30);


  for(int i = Motor1; i <= Motor8; i++){
    dm_motor_enable(&hfdcan1, &motor[i]);
    HAL_Delay(2);
    dm_motor_enable(&hfdcan1, &motor[i]);
    HAL_Delay(2);
  }

   for(int i = Motor9; i <= Motor17; i++){
    dm_motor_enable(&hfdcan3, &motor[i]);
    HAL_Delay(2);
    dm_motor_enable(&hfdcan3, &motor[i]);
    HAL_Delay(2);
  }


	HAL_TIM_Base_Start_IT(&htim3);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    static uint32_t usb_display_tick = 0U;
    static uint8_t usb_display_state = 0xFFU;
    uint8_t usb_state;
    static uint16_t adc_filtered = 0U;

    pi_usb_process();
    lidar_process();

    if ((HAL_GetTick() - usb_display_tick) >= 200U)
    {
      usb_display_tick = HAL_GetTick();
      usb_state = pi_usb_link_alive();
      if (usb_state != usb_display_state)
      {
        usb_display_state = usb_state;
        if (usb_state != 0U)
        {
          LCD_ShowString(10, 10, (const uint8_t *)"USB: OK  ", GREEN, BLACK, 16, 0);
        }
        else
        {
          LCD_ShowString(10, 10, (const uint8_t *)"USB: WAIT", YELLOW, BLACK, 16, 0);
        }
      }
    }

    if(HAL_GetTick() - adc_filter_tick >= 10){
      adc_filter_tick = HAL_GetTick();
      uint16_t adc_raw = adc_val[0];
      adc_filtered = adc_filter(adc_raw);

    }


    // char value[10];
    // uint16_t len = sprintf(value, "%d\r\n" , adc_val[0]);
    // CDC_Transmit_HS((uint8_t *)value, len);
    // HAL_Delay(200);

		LCD_ShowIntNum(10, 30, adc_filtered, 5, LIGHTGREEN, BLACK, 16);//
    // // LCD_ShowChinese(84, 120, (uint8_t *)"距离", LBBLUE, BLACK, 16, 0);
    // LCD_ShowString(5, 40, (uint8_t *)"M5 Torque:", WHITE, BLACK, 16, 0);
    // LCD_ShowFloatNum(100, 40, motor[Motor5].para.tor, 7, 2, WHITE, BLACK, 16);

    // LCD_ShowString(5, 60, (uint8_t *)"M5 OutPos:", WHITE, BLACK, 16, 0);
    // LCD_ShowFloatNum(100, 60, motor[Motor5].turns.output_total_position, 8, 2, WHITE, BLACK, 16);
  
    /* Display at 10 Hz; receiving/parsing continues independently. */
    static uint32_t laser_display_tick = 0U;
    if ((HAL_GetTick() - laser_display_tick) >= 100U)
    {
      laser_display_tick = HAL_GetTick();
      for (uint8_t i = 0U; i < LIDAR_COUNT; ++i)
      {
        uint16_t y = (uint16_t)(80U + 20U * i);
        uint8_t label[] = "Laser0:";
        label[5] = (uint8_t)('0' + i);
        LCD_ShowString(5, y, label, WHITE, BLACK, 16, 0);
        if (lidar_is_online(i))
        {
          LCD_ShowIntNum(100, y, lidar_get_distance(i), 5, WHITE, BLACK, 16);
        }
        else
        {
          LCD_ShowString(100, y, (uint8_t *)"-----", YELLOW, BLACK, 16, 0);
        }
      }
      LCD_ShowString(5, 190, (uint8_t *)"Encoder:", WHITE, BLACK, 16, 0);
      LCD_ShowIntNum(100, 190, encoder[0][0].ecd_abs, 4, WHITE, BLACK, 16);
    }

    if (adc_val[0] < 100U)//软件复位系统
    {
      WS2812_Ctrl(20U, 0U, 0U);
      NVIC_SystemReset();
    }
   
    
    if ((HAL_GetTick() - ws_color_tick) >= 1000U)//ws2812灯带颜色循环
    {
      ws_color_tick = HAL_GetTick();
      switch (ws_color_index)
      {
        case 0U:
          WS2812_Ctrl(0U, 0U, 20U);       /* red */
          break;
        case 1U:
          WS2812_Ctrl(16U, 10U, 0U);      /* yellow */
          break;
        default:
          WS2812_Ctrl(0U, 18U, 0U);       /* green */
          break;
      }
      ws_color_index = (uint8_t)((ws_color_index + 1U) % 3U);
    }



		
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    lidar_uart_rx_cplt(huart);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    lidar_uart_rx_event(huart, Size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    lidar_uart_error_cplt(huart);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
