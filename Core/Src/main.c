/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "stdio.h"
#include "max6675.h"
#include "pid.h"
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
MAX6675_Handle temp_sensor;
PID_Handle pid_heat;   // 加热
PID_Handle pid_cool;   // 制冷
//初始目标温度
float target_temp = 40.0f;

// 死区控制，防止频繁开关
const float deadband = 0.5f;

// PWM 输出最大值
const float PWM_MAX = 9999.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Display_Info(float target, float current, float output);
//风扇驱动
void Set_Fan(int power)
{
    if(power < 0) power = 0;
    if(power > 100) power = 100;

    uint16_t pwm = 6000 - power * 59;   // 反向

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm);
}


/* ��дprintf�����ڣ����ڵ��ԣ�//
int fputc(int ch, FILE *f) {
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 100);
    return ch;
}*/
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
  MX_SPI1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
MAX6675_Init(&temp_sensor, &hspi1, CS_MAX6675_GPIO_Port, CS_MAX6675_Pin);

// 初始化 PID
PID_Init(&pid_heat, 80.0f, 0.5f, 10.0f, 0, PWM_MAX);
PID_Init(&pid_cool, 80.0f, 0.5f, 10.0f, 0, PWM_MAX);

HAL_Delay(100);
OLED_Init();

// 启动 PWM
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);  // 加热
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);  // 制冷（风扇）

// LED闪烁提示
for(int i=0;i<3;i++){
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_Delay(500);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_Delay(500);
}
   
	//OLED_Test();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  // 读取温度并滤波
    float raw_temp = MAX6675_ReadTemp(&temp_sensor);
    float current_temp = Filter_Temp(raw_temp);

    float output_heat = 0;
    float output_cool = 0;
    float display_output = 0;

    // 双向温控
    if(current_temp < target_temp - deadband)
    {
        // 加热
        output_heat = PID_Calc_Heat(&pid_heat, target_temp, current_temp);
        if(output_heat > PWM_MAX) output_heat = PWM_MAX;

        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, output_heat);  // 加热
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);            // 停止制冷
        display_output = output_heat;
    }
    else if(current_temp > target_temp + deadband)
    {
        // 制冷
        output_cool = PID_Calc_Cool(&pid_cool, target_temp, current_temp);
        Set_Fan(output_cool / 100);

        display_output = -output_cool;
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
        display_output = 0;
    }

    // OLED显示
    Display_Info(target_temp, current_temp, display_output);

    HAL_Delay(500);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void Display_Info(float target, float current, float output) {
    char str[20];
    OLED_NewFrame();
    // 显示目标温度（第0行）
    sprintf(str, "Set:%5.2f C", target);
    OLED_PrintASCIIString(0, 5,str, &afont12x6, OLED_COLOR_NORMAL);
    
    // 显示当前温度（第2行）
    sprintf(str, "Cur:%5.2f C", current);
    OLED_PrintASCIIString(0, 20, str, &afont12x6, OLED_COLOR_NORMAL);
    
    // 显示PID输出（第4行）
    sprintf(str, "Out:%6.2f", output);
    OLED_PrintASCIIString(0, 35, str, &afont12x6, OLED_COLOR_NORMAL);
    
    // 如果热电偶断开（温度小于-500），显示错误信息（第6行）
    if (current < -500) {
        OLED_PrintASCIIString(0, 6, (uint8_t*)"TC Error!", &afont12x6, OLED_COLOR_NORMAL);
    }
	
	OLED_ShowFrame();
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
#ifdef USE_FULL_ASSERT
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
