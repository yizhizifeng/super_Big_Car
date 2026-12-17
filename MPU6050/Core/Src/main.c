/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : MPU6050 姿态解算 + OLED 显示
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb_otg.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mpu6050.h"
#include "oled.h"
#include "motor.h"
#include "key.h"
#include "host_proto.h"
#include "balance.h"
#include "track.h"
#include "menu.h"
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
MPU6050_typedef mpu;      /* 全局：姿态数据（balance/menu/host_proto 都用它）*/
char      g_line[40];     /* OLED 行缓冲（留足余量，防 snprintf 截断）*/

/* 启动诊断结果（主循环里反复打印，防止被刷掉） */
uint8_t g_mpu_init_ok  = 0;
uint8_t g_oled_init_r  = 0xFF;
int16_t g_oled_wst     = -1;
uint8_t g_mpu_after_ok = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#include <stdio.h>

/* printf 重定向到 USART1 */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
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
  /* SysTick 提到最高优先级：TIM6 中断里的 I2C 超时要靠 HAL_GetTick() 计时 */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* TIM6 优先级降为 5（SysTick 是 0）：TIM6 中断里的 I2C 超时才能被 SysTick 计时 */
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 5, 0);

  printf("\r\n===== MPU6050 + OLED =====\r\n");

  /* ---------- 1. 总线健康检查 ---------- */
  {
    uint8_t who = 0;
    HAL_StatusTypeDef st;

    st = HAL_I2C_Mem_Read(&hi2c1, 0x68 << 1, 0x75,
                          I2C_MEMADD_SIZE_8BIT, &who, 1, 100);
    printf(">> WHO_AM_I: st=%d id=0x%02X (expect 0x68)\r\n", (int)st, who);
  }

  /* ---------- 2. 先初始化 MPU6050（避免 OLED 干扰总线） ---------- */
  g_mpu_init_ok = MPU6050_Init(&hi2c1);
  printf(">> MPU6050_Init = %d (1=OK)\r\n", g_mpu_init_ok);

  /* ---------- 3. OLED 初始化 ---------- */
  {
    g_oled_init_r = OLED_Init(&hi2c1);
    printf(">> OLED_Init = %d (0=OK, 1=not found)\r\n", g_oled_init_r);
  }

  /* ---------- 4. MPU6050 必须可用 ---------- */
  if (!g_mpu_init_ok)
  {
    printf(">> MPU6050 init FAIL, stop.\r\n");
    while (1) { HAL_Delay(500); }
  }

  /* ---------- 5. 陀螺仪零偏校准 ---------- */
  MPU6050_ReadAll(&mpu);
  MPU6050_CalibrateGyro(&mpu, 200);
  MPU6050_InitAttitude(&mpu);


  MOTOR_INIT(&MOTOR_L);            /* 左电机初始化（PWM + 编码器 + PID） */
  MOTOR_INIT(&MOTOR_R);            /* 右电机初始化 */
  BAL_FREE();                      /* 直立环状态机：待机（高阻滑行） */
  Key_Init();                      /* 3 键：PA0=确认 / PB1=左 / PB12=右 */
  HAL_TIM_Base_Start_IT(&htim6);   /* 10ms 中断：BAL_LOOP + MOTOR_UPDATE */
  Host_Init();                     /* 串口（USART1 + USART2）接收 */
  Menu_Init();                     /* OLED 菜单（主菜单） */
  printf(">> Dual Motor Ready. Menu: LEFT/RIGHT + OK\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t t_host  = HAL_GetTick();
  while (1)
  {
    uint32_t t_now = HAL_GetTick();

    /* ===== 上位机：50ms 发一帧数据 ===== */
    if (t_now - t_host >= 50u)
    {
      t_host = t_now;
      Host_SendFrame();
    }

    /* ===== 上位机：处理收到的命令 ===== */
    Host_Poll();

    /* ===== 按键：3 键菜单（PA0=确认 / PB1=左 / PB12=右）===== */
    Menu_Task(Key_Scan());

    HAL_Delay(10);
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    /* ① 读 MPU + 姿态更新（固定 10ms，不受主循环/OLED 影响） */
    if (MPU6050_ReadAll(&mpu))
    {
      MPU6050_UpdateAttitude(&mpu, 0.01f);
    }

    /* ② 直立环：pitch → 目标速度 */
    BAL_LOOP();

    /* ③ 速度环：目标 → PWM（左右） */
    MOTOR_UPDATE(&MOTOR_L);
    MOTOR_UPDATE(&MOTOR_R);
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
