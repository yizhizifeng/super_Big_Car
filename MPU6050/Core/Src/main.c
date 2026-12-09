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
MPU6050_t g_mpu;          /* 全局，方便调试器查看 */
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
  /* USER CODE BEGIN 2 */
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

  /* ---------- 3. OLED 初始化 + 写测试 ---------- */
  {
    uint8_t test_byte = 0xAF;

    g_oled_init_r = OLED_Init(&hi2c1);
    printf(">> OLED_Init = %d (0=OK, 1=not found)\r\n", g_oled_init_r);

    g_oled_wst = (int16_t)HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(0x3C << 1), 0x00,
                                            I2C_MEMADD_SIZE_8BIT, &test_byte, 1, 100);
    printf(">> OLED write st=%d (0=OK)\r\n", (int)g_oled_wst);
  }

  /* ---------- 4. MPU6050 必须可用 ---------- */
  if (!g_mpu_init_ok)
  {
    printf(">> MPU6050 init FAIL, stop.\r\n");
    while (1) { HAL_Delay(500); }
  }

  /* ---------- 5. 陀螺仪零偏校准 ---------- */
  MPU6050_ReadAll(&g_mpu);
  MPU6050_CalibrateGyro(&g_mpu, 200);
  MPU6050_InitAttitude(&g_mpu);


  Motor_Init();                    /* 双电机初始化：左 TIM3_CH1+TIM4 / 右 TIM3_CH2+TIM8 */
  HAL_TIM_Base_Start_IT(&htim6);   /* 启动 10ms 中断，SpeedLoop 在里面跑 */
  Motor_SetTarget(0, 0);           /* 初始目标 0，按 SW2 加速 */
  Host_Init();                     /* 启动上位机串口接收 */
  printf(">> Dual Motor Ready, press SW2 to change speed\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t t_last = HAL_GetTick();
  uint32_t t_print = t_last;
  uint32_t t_host  = t_last;
  while (1)
  {
    uint32_t t_now = HAL_GetTick();
    float dt = (float)(t_now - t_last) / 1000.0f;
    t_last = t_now;

    if (dt <= 0.0f || dt > 0.2f) dt = 0.01f;

    if (MPU6050_ReadAll(&g_mpu))
    {
      MPU6050_UpdateAttitude(&g_mpu, dt);

      /* 串口 + OLED 输出姿态数据（5Hz） */
      if (t_now - t_print >= 200u)
      {
        t_print = t_now;
        /* ---- 第 0 行：左轮 目标/实际 方向PWM ---- */
        snprintf(g_line, sizeof(g_line), "L%5ld/%5ld %c%3ld",
                 (long)g_motor_l.target_pps, (long)g_motor_l.actual_pps,
                 (g_motor_l.pwm_out >= 0) ? '+' : '-',
                 (long)((g_motor_l.pwm_out >= 0) ? g_motor_l.pwm_out : -g_motor_l.pwm_out));
        OLED_PrintLine(0, g_line);

        /* ---- 第 1 行：右轮 目标/实际 方向PWM ---- */
        snprintf(g_line, sizeof(g_line), "R%5ld/%5ld %c%3ld",
                 (long)g_motor_r.target_pps, (long)g_motor_r.actual_pps,
                 (g_motor_r.pwm_out >= 0) ? '+' : '-',
                 (long)((g_motor_r.pwm_out >= 0) ? g_motor_r.pwm_out : -g_motor_r.pwm_out));
        OLED_PrintLine(1, g_line);

        /* ---- 第 2~7 行：姿态 ---- */
        snprintf(g_line, sizeof(g_line), "PITCH:%7.2f", g_mpu.pitch);
        OLED_PrintLine(2, g_line);

        snprintf(g_line, sizeof(g_line), "ROLL :%7.2f", g_mpu.roll);
        OLED_PrintLine(3, g_line);

        snprintf(g_line, sizeof(g_line), "AX:%5.2f AY:%5.2f",
                 g_mpu.ax_g, g_mpu.ay_g);
        OLED_PrintLine(4, g_line);

        snprintf(g_line, sizeof(g_line), "AZ:%5.2f", g_mpu.az_g);
        OLED_PrintLine(5, g_line);

        snprintf(g_line, sizeof(g_line), "GX:%5.1f GY:%5.1f",
                 g_mpu.gx_dps, g_mpu.gy_dps);
        OLED_PrintLine(6, g_line);

        snprintf(g_line, sizeof(g_line), "GZ:%5.1f", g_mpu.gz_dps);
        OLED_PrintLine(7, g_line);
      }
    }
    /* ===== 上位机：50ms 发一帧数据 ===== */
    if (t_now - t_host >= 50u)
    {
      t_host = t_now;
      Host_SendFrame();
    }

    /* ===== 上位机：处理收到的命令 ===== */
    Host_Poll();

    /* ===== 按键：按一下换一档（左右同步）===== */
    if (Key_Pressed())
    {
      int32_t t = g_motor_l.target_pps + 500;
      if (t > 2000) t = 0;
      Motor_SetTarget(t, t);
    }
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
    SpeedLoop(); /* 电机速度环 */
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
