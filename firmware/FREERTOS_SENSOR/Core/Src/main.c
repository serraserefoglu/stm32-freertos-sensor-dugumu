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
#include "cmsis_os.h"
#include "lwip.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "uygulama_bilgi.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include "lwip/netif.h"
#include <string.h>
#include "lwip/apps/mqtt.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
	int16_t ax;
	int16_t ay;
	int16_t az;
	int16_t gx;
	int16_t gy;
	int16_t gz;
} olcum_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define UYGULAMA_SURUM 7
#define MPU_ADRES      (0x68 << 1)
#define MPU_WHO_AM_I   0x75
#define MPU_PWR_MGMT_1 0x6B
#define MPU_ACCEL_XOUT_H 0x3B
#define BIT_ORNEK   (1U << 0)
#define BIT_ISLEME  (1U << 1)
#define BIT_AG      (1U << 2)
#define BIT_UART    (1U << 3)
#define TUM_GOREVLER (BIT_ORNEK | BIT_ISLEME | BIT_AG | BIT_UART)
#define GUNCELLEME_ISTEGI 0x47554E43   // "GUNC"
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_rx;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* Definitions for ledGorevi */
osThreadId_t ledGoreviHandle;
const osThreadAttr_t ledGorevi_attributes = {
  .name = "ledGorevi",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for uartGorevi */
osThreadId_t uartGoreviHandle;
const osThreadAttr_t uartGorevi_attributes = {
  .name = "uartGorevi",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ornekGorevi */
osThreadId_t ornekGoreviHandle;
const osThreadAttr_t ornekGorevi_attributes = {
  .name = "ornekGorevi",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for islemeGorevi */
osThreadId_t islemeGoreviHandle;
const osThreadAttr_t islemeGorevi_attributes = {
  .name = "islemeGorevi",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for agGorevi */
osThreadId_t agGoreviHandle;
const osThreadAttr_t agGorevi_attributes = {
  .name = "agGorevi",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

__attribute__((section(".uygulama_bilgi"), used))
const uygulama_bilgi_t uygulama_bilgi = { UYGULAMA_SIHIRLI, 0, 0, UYGULAMA_SURUM};
osMessageQueueId_t ornekKuyrugu;
volatile uint32_t kacanOrnek = 0;
volatile float roll = 0, pitch = 0;

volatile uint8_t lwipHazir = 0;
mqtt_client_t *mqttIstemci;
osEventFlagsId_t hayatBayraklari;
volatile uint8_t guncelleIstegi = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
void LedGorevi(void *argument);
void UartGorevi(void *argument);
void OrnekGorevi(void *argument);
void IslemeGorevi(void *argument);
void AgGorevi(void *argument);

/* USER CODE BEGIN PFP */

void DenetleyiciGorevi(void *argument);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch){
    HAL_UART_Transmit(&huart3, (uint8_t*) &ch, 1, 100);
    return ch;
}
static void i2cHatKurtar(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_8;                 // SCL: açık-drain çıkış
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_9;                 // SDA: giriş, sadece okuyoruz
    g.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOB, &g);

    // SDA 0'da kaldıkça en fazla 9 saat darbesi ver
    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET; i++)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        HAL_Delay(1);
    }
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8 | GPIO_PIN_9);   // pinleri I2C'ye geri bırak
}

static void mqttGelenKonu(void *arg, const char *konu, u32_t uzunluk)
{
    // tek konuya abone olduğumuz için konuyu ayırt etmemiz gerekmiyor
}

static void mqttGelenVeri(void *arg, const u8_t *veri, u16_t uzunluk, u8_t bayraklar)
{
    if (uzunluk == 8 && memcmp(veri, "guncelle", 8) == 0)
    {
        guncelleIstegi = 1;    // reseti burada değil, ağ görevinde yapacağız
    }
}

static void mqttBaglantiSonucu(mqtt_client_t *client, void *arg, mqtt_connection_status_t durum)
{
	printf("MQTT baglanti durumu: %d\r\n", durum);
	if (durum == MQTT_CONNECT_ACCEPTED)
	{
	    mqtt_set_inpub_callback(client, mqttGelenKonu, mqttGelenVeri, NULL);
	    mqtt_subscribe(client, "sensor/komut", 0, NULL, NULL);
	}
}

static void mqttBaglan(void)
{
    ip_addr_t brokerIp;
    IP4_ADDR(&brokerIp, 192, 168, 2, 1);
    struct mqtt_connect_client_info_t bilgi = {0};
    bilgi.client_id = "stm32-sensor";
    bilgi.keep_alive = 60;
    mqtt_client_connect(mqttIstemci, &brokerIp, 1883, mqttBaglantiSonucu, NULL, &bilgi);
}

void configureTimerForRunTimeStats(void)
{
    HAL_TIM_Base_Start(&htim2);
}

unsigned long getRunTimeCounterValue(void)
{
    return TIM2->CNT;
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  i2cHatKurtar();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  char yuva = ((uint32_t)&uygulama_bilgi >= 0x08080000) ? 'B' : 'A';
  printf("Uygulama v%lu basladi, yuva %c\r\n", uygulama_bilgi.surum, yuva);
  #if UYGULAMA_SURUM == 2
    printf("Hatali surum: kilitleniyorum\r\n");
    while (1) {}
  #endif
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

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
  ornekKuyrugu = osMessageQueueNew(16, sizeof(olcum_t), NULL);
  hayatBayraklari = osEventFlagsNew(NULL);
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ledGorevi */
  ledGoreviHandle = osThreadNew(LedGorevi, NULL, &ledGorevi_attributes);

  /* creation of uartGorevi */
  uartGoreviHandle = osThreadNew(UartGorevi, NULL, &uartGorevi_attributes);

  /* creation of ornekGorevi */
  ornekGoreviHandle = osThreadNew(OrnekGorevi, NULL, &ornekGorevi_attributes);

  /* creation of islemeGorevi */
  islemeGoreviHandle = osThreadNew(IslemeGorevi, NULL, &islemeGorevi_attributes);

  /* creation of agGorevi */
  agGoreviHandle = osThreadNew(AgGorevi, NULL, &agGorevi_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  const osThreadAttr_t denetleyici_ozellik = {
      .name = "denetleyici",
      .stack_size = 512 * 4,
      .priority = osPriorityHigh,
  };
  osThreadNew(DenetleyiciGorevi, NULL, &denetleyici_ozellik);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x2010091A;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 959;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(OLCUM_PIN_GPIO_Port, OLCUM_PIN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : OLCUM_PIN_Pin */
  GPIO_InitStruct.Pin = OLCUM_PIN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OLCUM_PIN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        BaseType_t uyandir = pdFALSE;
        vTaskNotifyGiveFromISR((TaskHandle_t)ornekGoreviHandle, &uyandir);
        portYIELD_FROM_ISR(uyandir);   // uyanan görev daha öncelikliyse hemen ona geç
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    HAL_I2C_MemRxCpltCallback(hi2c);   // hata olsa da görevi uyandır, ErrorCode'a bakacak
}

void DenetleyiciGorevi(void *argument)
{
    for(;;)
    {
        uint32_t sonuc = osEventFlagsWait(hayatBayraklari, TUM_GOREVLER, osFlagsWaitAll, 2000);
        if ((sonuc & osFlagsError) == 0)
        {
            IWDG->KR = 0xAAAA;
            if (RTC->BKP1R != uygulama_bilgi.surum)
            {
                RTC->BKP1R = uygulama_bilgi.surum;
                printf("Onay verildi: surum %lu (tum gorevler saglikli)\r\n", uygulama_bilgi.surum);
            }
        }
        else
        {
            printf("Denetleyici: eksik gorev! gelenler=0x%lX\r\n", osEventFlagsGet(hayatBayraklari));
        }
    }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_LedGorevi */
/**
  * @brief  Function implementing the ledGorevi thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_LedGorevi */
void LedGorevi(void *argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN 5 */
  lwipHazir = 1;
  /* Infinite loop */
  for(;;)
  {
	HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    osDelay(500);

  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_UartGorevi */
/**
* @brief Function implementing the uartGorevi thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_UartGorevi */
void UartGorevi(void *argument)
{
  /* USER CODE BEGIN UartGorevi */
  /* Infinite loop */
	uint32_t sayac = 0;
	static char tablo[512];

  for(;;)
  {
	  printf("t=%lu s | roll: %.1f pitch: %.1f | kacan: %lu | mqtt: %d\r\n",
	           sayac, roll, pitch, kacanOrnek, (mqttIstemci != NULL) && mqtt_client_is_connected(mqttIstemci));
	  osEventFlagsSet(hayatBayraklari, BIT_UART);

	  if (sayac % 10 == 0)
	  {
	      vTaskList(tablo);
	      printf("Gorev\t\tDurum\tOnc\tStack\tNo\r\n%s", tablo);
	      vTaskGetRunTimeStats(tablo);
	      printf("Gorev\t\tSure\t\tYuzde\r\n%s", tablo);
	      printf("Heap bos: %u, en az: %u\r\n", xPortGetFreeHeapSize(), xPortGetMinimumEverFreeHeapSize());
	  }

	  sayac++;
	  osDelay(1000);
  }
  /* USER CODE END UartGorevi */
}

/* USER CODE BEGIN Header_OrnekGorevi */
/**
* @brief Function implementing the ornekGorevi thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_OrnekGorevi */
void OrnekGorevi(void *argument)
{
  /* USER CODE BEGIN OrnekGorevi */
  /* Infinite loop */
	uint8_t veri = 0;
	static uint8_t ham[14];

	HAL_I2C_Mem_Read(&hi2c1, MPU_ADRES, MPU_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &veri, 1, 100);
	printf("MPU6050 WHO_AM_I: 0x%02X\r\n", veri);

	veri = 0;
	HAL_I2C_Mem_Write(&hi2c1, MPU_ADRES, MPU_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &veri, 1, 100);

	TickType_t sonUyanma = xTaskGetTickCount();
  for(;;)
  {
	vTaskDelayUntil(&sonUyanma, pdMS_TO_TICKS(1));
	HAL_GPIO_WritePin(OLCUM_PIN_GPIO_Port, OLCUM_PIN_Pin, GPIO_PIN_SET);

	if (HAL_I2C_Mem_Read_DMA(&hi2c1, MPU_ADRES, MPU_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT, ham, 14) == HAL_OK
	    && ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2)) == 1
	    && hi2c1.ErrorCode == HAL_I2C_ERROR_NONE)
	{
	    osEventFlagsSet(hayatBayraklari, BIT_ORNEK);
	}
	olcum_t olcum;
	olcum.ax = (int16_t)((ham[0] << 8) | ham[1]);
	olcum.ay = (int16_t)((ham[2] << 8) | ham[3]);
	olcum.az = (int16_t)((ham[4] << 8) | ham[5]);
	olcum.gx = (int16_t)((ham[8] << 8) | ham[9]);
	olcum.gy = (int16_t)((ham[10] << 8) | ham[11]);
	olcum.gz = (int16_t)((ham[12] << 8) | ham[13]);
	if (osMessageQueuePut(ornekKuyrugu, &olcum, 0, 0) != osOK)
	{

	    kacanOrnek++;
	}

	HAL_GPIO_WritePin(OLCUM_PIN_GPIO_Port, OLCUM_PIN_Pin, GPIO_PIN_RESET);
  }

  /* USER CODE END OrnekGorevi */
}

/* USER CODE BEGIN Header_IslemeGorevi */
/**
* @brief Function implementing the islemeGorevi thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_IslemeGorevi */
void IslemeGorevi(void *argument)
{
  /* USER CODE BEGIN IslemeGorevi */
  /* Infinite loop */
	olcum_t olcum;
  for(;;)
  {
	  osMessageQueueGet(ornekKuyrugu, &olcum, NULL, osWaitForever);
	  float rollIvme  = atan2f(olcum.ay, olcum.az) * 57.2958f;
	  float pitchIvme = atan2f(-olcum.ax, sqrtf(olcum.ay*olcum.ay + olcum.az*olcum.az)) * 57.2958f;

	  osEventFlagsSet(hayatBayraklari, BIT_ISLEME);

	  if (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET)
	  {
	      printf("TEST: islemeGorevi kilitleniyor\r\n");
	      for(;;) { osDelay(1000); }    // görev takılı kalıyor, diğerleri çalışmaya devam ediyor
	  }

	  roll  = 0.98f * (roll  + (olcum.gx / 131.0f) * 0.001f) + 0.02f * rollIvme;
	  pitch = 0.98f * (pitch + (olcum.gy / 131.0f) * 0.001f) + 0.02f * pitchIvme;
  }
  /* USER CODE END IslemeGorevi */
}

/* USER CODE BEGIN Header_AgGorevi */
/**
* @brief Function implementing the agGorevi thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_AgGorevi */
void AgGorevi(void *argument)
{
  /* USER CODE BEGIN AgGorevi */
  /* Infinite loop */

	  while (!lwipHazir)
	  {
	      osDelay(10);
	  }
	  mqttIstemci = mqtt_client_new();
	  uint32_t sonGonderim = 0, sonDeneme = 0;
	  char mesaj[64];

	  for(;;)
	  {
	      MX_LWIP_Process();
	      osEventFlagsSet(hayatBayraklari, BIT_AG);
	      uint32_t simdi = HAL_GetTick();

	      if (!mqtt_client_is_connected(mqttIstemci))
	      {
	          if (simdi - sonDeneme >= 2000)      // 2 sn'de bir yeniden dene
	          {
	              sonDeneme = simdi;
	              mqttBaglan();
	          }
	      }
	      else if (simdi - sonGonderim >= 100)    // saniyede 10 mesaj
	      {
	          sonGonderim = simdi;
	          int uzunluk = snprintf(mesaj, sizeof(mesaj), "{\"roll\":%.1f,\"pitch\":%.1f}", roll, pitch);
	          mqtt_publish(mqttIstemci, "sensor/egim", mesaj, uzunluk, 0, 0, NULL, NULL);
	      }
	      if (guncelleIstegi)
	      {
	          printf("Guncelleme istegi alindi, bootloader'a geciliyor\r\n");
	          RTC->BKP3R = GUNCELLEME_ISTEGI;
	          osDelay(100);              // UART mesajı bitsin
	          NVIC_SystemReset();
	      }
	      osDelay(1);
	  }


  /* USER CODE END AgGorevi */
}

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
