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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
CAN_HandleTypeDef hcan;

/* USER CODE BEGIN PV */
volatile uint8_t err_stage = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HK32_CAN_SafeInit(uint8_t loopback)
{
    uint32_t tickstart;

    hcan.Instance = CAN1;
    HAL_CAN_MspInit(&hcan);

    __HAL_RCC_CAN1_FORCE_RESET();
    __HAL_RCC_CAN1_RELEASE_RESET();

    // Aşama 2: Sleep modundan çık (SLAK = 0 olana kadar bekle)
    err_stage = 2;
    CLEAR_BIT(CAN1->MCR, CAN_MCR_SLEEP);
    tickstart = HAL_GetTick();
    while ((CAN1->MSR & CAN_MSR_SLAK) != 0U)
    {
        if ((HAL_GetTick() - tickstart) > 100U) { Error_Handler(); }
    }

    // Aşama 3: Initialization moduna gir (INAK = 1 olana kadar bekle)
    err_stage = 3;
    SET_BIT(CAN1->MCR, CAN_MCR_INRQ);
    tickstart = HAL_GetTick();
    while ((CAN1->MSR & CAN_MSR_INAK) == 0U)
    {
        if ((HAL_GetTick() - tickstart) > 100U) { Error_Handler(); }
    }

    // Auto Bus-Off aktif, Auto Retransmission aktif (NART = 0)
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM;

    // 36 MHz PCLK1 için 250 kbit/s bit zamanlaması (Prescaler=9, TS1=13, TS2=2, SJW=1)
    uint32_t btr = ((1U - 1U) << CAN_BTR_SJW_Pos) |
                   ((13U - 1U) << CAN_BTR_TS1_Pos) |
                   ((2U - 1U) << CAN_BTR_TS2_Pos) |
                   ((9U - 1U) << CAN_BTR_BRP_Pos);
    if (loopback)
    {
        btr |= CAN_BTR_LBKM;
    }
    CAN1->BTR = btr;

    // Aşama 4: Normal/Loopback çalışma moduna geç (INAK = 0 olana kadar bekle)
    err_stage = 4;
    CLEAR_BIT(CAN1->MCR, CAN_MCR_INRQ);
    tickstart = HAL_GetTick();
    while ((CAN1->MSR & CAN_MSR_INAK) != 0U)
    {
        if ((HAL_GetTick() - tickstart) > 100U) { Error_Handler(); }
    }

    hcan.State = HAL_CAN_STATE_READY;
}

void ADC1_PA2_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    // APB2 = 72 MHz -> ADC saati 72 / 6 = 12 MHz (14 MHz sınırının altında)
    MODIFY_REG(RCC->CFGR, RCC_CFGR_ADCPRE, RCC_CFGR_ADCPRE_DIV6);

    // PA2 -> Analog Giriş (ADC1_IN2)
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // ADC1 tek kanal (Kanal 2) ve yazılımsal tetikleme (SWSTART) ayarı
    ADC1->CR1 = 0U;
    ADC1->CR2 = ADC_CR2_EXTTRIG | ADC_CR2_EXTSEL; // EXTSEL = 111 (SWSTART)
    ADC1->SMPR2 &= ~ADC_SMPR2_SMP2;
    ADC1->SMPR2 |= (7U << ADC_SMPR2_SMP2_Pos);     // 239.5 çevrim örnekleme (kararlı okuma)
    ADC1->SQR1 = 0U;                               // 1 dönüşüm
    ADC1->SQR3 = 2U;                               // Kanal 2 (PA2)

    // ADC birimini uyandır ve kalibre et
    ADC1->CR2 |= ADC_CR2_ADON;
    HAL_Delay(2);

    ADC1->CR2 |= ADC_CR2_RSTCAL;
    while ((ADC1->CR2 & ADC_CR2_RSTCAL) != 0U);

    ADC1->CR2 |= ADC_CR2_CAL;
    while ((ADC1->CR2 & ADC_CR2_CAL) != 0U);
}

uint16_t ADC1_PA2_ReadAveraged(void)
{
    uint32_t sum = 0;
    for (uint8_t i = 0; i < 16; i++)
    {
        ADC1->SR = 0U;
        ADC1->CR2 |= ADC_CR2_SWSTART;
        while ((ADC1->SR & ADC_SR_EOC) == 0U);
        sum += (ADC1->DR & 0x0FFFU);
    }
    return (uint16_t)(sum >> 4); // 16 örneğin ortalaması (0..4095)
}

static uint8_t dht_temp_c = 0xFF;
static uint8_t dht_hum_pct = 0xFF;

void DWT_Delay_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline void delay_us(uint32_t us)
{
    uint32_t cycles = us * 72U; // 72 MHz SYSCLK -> 1 us = 72 çevrim
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles);
}

void DHT_PB1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Open-Drain çıkış: SET yapıldığında hat R5 direnciyle 3.3V'a çıkar ve IDR okunabilir
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

uint8_t DHT_PB1_Read(uint8_t *temp_out, uint8_t *hum_out)
{
    uint8_t data[5] = {0};
    uint32_t timeout;

    // 1. Başlatma darbesi (18 ms LOW, ardından 30 us HIGH)
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    delay_us(18000U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
    delay_us(30U);

    // 2. Sensör yanıtı: ~80 us LOW + ~80 us HIGH
    timeout = 0U;
    while ((GPIOB->IDR & GPIO_IDR_IDR1) != 0U)
    {
        if (++timeout > 200U) { return 0U; }
        delay_us(1U);
    }
    timeout = 0U;
    while ((GPIOB->IDR & GPIO_IDR_IDR1) == 0U)
    {
        if (++timeout > 200U) { return 0U; }
        delay_us(1U);
    }
    timeout = 0U;
    while ((GPIOB->IDR & GPIO_IDR_IDR1) != 0U)
    {
        if (++timeout > 200U) { return 0U; }
        delay_us(1U);
    }

    // 3. 40 bit veri okuma
    for (uint8_t i = 0; i < 40; i++)
    {
        timeout = 0U;
        while ((GPIOB->IDR & GPIO_IDR_IDR1) == 0U)
        {
            if (++timeout > 150U) { return 0U; }
            delay_us(1U);
        }

        delay_us(40U); // 26-28 us = '0', 70 us = '1'
        data[i / 8] <<= 1;
        if ((GPIOB->IDR & GPIO_IDR_IDR1) != 0U)
        {
            data[i / 8] |= 1U;
        }

        timeout = 0U;
        while ((GPIOB->IDR & GPIO_IDR_IDR1) != 0U)
        {
            if (++timeout > 150U) { return 0U; }
            delay_us(1U);
        }
    }

    // 4. Sağlama toplamı (Checksum) doğrulaması
    if (((uint8_t)(data[0] + data[1] + data[2] + data[3])) != data[4])
    {
        return 0U;
    }

    // Yeni nesil DHT11 (data[1] ve data[3] ondalık hanedir, < 10 olur) vs DHT22 ayrımı
        if (data[1] < 10U && data[3] < 10U && data[0] <= 100U && data[2] <= 60U)
        {
            *hum_out = data[0];
            *temp_out = data[2];
        }
        else
        {
            *hum_out = (uint8_t)((((uint16_t)data[0] << 8) | data[1]) / 10U);
            *temp_out = (uint8_t)(((((uint16_t)(data[2] & 0x7FU) << 8) | data[3])) / 10U);
        }
        return 1U;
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
  err_stage = 1;
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();

    __HAL_RCC_CAN1_FORCE_RESET();
    __HAL_RCC_CAN1_RELEASE_RESET();

    err_stage = 2;

  // MX_CAN_Init();
    HK32_CAN_SafeInit(0);
  /* USER CODE BEGIN 2 */

  err_stage = 5;
    // Başlangıçta tüm LED'leri söndür
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   // Sarı LED sönük
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_RESET); // Kırmızı ve Yeşil sönük

    // Tüm mesajları kabul eden CAN filtresi
    CAN_FilterTypeDef sFilterConfig;
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }

    // CAN birimini başlat (Başarısız olursa Kırmızı LED hızlı çakar)
    if (HAL_CAN_Start(&hcan) != HAL_OK)
    {
        while (1)
        {
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
            HAL_Delay(100);
        }

    }
    err_stage = 0;

    ADC1_PA2_Init();
    DWT_Delay_Init();
    DHT_PB1_Init();

    /* USER CODE END 2 */

  /* Infinite loop */
    /* USER CODE BEGIN WHILE */
      CAN_TxHeaderTypeDef TxHeader;
      uint8_t TxData[6] = {0xAA, 90, 0x05, 0xDC, 0xFF, 0xFF};
      uint32_t TxMailbox;
      uint8_t blink_div = 0;
      uint32_t last_dht_tick = 0;

      TxHeader.StdId = 0x101;
      TxHeader.ExtId = 0x00;
      TxHeader.RTR = CAN_RTR_DATA;
      TxHeader.IDE = CAN_ID_STD;
      TxHeader.DLC = 6;
      TxHeader.TransmitGlobalTime = DISABLE;

      while (1)
      {
          // Her 2 saniyede bir sıcaklık ve nem sensörünü oku
          if ((HAL_GetTick() - last_dht_tick) >= 2000U)
          {
              last_dht_tick = HAL_GetTick();
              uint8_t t_val = 0, h_val = 0;
              if (DHT_PB1_Read(&t_val, &h_val))
              {
                  dht_temp_c = t_val;
                  dht_hum_pct = h_val;
              }
          }

          uint16_t adc_raw = ADC1_PA2_ReadAveraged();
          uint8_t angle_deg = (uint8_t)((adc_raw * 180UL) / 4095UL);
          uint16_t pulse_us = (uint16_t)(1000UL + ((adc_raw * 1000UL) / 4095UL));

          TxData[0] = 0xAA;
          TxData[1] = angle_deg;
          TxData[2] = (uint8_t)(pulse_us >> 8);
          TxData[3] = (uint8_t)(pulse_us & 0xFF);
          TxData[4] = dht_temp_c;
          TxData[5] = dht_hum_pct;

          if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0)
          {
              if (HAL_CAN_AddTxMessage(&hcan, &TxHeader, TxData, &TxMailbox) == HAL_OK)
              {
                  uint32_t tx_start = HAL_GetTick();
                  while (HAL_CAN_IsTxMessagePending(&hcan, TxMailbox))
                  {
                      if ((HAL_GetTick() - tx_start) > 15U)
                      {
                          HAL_CAN_AbortTxRequest(&hcan, TxMailbox);
                          break;
                      }
                  }

                  if ((CAN1->ESR & (CAN_ESR_BOFF | CAN_ESR_EPVF)) == 0U &&
                      ((CAN1->ESR >> 16) & 0xFFU) < 96U)
                  {
                      if (++blink_div >= 25)
                      {
                          blink_div = 0;
                          HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
                      }
                      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
                      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
                  }
                  else
                  {
                      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
                      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
                      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
                  }
              }
          }
          HAL_Delay(20);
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

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 9;
  hcan.Init.Mode = CAN_MODE_LOOPBACK;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
	      for (uint8_t k = 0; k < err_stage; k++)
	      {
	          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_SET);
	          HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
	          for (volatile uint32_t i = 0; i < 2200000; i++);

	          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_RESET);
	          HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
	          for (volatile uint32_t i = 0; i < 2200000; i++);
	      }
	      for (volatile uint32_t i = 0; i < 14000000; i++);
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
