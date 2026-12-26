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

#include <stdio.h>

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

    err_stage = 2;
    CLEAR_BIT(CAN1->MCR, CAN_MCR_SLEEP);
    tickstart = HAL_GetTick();
    while ((CAN1->MSR & CAN_MSR_SLAK) != 0U)
    {
        if ((HAL_GetTick() - tickstart) > 100U) { Error_Handler(); }
    }

    err_stage = 3;
    SET_BIT(CAN1->MCR, CAN_MCR_INRQ);
    tickstart = HAL_GetTick();
    while ((CAN1->MSR & CAN_MSR_INAK) == 0U)
    {
        if ((HAL_GetTick() - tickstart) > 100U) { Error_Handler(); }
    }

    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM;

    uint32_t btr = ((1U - 1U) << CAN_BTR_SJW_Pos) |
                   ((13U - 1U) << CAN_BTR_TS1_Pos) |
                   ((2U - 1U) << CAN_BTR_TS2_Pos) |
                   ((9U - 1U) << CAN_BTR_BRP_Pos);
    if (loopback)
    {
        btr |= CAN_BTR_LBKM;
    }
    CAN1->BTR = btr;

    err_stage = 4;
    CLEAR_BIT(CAN1->MCR, CAN_MCR_INRQ);
    tickstart = HAL_GetTick();
    while ((CAN1->MSR & CAN_MSR_INAK) != 0U)
    {
        if ((HAL_GetTick() - tickstart) > 100U) { Error_Handler(); }
    }

    hcan.State = HAL_CAN_STATE_READY;
}

void TIM2_PA1_Servo_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    // PA1 -> TIM2_CH2 Alternate Function Push-Pull
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // TIM2CLK = 72 MHz -> PSC = 71 ile 1 MHz (1 tick = 1 us)
    // ARR = 19999 -> 20000 us = 20 ms (50 Hz standart servo periyodu)
    TIM2->CR1 = 0U;
    TIM2->PSC = 71U;
    TIM2->ARR = 19999U;
    TIM2->CCR2 = 1500U; // Başlangıçta güvenli merkez konumu (90 derece)

    // Kanal 2: PWM Mode 1 ve Preload aktif
    TIM2->CCMR1 &= ~(TIM_CCMR1_CC2S | TIM_CCMR1_OC2M);
    TIM2->CCMR1 |= (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;

    TIM2->CCER |= TIM_CCER_CC2E; // CH2 çıkışını etkinleştir
    TIM2->CR1 |= TIM_CR1_ARPE;
    TIM2->EGR = TIM_EGR_UG;      // Yazmaçları hemen yükle
    TIM2->CR1 |= TIM_CR1_CEN;    // Sayıcıyı başlat
}

void Servo_SetPulse_us(uint16_t pulse_us)
{
    if (pulse_us < 1000U) { pulse_us = 1000U; }
    if (pulse_us > 2000U) { pulse_us = 2000U; }
    TIM2->CCR2 = pulse_us;
}

#define OLED_I2C_ADDR 0x78U // 0x3C << 1

void I2C1_PB6_PB7_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    // PB6 -> I2C1_SCL, PB7 -> I2C1_SDA (Alternate Function Open-Drain)
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Olası BUSY kilidini çözmek için yazılımsal reset
    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;

    // PCLK1 = 36 MHz -> 100 kHz Standart I2C hızı
    I2C1->CR2 = 36U;
    I2C1->CCR = 180U;
    I2C1->TRISE = 37U;
    I2C1->CR1 |= I2C_CR1_PE;
}

static uint8_t I2C1_WritePacket(uint8_t ctrl, const uint8_t *buf, uint16_t len)
{
    uint32_t t = 0U;

    I2C1->CR1 |= I2C_CR1_START;
    while ((I2C1->SR1 & I2C_SR1_SB) == 0U) { if (++t > 5000U) { return 0U; } }

    I2C1->DR = OLED_I2C_ADDR;
    t = 0U;
    while ((I2C1->SR1 & I2C_SR1_ADDR) == 0U)
    {
        if ((I2C1->SR1 & I2C_SR1_AF) != 0U || ++t > 5000U)
        {
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return 0U;
        }
    }
    (void)I2C1->SR2;

    t = 0U;
    while ((I2C1->SR1 & I2C_SR1_TXE) == 0U) { if (++t > 5000U) { return 0U; } }
    I2C1->DR = ctrl;

    for (uint16_t i = 0; i < len; i++)
    {
        t = 0U;
        while ((I2C1->SR1 & I2C_SR1_TXE) == 0U) { if (++t > 5000U) { return 0U; } }
        I2C1->DR = buf[i];
    }

    t = 0U;
    while ((I2C1->SR1 & I2C_SR1_BTF) == 0U) { if (++t > 5000U) { return 0U; } }
    I2C1->CR1 |= I2C_CR1_STOP;
    return 1U;
}

static void OLED_Cmd(uint8_t cmd)
{
    I2C1_WritePacket(0x00U, &cmd, 1U);
}

void OLED_Init(void)
{
    const uint8_t init_seq[] = {
        0xAE, 0x20, 0x00, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0xCF, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
        0x00, 0xD5, 0x80, 0xD9, 0xF1, 0xDA, 0x12, 0xDB,
        0x40, 0x8D, 0x14, 0xAF
    };
    HAL_Delay(50);
    for (uint16_t i = 0; i < sizeof(init_seq); i++)
    {
        OLED_Cmd(init_seq[i]);
    }
}

static void OLED_GetGlyph(char c, uint8_t g[5])
{
    for (uint8_t i = 0; i < 5; i++) { g[i] = 0x00; }
    switch (c)
    {
        case '0': g[0]=0x3E; g[1]=0x51; g[2]=0x49; g[3]=0x45; g[4]=0x3E; break;
        case '1': g[0]=0x00; g[1]=0x42; g[2]=0x7F; g[3]=0x40; g[4]=0x00; break;
        case '2': g[0]=0x42; g[1]=0x61; g[2]=0x51; g[3]=0x49; g[4]=0x46; break;
        case '3': g[0]=0x21; g[1]=0x41; g[2]=0x45; g[3]=0x4B; g[4]=0x31; break;
        case '4': g[0]=0x18; g[1]=0x14; g[2]=0x12; g[3]=0x7F; g[4]=0x10; break;
        case '5': g[0]=0x27; g[1]=0x45; g[2]=0x45; g[3]=0x45; g[4]=0x39; break;
        case '6': g[0]=0x3C; g[1]=0x4A; g[2]=0x49; g[3]=0x49; g[4]=0x30; break;
        case '7': g[0]=0x01; g[1]=0x71; g[2]=0x09; g[3]=0x05; g[4]=0x03; break;
        case '8': g[0]=0x36; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x36; break;
        case '9': g[0]=0x06; g[1]=0x49; g[2]=0x49; g[3]=0x29; g[4]=0x1E; break;
        case 'A': g[0]=0x7E; g[1]=0x11; g[2]=0x11; g[3]=0x11; g[4]=0x7E; break;
        case 'B': g[0]=0x7F; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x36; break;
        case 'C': g[0]=0x3E; g[1]=0x41; g[2]=0x41; g[3]=0x41; g[4]=0x22; break;
        case 'D': g[0]=0x7F; g[1]=0x41; g[2]=0x41; g[3]=0x22; g[4]=0x1C; break;
        case 'E': g[0]=0x7F; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x41; break;
        case 'F': g[0]=0x7F; g[1]=0x09; g[2]=0x09; g[3]=0x09; g[4]=0x01; break;
        case 'G': g[0]=0x3E; g[1]=0x41; g[2]=0x49; g[3]=0x49; g[4]=0x7A; break;
        case 'I': g[0]=0x00; g[1]=0x41; g[2]=0x7F; g[3]=0x41; g[4]=0x00; break;
        case 'K': g[0]=0x7F; g[1]=0x08; g[2]=0x14; g[3]=0x22; g[4]=0x41; break;
        case 'L': g[0]=0x7F; g[1]=0x40; g[2]=0x40; g[3]=0x40; g[4]=0x40; break;
        case 'M': g[0]=0x7F; g[1]=0x02; g[2]=0x0C; g[3]=0x02; g[4]=0x7F; break;
        case 'N': g[0]=0x7F; g[1]=0x04; g[2]=0x08; g[3]=0x10; g[4]=0x7F; break;
        case 'O': g[0]=0x3E; g[1]=0x41; g[2]=0x41; g[3]=0x41; g[4]=0x3E; break;
        case 'P': g[0]=0x7F; g[1]=0x09; g[2]=0x09; g[3]=0x09; g[4]=0x06; break;
        case 'S': g[0]=0x46; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x31; break;
        case 'T': g[0]=0x01; g[1]=0x01; g[2]=0x7F; g[3]=0x01; g[4]=0x01; break;
        case 'U': g[0]=0x3F; g[1]=0x40; g[2]=0x40; g[3]=0x40; g[4]=0x3F; break;
        case ':': g[0]=0x00; g[1]=0x36; g[2]=0x36; g[3]=0x00; g[4]=0x00; break;
        case '-': g[0]=0x08; g[1]=0x08; g[2]=0x08; g[3]=0x08; g[4]=0x08; break;
        case '%': g[0]=0x23; g[1]=0x13; g[2]=0x08; g[3]=0x64; g[4]=0x62; break;
        case '!': g[0]=0x00; g[1]=0x00; g[2]=0x5F; g[3]=0x00; g[4]=0x00; break;
        default:  break;
    }
}

void OLED_PrintLine(uint8_t page, const char *str)
{
    uint8_t line_buf[128] = {0};
    uint8_t pos = 0;

    while (*str && pos <= 122)
    {
        uint8_t glyph[5];
        OLED_GetGlyph(*str++, glyph);
        for (uint8_t i = 0; i < 5; i++) { line_buf[pos++] = glyph[i]; }
        line_buf[pos++] = 0x00;
    }

    OLED_Cmd(0xB0U | (page & 0x07U));
    OLED_Cmd(0x00U);
    OLED_Cmd(0x10U);
    I2C1_WritePacket(0x40U, line_buf, 128U);
}

void OLED_Clear(void)
{
    for (uint8_t p = 0; p < 8; p++) { OLED_PrintLine(p, ""); }
}

void USART3_PB10_PB11_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();

    // PB10 -> USART3_TX (Alternate Function Push-Pull)
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // PB11 -> USART3_RX (Input Floating)
    GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // PCLK1 = 36 MHz -> 115200 baud (36000000 / 115200 = 312.5 -> 0x0139)
    USART3->CR1 = 0U;
    USART3->BRR = 0x0139U;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void USART3_SendString(const char *str)
{
    while (*str)
    {
        uint32_t t = 0U;
        while ((USART3->SR & USART_SR_TXE) == 0U)
        {
            if (++t > 10000U) { return; }
        }
        USART3->DR = (uint8_t)(*str++);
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
  // MX_CAN_Init();
  HK32_CAN_SafeInit(0);

  /* USER CODE BEGIN 2 */
    err_stage = 5;
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5 | GPIO_PIN_6, GPIO_PIN_RESET);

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

    if (HAL_CAN_Start(&hcan) != HAL_OK)
    {
        while (1)
        {
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
            HAL_Delay(100);
        }
    }
    err_stage = 0;

    TIM2_PA1_Servo_Init();
    I2C1_PB6_PB7_Init();
    OLED_Init();
    OLED_Clear();
    USART3_PB10_PB11_Init();

    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
      CAN_RxHeaderTypeDef RxHeader;
      uint8_t RxData[8];
      uint32_t last_rx_tick = HAL_GetTick();
      uint32_t last_oled_tick = 0;
      uint32_t last_uart_tick = 0;
      char uart_buf[64];
      uint32_t pkt_count = 0;
      uint8_t cur_angle = 90;
      uint16_t cur_pulse = 1500;
      uint8_t cur_temp = 0xFF;
      uint8_t cur_hum = 0xFF;
      uint8_t can_online = 0;
      uint8_t rx_blink_div = 0;
      char line_str[24];

      while (1)
      {
          if (HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) > 0)
          {
              if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
              {
                  if (RxHeader.StdId == 0x101 && RxHeader.DLC >= 6 && RxData[0] == 0xAA)
                  {
                      last_rx_tick = HAL_GetTick();
                      can_online = 1;
                      pkt_count++;

                      cur_angle = RxData[1];
                      cur_pulse = ((uint16_t)RxData[2] << 8) | RxData[3];
                      cur_temp  = RxData[4];
                      cur_hum   = RxData[5];

                      Servo_SetPulse_us(cur_pulse);

                      if (++rx_blink_div >= 25)
                      {
                          rx_blink_div = 0;
                          HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
                      }
                      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
                      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
                  }
              }
          }

          if ((HAL_GetTick() - last_rx_tick) > 500U)
          {
              can_online = 0;
              cur_angle = 90;
              cur_pulse = 1500;
              Servo_SetPulse_us(1500U);
              HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
          }

          // Her 100 ms'de bir OLED telemetri ekranını güncelle
          if ((HAL_GetTick() - last_oled_tick) >= 100U)
          {
              last_oled_tick = HAL_GetTick();

              OLED_PrintLine(0, can_online ? "CAN BUS: AKTIF" : "CAN BUS: FAIL-SAFE!");

              snprintf(line_str, sizeof(line_str), "ACI: %3u DEG %4uUS", cur_angle, cur_pulse);
              OLED_PrintLine(2, line_str);

              if (cur_temp != 0xFF && cur_hum != 0xFF)
              {
                  snprintf(line_str, sizeof(line_str), "SIC:%2uC  NEM:%%%2u", cur_temp, cur_hum);
              }
              else
              {
                  snprintf(line_str, sizeof(line_str), "SIC:--C  NEM:%%--");
              }
              OLED_PrintLine(4, line_str);

              snprintf(line_str, sizeof(line_str), "PKT: %lu", (unsigned long)pkt_count);
              OLED_PrintLine(6, line_str);

              // Her 500 ms'de bir ESP32'ye USART3 (PB10) üzerinden telemetri satırı bas
                    if ((HAL_GetTick() - last_uart_tick) >= 500U)
                    {
                        last_uart_tick = HAL_GetTick();
                        int t_send = (cur_temp == 0xFF) ? -1 : (int)cur_temp;
                        int h_send = (cur_hum  == 0xFF) ? -1 : (int)cur_hum;

                        snprintf(uart_buf, sizeof(uart_buf), "$TLM,%u,%u,%u,%d,%d,%lu\r\n",
                                 can_online, cur_angle, cur_pulse, t_send, h_send, (unsigned long)pkt_count);
                        USART3_SendString(uart_buf);
                    }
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
  hcan.Init.Mode = CAN_MODE_NORMAL;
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
	  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET); // Sistem hatasında Kırmızı LED sabit yanar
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
