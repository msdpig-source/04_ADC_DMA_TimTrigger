/* USER CODE BEGIN Header */
/*
 * STM32 Sensor PWM Monitor - Proteus compatibility test
 * Based on sckim/Stm32NucleoF103RB, Examples/03_ADC/04_ADC_DMA_TimTrigger.
 * Original CubeMX template copyright (c) 2026 STMicroelectronics.
 * Original software is subject to its accompanying license terms;
 * if no LICENSE is supplied with the ST component, it is provided AS-IS.
 *
 * HSI 8 MHz / 2 * 16 = 64 MHz (original example clock).
 * TIM3 TRGO: 1 kHz -> ADC1 IN0 PA0 -> DMA circular, two halfwords.
 * TIM1 CH1 PA8: 20 kHz PWM; PA5: alarm; PB0: toggled per ADC sample.
 * USART2: 115200 8N1, status every 200 ms nominally.
 */
/* USER CODE END Header */

#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_MAX_CODE 4095U
#define ADC_REF_MV 3300U
#define ADC_ALARM_CODE 3103U
#define ADC_DMA_LEN 2U
#define UART_PERIOD_MS 200U
/* USER CODE END PD */

/* Keep the original MSP and interrupt handlers' external symbols. */
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim1;
UART_HandleTypeDef huart2;

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static volatile uint16_t adc_buf[ADC_DMA_LEN] __attribute__((aligned(4)));
static volatile uint16_t latest_adc;
static volatile uint32_t sample_count;
/* USER CODE END PV */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
static void MX_TIM1_Init(void);   /* PWM 20 kHz (hand-written, see USER CODE 4) */
/* USER CODE END PFP */
static void MX_USART2_UART_Init(void);

int main(void)
{
    /* USER CODE BEGIN 1 */
    char msg[96];
    /* USER CODE END 1 */
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC1_Init();
    MX_TIM3_Init();
    MX_USART2_UART_Init();

    /* USER CODE BEGIN 2 */
    /* A one-time diagnostic message confirms UART initialization. */
    HAL_UART_Transmit(&huart2, (uint8_t *)"START\r\n", 7, 100);

    MX_TIM1_Init();
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) Error_Handler();
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_DMA_LEN) != HAL_OK) Error_Handler();
    if (HAL_TIM_Base_Start(&htim3) != HAL_OK) Error_Handler();

    uint32_t last_tx = HAL_GetTick();
    const uint32_t counts = htim1.Init.Period + 1U;
    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* USER CODE END WHILE */
        /* USER CODE BEGIN 3 */
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        uint32_t raw = latest_adc;
        uint32_t count = sample_count;
        __set_PRIMASK(mask);

        if (raw > ADC_MAX_CODE) raw = ADC_MAX_CODE;
        uint32_t mv = (raw * ADC_REF_MV + ADC_MAX_CODE / 2U) / ADC_MAX_CODE;
        uint32_t ccr = counts / 10U +
            (raw * (counts * 8U / 10U) + ADC_MAX_CODE / 2U) / ADC_MAX_CODE;
        uint32_t duty = (ccr * 1000U + counts / 2U) / counts;
        uint32_t alarm = (count != 0U && raw >= ADC_ALARM_CODE);

        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin,
                          alarm ? GPIO_PIN_SET : GPIO_PIN_RESET);

        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - last_tx) >= UART_PERIOD_MS)
        {
            last_tx = now;
            int n = snprintf(msg, sizeof(msg),
                "ADC=%lu V=%lumV PWM=%lu.%lu%% STATUS=%s COUNT=%lu\r\n",
                (unsigned long)raw, (unsigned long)mv,
                (unsigned long)(duty / 10U), (unsigned long)(duty % 10U),
                count == 0U ? "WAIT" : (alarm ? "ALARM" : "NORMAL"),
                (unsigned long)count);
            if (n > 0 && n < (int)sizeof(msg))
                HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)n, 100);
        }
        HAL_Delay(1);
    }
    /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    RCC_PeriphCLKInitTypeDef periph = {0};

    /* Preserve the professor's known-working HSI clock configuration. */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL = RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Error_Handler();

    periph.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    periph.AdcClockSelection = RCC_ADCPCLK2_DIV6;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) Error_Handler();
}

static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef ch = {0};
    hadc1.Instance = ADC1;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    ch.Channel = ADC_CHANNEL_0;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
    if (HAL_ADC_ConfigChannel(&hadc1, &ch) != HAL_OK) Error_Handler();
}

static void MX_TIM3_Init(void)
{
    TIM_ClockConfigTypeDef source = {0};
    TIM_MasterConfigTypeDef master = {0};
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 63;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 999;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim3) != HAL_OK) Error_Handler();
    source.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim3, &source) != HAL_OK) Error_Handler();
    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &master) != HAL_OK) Error_Handler();
}

static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = LD2_Pin;
    HAL_GPIO_Init(LD2_GPIO_Port, &gpio);
    gpio.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &gpio);
}

/* USER CODE BEGIN 4 */
static void MX_TIM1_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};

    /* Explicit clock and pin setup: no new MSP function is needed. */
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_8;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = 3199;  /* 64 MHz / 3200 = 20 kHz */
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 320;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        latest_adc = adc_buf[0];
        sample_count++;
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        latest_adc = adc_buf[1];
        sample_count++;
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);
    }
}
/* USER CODE END 4 */

void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    __disable_irq();
    while (1) { }
    /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
