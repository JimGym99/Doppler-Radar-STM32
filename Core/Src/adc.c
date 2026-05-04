/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.c
  * @brief   Implementation of ADC2 and Optimized Doppler Signal Processing.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "adc.h"
#include "main.h"

/* ===========================================================================
   1. GLOBAL DEFINITIONS (ALLOCATE MEMORY)
   These variables are 'extern' in adc.h. We MUST define them here.
   =========================================================================== */

// --- Hardware Handles ---
ADC_HandleTypeDef hadc2;      // <--- CHANGED TO ADC2
DMA_HandleTypeDef hdma_adc2;  // <--- CHANGED TO ADC2 DMA
TIM_HandleTypeDef htim2;

// Timer DMA handle required by stm32l4xx_it.c
DMA_HandleTypeDef hdma_tim2_up;

// --- Shared Data Buffers ---
volatile uint16_t adc_buffer[FFT_SIZE];
volatile uint8_t adc_dma_complete = 0;

// --- Global Result Struct ---
RadarData_t radarData;


/* ===========================================================================
   2. PRIVATE DSP VARIABLES (Hidden from main.c)
   =========================================================================== */
static float32_t fftInputBuffer[FFT_SIZE];
static float32_t fftOutputComplex[FFT_SIZE];
static float32_t fftMagnitude[FFT_SIZE/2];
static arm_rfft_fast_instance_f32 fftHandler;

/* Private Function Prototypes */
static void InitializeFFT(void);
static float CalculateSpeedFromDoppler(float dopplerFreq);


/* ===========================================================================
   3. FUNCTION DEFINITIONS
   =========================================================================== */

void MX_ADC2_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  /** Common config */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  // Trigger from Timer 2 TRGO
  hadc2.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T2_TRGO; // <--- ENSURE TRIGGER IS SET
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 79;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 499;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

void Initialize_ADC_for_Continuous_DMA(void)
{
    InitializeFFT();

    // Start DMA on ADC2
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t*)adc_buffer, FFT_SIZE) != HAL_OK)
    {
        Error_Handler();
    }

    // Start Timer
    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    char init_msg[64];
    snprintf(init_msg, sizeof(init_msg), "=== ADC2 Ready. Sampling @ %lu Hz ===\r\n", (uint32_t)SAMPLE_RATE);
    HAL_UART_Transmit(&huart2, (uint8_t*)init_msg, strlen(init_msg), 1000);
    PrintHeader();
}

static void InitializeFFT(void)
{
    arm_rfft_fast_init_f32(&fftHandler, FFT_SIZE);
}

RadarData_t ProcessDopplerFFT(volatile uint16_t *raw_data)
{
	 RadarData_t result;    // <-- local struct that will be returned

	    // 1. Copy raw ADC
	    result.rawADC = raw_data[FFT_SIZE - 1];
	    result.voltage = (result.rawADC * 3.3f) / 4095.0f;

	    // 2. Prepare FFT input
	    for (uint32_t i = 0; i < FFT_SIZE; i++) {
	        fftInputBuffer[i] = (float)raw_data[i];
	    }
	    result.signalLevel = fftInputBuffer[FFT_SIZE - 1];

	    // 3. Remove DC offset
	    float dcBias = 0;
	    arm_mean_f32(fftInputBuffer, FFT_SIZE, &dcBias);
	    arm_offset_f32(fftInputBuffer, -dcBias, fftInputBuffer, FFT_SIZE);

	    // 4. FFT
	    arm_rfft_fast_f32(&fftHandler, fftInputBuffer, fftOutputComplex, 0);

	    // 5. Magnitude
	    arm_cmplx_mag_f32(fftOutputComplex, fftMagnitude, FFT_SIZE / 2);

	    // 6. Peak detection
	    float maxVal;
	    uint32_t maxIndex;
	    arm_max_f32(&fftMagnitude[5], (FFT_SIZE/2) - 5, &maxVal, &maxIndex);
	    maxIndex += 5;

	    // 7. Physics
	    if (maxVal > 50.0f)
	    {
	        result.dopplerFreq =
	            (float)maxIndex * (float)SAMPLE_RATE / (float)FFT_SIZE;

	        result.speed_ms =
	            (result.dopplerFreq * SPEED_OF_LIGHT) / (2.0f * 10.525e9f);

	        result.speed_kmh = result.speed_ms * 3.6f;
	        result.speed_mph = result.speed_ms * 2.23694f;
	    }
	    else
	    {
	        result.dopplerFreq = 0;
	        result.speed_ms = 0;
	        result.speed_kmh = 0;
	        result.speed_mph = 0;
	    }

	    return result;  // <-- return everything cleanly
}

static float CalculateSpeedFromDoppler(float dopplerFreq)
{
    return (dopplerFreq * SPEED_OF_LIGHT) / (2.0f * 10.525e9f);
}

void PrintHeader(void)
{
    char header[] = "\r\nADC | V | Spd(km/h) | Freq\r\n";
    HAL_UART_Transmit(&huart2, (uint8_t*)header, strlen(header), 100);
}
