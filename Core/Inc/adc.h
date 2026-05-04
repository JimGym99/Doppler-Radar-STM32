/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.h
  * @brief   Header for adc.c. Contains Radar Data Structure and API.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __ADC_H
#define __ADC_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32l4xx_hal.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "arm_math.h"

/* Exported Types ------------------------------------------------------------*/

/** * @brief Struct to hold all processed Radar/ADC results.
 * Usage: Access values via radarData.speed_kmh, radarData.voltage, etc.
 */
typedef struct {
    // Signal Status
    uint32_t rawADC;        // Latest raw 12-bit value
    float    voltage;       // Converted voltage (0-3.3V)
    float    signalLevel;   // Float signal value (for display)

    // Doppler Results
    float    dopplerFreq;   // Detected frequency peak (Hz)
    float    speed_ms;      // Speed in meters/second
    float    speed_kmh;     // Speed in km/h
    float    speed_mph;     // Speed in mph
} RadarData_t;

/* Exported Constants --------------------------------------------------------*/
#define FFT_SIZE      256
#define SAMPLE_RATE   4000  // 4 kHz
#define RADAR_FREQ    24.125e9f
#define SPEED_OF_LIGHT 3e8f

/* Exported Variables --------------------------------------------------------*/

// The Main Result Object
extern RadarData_t radarData;

// Hardware Handles (Updated to ADC2)
extern ADC_HandleTypeDef hadc2;     // <--- CHANGED TO ADC2
extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart2;

// DMA Buffer (Must be shared with hardware)
extern volatile uint16_t adc_buffer[FFT_SIZE];
extern volatile uint8_t adc_dma_complete;

/* Exported Functions --------------------------------------------------------*/
void MX_ADC2_Init(void);
void MX_TIM2_Init(void);
void Initialize_ADC_for_Continuous_DMA(void);
RadarData_t ProcessDopplerFFT(volatile uint16_t *raw_data);
void PrintHeader(void);
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H */
