/*
 * comparator.c
 *
 *  Created on: Nov 4, 2025
 *      Author: reuel
 */

#include "comparator.h"

#define IDLE   0
#define DONE   1
//#define F_CLK 16000000UL
#define F_CLK 4000000UL

#ifndef SRC_COMPARATOR_C_
#define SRC_COMPARATOR_C_

volatile uint8_t State = IDLE;
volatile uint32_t T1 = 0;
volatile uint32_t T2 = 0;
volatile uint32_t Ticks = 0;
volatile uint16_t TIM1_OVC = 0;
volatile uint32_t freq = 0;
volatile uint32_t lastfreq = 0;


void Comparator_Init(TIM_HandleTypeDef *htim1)
{
    HAL_TIM_Base_Start_IT(htim1);
    HAL_TIM_IC_Start_IT(htim1, TIM_CHANNEL_1);
}

uint32_t Comparator_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim)
{
    if(State == IDLE)
    {
        T1 = TIM1->CCR1;
        TIM1_OVC = 0;
        State = DONE;
    }
    else if(State == DONE)
    {
        T2 = TIM1->CCR1;
        Ticks = (T2 + (TIM1_OVC * 65536)) - T1;
        lastfreq = freq;
        freq = (uint32_t)(F_CLK/(Ticks));
        State = IDLE;
        if(freq == 0)
        freq = lastfreq;
    }

    return ((freq*20.8)+5);
}

void Comparator_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
    TIM1_OVC++;
}



#endif /* SRC_COMPARATOR_C_ */
