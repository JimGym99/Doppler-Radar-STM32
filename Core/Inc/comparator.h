/*
 * comparator.h
 *
 *  Created on: Nov 4, 2025
 *      Author: reuel
 */

#include "main.h"
#include <stdio.h>
#include <string.h>

#ifndef COMPARATOR_H_
#define COMPARATOR_H_

void Comparator_Init(TIM_HandleTypeDef *htim);
uint32_t Comparator_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim);
void Comparator_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

#endif /* COMPARATOR_H_ */
