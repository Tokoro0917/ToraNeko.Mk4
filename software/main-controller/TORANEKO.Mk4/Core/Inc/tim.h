/* USER CODE BEGIN Header */
/* tim.h — tim の初期化(CubeMX が作る形と同じ。中身は ../Src/tim.c) */
/* USER CODE END Header */
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern TIM_HandleTypeDef htim1;  /* モーターの PWM（100kHz、センターアライン）。20kHz ごとに ADC を起動する */
extern TIM_HandleTypeDef htim5;  /* µs を数える(1MHz、32 ビット) */

void MX_TIM1_Init(void);
void MX_TIM5_Init(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif
