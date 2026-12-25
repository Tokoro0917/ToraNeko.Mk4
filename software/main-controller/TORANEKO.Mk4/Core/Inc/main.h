/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : ピンの名前(CubeMX の User Label と同じ形)と、main.c の宣言
  ******************************************************************************
  * ToraNeko.Mk4（STM32H562RGV6）。KOGUMA Mk4 の main.h（CubeMX と同じ形に手で書いたもの）を元に、
  * 2026-12-26 にピンを Mk4 に直した。.ioc は使わない（../CUBEMX_SETUP.md の 1）。
  * ピンは docs/mk4-circuit.md の「ピンの割り当て（STM32H562RGV6）」と同じ。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h5xx_hal.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

void Error_Handler(void);

/* ピンの名前（docs/mk4-circuit.md の割り当て表と同じ） */
/* 右の辺（1〜17 番ピン） */
#define ENC_R_CS_Pin GPIO_PIN_13
#define ENC_R_CS_GPIO_Port GPIOC
#define WALL_FR_Pin GPIO_PIN_0
#define WALL_FR_GPIO_Port GPIOC
#define WALL_L_Pin GPIO_PIN_1
#define WALL_L_GPIO_Port GPIOC
#define LED5_Pin GPIO_PIN_2
#define LED5_GPIO_Port GPIOC
#define BATT_Pin GPIO_PIN_3
#define BATT_GPIO_Port GPIOC
#define WALL_LED_A_Pin GPIO_PIN_0
#define WALL_LED_A_GPIO_Port GPIOA
#define SW_USER_Pin GPIO_PIN_1
#define SW_USER_GPIO_Port GPIOA
#define LED4_Pin GPIO_PIN_2
#define LED4_GPIO_Port GPIOA
#define LED3_Pin GPIO_PIN_3
#define LED3_GPIO_Port GPIOA
/* 前の辺（18〜34 番ピン） */
#define ENC_SCK_Pin GPIO_PIN_5
#define ENC_SCK_GPIO_Port GPIOA
#define ENC_MISO_Pin GPIO_PIN_6
#define ENC_MISO_GPIO_Port GPIOA
#define ENC_MOSI_Pin GPIO_PIN_7
#define ENC_MOSI_GPIO_Port GPIOA
#define WALL_R_Pin GPIO_PIN_4
#define WALL_R_GPIO_Port GPIOC
#define WALL_FL_Pin GPIO_PIN_5
#define WALL_FL_GPIO_Port GPIOC
#define MOT_R_I_Pin GPIO_PIN_0
#define MOT_R_I_GPIO_Port GPIOB
#define MOT_L_I_Pin GPIO_PIN_1
#define MOT_L_I_GPIO_Port GPIOB
#define ENC_L_CS_Pin GPIO_PIN_2
#define ENC_L_CS_GPIO_Port GPIOB
#define LED1_Pin GPIO_PIN_10
#define LED1_GPIO_Port GPIOB
#define LED2_Pin GPIO_PIN_11
#define LED2_GPIO_Port GPIOB
#define LED_BLE_Pin GPIO_PIN_12
#define LED_BLE_GPIO_Port GPIOB
/* 左の辺（35〜51 番ピン） */
#define IMU_SCK_Pin GPIO_PIN_13
#define IMU_SCK_GPIO_Port GPIOB
#define IMU_MISO_Pin GPIO_PIN_14
#define IMU_MISO_GPIO_Port GPIOB
#define IMU_MOSI_Pin GPIO_PIN_15
#define IMU_MOSI_GPIO_Port GPIOB
#define IMU_CS_Pin GPIO_PIN_12
#define IMU_CS_GPIO_Port GPIOD
#define MOT_L_IN1_Pin GPIO_PIN_8
#define MOT_L_IN1_GPIO_Port GPIOA
#define MOT_L_IN2_Pin GPIO_PIN_9
#define MOT_L_IN2_GPIO_Port GPIOA
#define MOT_R_IN1_Pin GPIO_PIN_10
#define MOT_R_IN1_GPIO_Port GPIOA
#define MOT_R_IN2_Pin GPIO_PIN_11
#define MOT_R_IN2_GPIO_Port GPIOA
/* 後ろの辺（52〜68 番ピン） */
#define LED6_Pin GPIO_PIN_11
#define LED6_GPIO_Port GPIOC
#define LED7_Pin GPIO_PIN_12
#define LED7_GPIO_Port GPIOC
#define WALL_LED_B_Pin GPIO_PIN_3
#define WALL_LED_B_GPIO_Port GPIOB
#define FAN_EN_Pin GPIO_PIN_5
#define FAN_EN_GPIO_Port GPIOB
#define UART_TX_Pin GPIO_PIN_6
#define UART_TX_GPIO_Port GPIOB
#define UART_RX_Pin GPIO_PIN_7
#define UART_RX_GPIO_Port GPIOB
#define I2C_SCL_Pin GPIO_PIN_8
#define I2C_SCL_GPIO_Port GPIOB
#define I2C_SDA_Pin GPIO_PIN_9
#define I2C_SDA_GPIO_Port GPIOB
/* どこにもつないでいないピン（浮かせないように、出力の Low にする。gpio.c） */
#define SPARE_PA4_Pin GPIO_PIN_4
#define SPARE_PA4_GPIO_Port GPIOA
#define SPARE_PA12_Pin GPIO_PIN_12
#define SPARE_PA12_GPIO_Port GPIOA
#define SPARE_PA15_Pin GPIO_PIN_15
#define SPARE_PA15_GPIO_Port GPIOA
#define SPARE_PB4_Pin GPIO_PIN_4
#define SPARE_PB4_GPIO_Port GPIOB
#define SPARE_PC6_Pin GPIO_PIN_6
#define SPARE_PC6_GPIO_Port GPIOC
#define SPARE_PC7_Pin GPIO_PIN_7
#define SPARE_PC7_GPIO_Port GPIOC
#define SPARE_PC8_Pin GPIO_PIN_8
#define SPARE_PC8_GPIO_Port GPIOC
#define SPARE_PC9_Pin GPIO_PIN_9
#define SPARE_PC9_GPIO_Port GPIOC
#define SPARE_PC10_Pin GPIO_PIN_10
#define SPARE_PC10_GPIO_Port GPIOC
#define SPARE_PC14_Pin GPIO_PIN_14
#define SPARE_PC14_GPIO_Port GPIOC
#define SPARE_PC15_Pin GPIO_PIN_15
#define SPARE_PC15_GPIO_Port GPIOC
#define SPARE_PD11_Pin GPIO_PIN_11
#define SPARE_PD11_GPIO_Port GPIOD
#define SPARE_PE0_Pin GPIO_PIN_0
#define SPARE_PE0_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
