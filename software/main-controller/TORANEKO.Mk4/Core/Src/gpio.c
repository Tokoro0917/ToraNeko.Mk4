/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   ふつうの入出力のピンの設定(CubeMX の GPIO の画面と同じ。../../CUBEMX_SETUP.md の 2 章)
  ******************************************************************************
  * タイマー・ADC・SPI・I2C・UART のピンは、それぞれのファイル（tim.c・adc.c など）で設定する。
  * - LED・壁センサの発光・吸引ファンの EN は L で始める（消灯・ファンは止まったまま）
  * - エンコーダ・IMU の CS は H で始める（選ばない。L で始めると、電源を入れた直後に選ばれた状態になる）
  ******************************************************************************
  */
/* USER CODE END Header */

#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* 出力のピンを 1 つ設定する(初めの出力を先に決めてから出力にする) */
static void output_pin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState first_state, uint32_t speed)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  HAL_GPIO_WritePin(port, pin, first_state);
  GPIO_InitStruct.Pin = pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = speed;
  HAL_GPIO_Init(port, &GPIO_InitStruct);
}

/* 入力のピンを 1 つ設定する(プルは外付けの抵抗があるので、中のものは使わない) */
static void input_pin(GPIO_TypeDef *port, uint16_t pin)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIO_InitStruct.Pin = pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(port, &GPIO_InitStruct);
}

/* ふつうの入出力のピンを設定する */
void MX_GPIO_Init(void)
{
  /* ピンの時計を入れる(入れないと、ピンの設定を書いても効かない) */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();

  /* 表示の LED 7 個と、BLE の状態の LED */
  output_pin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(LED4_GPIO_Port, LED4_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(LED5_GPIO_Port, LED5_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(LED6_GPIO_Port, LED6_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(LED7_GPIO_Port, LED7_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(LED_BLE_GPIO_Port, LED_BLE_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  /* 壁センサの発光（消灯で始める。点けたり消したりを速くするので High） */
  output_pin(WALL_LED_A_GPIO_Port, WALL_LED_A_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_HIGH);
  output_pin(WALL_LED_B_GPIO_Port, WALL_LED_B_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_HIGH);
  /* 吸引ファンの電源 MP8859 の EN（L で止まったまま。drv/fan.c） */
  output_pin(FAN_EN_GPIO_Port, FAN_EN_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  /* エンコーダ・IMU の CS（H = 選ばない） */
  output_pin(ENC_L_CS_GPIO_Port, ENC_L_CS_Pin, GPIO_PIN_SET, GPIO_SPEED_FREQ_HIGH);
  output_pin(ENC_R_CS_GPIO_Port, ENC_R_CS_Pin, GPIO_PIN_SET, GPIO_SPEED_FREQ_LOW);  /* PC13 は 2MHz までの弱いピンなので Low */
  output_pin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET, GPIO_SPEED_FREQ_HIGH);

  /* どこにもつないでいないピン（浮かせないように L を出す） */
  output_pin(SPARE_PA4_GPIO_Port, SPARE_PA4_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PA12_GPIO_Port, SPARE_PA12_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PA15_GPIO_Port, SPARE_PA15_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PB4_GPIO_Port, SPARE_PB4_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PC6_GPIO_Port, SPARE_PC6_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PC7_GPIO_Port, SPARE_PC7_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PC8_GPIO_Port, SPARE_PC8_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PC9_GPIO_Port, SPARE_PC9_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PC10_GPIO_Port, SPARE_PC10_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PC14_GPIO_Port, SPARE_PC14_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PC15_GPIO_Port, SPARE_PC15_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PD11_GPIO_Port, SPARE_PD11_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);
  output_pin(SPARE_PE0_GPIO_Port, SPARE_PE0_Pin, GPIO_PIN_RESET, GPIO_SPEED_FREQ_LOW);

  /* 入力：スイッチ SW1（押すと H。抵抗 10kΩ で GND へ引いてある） */
  input_pin(SW_USER_GPIO_Port, SW_USER_Pin);
}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
