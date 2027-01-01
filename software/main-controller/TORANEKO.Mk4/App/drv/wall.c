/*
 * wall.c
 * 壁センサ（受光 4 つ、発光 2 組）の AD 値の読み取りと、発光の順番
 *
 * ■ 測定の流れ（Mk3 は TIM3 と DMA の連鎖だった。Mk4 は KOGUMA Mk4 と同じく、モーターの PWM〈TIM1〉に合わせる）
 *   1. TIM1 が 50µs ごと（20kHz）に合図を出し、ADC1 が受光 4 つを続けて変換する（約 4µs）
 *   2. 変換が終わると割り込みが来て、sys/scheduler.c が wall_read_adc() を呼ぶ
 *   3. 今の回（s_step）の値を読んで残し、次の回のために LED を点ける・消す
 *   4. 次の合図は約 45µs あとなので、そのあいだに受光の値が落ち着く
 * これを 10 回（回 0〜9。wall.h の先頭）くり返して 0.5ms で 1 巡する。モーターの PWM のいつも同じところで読むので、
 * PWM の切り替わりのノイズが入りにくい。
 *
 * - 「全部消して待つだけ」の回 2 を入れるのは、LED を消したあとも受光の値がすぐには下がりきらないため（Mk3 で 2026-10-22 に
 *   気づいた）。組A の光が残ったまま組B を測らないようにする
 * - 回 3 で組B を測り終えると、wall_read_adc() が true を返す。ここで制御の処理が起こされるので、制御はいつも
 *   LED が消えているあいだに動く。LED の大きな電流（約 155mA）のパルスが、エンコーダ・IMU の読み取りに混ざらない（Mk3 と同じ考え）
 *
 * ■ ピン（docs/mk4-circuit.md）
 *   発光：組A = PA0（左前の LED ＋ 右を見る OPV322）、組B = PB3（右前の LED ＋ 左を見る OPV322）。High で点く
 *   受光：番号 1 左前 = PC5、2 右 = PC4、3 左 = PC1、4 右前 = PC0
 *   ADC1 が変換する順番は 左前・左・右・右前（Core/Src/adc.c）なので、読むときに番号へ直す
 */
#include "drv/wall.h"

#include "adc.h"
#include "drv/current.h"
#include "drv/irq.h"
#include "main.h"

/* 1 巡の中の回（wall.h の先頭） */
#define STEP_DARK  0   /* 全部消して測った */
#define STEP_LED_A 1   /* 組A を点けて測った */
#define STEP_GAP   2   /* 組A を消して待った（値は使わない） */
#define STEP_LED_B 3   /* 組B を点けて測った */
#define STEP_COUNT 10  /* 1 巡の回の数（20kHz ÷ 10 = 2kHz） */

/* 割り込みの中で書き換える値（volatile の理由は sys/scheduler.c の先頭のコメント）。
 * 添字は受光の番号（1〜4）。0 は使わない */
static volatile uint16_t s_lit_a[WALL_SENSOR_COUNT + 1];
static volatile uint16_t s_lit_b[WALL_SENSOR_COUNT + 1];
static volatile uint16_t s_dark[WALL_SENSOR_COUNT + 1];
static volatile int s_step = STEP_DARK;  /* 次に読む値が、どの回のものか */

/* 組A・組B の LED を点ける（true）・消す（false） */
static void set_led_a(bool on)
{
  if (on) {
    HAL_GPIO_WritePin(WALL_LED_A_GPIO_Port, WALL_LED_A_Pin, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(WALL_LED_A_GPIO_Port, WALL_LED_A_Pin, GPIO_PIN_RESET);
  }
}

static void set_led_b(bool on)
{
  if (on) {
    HAL_GPIO_WritePin(WALL_LED_B_GPIO_Port, WALL_LED_B_Pin, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(WALL_LED_B_GPIO_Port, WALL_LED_B_Pin, GPIO_PIN_RESET);
  }
}

/* 受光 4 つの今の値を読んで、決めた配列に入れる（ADC1 の順番 1〜4 は 左前・左・右・右前） */
static void read_sensors(volatile uint16_t *values)
{
  values[1] = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_1);  /* 左前 */
  values[2] = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_3);  /* 右 */
  values[3] = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_2);  /* 左 */
  values[4] = LL_ADC_INJ_ReadConversionData12(ADC1, LL_ADC_INJ_RANK_4);  /* 右前 */
}

/* 起動時に 1 回だけ呼ぶ。LED を消し、ADC1 を校正して、TIM1 の合図を待つようにする。
 * TIM1 を動かす前（motor_init() の前）に呼ぶ。ADC1 の割り込みは使わない（ADC2 の割り込みの中で読む） */
void wall_init(void)
{
  set_led_a(false);
  set_led_b(false);
  s_step = STEP_DARK;
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_InjectedStart(&hadc1);
}

/* 20kHz の処理から呼ぶ（割り込みの中）。今の回の値を読み、次の回のために LED を切り替える。
 * 組B を測り終えたとき（1 巡に 1 回）だけ true を返す */
bool wall_read_adc(void)
{
  bool measured_all = false;
  if (s_step == STEP_DARK) {
    read_sensors(s_dark);
    set_led_a(true);
  } else if (s_step == STEP_LED_A) {
    read_sensors(s_lit_a);
    set_led_a(false);
  } else if (s_step == STEP_GAP) {
    set_led_b(true);
  } else if (s_step == STEP_LED_B) {
    read_sensors(s_lit_b);
    set_led_b(false);
    measured_all = true;
  }

  int next_step = s_step + 1;
  if (next_step >= STEP_COUNT) {
    next_step = STEP_DARK;
  }
  s_step = next_step;
  return measured_all;
}

/* LED を両方消す（故障で止まるときにも呼ぶ。sys/scheduler.c の scheduler_emergency_stop()） */
void wall_leds_off(void)
{
  set_led_a(false);
  set_led_b(false);
}

/* 測定をやめて LED を消し、次は回 0 から始める（sys/scheduler.c の scheduler_stop() から呼ぶ）。
 * 途中で 20kHz の割り込みが入って LED を点けないように、割り込みを止めておく */
void wall_abort(void)
{
  irq_disable();
  wall_leds_off();
  s_step = STEP_DARK;
  irq_enable();
}

/* 測定の途中か（LED を点けているかもしれないあいだは true）。Flash を消す前に、終わったかを確かめるのに使う（sys/flash.c） */
bool wall_is_measuring(void)
{
  if (s_step == STEP_LED_A || s_step == STEP_GAP || s_step == STEP_LED_B) {
    return true;
  }
  return false;
}

/* 受光 num（1〜4）の、組A を点けたときの AD 値 */
uint16_t wall_get_lit_a(int num)
{
  return s_lit_a[num];
}

/* 受光 num（1〜4）の、組B を点けたときの AD 値 */
uint16_t wall_get_lit_b(int num)
{
  return s_lit_b[num];
}

/* 受光 num（1〜4）の、全部消したときの AD 値 */
uint16_t wall_get_dark(int num)
{
  return s_dark[num];
}

/* 受光 num（1〜4）の、組A を点けたときの値から、全部消したときの値を引いたもの（LED の光の分だけ） */
int32_t wall_get_a_minus_dark(int num)
{
  int32_t value = s_lit_a[num];
  value = value - s_dark[num];
  return value;
}

/* 受光 num（1〜4）の、組B を点けたときの値から、全部消したときの値を引いたもの */
int32_t wall_get_b_minus_dark(int num)
{
  int32_t value = s_lit_b[num];
  value = value - s_dark[num];
  return value;
}

/* 電池の電圧 [V]（測っているのは drv/current.c） */
float wall_get_battery_v(void)
{
  return current_get_battery_v();
}
