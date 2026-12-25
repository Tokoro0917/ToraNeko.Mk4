/*
 * current.c
 * 左右のモーターの電流と、電池の電圧の読み取り（ADC2。Mk4 で新しく作った。KOGUMA Mk4 の current.c が元）
 *
 * ■ 読み方（Core/Src/adc.c の先頭）
 * ADC2 は、TIM1 の合図（20kHz）で、左の電流・右の電流を続けて変換する。終わると割り込みが来て、
 * sys/scheduler.c が current_read_adc() を呼ぶ。電池は、current_read_adc() の最後に次の変換を始め、
 * 次の回（50µs あと）に読む。値は LL の関数（HAL より小さい、レジスタを 1 つ読むだけの関数）で読む。
 *
 * ■ 値の直し方
 * ADC は 0〜3.3V を 0〜4095 にする。
 *   電流：シャント抵抗 10mΩ の電圧を INA241A3 で 50 倍する → 1A で 0.5V。0A のとき 1.65V（約 2048）
 *   電池：100kΩ と 47kΩ で分けた電圧。電池の電圧 = ADC の電圧 × (100 + 47) ÷ 47
 * 0A の値は部品ごとに少し違うので、起動したとき（モーターを止めているとき）に 0.1 秒測って決める。
 *
 * ■ 電流の向き（2026-12-26 に回路図で確かめた。実機でも確かめる。BRINGUP.md）
 * drv/motor.c は、+ の電圧のとき IN2 を High のまま、IN1 を PWM で Low にする。電流は OUT2 → モーター → OUT1 と流れる。
 *   左（U7）：INA241A3 の ＋ は OUT1 の側。電流はモーターから OUT1 へ流れるので ＋ のほうが低く、値は 0A より下がる
 *   右（U8）：INA241A3 の − は OUT2 の側。電流は OUT2 からモーターへ流れるので − のほうが高く、値は 0A より下がる
 * どちらも下がるので、CURRENT_SENSE_*_SIGN は −1。さらに MOTOR_*_SIGN（モーターの向き）をかけると、
 * 前に進む向きの電流が + になる。
 */
#include "drv/current.h"

#include "adc.h"
#include "config/robot_params.h"
#include "main.h"

#define ADC_VREF_V 3.3f
#define ADC_FULL_SCALE 4095.0f
#define CURRENT_V_PER_A 0.5f                  /* 1A あたりの電圧 [V]（10mΩ × 50 倍） */
#define ZERO_DEFAULT_COUNT 2048.0f            /* 0A の値を測る前に使う値（1.65V） */
#define BATTERY_DIVIDER (147.0f / 47.0f)      /* 分けた電圧を、電池の電圧に戻す倍率 */
#define FILTER_RATIO 0.01f                    /* ならす割合。1 回で新しい値に 1% 近づける（20kHz なので約 5ms で落ち着く） */
#define ZERO_SAMPLE_COUNT 2000                /* 0A の値を測る回数（20kHz で 0.1 秒） */
#define CURRENT_SENSE_LEFT_SIGN -1            /* 左の測る向き（先頭のコメントの「電流の向き」） */
#define CURRENT_SENSE_RIGHT_SIGN -1           /* 右の測る向き */

/* 割り込みの中で書き換える値（volatile の理由は sys/scheduler.c の先頭のコメント） */
static volatile float s_left_count = ZERO_DEFAULT_COUNT;   /* ならした AD 値（0〜4095） */
static volatile float s_right_count = ZERO_DEFAULT_COUNT;
static volatile float s_left_zero = ZERO_DEFAULT_COUNT;    /* 0A のときの AD 値 */
static volatile float s_right_zero = ZERO_DEFAULT_COUNT;
static volatile float s_left_zero_sum = 0.0f;              /* 0A の値を測っているあいだの合計 */
static volatile float s_right_zero_sum = 0.0f;
static volatile int s_zero_count = 0;                      /* 0A の値を測った回数 */
static volatile bool s_zero_ready = false;
static volatile float s_battery_v = 0.0f;
static volatile int s_battery_skip_count = 2;              /* 起動してすぐの電池の値を使わない残りの回数 */

/* 起動時に 1 回だけ呼ぶ。ADC2 を校正して、TIM1 の合図を待つようにする。TIM1 を動かす前（motor_init() の前）に呼ぶ */
void current_init(void)
{
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
  HAL_ADCEx_InjectedStart_IT(&hadc2);  /* 合図が来たら変換し、終わったら割り込み（_IT は割り込みありの意味） */
  HAL_ADC_Start(&hadc2);               /* 電池の最初の変換 */
}

/* 0A の値を測り直す。合計と回数を先に 0 にしてから、最後に「測っていない」にする（割り込みに途中の値を使わせないため） */
void current_start_zero_measure(void)
{
  s_left_zero_sum = 0.0f;
  s_right_zero_sum = 0.0f;
  s_zero_count = 0;
  s_zero_ready = false;
}

/* 0A の値を測り終えたら true */
bool current_is_zero_ready(void)
{
  return s_zero_ready;
}

/* 0A の値を測っているあいだ、1 回分を足す。ZERO_SAMPLE_COUNT 回たまったら、平均を 0A の値にする */
static void add_zero_sample(float left_count, float right_count)
{
  if (s_zero_ready) {
    return;
  }
  s_left_zero_sum = s_left_zero_sum + left_count;
  s_right_zero_sum = s_right_zero_sum + right_count;
  s_zero_count = s_zero_count + 1;
  if (s_zero_count >= ZERO_SAMPLE_COUNT) {
    s_left_zero = s_left_zero_sum / ZERO_SAMPLE_COUNT;
    s_right_zero = s_right_zero_sum / ZERO_SAMPLE_COUNT;
    s_zero_ready = true;
  }
}

/* 電池の電圧を読んでならし、次の変換を始める */
static void read_battery(void)
{
  float battery_v = LL_ADC_REG_ReadConversionData12(ADC2) * ADC_VREF_V / ADC_FULL_SCALE * BATTERY_DIVIDER;
  if (s_battery_skip_count > 0) {
    /* 起動してすぐは、まだならす元の値がないので、読んだ値をそのまま使う */
    s_battery_v = battery_v;
    s_battery_skip_count = s_battery_skip_count - 1;
  } else {
    s_battery_v = s_battery_v + (battery_v - s_battery_v) * FILTER_RATIO;
  }
  LL_ADC_REG_StartConversion(ADC2);
}

/* 20kHz の処理の最初に呼ぶ（割り込みの中）。左右の電流と電池を読む */
void current_read_adc(void)
{
  float left_count = LL_ADC_INJ_ReadConversionData12(ADC2, LL_ADC_INJ_RANK_1);
  float right_count = LL_ADC_INJ_ReadConversionData12(ADC2, LL_ADC_INJ_RANK_2);
  s_left_count = s_left_count + (left_count - s_left_count) * FILTER_RATIO;
  s_right_count = s_right_count + (right_count - s_right_count) * FILTER_RATIO;
  add_zero_sample(left_count, right_count);
  read_battery();
}

/* 左のモーターの電流 [A] */
float current_get_left_a(void)
{
  float voltage_v = (s_left_count - s_left_zero) * ADC_VREF_V / ADC_FULL_SCALE;
  return MOTOR_LEFT_SIGN * CURRENT_SENSE_LEFT_SIGN * voltage_v / CURRENT_V_PER_A;
}

/* 右のモーターの電流 [A] */
float current_get_right_a(void)
{
  float voltage_v = (s_right_count - s_right_zero) * ADC_VREF_V / ADC_FULL_SCALE;
  return MOTOR_RIGHT_SIGN * CURRENT_SENSE_RIGHT_SIGN * voltage_v / CURRENT_V_PER_A;
}

/* 電池の電圧 [V] */
float current_get_battery_v(void)
{
  return s_battery_v;
}
