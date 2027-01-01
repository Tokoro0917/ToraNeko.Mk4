/*
 * scheduler.c
 * 20kHz の割り込みで壁センサ・電流を読み、制御周期（2kHz）の割り込みで制御の処理を呼ぶ
 *
 * ■ 仕組み（Mk3 は TIM11 の割り込みだった。Mk4 は KOGUMA Mk4 と同じく、モーターの PWM〈TIM1〉に合わせる）
 *   1. TIM1 が 50µs ごと（20kHz）に合図を出し、ADC1（壁センサ）と ADC2（電流）が変換する
 *   2. 変換が終わると ADC2 の割り込みが来て、scheduler_on_adc_done() が呼ばれる（stm32h5xx_it.c の ADC2_IRQHandler から）。
 *      電流・電池・壁センサの値を読み、壁センサの LED を次の番に切り替える（数 µs で終わる）
 *   3. 10 回に 1 回（0.5ms ごと = 2kHz）、壁センサを一通り測り終えたところで、制御の処理を起こす。
 *      ここで直接呼ぶと、長い処理のあいだ次の 20kHz の割り込みが待たされるので、別の弱い割り込みにする：
 *      NVIC_SetPendingIRQ(TIM6_IRQn) は「TIM6 の割り込みが来た」ことにする命令（TIM6 というタイマーは使っていない。
 *      割り込みの名前だけを借りている）
 *   4. 20kHz の割り込みが終わると、scheduler_on_control_tick() が呼ばれる → run_control()（制御の処理）
 *
 * ■ 割り込みの優先度（小さいほど強い。強い割り込みは、弱い割り込みの途中でも割り込める）
 *   0：ADC2（20kHz の処理）、1：USART1（シリアル）、2：TIM6 の名前を借りた制御の処理、15：SysTick（ms を数える）
 *
 * ■ 処理時間の記録
 * 毎回、TIM5（µs）で「始まった時刻」と「終わった時刻」を読み、かかった時間と、前の回からの間隔を記録する。
 * scheduler_take_stats() で取り出せる（モード5 No.7 で出す。sys/part_check.c）。
 *
 * ■ 割り込みの中で気をつけること
 * - 割り込みの中では printf や待ち（timebase_wait_ms）を使わない。SysTick（ms を数える割り込み）は
 *   制御周期より優先度が低いので、この中では ms が進まない
 * - 割り込みの中で書き換える変数には volatile を付ける。volatile がないと、コンパイラが
 *   「この変数は変わらない」と考えて、メインの処理で古い値を使い続けることがある
 */
#include "sys/scheduler.h"

#include <stdbool.h>

#include "adc.h"
#include "ctrl/control.h"
#include "ctrl/odometry.h"
#include "drv/current.h"
#include "drv/encoder.h"
#include "drv/fan.h"
#include "drv/imu.h"
#include "drv/motor.h"
#include "drv/wall.h"
#include "drv/timebase.h"
#include "main.h"
#include "sys/encoder_cal.h"

#define CONTROL_IRQ_PRIORITY 2  /* 制御の処理の割り込みの優先度（先頭のコメント） */

/* 制御を動かしているか（scheduler_start() から scheduler_stop() まで true）。割り込みの中で見るので volatile */
static volatile bool s_running = false;

/* 割り込みの中で書き換える記録（volatile の理由は先頭のコメント） */
static volatile uint32_t s_tick_count = 0;
static volatile uint32_t s_busy_max_us = 0;
static volatile uint32_t s_period_min_us = 0xFFFFFFFF;  /* まだ測っていないときは、いちばん大きい数にしておく */
static volatile uint32_t s_period_max_us = 0;
static volatile uint32_t s_last_start_us = 0;          /* 前の回が始まった時刻 [µs] */
static volatile bool s_has_last_start = false;         /* 前の回の時刻があるか（最初の 1 回は間隔を測れない） */

/* 制御の処理。制御周期ごとに 1 回呼ばれる */
static void run_control(void)
{
  encoder_update();
  encoder_cal_record();  /* エンコーダの歪みを測っているときだけ、角度を記録する（モード6 No.5） */
  imu_update();
  odometry_update();     /* エンコーダから、速さと距離を求める */
  control_update();      /* 走っているときだけ、目標の速さ・向きになるようにモーターの電圧を決める */
}

/* 割り込みの間隔を記録する */
static void record_period(uint32_t start_us)
{
  if (s_has_last_start) {
    uint32_t period_us = start_us - s_last_start_us;
    if (period_us < s_period_min_us) {
      s_period_min_us = period_us;
    }
    if (period_us > s_period_max_us) {
      s_period_max_us = period_us;
    }
  }
  s_last_start_us = start_us;
  s_has_last_start = true;
}

/* 20kHz の処理（割り込みの中。流れは先頭のコメント）。電流と電池は、制御を止めていても読む（起動してすぐに、
 * 電池の電圧と 0A の値を測るため） */
void scheduler_on_adc_done(void)
{
  LL_ADC_ClearFlag_JEOS(ADC2);  /* 「変換が終わった」の印を消す（消さないと、割り込みがすぐまた来る） */
  current_read_adc();
  if (!s_running) {
    return;
  }
  bool measured_all = wall_read_adc();
  if (measured_all) {
    NVIC_SetPendingIRQ(TIM6_IRQn);  /* 制御の処理を起こす */
  }
}

/* 制御周期の割り込みが来るたびに呼ばれる。制御の処理を呼び、かかった時間を記録する */
void scheduler_on_control_tick(void)
{
  uint32_t start_us = timebase_get_us();
  record_period(start_us);

  run_control();

  uint32_t busy_us = timebase_get_us() - start_us;
  if (busy_us > s_busy_max_us) {
    s_busy_max_us = busy_us;
  }
  s_tick_count = s_tick_count + 1;
}

/* 制御周期の処理を始める。timebase_init()・wall_init()・current_init()・motor_init() のあとに呼ぶ
 * （scheduler_stop() で止めたあと、また動かすときも呼ぶ） */
void scheduler_start(void)
{
  HAL_NVIC_SetPriority(TIM6_IRQn, CONTROL_IRQ_PRIORITY, 0);
  HAL_NVIC_EnableIRQ(TIM6_IRQn);
  s_running = true;
}

/* 制御周期の処理と壁センサの測定を止める（Flash を消す前。sys/flash.c）。また動かすときは scheduler_start() を呼ぶ */
void scheduler_stop(void)
{
  s_running = false;
  wall_abort();  /* 測っている途中なら、壁センサの LED を消す */
  /* 止めていたあいだを、割り込みの間隔として記録しないように、前の回の時刻を忘れる */
  s_has_last_start = false;
}

/* 故障（HardFault など）で止まるときに、モーター・吸引ファン・壁センサの LED を止める（stm32h5xx_it.c と main.c から）。
 * 故障のあとは、そこでずっと止まったままになる。何もしないと、PWM はその瞬間の出力のまま動き続けるので、
 * 走っている途中なら、モーターとファンが回ったままになる（Mk3 の 2026-12-13 の見直しから） */
void scheduler_emergency_stop(void)
{
  s_running = false;
  motor_emergency_off();
  fan_stop();
  wall_leds_off();
}

/* 前に取り出してからの記録を stats に入れて、記録を 0 から取り直す。メインの処理から呼ぶ */
void scheduler_take_stats(scheduler_stats_t *stats)
{
  /* 写しているあいだに割り込みが入ると、半分だけ新しい記録になるので、割り込みを少しのあいだ止める。
   * 止めるのは数行（1µs 未満）なので、止めているあいだに来た割り込みは、再開したときにすぐ処理される */
  __disable_irq();
  stats->tick_count = s_tick_count;
  stats->busy_max_us = s_busy_max_us;
  stats->period_min_us = s_period_min_us;
  stats->period_max_us = s_period_max_us;
  s_tick_count = 0;
  s_busy_max_us = 0;
  s_period_min_us = 0xFFFFFFFF;
  s_period_max_us = 0;
  __enable_irq();
}
