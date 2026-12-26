/*
 * part_check.c
 * Mk4 で新しく足した部品の確かめ（モード5 No.7。MODES.md）
 *
 * スイッチが押されるまで、0.2 秒ごとに次の 2 行をシリアルに出す。機体は動かない（モーターもファンも回さない）。
 *   PART,ToF の距離[mm],測れたか,状態の番号,光の強さ,左の電流[A],右の電流[A],電池[V]
 *     ToF がつながっていないか、途中で切れたら、距離は -1（つなぎ直したら、モードを選び直す）
 *     電流は、モーターを回していないので 0.00 の近くなら正しい
 *   TIME,制御の処理時間の最大[us],割り込みの間隔の最小[us],最大[us],0.2 秒に来た回数
 *     間隔は 500、回数は 400 の近くなら正しい（2kHz）。処理時間は 500 よりずっと小さいこと
 * LED：ToF で測れているあいだ、真ん中の 3 個（LED3・4・5）を点ける。つながっていなければ、両端（LED1・7）を点ける
 *
 * ファンの電源（MP8859）は、回さないと I2C も止まっているので、モード6 No.4（吸引の力）で確かめる（sys/adjust.c）。
 */
#include "sys/part_check.h"

#include <stdio.h>

#include "drv/current.h"
#include "drv/led.h"
#include "drv/timebase.h"
#include "drv/tof.h"
#include "sys/scheduler.h"
#include "sys/ui.h"

#define PRINT_INTERVAL_MS 200  /* シリアルに出す間隔 [ms] */
#define TOF_LOST_MS       200  /* これだけ新しい値が来なければ、ToF が切れたとみなす [ms]（ふつうは 30ms ごとに来る） */

/* ToF の結果と、電流・電池を 1 行出す。is_connected は ToF がつながっているか */
static void print_parts(bool is_connected, tof_result_t tof)
{
  int distance_mm = -1;
  int valid = 0;
  if (is_connected) {
    distance_mm = tof.distance_mm;
  }
  if (tof.is_valid) {
    valid = 1;
  }
  printf("PART,%d,%d,%d,%lu,%.3f,%.3f,%.2f\r\n", distance_mm, valid, tof.raw_status, tof.signal_kcps,
         current_get_left_a(), current_get_right_a(), current_get_battery_v());
}

/* 制御の処理時間の記録を 1 行出す */
static void print_times(void)
{
  scheduler_stats_t stats;
  scheduler_take_stats(&stats);
  printf("TIME,%lu,%lu,%lu,%lu\r\n", stats.busy_max_us, stats.period_min_us, stats.period_max_us, stats.tick_count);
}

/* ToF の様子を LED に出す（先頭のコメント） */
static void show_tof(bool is_connected, bool is_valid)
{
  ui_all_off();
  if (!is_connected) {
    led_set(1, true);
    led_set(7, true);
  } else if (is_valid) {
    led_set(3, true);
    led_set(4, true);
    led_set(5, true);
  }
}

/* モード5 No.7：スイッチが押されるまで、足した部品の値をシリアルに出し続ける */
void part_check_run(void)
{
  tof_result_t tof = {false, 0, 0, 0};
  bool is_connected = tof_init();  /* 使えるようにする（約 50ms かかる） */
  scheduler_stats_t old_stats;
  scheduler_take_stats(&old_stats);  /* 起動してからの古い記録を捨てる */

  uint32_t last_tof_ms = timebase_get_ms();
  uint32_t next_print_ms = timebase_get_ms() + PRINT_INTERVAL_MS;
  while (!ui_switch_pushed()) {
    if (is_connected && tof_read(&tof)) {
      last_tof_ms = timebase_get_ms();  /* 新しく測り終わっていて、tof が新しい値に変わった */
    }
    if (timebase_get_ms() - last_tof_ms > TOF_LOST_MS) {
      is_connected = false;  /* 途中で切れた。古い値を出し続けない */
      tof.is_valid = false;
    }
    if (timebase_get_ms() >= next_print_ms) {
      show_tof(is_connected, tof.is_valid);
      print_parts(is_connected, tof);
      print_times();
      next_print_ms = timebase_get_ms() + PRINT_INTERVAL_MS;
    }
    ui_wait_ms(UI_POLL_MS);
  }

  if (is_connected) {
    tof_stop();
  }
  ui_all_off();
}
