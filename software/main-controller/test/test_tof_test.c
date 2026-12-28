/*
 * test_tof_test.c
 * 走りながらの ToF の確かめ（App/sys/tof_test.c）の PC テスト。
 * 仮の機体を 1ms ずつ走らせ、仮の ToF（30ms ごとに、測っているあいだのまん中の距離を返す）の値を、正しく数えるかを見る。
 */
#include <stdio.h>

#include "ctrl/control.h"
#include "ctrl/odometry.h"
#include "ctrl/trajectory.h"
#include "drv/imu.h"
#include "drv/tof.h"
#include "drv/uart.h"
#include "sys/failsafe.h"
#include "sys/log.h"
#include "sys/tof_test.h"
#include "sys/ui.h"

static int s_fail_count = 0;

static void check(bool ok, const char *message)
{
  if (ok) {
    printf("  成功: %s\n", message);
  } else {
    printf("  失敗: %s\n", message);
    s_fail_count = s_fail_count + 1;
  }
}

/* ---- 仮の機体（一定の速さで走る。走り出す前のエンコーダの距離は 1000mm にして、差を取っているかも見る） ---- */
#define SIM_START_MM       1000.0f
#define SIM_WALL_MM        299.4f  /* 走り出す前の、ToF から奥の壁まで（357 − 35 − 22.6） */
#define SIM_MEASURE_MS     30

static bool s_connected;       /* ToF がつながっているか */
static bool s_running;         /* 直進しているか */
static int s_start_count;      /* 直進を頼まれた回数 */
static float s_goal_mm;        /* 頼まれた距離 */
static float s_speed_mm_s;
static float s_moved_mm;
static int s_time_ms;          /* 走り出してからの時間 */
static float s_offset_mm;      /* 仮の ToF の値に足すずれ */
static bool s_valid;           /* 仮の ToF が測れるか */
static int s_error_signal_count;

bool tof_init(void)
{
  return s_connected;
}

void tof_stop(void)
{
}

/* 呼ばれるたびに 1ms 進める。30ms ごとに 1 回、測り終わる */
bool tof_read(tof_result_t *result)
{
  if (!s_running) {
    return true;  /* 走り出す前の古い値 */
  }
  s_time_ms = s_time_ms + 1;
  s_moved_mm = s_moved_mm + s_speed_mm_s / 1000.0f;
  if (s_time_ms < SIM_MEASURE_MS) {
    return false;
  }
  s_time_ms = 0;
  float middle_mm = s_moved_mm - s_speed_mm_s * SIM_MEASURE_MS / 1000.0f / 2.0f;
  result->is_valid = s_valid;
  result->raw_status = 9;
  float distance_mm = SIM_WALL_MM - middle_mm + s_offset_mm + 0.5f;
  if (distance_mm < 0.0f) {
    distance_mm = 0.0f;  /* 距離はマイナスにならない（符号のない数に入れると、とても大きい数に化ける） */
  }
  result->distance_mm = distance_mm;
  result->signal_kcps = 100;
  return true;
}

void trajectory_start_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2)
{
  (void)end_speed_mm_s;  /* 使わない引数の警告を消す */
  (void)accel_mm_s2;
  s_goal_mm = distance_mm;
  s_speed_mm_s = max_speed_mm_s;
  s_running = true;
  s_start_count = s_start_count + 1;
}

bool trajectory_is_done(void)
{
  return s_moved_mm >= s_goal_mm;
}

float odometry_get_distance_mm(void)
{
  return SIM_START_MM + s_moved_mm;
}

float odometry_get_speed_mm_s(void)
{
  return s_speed_mm_s;
}

bool failsafe_is_stopped(void)
{
  return false;
}

void ui_signal_error(void)
{
  s_error_signal_count = s_error_signal_count + 1;
}

/* ここから下は、呼ばれても何もしない */
void failsafe_clear(void) {}
void imu_remeasure_offset(void) {}
void log_start(int interval_ms) { (void)interval_ms; }
void log_stop(void) {}
void control_start(void) {}
void control_stop(void) {}
void control_set_wall_control(bool on) { (void)on; }
void ui_wait_ms(uint32_t wait_ms) { (void)wait_ms; }
void ui_signal_ok(void) {}
void ui_wait_failsafe_reset(void) {}
void uart_wait_free(uint32_t count) { (void)count; }

/* 1 回走らせて、数えた結果を返す */
static tof_test_summary_t run(int number, bool connected, bool valid, float offset_mm)
{
  s_connected = connected;
  s_valid = valid;
  s_offset_mm = offset_mm;
  s_running = false;
  s_start_count = 0;
  s_moved_mm = 0.0f;
  s_time_ms = 0;
  s_error_signal_count = 0;
  tof_test_run(number);
  return tof_test_get_summary();
}

int main(void)
{
  tof_test_summary_t summary = run(8, true, true, 0.0f);
  check(s_speed_mm_s == 300.0f && summary.total >= 20 && summary.good == summary.total, "No.8 は 300mm/s。正しい ToF なら、全部当たり");

  summary = run(9, true, true, 0.0f);
  check(s_speed_mm_s == 600.0f && summary.total >= 10 && summary.good == summary.total,
        "No.9 は 600mm/s。測っているあいだに進む分を直すので、正しい ToF なら全部当たり");

  summary = run(9, true, true, 40.0f);
  check(summary.good == summary.total, "40mm 遠くても、境目は正しく当てられる");

  summary = run(9, true, true, 90.0f);
  check(summary.total > 0 && summary.far == summary.total, "1 区画遠いと答えたら、全部 far（「壁なし」のまちがい）");

  summary = run(9, true, true, -50.0f);
  check(summary.near >= summary.total - 2 && summary.far == 0,
        "50mm 近いと答えたら near（壁のすぐ手前の 2 回までは、0mm で止まってずれが小さくなるので good でもよい）");

  summary = run(9, true, false, 90.0f);
  check(summary.total > 0 && summary.unknown == summary.total, "測れなかったら、値がおかしくても unknown");

  tof_test_forget();
  check(tof_test_get_summary().total == 0, "消したら、前の結果は残らない");

  summary = run(8, false, true, 0.0f);
  check(s_start_count == 0 && s_error_signal_count == 1 && summary.total == 0, "ToF がつながっていなければ、走らずに「できなかった」を出す");

  if (s_fail_count > 0) {
    printf("失敗 %d 個\n", s_fail_count);
    return 1;
  }
  printf("すべて成功\n");
  return 0;
}
