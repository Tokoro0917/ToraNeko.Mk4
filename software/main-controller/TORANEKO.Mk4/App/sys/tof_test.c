/*
 * tof_test.c
 * 走りながら ToF センサの値を確かめるテスト（モード5 No.8・9。2026-12-28）
 *
 * 未知区間加速（まだ通っていないまっすぐを速く走る）を入れてよいかを決めるためのテスト（docs/next-machine.md の 4 の U3）。
 * いちばん危ないのは、壁があるのに「壁なし」とまちがえること。4 区画の通路を走りながら、いちばん奥の壁までの距離を ToF で測り、
 * エンコーダからわかる本当の距離とくらべる。探索の走り方は変えない。
 *   No.8：300mm/s（探索の速さ）  No.9：600mm/s（未知区間加速の最高速）
 *
 * ■ 置き方
 * 北へ 4 区画まっすぐの通路。4 区画目 (0, 3) の北には必ず壁を置き、途中に前をふさぐ壁は置かない。
 * スタート区画 (0, 0) に、北向きに、お尻を後ろの壁に付けて置く。吸引はしない（探索と同じ）。
 * 横の壁は、全部あり・全部なし（柱だけ）・片側だけ、と変えて試す（ToF は見る範囲が広く、横の壁や柱を見ることがあるため）。
 *
 * ■ 流れ
 *   1. ToF を使えるようにする。つながっていなければ、走らずに「できなかった」を出す
 *   2. ジャイロのゼロ点を測り直し、制御とログを始める。測り直すあいだにたまった古い値を 1 つ捨てる
 *   3. 280mm 走って、4 区画目のまん中で止まる。走っているあいだ、ToF が新しく測り終わるたびに、走った距離といっしょに覚える
 *   4. 結果をシリアルに出す。ケーブルを挿していなくても、あとからモード7 No.1 で出せる
 *
 * ■ どこで測った値か
 * ToF は 1 回測るのに 30ms かかり、600mm/s ではそのあいだに 18mm 進む。値は、測り始めと測り終わりのまん中の場所で測ったものと
 * みなす。続けて測っているので、測り始めは「1 つ前の値が来たとき」とする。
 *
 * ■ 当たり・まちがいの分け方
 * 境目は 90mm ごとなので、本当の距離とのずれが半分（45mm）までなら、壁のある境目を正しく当てられる。
 *   ずれが +45mm より大きい → far（遠いとまちがえた。「壁なし」のまちがい）
 *   ずれが -45mm より小さい → near（近いとまちがえた）
 *   測れなかった            → unknown
 */
#include "sys/tof_test.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "config/run_params.h"
#include "ctrl/control.h"
#include "ctrl/odometry.h"
#include "ctrl/trajectory.h"
#include "drv/imu.h"
#include "drv/tof.h"
#include "drv/uart.h"
#include "sys/failsafe.h"
#include "sys/log.h"
#include "sys/ui.h"

#define TOF_TEST_DISTANCE_MM     280.0f   /* 走る距離 [mm]（スタートから 4 区画目のまん中まで：10 + 3 × 90） */
#define TOF_TEST_ACCEL_MM_S2     2000.0f  /* 加速度 [mm/s²]（未知区間加速の案と同じ。0 → 600mm/s に 90mm） */
#define TOF_TEST_LOG_INTERVAL_MS 1        /* 走行ログの間隔 [ms] */
#define TOF_TEST_SETTLE_MS       300      /* 止まってから、制御を続けて待つ時間 [ms]（ぴたりと止めるため） */

#define HALF_WALL_MM       3.0f   /* 壁の厚さの半分 [mm] */
#define TOF_AHEAD_MM       22.6f  /* ToF の面は、タイヤの軸から何 mm 前か（mechanical/mk4_board/main_board.py：軸 y = 5.0、面 y = -17.6） */

/* 走り出す前の、ToF の面から奥の壁の面までの距離 [mm]。
 * 奥の壁の面は、スタート区画の南の辺から 4 × 90 − 3 = 357mm。タイヤの軸は 45 − 10 = 35mm、ToF はその 22.6mm 前なので、299.4mm */
#define WALL_FROM_START_MM (4.0f * CELL_MM - HALF_WALL_MM - (HALF_CELL_MM - START_OFFSET_MM) - TOF_AHEAD_MM)

#define TOF_TEST_SIGHT_MM  160.0f /* 奥の壁がこれより近いときだけ、まちがいを数える [mm]。未知区間加速で使うのは 2 つ先の境目まで
                                     （2026-12-28 に作者が決めた）。その壁は、区画の入口から 2 × 90 − 3 − 22.6 = 154mm なので、
                                     それより少し長くした。もっと遠いときの値も、表には出す */
#define JUDGE_LIMIT_MM     45.0f  /* 境目を当てられる、ずれの上限 [mm]（境目の間隔 90mm の半分） */

#define ROW_MAX            100    /* 覚える回数（300mm/s でも約 1 秒 ＝ 約 35 回なので、十分に大きい） */
#define LINE_LENGTH_MAX    120    /* 1 行の長さの上限 [文字]。出す前に、送信待ちバッファにこれだけの空きを待つ */

/* 1 回測った結果 */
typedef struct {
  float before_mm;     /* 1 つ前の値が来たとき（測り始め）までに走った距離 [mm] */
  float after_mm;      /* この値が来たとき（測り終わり）までに走った距離 [mm] */
  float speed_mm_s;    /* そのときの速さ [mm/s] */
  tof_result_t tof;    /* ToF の値 */
} tof_row_t;

static tof_row_t s_rows[ROW_MAX];
static int s_row_count = 0;
static float s_speed_mm_s = 0.0f;  /* 走らせた最高速 [mm/s] */
static bool s_failsafe = false;    /* フェイルセーフで止まったか */

/* 測ったとき（測り始めと終わりのまん中）の、本当の距離 [mm] */
static float true_distance_mm(const tof_row_t *row)
{
  float moved_mm = (row->before_mm + row->after_mm) / 2.0f;
  return WALL_FROM_START_MM - moved_mm;
}

/* 当たり・まちがい（先頭のコメント） */
typedef enum { JUDGE_GOOD, JUDGE_FAR, JUDGE_NEAR, JUDGE_UNKNOWN } judge_t;

/* 1 回ぶんの値を、本当の距離とくらべる */
static judge_t judge(const tof_row_t *row)
{
  if (!row->tof.is_valid) {
    return JUDGE_UNKNOWN;
  }
  float error_mm = row->tof.distance_mm - true_distance_mm(row);
  if (error_mm > JUDGE_LIMIT_MM) {
    return JUDGE_FAR;
  }
  if (error_mm < -JUDGE_LIMIT_MM) {
    return JUDGE_NEAR;
  }
  return JUDGE_GOOD;
}

/* 当たり・まちがいの名前（シリアルに出す） */
static const char *judge_name(judge_t result)
{
  if (result == JUDGE_GOOD) {
    return "good";
  }
  if (result == JUDGE_FAR) {
    return "far";
  }
  if (result == JUDGE_NEAR) {
    return "near";
  }
  return "unknown";
}

/* 奥の壁が TOF_TEST_SIGHT_MM より近いときの、当たり・まちがいを数える */
tof_test_summary_t tof_test_get_summary(void)
{
  tof_test_summary_t summary = {0, 0, 0, 0, 0};
  for (int i = 0; i < s_row_count; i++) {
    const tof_row_t *row = &s_rows[i];
    if (true_distance_mm(row) > TOF_TEST_SIGHT_MM) {
      continue;
    }
    summary.total = summary.total + 1;
    judge_t result = judge(row);
    if (result == JUDGE_GOOD) {
      summary.good = summary.good + 1;
    } else if (result == JUDGE_FAR) {
      summary.far = summary.far + 1;
    } else if (result == JUDGE_NEAR) {
      summary.near = summary.near + 1;
    } else {
      summary.unknown = summary.unknown + 1;
    }
  }
  return summary;
}

/* 走り終わるまで、ToF が新しく測り終わるたびに覚える。start_mm は、走り出すときのエンコーダの距離 */
static void record_while_running(float start_mm)
{
  float before_mm = 0.0f;
  while (!trajectory_is_done() && !failsafe_is_stopped()) {
    tof_result_t tof;
    if (!tof_read(&tof)) {
      continue;  /* まだ測り終わっていない */
    }
    float after_mm = odometry_get_distance_mm() - start_mm;
    if (s_row_count < ROW_MAX) {
      s_rows[s_row_count].before_mm = before_mm;
      s_rows[s_row_count].after_mm = after_mm;
      s_rows[s_row_count].speed_mm_s = odometry_get_speed_mm_s();
      s_rows[s_row_count].tof = tof;
      s_row_count = s_row_count + 1;
    }
    before_mm = after_mm;
  }
}

/* モード5 No.number（8 か 9）のテストを走らせる（流れは先頭のコメント） */
void tof_test_run(int number)
{
  tof_test_forget();
  s_speed_mm_s = 300.0f;
  if (number == 9) {
    s_speed_mm_s = 600.0f;
  }

  if (!tof_init()) {
    ui_signal_error();  /* ToF がつながっていない。走らない */
    return;
  }
  imu_remeasure_offset();  /* ジャイロのゼロ点を測り直す（約 0.5 秒） */
  tof_result_t old_tof;
  tof_read(&old_tof);      /* 測り直すあいだにたまった古い値を捨てる（ここから、新しく測り始める） */

  float start_mm = odometry_get_distance_mm();
  log_start(TOF_TEST_LOG_INTERVAL_MS);
  control_set_wall_control(true);  /* 横の壁に沿って走る補正（探索と同じ） */
  control_start();
  trajectory_start_straight(TOF_TEST_DISTANCE_MM, s_speed_mm_s, 0.0f, TOF_TEST_ACCEL_MM_S2);
  record_while_running(start_mm);

  s_failsafe = failsafe_is_stopped();
  if (!s_failsafe) {
    ui_wait_ms(TOF_TEST_SETTLE_MS);  /* 目標の速さ 0 のまま制御を続けて、ぴたりと止める */
  }
  control_stop();
  log_stop();
  control_set_wall_control(false);  /* ほかの動きに残さないように、切っておく */
  tof_stop();

  tof_test_print();  /* ケーブルを挿したまま走らせたときのために、すぐにも出す */
  if (s_failsafe) {
    ui_wait_failsafe_reset();
    failsafe_clear();
  } else {
    ui_signal_ok();
  }
}

/* 最後のテストの結果をシリアルに出す。モード7 No.1（ログ出力）でも呼ぶ。走らせていなければ何も出さない。
 *   #BEGIN TOF speed=最高速 n=行の数 failsafe=止まったか total=数えた回数 good= far= near= unknown=
 *   before_mm,after_mm,speed,status,signal,tof_mm,true_mm,error_mm,judge
 *   #END TOF */
void tof_test_print(void)
{
  if (s_row_count == 0) {
    return;
  }
  int failsafe = 0;
  if (s_failsafe) {
    failsafe = 1;
  }
  tof_test_summary_t summary = tof_test_get_summary();
  uart_wait_free(LINE_LENGTH_MAX);
  printf("\r\n#BEGIN TOF speed=%.0f n=%d failsafe=%d total=%d good=%d far=%d near=%d unknown=%d\r\n", s_speed_mm_s,
         s_row_count, failsafe, summary.total, summary.good, summary.far, summary.near, summary.unknown);
  uart_wait_free(LINE_LENGTH_MAX);
  printf("before_mm,after_mm,speed,status,signal,tof_mm,true_mm,error_mm,judge\r\n");
  for (int i = 0; i < s_row_count; i++) {
    const tof_row_t *row = &s_rows[i];
    float true_mm = true_distance_mm(row);
    int tof_mm = row->tof.distance_mm;
    int signal_kcps = row->tof.signal_kcps;
    uart_wait_free(LINE_LENGTH_MAX);
    printf("%.1f,%.1f,%.0f,%d,%d,%d,%.1f,%.1f,%s\r\n", row->before_mm, row->after_mm, row->speed_mm_s, row->tof.raw_status,
           signal_kcps, tof_mm, true_mm, tof_mm - true_mm, judge_name(judge(row)));
  }
  uart_wait_free(LINE_LENGTH_MAX);
  printf("#END TOF\r\n");
}

/* 前の結果を消す（ほかのモードを走らせたあとのログ出力に、前の結果がまざらないように。sys/mode.c） */
void tof_test_forget(void)
{
  s_row_count = 0;
}
