/*
 * localize_test.c
 * 自己位置特定の試し（モード5 No.10。2026-12-28。作者の依頼）。
 * 手で好きな区画に置いた機体が、まわりの壁を見ながら走り、地図のどこにいるかを自分で見つける。
 * ぶつかったあとに自分で走り直す「自動復帰」の、位置を見つけるところだけを先に試す（docs/next-machine.md の 8）。
 *
 * ■ 置き方
 * 後ろに壁があって、前に壁がない区画に、お尻を後ろの壁に付けて置く（スタートに置くときと同じ）。どの向きでもよい。
 * 地図は、先に探索しておくか、迷路呼び出し（モード7 No.15）で RAM に戻しておく。地図は読むだけで、書きかえない。
 *
 * ■ 流れ
 *   1. 走り出して、となりの区画の入口の辺まで進む（探索のスタートと同じ動き）
 *   2. 入口で横の壁を見て、区画のまん中で止まる。前の壁は、入口とまん中のどちらかで見えたら「あり」とする
 *   3. 見た壁を地図とくらべる（maze/localize.c）。位置が決まったら 6 へ
 *   4. 次に進む向きを決めて、その場で向きを変えて止まる。前に壁が見えたら（横の壁の見落とし）、壁を直して 4 をやり直す
 *   5. 1 区画進む。2 へ戻る
 *   6. 止まったまま、見つけた位置を LED に出す：7 個全部が点いたあと、x → （スイッチ・2 回点滅）→ y → （スイッチ・3 回点滅）
 *      → 向き → スイッチで終わり。向きは 0 が北、1 が東、2 が南、3 が西
 *
 * 計算は、候補が 4096 個あって時間がかかるので、必ず止まってからする。試算（test/sim_localize.c）は止まらずに走る時間
 * なので、このモードはそれより遅い。計算にかかった時間も測って出すので、走りながら計算できるかは、その値を見て決める。
 *
 * 結果はモード7 No.1 で出る（#BEGIN LOCALIZE … #END LOCALIZE）。次に走らせるか、電源を切ると消える。
 */
#include "sys/localize_test.h"

#include <stdint.h>
#include <stdio.h>

#include "ctrl/run.h"
#include "ctrl/wall_ctrl.h"
#include "drv/timebase.h"
#include "drv/uart.h"
#include "maze/maze_map.h"
#include "maze/search.h"
#include "sys/failsafe.h"
#include "sys/ui.h"

#define LOCALIZE_MARGIN_WALLS 2    /* 位置を決めるのに要る、2 番目の候補との差 [壁の枚数]。試算で、1 枚だと 4〜9% まちがえ、
                                      2 枚だと 1% 以下だった。大きくすると、まちがいは減るが、長く走る */
#define CELL_LIMIT            100  /* これだけ走っても決まらなければ、あきらめる [区画] */
#define LINE_LENGTH_MAX       120  /* 1 行の長さの上限 [文字]。出す前に、送信待ちバッファにこれだけの空きを待つ */

/* 1 区画ごとの記録 */
typedef struct {
  bool wall_front;
  bool wall_left;
  bool wall_right;
  action_t action;       /* そのあと、どちらを向いて進んだか（位置が決まった区画では ACTION_STOP） */
  int candidate_count;   /* 壁をくらべたあとの、残っている候補の数 */
  uint32_t calc_us;      /* 計算にかかった時間 [µs] */
} localize_row_t;

static localize_row_t s_rows[CELL_LIMIT];
static int s_row_count = 0;
static localize_result_t s_result = LOCALIZE_RESULT_NONE;
static localize_pose_t s_pose;  /* 見つけた位置（s_result が LOCALIZE_RESULT_FOUND のときだけ） */

/* 前に走らせた結果を消す */
void localize_test_forget(void)
{
  s_row_count = 0;
  s_result = LOCALIZE_RESULT_NONE;
}

/* 最後の結果。位置が決まっていれば、pose に入れる */
localize_result_t localize_test_get_result(localize_pose_t *pose)
{
  if (s_result == LOCALIZE_RESULT_FOUND) {
    *pose = s_pose;
  }
  return s_result;
}

/* 走り出せるか。地図があるか（探索で必ず通る、スタートの北隣の区画を見たことがあるか）と、前に壁がないかを調べる */
static bool can_run(void)
{
  if (!maze_map_is_visited(0, 1)) {
    return false;
  }
  if (wall_ctrl_has_wall_front_at_center()) {
    return false;
  }
  return true;
}

/* 区画の入口の辺に着いたところから呼ぶ。壁を見て、まん中で止まり、見た壁を row に入れる。
 * 横の壁が近すぎたら、探索と同じく、その壁で位置を直す（横壁合わせ） */
static void see_walls_and_stop(localize_row_t *row)
{
  row->wall_front = wall_ctrl_has_wall_front();
  row->wall_left = wall_ctrl_has_wall_left();
  row->wall_right = wall_ctrl_has_wall_right();
  bool left_too_close = wall_ctrl_is_left_too_close();
  bool right_too_close = wall_ctrl_is_right_too_close();

  run_search_stop_at_center();
  if (failsafe_is_stopped()) {
    return;
  }
  if (wall_ctrl_has_wall_front_at_center()) {
    row->wall_front = true;
  }
  if (left_too_close || right_too_close) {
    run_search_align_to_side(left_too_close);
  }
}

/* 動き action に合わせて、その場で向きを変えて止まる */
static void turn_at_center(action_t action)
{
  if (action == ACTION_TURN_LEFT) {
    run_search_pivot_at_center(RUN_TURN_LEFT);
  } else if (action == ACTION_TURN_RIGHT) {
    run_search_pivot_at_center(RUN_TURN_RIGHT);
  } else if (action == ACTION_UTURN) {
    run_search_pivot_at_center(RUN_TURN_BACK);
  }
}

/* 次に進む向きを決めて、そちらを向く。向いてみて前に壁があれば、壁を直して決め直す。
 * 行ける向きが見つかったら true。見つからない・フェイルセーフで止まったなら false */
static bool turn_to_next_cell(localize_row_t *row)
{
  /* 区画の向きは 4 つなので、向き直すのは多くても 4 回で終わるはず。やり直し（localize_restart()）の分も入れて 8 回まで */
  for (int i = 0; i < 8; i++) {
    uint32_t start_us = timebase_get_us();
    action_t action = localize_decide_turn();
    row->calc_us = row->calc_us + (timebase_get_us() - start_us);
    if (action == ACTION_STOP) {
      localize_restart();  /* 行ける所がなくなった（壁を「ある」と読みまちがえた）。今の区画からやり直す */
      continue;
    }

    turn_at_center(action);
    if (failsafe_is_stopped()) {
      return false;
    }
    localize_turn(action);
    row->action = action;
    if (!wall_ctrl_has_wall_front_at_center()) {
      return true;
    }
    localize_fix_front_wall();
  }
  return false;
}

/* 位置が決まるまで走る。終わったときは、区画のまん中で止まっている（フェイルセーフのときは、その場） */
static localize_result_t run_until_found(void)
{
  localize_reset(LOCALIZE_MARGIN_WALLS);
  localize_set_wall(LOCALIZE_BACK, true);    /* お尻を後ろの壁に付けて置いてある */
  localize_set_wall(LOCALIZE_FRONT, false);  /* 前に壁がないのは、can_run() で確かめてある */
  run_search_start();

  while (s_row_count < CELL_LIMIT) {
    if (failsafe_is_stopped()) {
      return LOCALIZE_RESULT_FAILSAFE;
    }
    localize_row_t *row = &s_rows[s_row_count];
    s_row_count = s_row_count + 1;
    row->action = ACTION_STOP;
    row->candidate_count = 0;
    row->calc_us = 0;
    see_walls_and_stop(row);
    if (failsafe_is_stopped()) {
      return LOCALIZE_RESULT_FAILSAFE;
    }

    /* ここから計算（止まっている） */
    uint32_t start_us = timebase_get_us();
    localize_go_forward();
    localize_set_wall(LOCALIZE_FRONT, row->wall_front);
    localize_set_wall(LOCALIZE_LEFT, row->wall_left);
    localize_set_wall(LOCALIZE_RIGHT, row->wall_right);
    row->candidate_count = localize_count_candidates();
    bool found = localize_get_pose(&s_pose);
    row->calc_us = timebase_get_us() - start_us;
    if (found) {
      return LOCALIZE_RESULT_FOUND;
    }

    if (!turn_to_next_cell(row)) {
      if (failsafe_is_stopped()) {
        return LOCALIZE_RESULT_FAILSAFE;
      }
      return LOCALIZE_RESULT_NOT_FOUND;
    }
    run_search_go_from_center(RUN_TURN_NONE);
  }

  /* 決めた区画の数だけ走った。次の区画の入口の辺を走っているので、止まる */
  run_search_stop_at_center();
  if (failsafe_is_stopped()) {
    return LOCALIZE_RESULT_FAILSAFE;
  }
  return LOCALIZE_RESULT_NOT_FOUND;
}

/* スイッチが押されるまで、値 value を LED に出す */
static void show_value_until_switch(int value)
{
  ui_show_value(value);
  while (!ui_switch_pushed()) {
    ui_wait_ms(UI_POLL_MS);
  }
}

/* 見つけた位置を LED に出す（先頭のコメントの 6） */
static void show_pose(void)
{
  show_value_until_switch(s_pose.x);
  ui_blink_all(2);
  show_value_until_switch(s_pose.y);
  ui_blink_all(3);
  show_value_until_switch(s_pose.dir);
}

/* 自己位置特定の試し。機体を置いて、手をかざして離したあとに呼ぶ */
void localize_test_run(void)
{
  localize_test_forget();
  if (!can_run()) {
    s_result = LOCALIZE_RESULT_CANNOT_RUN;
    ui_signal_error();
    return;
  }

  s_result = run_until_found();
  localize_test_print();  /* ケーブルを挿したまま走らせたときのために、すぐにも出す */
  if (s_result == LOCALIZE_RESULT_FAILSAFE) {
    ui_wait_failsafe_reset();
    failsafe_clear();
  } else if (s_result == LOCALIZE_RESULT_FOUND) {
    ui_signal_ok();
    show_pose();
  } else {
    ui_signal_error();
  }
}

/* 結果の名前（シリアルに出す） */
static const char *result_name(void)
{
  if (s_result == LOCALIZE_RESULT_FOUND) {
    return "found";
  }
  if (s_result == LOCALIZE_RESULT_FAILSAFE) {
    return "failsafe";
  }
  return "not_found";
}

/* 向きを変えた動きの名前（シリアルに出す） */
static const char *action_name(action_t action)
{
  if (action == ACTION_FORWARD) {
    return "forward";
  }
  if (action == ACTION_TURN_LEFT) {
    return "left";
  }
  if (action == ACTION_TURN_RIGHT) {
    return "right";
  }
  if (action == ACTION_UTURN) {
    return "back";
  }
  return "stop";
}

/* 計算にかかった、いちばん長い時間 [µs] */
static uint32_t get_longest_calc_us(void)
{
  uint32_t longest_us = 0;
  for (int i = 0; i < s_row_count; i++) {
    if (s_rows[i].calc_us > longest_us) {
      longest_us = s_rows[i].calc_us;
    }
  }
  return longest_us;
}

/* 最後の結果をシリアルに出す（モード7 No.1）。走らせていなければ何も出さない */
void localize_test_print(void)
{
  if (s_row_count == 0) {
    return;
  }
  /* 決まらなかったときは、位置を -1 にする */
  int x = -1;
  int y = -1;
  int dir = -1;
  if (s_result == LOCALIZE_RESULT_FOUND) {
    x = s_pose.x;
    y = s_pose.y;
    dir = s_pose.dir;
  }
  float longest_calc_ms = get_longest_calc_us() / 1000.0f;
  uart_wait_free(LINE_LENGTH_MAX);
  printf("\r\n#BEGIN LOCALIZE result=%s x=%d y=%d dir=%d cells=%d margin=%d calc_max_ms=%.1f\r\n", result_name(), x, y, dir,
         s_row_count, LOCALIZE_MARGIN_WALLS, longest_calc_ms);
  uart_wait_free(LINE_LENGTH_MAX);
  printf("cell,wall_front,wall_left,wall_right,candidates,action,calc_ms\r\n");
  for (int i = 0; i < s_row_count; i++) {
    const localize_row_t *row = &s_rows[i];
    float calc_ms = row->calc_us / 1000.0f;
    uart_wait_free(LINE_LENGTH_MAX);
    printf("%d,%d,%d,%d,%d,%s,%.1f\r\n", i + 1, row->wall_front, row->wall_left, row->wall_right, row->candidate_count,
           action_name(row->action), calc_ms);
  }
  uart_wait_free(LINE_LENGTH_MAX);
  printf("#END LOCALIZE\r\n");
}
