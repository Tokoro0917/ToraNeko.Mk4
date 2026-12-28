/*
 * test_localize.c
 * 自己位置特定（App/maze/localize.c）と、その試しのモード（App/sys/localize_test.c。モード5 No.10）の PC テスト。
 * 仮の機体を乱数の迷路の中で走らせ、見つけた位置が本当の位置と合うか、壁に向かって進まないかを見る。
 */
#include <stdio.h>

#include "ctrl/run.h"
#include "ctrl/wall_ctrl.h"
#include "drv/timebase.h"
#include "drv/uart.h"
#include "sim_maze.h"
#include "sys/failsafe.h"
#include "sys/localize_test.h"
#include "sys/ui.h"

#define MAZE_COUNT  30   /* 迷路の数（16×16 と 32×32 の両方で） */
#define PLACE_COUNT 5    /* 1 つの迷路で、置く場所を変える回数 */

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

/* ---- 仮の機体 ---- */
static int s_x;
static int s_y;
static direction_t s_dir;
static bool s_stopped;            /* 区画のまん中で止まっているか（false なら、入口の辺を走っている） */
static bool s_failsafe;
static int s_motion_count;        /* 動きを頼まれた回数 */
static int s_failsafe_at;         /* この回数目の動きでフェイルセーフを起こす（-1 なら起こさない） */
static int s_error_count;         /* 壁に向かって進んだ・おかしな順番で頼まれた回数 */
static int s_align_count;         /* 横壁合わせの回数 */
static bool s_left_too_close;     /* 左の壁があるとき、いつも「近すぎる」と答えるか */
static int s_misread_percent;     /* 入口で見た壁を、あるなし逆に答える割合 [%] */
static bool s_always_wall;        /* 入口では、いつも横の壁が「ある」と答えるか */
static unsigned int s_misread_seed;

/* 画面（LED）の記録 */
static int s_ok_count;
static int s_error_signal_count;
static int s_reset_wait_count;
static int s_shown_values[10];
static int s_shown_count;

/* 動きを始めてよいか。must_be_stopped は、止まっているはずの動きなら true */
static bool begin_motion(bool must_be_stopped)
{
  if (s_failsafe) {
    s_error_count = s_error_count + 1;  /* 止まったあとに、動きを頼まれた */
    return false;
  }
  if (s_stopped != must_be_stopped) {
    s_error_count = s_error_count + 1;
  }
  s_motion_count = s_motion_count + 1;
  if (s_motion_count == s_failsafe_at) {
    s_failsafe = true;
    return false;
  }
  return true;
}

/* 1 区画前へ進む */
static void go_forward(void)
{
  if (sim_wall[s_x][s_y][s_dir]) {
    s_error_count = s_error_count + 1;  /* ぶつかった */
    return;
  }
  s_x = maze_next_x(s_x, s_dir);
  s_y = maze_next_y(s_y, s_dir);
  s_stopped = false;
}

void run_search_start(void)
{
  if (begin_motion(true)) {
    go_forward();
  }
}

void run_search_stop_at_center(void)
{
  if (begin_motion(false)) {
    s_stopped = true;
  }
}

void run_search_pivot_at_center(run_turn_t turn)
{
  if (!begin_motion(true)) {
    return;
  }
  if (turn == RUN_TURN_LEFT) {
    s_dir = maze_turn_left(s_dir);
  } else if (turn == RUN_TURN_RIGHT) {
    s_dir = maze_turn_right(s_dir);
  } else if (turn == RUN_TURN_BACK) {
    s_dir = maze_turn_back(s_dir);
  }
}

void run_search_go_from_center(run_turn_t turn)
{
  if (!begin_motion(true)) {
    return;
  }
  if (turn != RUN_TURN_NONE) {
    s_error_count = s_error_count + 1;  /* 前の壁を見直してから進むので、ここでは回らないはず */
  }
  go_forward();
}

void run_search_align_to_side(bool is_left)
{
  direction_t side = maze_turn_right(s_dir);
  if (is_left) {
    side = maze_turn_left(s_dir);
  }
  if (begin_motion(true) && !sim_wall[s_x][s_y][side]) {
    s_error_count = s_error_count + 1;  /* 壁のない側で合わせようとした */
  }
  s_align_count = s_align_count + 1;
}

/* 入口で見た壁。決めた割合で読みまちがえる */
static bool read_wall(direction_t dir)
{
  bool wall = sim_wall[s_x][s_y][dir];
  if (sim_random_percent(&s_misread_seed) < s_misread_percent) {
    return !wall;
  }
  return wall;
}

bool wall_ctrl_has_wall_front(void)
{
  return read_wall(s_dir);
}

bool wall_ctrl_has_wall_left(void)
{
  if (s_always_wall) {
    return true;
  }
  return read_wall(maze_turn_left(s_dir));
}

bool wall_ctrl_has_wall_right(void)
{
  if (s_always_wall) {
    return true;
  }
  return read_wall(maze_turn_right(s_dir));
}

/* まん中では、前の壁をはっきり見られる */
bool wall_ctrl_has_wall_front_at_center(void)
{
  if (!s_stopped) {
    s_error_count = s_error_count + 1;
  }
  return sim_wall[s_x][s_y][s_dir];
}

bool wall_ctrl_is_left_too_close(void)
{
  return s_left_too_close && sim_wall[s_x][s_y][maze_turn_left(s_dir)];
}

bool wall_ctrl_is_right_too_close(void)
{
  return false;
}

bool failsafe_is_stopped(void)
{
  return s_failsafe;
}

void failsafe_clear(void)
{
  s_failsafe = false;
}

uint32_t timebase_get_us(void)
{
  return 0;
}

void ui_signal_ok(void)
{
  s_ok_count = s_ok_count + 1;
}

void ui_signal_error(void)
{
  s_error_signal_count = s_error_signal_count + 1;
}

void ui_wait_failsafe_reset(void)
{
  s_reset_wait_count = s_reset_wait_count + 1;
}

void ui_show_value(int value)
{
  if (s_shown_count < 10) {
    s_shown_values[s_shown_count] = value;
    s_shown_count = s_shown_count + 1;
  }
}

/* 値が出たら、すぐにスイッチが押される */
bool ui_switch_pushed(void)
{
  return true;
}

void ui_blink_all(int times) { (void)times; }
void ui_wait_ms(uint32_t wait_ms) { (void)wait_ms; }
void uart_wait_free(uint32_t count) { (void)count; }

/* ---- テスト ---- */

/* 本当の迷路を、全部そのまま地図に写す */
static void copy_maze_to_map(void)
{
  maze_map_init();
  for (int x = 0; x < sim_size; x++) {
    for (int y = 0; y < sim_size; y++) {
      for (int i = 0; i < 4; i++) {
        direction_t dir = (direction_t)i;
        if (sim_wall[x][y][dir]) {
          maze_map_set_wall(x, y, dir, WALL_EXIST);
        } else {
          maze_map_set_wall(x, y, dir, WALL_NONE);
        }
      }
      maze_map_set_visited(x, y, true);
    }
  }
}

/* 後ろに壁があって前に壁がない所を、乱数で選んで置く */
static void place_mouse(unsigned int *seed)
{
  do {
    s_x = sim_random_percent(seed) * sim_size / 100;
    s_y = sim_random_percent(seed) * sim_size / 100;
    s_dir = (direction_t)(sim_random_percent(seed) * 4 / 100);
  } while (sim_wall[s_x][s_y][s_dir] || !sim_wall[s_x][s_y][maze_turn_back(s_dir)]);
}

/* 仮の機体の状態を、はじめに戻す（置いた場所は変えない） */
static void reset_robot(void)
{
  s_stopped = true;
  s_failsafe = false;
  s_motion_count = 0;
  s_failsafe_at = -1;
  s_align_count = 0;
  s_left_too_close = false;
  s_misread_percent = 0;
  s_always_wall = false;
  s_ok_count = 0;
  s_error_signal_count = 0;
  s_reset_wait_count = 0;
  s_shown_count = 0;
}

/* 見つけた位置が、本当の位置と合っているか。LED に出した x・y・向きも見る */
static bool found_correct_pose(void)
{
  localize_pose_t pose;
  if (localize_test_get_result(&pose) != LOCALIZE_RESULT_FOUND) {
    return false;
  }
  if (pose.x != s_x || pose.y != s_y || pose.dir != s_dir) {
    return false;
  }
  return s_ok_count == 1 && s_shown_count == 3 && s_shown_values[0] == s_x && s_shown_values[1] == s_y &&
         s_shown_values[2] == (int)s_dir;
}

/* 迷路 MAZE_COUNT 個 × PLACE_COUNT か所で走らせ、正しく見つけた回数を返す */
static int count_correct(int size, int misread_percent, bool left_too_close)
{
  int correct_count = 0;
  for (int m = 0; m < MAZE_COUNT; m++) {
    unsigned int seed = 500u + (unsigned int)m * 7919u;
    sim_make_maze(size, seed, 30);
    copy_maze_to_map();
    s_misread_seed = seed + 1;
    for (int i = 0; i < PLACE_COUNT; i++) {
      reset_robot();
      place_mouse(&seed);
      s_misread_percent = misread_percent;
      s_left_too_close = left_too_close;
      localize_test_run();
      if (found_correct_pose()) {
        correct_count = correct_count + 1;
      }
    }
  }
  return correct_count;
}

/* 地図が、本当の迷路のままか */
static bool map_is_same(void)
{
  for (int x = 0; x < sim_size; x++) {
    for (int y = 0; y < sim_size; y++) {
      for (int i = 0; i < 4; i++) {
        bool wall = (maze_map_get_wall(x, y, (direction_t)i) == WALL_EXIST);
        if (wall != sim_wall[x][y][i]) {
          return false;
        }
      }
    }
  }
  return true;
}

/* 正しく見えるとき・読みまちがえるときに、位置を見つけられるか */
static void test_find_pose(void)
{
  int total = MAZE_COUNT * PLACE_COUNT;
  s_error_count = 0;
  int correct_16 = count_correct(16, 0, false);
  int correct_32 = count_correct(32, 0, false);
  fprintf(stderr, "読みまちがいなし：16×16 %d/%d、32×32 %d/%d\n", correct_16, total, correct_32, total);
  check(correct_16 == total && correct_32 == total, "読みまちがいがなければ、いつも正しい位置を見つけて、LED に x・y・向きを出す");
  check(map_is_same(), "地図は書きかえない");

  int correct_misread = count_correct(32, 3, false);
  fprintf(stderr, "読みまちがい 3%%：32×32 %d/%d\n", correct_misread, total);
  check(correct_misread * 100 >= total * 95, "壁を 3% 読みまちがえても、95% 以上は正しい位置を見つける");

  int correct_too_close = count_correct(16, 0, true);
  check(correct_too_close == total && s_align_count > 0, "横の壁が近すぎるときは、横壁合わせをして、位置も正しく見つける");
  check(s_error_count == 0, "どの走行でも、壁に向かって進まない・頼む順番もおかしくない");
}

/* いつも横の壁が「ある」と見えて、行き止まりだらけに見えても、ぶつからずに終わるか */
static void test_always_wall(void)
{
  sim_make_maze(16, 77u, 30);
  copy_maze_to_map();
  unsigned int seed = 3u;
  s_error_count = 0;
  bool finished = true;
  for (int i = 0; i < 20; i++) {
    reset_robot();
    place_mouse(&seed);
    s_always_wall = true;
    localize_test_run();
    if (s_ok_count + s_error_signal_count != 1) {
      finished = false;
    }
  }
  check(finished && s_error_count == 0, "いつも横の壁があると見えても、ぶつからずに終わる");
}

/* 走れないとき・フェイルセーフのとき */
static void test_cannot_run(void)
{
  localize_pose_t pose;
  sim_make_maze(16, 77u, 30);
  unsigned int seed = 3u;

  maze_map_init();
  reset_robot();
  place_mouse(&seed);
  localize_test_run();
  check(s_motion_count == 0 && s_error_signal_count == 1 && localize_test_get_result(&pose) == LOCALIZE_RESULT_CANNOT_RUN,
        "地図がなければ、走らずに「できなかった」を出す");

  copy_maze_to_map();
  reset_robot();
  s_x = 0;
  s_y = 0;
  s_dir = DIR_EAST;  /* スタート区画の東は、いつも壁 */
  localize_test_run();
  check(s_motion_count == 0 && s_error_signal_count == 1, "前に壁があれば、走らずに「できなかった」を出す");

  /* 動きの 1〜12 回目のそれぞれで、フェイルセーフを起こす */
  bool all_ok = true;
  s_error_count = 0;
  for (int i = 1; i <= 12; i++) {
    reset_robot();
    seed = 3u;
    place_mouse(&seed);
    s_failsafe_at = i;
    localize_test_run();
    localize_result_t result = localize_test_get_result(&pose);
    if (s_motion_count == i && (result != LOCALIZE_RESULT_FAILSAFE || s_reset_wait_count != 1 || s_failsafe)) {
      all_ok = false;
    }
    if (s_motion_count < i && result != LOCALIZE_RESULT_FOUND) {
      all_ok = false;  /* その回数の前に、位置が見つかって終わったはず */
    }
  }
  check(all_ok && s_error_count == 0, "動きのどこでフェイルセーフになっても、そのあとは動かさず、解除を待って終わる");

  localize_test_forget();
  check(localize_test_get_result(&pose) == LOCALIZE_RESULT_NONE, "消したら、前の結果は残らない");
}

int main(void)
{
  test_find_pose();
  test_always_wall();
  test_cannot_run();
  if (s_fail_count > 0) {
    printf("失敗 %d 個\n", s_fail_count);
    return 1;
  }
  printf("すべて成功\n");
  return 0;
}
