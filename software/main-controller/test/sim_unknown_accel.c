/*
 * sim_unknown_accel.c
 * 未知区間加速（まだ通っていないまっすぐも速く走る）で、探索がどれだけ速くなるかの試算（PC だけで動く。テストではない）
 *
 *   make sim_unknown_accel && ./sim_unknown_accel 10     … 10 は迷路の数（10 個で約 1 分、100 個で約 9 分）
 *
 * ■ 本物を使うところ：道の決め方（maze/maze_map.c・search.c・path.c・dijkstra.c をそのままリンク）
 * ■ まねるところ    ：探索の流れ（sys/explore.c を短く書き直したもの）と、動きにかかる時間（下の「時間」）
 *
 * ■ 未知区間加速の決まり（この試算での案）
 * 区画の入口の辺に着くたびに、壁を見て、「壁がないとわかっている境目が、まっすぐ何区画続くか」を数える。
 * その最後の区画の入口の辺で、探索の速さ（300mm/s）に戻れる範囲で、速く走る。
 * 次の辺で先の境目がまた見えたら、範囲が伸びるので、減速せずに走り続けられる。
 * 途中で道が変わって曲がりたくなっても、300mm/s に落ちるまではまっすぐ進み、そこで考え直す（「曲がり損ね」と数える）。
 *
 * ■ 先が見える境目の数（見える数）
 *   1：前の壁センサだけ（今入った区画の前の壁）。2・3：ToF で、その先の境目も見る
 *
 * ■ 前の壁の読み直しを残す
 * 今の探索は、入口から 5〜15mm 進むあいだに前の壁を読み直す（config/run_params.h の FRONT_RECHECK_*）。これを今と同じ
 * 300mm/s でするために、300mm/s で入った区画では、読み直しが終わる 15mm までは速くしない。
 * （すでに速く走っている区画では、読み直しも速いままする）
 *
 * ToF の値は、測る時間のぶん遅れる。辺を通ってから TOF_DELAY_MM 進むまでは、新しく見えた境目を使わない。
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "config/run_params.h"
#include "maze/maze_map.h"
#include "maze/search.h"

/* ---- 時間（config/run_params.h の値から。＊ は見積もり） ---- */
#define SLALOM_TIME_S     0.256f  /* スラローム 90°：回る 90/600 + 600/8000 = 0.225 秒 と、前後の直進 9.3mm */
#define STOP_TIME_S       0.400f  /* まん中で止まる 0.3 秒 ＋ 落ち着くまで 0.1 秒 */
#define GO_TIME_S         0.300f  /* まん中から発進して、次の辺まで */
#define PIVOT_90_TIME_S   0.225f  /* その場で 90°：90/720 + 720/7200 */
#define FRONT_ALIGN_TIME_S 0.300f /* 前壁合わせ 1 回 ＊ */
#define PLAN_TIME_S       0.100f  /* 未知壁探索の計算 ＊ */

#define TOF_DELAY_MM  36.0f       /* ToF の遅れ：600mm/s で 60ms ぶん（測る 30ms ＋ 読むまで最大 30ms）＊ */
#define MOVE_LIMIT    20000

/* 探索の種類 */
typedef enum { TYPE_ROUND_TRIP, TYPE_UNKNOWN_WALLS, TYPE_FULL } sim_type_t;

/* 走り方の設定 */
typedef struct {
  const char *name;
  bool use_known;         /* 今の既知区間加速（通った区画だけ） */
  int sight;              /* 未知区間加速で見える境目の数（0 なら未知区間加速をしない） */
  int tof_miss_percent;   /* ToF が「測れなかった」と答える割合 [%] */
  float max_speed_mm_s;
  float accel_mm_s2;
  float recheck_mm;       /* 300mm/s で入った区画では、これだけ進んでから速くする [mm]（前の壁の読み直しを、今と同じ速さでするため） */
} sim_config_t;

static bool s_true_wall[MAZE_SIZE][MAZE_SIZE][4];
static int s_size;                      /* 迷路の大きさ（16 か 32） */
static int s_goal_x, s_goal_y;          /* ゴール（2×2）の左下 */

static sim_config_t s_config;
static int s_x, s_y;
static direction_t s_dir;
static bool s_stopped;
static float s_speed_mm_s;              /* 今の辺での速さ */
static float s_time_s;
static int s_missed_turn_count;         /* 曲がり損ねた回数 */
static int s_error_count;               /* 壁を突き抜けた回数（0 のはず） */
static int s_new_straight_count;        /* 初めて通る区画の直進の数 */
static int s_straight_count;            /* 直進の数 */
static int s_turn_count;                /* スラロームの数 */
static int s_uturn_count;               /* U ターンの数 */

/* ---- 乱数（毎回同じ並び） ---- */
static unsigned int s_seed;
static unsigned int s_miss_seed;        /* ToF の測れなさ用（迷路の乱数と分ける） */

/* 0〜99 の数。% は範囲を決めるために使う */
static int random_percent(unsigned int *seed)
{
  *seed = *seed * 1103515245u + 12345u;
  return (int)((*seed / 65536u) % 100u);
}

/* ---- 迷路を作る ---- */
static void set_true_wall(int x, int y, direction_t dir, bool exist)
{
  s_true_wall[x][y][dir] = exist;
  int next_x = maze_next_x(x, dir);
  int next_y = maze_next_y(y, dir);
  if (maze_is_inside(next_x, next_y)) {
    s_true_wall[next_x][next_y][maze_turn_back(dir)] = exist;
  }
}

static bool in_size(int x, int y)
{
  return x >= 0 && y >= 0 && x < s_size && y < s_size;
}

/* 穴掘り法で作り、壁の 10% を壊す。straight_percent の割合で、前と同じ向きに掘り進む（大きいほどまっすぐが長い） */
static void make_maze(int size, unsigned int seed, int straight_percent)
{
  static bool dug[MAZE_SIZE][MAZE_SIZE];
  static int stack_x[MAZE_SIZE * MAZE_SIZE];
  static int stack_y[MAZE_SIZE * MAZE_SIZE];
  static direction_t stack_dir[MAZE_SIZE * MAZE_SIZE];
  s_size = size;
  s_seed = seed;
  s_miss_seed = seed + 7;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      dug[x][y] = false;
      for (int i = 0; i < 4; i++) {
        s_true_wall[x][y][i] = true;
      }
    }
  }
  int count = 1;
  stack_x[0] = 0;
  stack_y[0] = 0;
  stack_dir[0] = DIR_NORTH;
  dug[0][0] = true;
  while (count > 0) {
    int x = stack_x[count - 1];
    int y = stack_y[count - 1];
    direction_t last = stack_dir[count - 1];
    direction_t can[4];
    int can_count = 0;
    bool can_straight = false;
    for (int i = 0; i < 4; i++) {
      int next_x = maze_next_x(x, (direction_t)i);
      int next_y = maze_next_y(y, (direction_t)i);
      if (in_size(next_x, next_y) && !dug[next_x][next_y]) {
        can[can_count] = (direction_t)i;
        can_count = can_count + 1;
        if ((direction_t)i == last) {
          can_straight = true;
        }
      }
    }
    if (can_count == 0) {
      count = count - 1;
      continue;
    }
    direction_t dir = can[random_percent(&s_seed) * can_count / 100];
    if (can_straight && random_percent(&s_seed) < straight_percent) {
      dir = last;
    }
    set_true_wall(x, y, dir, false);
    stack_x[count] = maze_next_x(x, dir);
    stack_y[count] = maze_next_y(y, dir);
    stack_dir[count] = dir;
    dug[stack_x[count]][stack_y[count]] = true;
    count = count + 1;
  }
  for (int x = 0; x < size; x++) {
    for (int y = 0; y < size; y++) {
      if (y + 1 < size && random_percent(&s_seed) < 10) {
        set_true_wall(x, y, DIR_NORTH, false);
      }
      if (x + 1 < size && random_percent(&s_seed) < 10) {
        set_true_wall(x, y, DIR_EAST, false);
      }
    }
  }
  s_goal_x = size / 2 - 1;
  s_goal_y = size / 2 - 1;
  set_true_wall(s_goal_x, s_goal_y, DIR_NORTH, false);
  set_true_wall(s_goal_x, s_goal_y, DIR_EAST, false);
  set_true_wall(s_goal_x + 1, s_goal_y + 1, DIR_SOUTH, false);
  set_true_wall(s_goal_x + 1, s_goal_y + 1, DIR_WEST, false);
  set_true_wall(0, 0, DIR_EAST, true);
  set_true_wall(0, 0, DIR_NORTH, false);
}

/* test/mazes/ の 32×32 のファイルを読む（形は test_maze.c の load_maze_file() と同じ）。ゴールは G の左下 2×2 とする */
static bool load_maze(const char *path)
{
  static char lines[2 * MAZE_SIZE + 1][4 * MAZE_SIZE + 8];
  FILE *file = fopen(path, "r");
  if (file == NULL) {
    return false;
  }
  for (int row = 0; row < 2 * MAZE_SIZE + 1; row++) {
    if (fgets(lines[row], sizeof(lines[row]), file) == NULL) {
      fclose(file);
      return false;
    }
  }
  fclose(file);
  s_size = MAZE_SIZE;
  s_miss_seed = 7;
  s_goal_x = MAZE_SIZE;
  s_goal_y = MAZE_SIZE;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      int row = 2 * (MAZE_SIZE - 1 - y) + 1;
      int col = 4 * x + 2;
      s_true_wall[x][y][DIR_NORTH] = (lines[row - 1][col] == '-');
      s_true_wall[x][y][DIR_SOUTH] = (lines[row + 1][col] == '-');
      s_true_wall[x][y][DIR_WEST] = (lines[row][col - 2] == '|');
      s_true_wall[x][y][DIR_EAST] = (lines[row][col + 2] == '|');
      if (lines[row][col] == 'G' && x < s_goal_x) {
        s_goal_x = x;
      }
      if (lines[row][col] == 'G' && y < s_goal_y) {
        s_goal_y = y;
      }
    }
  }
  return true;
}

/* ---- 壁を見る ---- */

/* 壁センサ：今入った区画の前・左・右 */
static void see_walls(void)
{
  maze_map_record_walls(s_x, s_y, s_dir, s_true_wall[s_x][s_y][s_dir], s_true_wall[s_x][s_y][maze_turn_left(s_dir)],
                        s_true_wall[s_x][s_y][maze_turn_right(s_dir)]);
}

/* ToF：前の境目を、見える数だけ地図に入れる。測れなかったときは、何も入れない（わからないまま＝速く走らない） */
static void see_far_walls(void)
{
  if (s_config.sight < 2 || random_percent(&s_miss_seed) < s_config.tof_miss_percent) {
    return;
  }
  int x = s_x;
  int y = s_y;
  for (int i = 0; i < s_config.sight; i++) {
    if (s_true_wall[x][y][s_dir]) {
      maze_map_set_wall(x, y, s_dir, WALL_EXIST);
      return;
    }
    maze_map_set_wall(x, y, s_dir, WALL_NONE);
    x = maze_next_x(x, s_dir);
    y = maze_next_y(y, s_dir);
  }
}

/* ---- まっすぐ何区画行けるか ---- */

/* 未知区間加速：「壁がないとわかっている境目」を通ってまっすぐ進むのが、何区画続くか。
 * through_target が true なら、目的地の区画でも数えるのをやめない（全面探索。見ていない区画は全部目的地なので） */
static int count_open_straight(bool through_target)
{
  int x = s_x;
  int y = s_y;
  int count = 0;
  while (count < MAZE_SIZE) {
    if (maze_map_get_wall(x, y, s_dir) != WALL_NONE) {
      break;
    }
    if (!through_target && search_is_in_target(x, y)) {
      break;
    }
    if (search_decide_action(x, y, s_dir) != ACTION_FORWARD) {
      break;
    }
    count = count + 1;
    x = maze_next_x(x, s_dir);
    y = maze_next_y(y, s_dir);
  }
  return count;
}

/* 今の既知区間加速（sys/explore.c の count_known_straight() と同じ） */
static int count_known_straight(void)
{
  int x = s_x;
  int y = s_y;
  int count = 0;
  while (count < MAZE_SIZE && maze_map_is_visited(x, y) && !search_is_in_target(x, y)
         && search_decide_action(x, y, s_dir) == ACTION_FORWARD) {
    count = count + 1;
    x = maze_next_x(x, s_dir);
    y = maze_next_y(y, s_dir);
  }
  return count;
}

/* ---- 動き ---- */

/* 1 区画進む。old_cells は辺に着いたときに（ToF の新しい値の前に）わかっていた区画の数、new_cells は ToF の値も入れた数。
 * 0.5mm ごとに、「残りの範囲の終わりで 300mm/s に戻れる」中でいちばん速い速さにする */
static void drive_one_cell(int old_cells, int new_cells)
{
  const float step_mm = 0.5f;
  bool entered_slow = s_speed_mm_s < SEARCH_SPEED_MM_S + 1.0f;
  for (float done_mm = 0.0f; done_mm < CELL_MM; done_mm += step_mm) {
    int cells = new_cells;
    if (done_mm < TOF_DELAY_MM && old_cells < new_cells) {
      cells = old_cells;
    }
    float left_mm = cells * CELL_MM - done_mm - step_mm;
    if (left_mm < 0.0f) {
      left_mm = 0.0f;
    }
    float limit_mm_s = sqrtf(SEARCH_SPEED_MM_S * SEARCH_SPEED_MM_S + 2.0f * s_config.accel_mm_s2 * left_mm);
    float next_mm_s = sqrtf(s_speed_mm_s * s_speed_mm_s + 2.0f * s_config.accel_mm_s2 * step_mm);
    next_mm_s = fminf(next_mm_s, fminf(limit_mm_s, s_config.max_speed_mm_s));
    if (entered_slow && done_mm < s_config.recheck_mm) {
      next_mm_s = SEARCH_SPEED_MM_S;  /* 前の壁の読み直しが終わるまでは、300mm/s のまま */
    }
    s_time_s += step_mm / ((s_speed_mm_s + next_mm_s) / 2.0f);
    s_speed_mm_s = next_mm_s;
  }
}

static void step_forward(void)
{
  if (s_true_wall[s_x][s_y][s_dir]) {
    s_error_count = s_error_count + 1;
  }
  s_x = maze_next_x(s_x, s_dir);
  s_y = maze_next_y(s_y, s_dir);
}

/* まん中で止まる */
static void stop_here(void)
{
  if (!s_stopped) {
    s_time_s += STOP_TIME_S;
    s_stopped = true;
  }
}

/* 300mm/s（または止まっているところ）から、1 つ動く */
static void move(action_t action)
{
  if (action == ACTION_UTURN) {
    stop_here();
    s_uturn_count = s_uturn_count + 1;
    if (maze_map_get_wall(s_x, s_y, s_dir) == WALL_EXIST) {
      s_time_s += FRONT_ALIGN_TIME_S;
    }
    s_time_s += 2.0f * PIVOT_90_TIME_S;
    s_dir = maze_turn_back(s_dir);
  } else if (action == ACTION_TURN_LEFT || action == ACTION_TURN_RIGHT) {
    s_turn_count = s_turn_count + 1;
    if (s_stopped) {
      s_time_s += PIVOT_90_TIME_S;
    } else {
      s_time_s += SLALOM_TIME_S;
    }
    if (action == ACTION_TURN_LEFT) {
      s_dir = maze_turn_left(s_dir);
    } else {
      s_dir = maze_turn_right(s_dir);
    }
  } else if (!s_stopped) {
    s_time_s += CELL_MM / SEARCH_SPEED_MM_S;
  }
  if (s_stopped) {
    s_time_s += GO_TIME_S;
  }
  s_stopped = false;
  s_speed_mm_s = SEARCH_SPEED_MM_S;
  step_forward();
}

/* 今の辺から、速く走れるなら走る。走ったら true。まだ壁を見ていない区画の直進も、ここで数える */
static bool try_fast(bool through_target)
{
  if (s_stopped) {
    return false;
  }
  if (s_config.use_known && s_config.sight == 0) {
    int count = count_known_straight();
    if (count < 2) {
      return false;
    }
    for (int i = 0; i < count; i++) {
      drive_one_cell(count - i, count - i);
      step_forward();
      s_straight_count = s_straight_count + 1;
    }
    s_speed_mm_s = SEARCH_SPEED_MM_S;
    see_walls();
    return true;
  }
  if (s_config.sight == 0) {
    return false;
  }

  int old_cells = count_open_straight(through_target);
  see_far_walls();
  search_update_step_map();  /* ToF で壁が増えたら、道が変わることがある */
  int new_cells = count_open_straight(through_target);

  /* 速さが残っているのに、道が変わって曲がりたくなった：300mm/s に落ちるまでの区画は、まっすぐ進む */
  float brake_mm = (s_speed_mm_s * s_speed_mm_s - SEARCH_SPEED_MM_S * SEARCH_SPEED_MM_S) / (2.0f * s_config.accel_mm_s2);
  int brake_cells = (int)ceilf((brake_mm - 1.0f) / CELL_MM);
  if (new_cells < brake_cells) {
    s_missed_turn_count = s_missed_turn_count + 1;
    new_cells = brake_cells;
  }
  if (old_cells < brake_cells) {
    old_cells = brake_cells;
  }
  if (new_cells == 0) {
    return false;
  }
  if (old_cells == 0) {
    old_cells = 1;  /* 前の壁がないことは、壁センサでわかっている */
  }
  drive_one_cell(old_cells, new_cells);
  step_forward();
  s_straight_count = s_straight_count + 1;
  if (!maze_map_is_visited(s_x, s_y)) {
    s_new_straight_count = s_new_straight_count + 1;
  }
  see_walls();
  return true;
}

/* 1 つ動いて壁を見る。行き先がなければ false */
static bool do_one_move(bool through_target)
{
  search_update_step_map();
  if (try_fast(through_target)) {
    return true;
  }
  action_t action = search_decide_action(s_x, s_y, s_dir);
  if (action == ACTION_STOP) {
    return false;
  }
  if (action == ACTION_FORWARD) {
    s_straight_count = s_straight_count + 1;
  }
  move(action);
  see_walls();
  return true;
}

/* 目的地に着くまで走る */
static void run_to_target(void)
{
  for (int i = 0; i < MOVE_LIMIT; i++) {
    if (search_is_in_target(s_x, s_y) || !do_one_move(false)) {
      return;
    }
  }
  s_error_count = s_error_count + 1;
}

/* 未知壁探索の計算（止まってから） */
static void stop_and_plan(void)
{
  stop_here();
  s_time_s += PLAN_TIME_S;
  search_plan_unknown_walls(s_goal_x, s_goal_y, 2, 2);
}

/* 未知壁探索（sys/explore.c の scan_unknown_walls() を短くしたもの） */
static void scan_unknown_walls(void)
{
  stop_and_plan();
  for (int i = 0; i < MOVE_LIMIT; i++) {
    int x, y;
    direction_t dir;
    unknown_wall_result_t result = search_check_unknown_walls(&x, &y, &dir);
    if (result == UNKNOWN_WALL_NONE || result == UNKNOWN_WALL_NO_PLAN) {
      return;
    }
    if (result == UNKNOWN_WALL_BLOCKED) {
      /* 止まれる速さ（まん中まで 45mm）になっていなければ、本当は 1 区画先で止まる。時間はほぼ同じなので、ここで止まるとする */
      stop_and_plan();
      continue;
    }
    search_set_target(x, y, 1, 1);
    search_update_step_map();
    if (search_decide_action(s_x, s_y, s_dir) == ACTION_UTURN && !s_stopped && s_speed_mm_s <= SEARCH_SPEED_MM_S + 1.0f) {
      stop_and_plan();
      continue;
    }
    if (!do_one_move(false)) {
      return;
    }
  }
  s_error_count = s_error_count + 1;
}

/* 1 つの迷路を、1 つの走り方で最後まで探索する */
static void explore(sim_type_t type)
{
  maze_map_init();
  maze_map_clear_recent_cells();
  s_x = 0;
  s_y = 0;
  s_dir = DIR_NORTH;
  s_stopped = true;
  s_time_s = 0.0f;
  s_speed_mm_s = 0.0f;
  move(ACTION_FORWARD);
  see_walls();
  search_set_target(s_goal_x, s_goal_y, 2, 2);
  run_to_target();
  if (type == TYPE_UNKNOWN_WALLS) {
    scan_unknown_walls();
  }
  if (type == TYPE_FULL) {
    search_set_target_unknown_cells(s_goal_x, s_goal_y, 2, 2);
    int count = 0;
    while (do_one_move(true) && count < MOVE_LIMIT) {
      count = count + 1;
    }
  }
  search_set_target(0, 0, 1, 1);
  run_to_target();
  stop_here();
  if (s_x != 0 || s_y != 0) {
    s_error_count = s_error_count + 1;  /* スタートに戻れなかった */
  }
}

/* maze_count 個の迷路（0 なら、読み込んである迷路 1 つ）で、全部の走り方を比べて表にする */
static void compare(const char *title, int maze_count, int size, int straight_percent, sim_type_t type,
                    const sim_config_t configs[], int config_count)
{
  printf("\n== %s ==\n", title);
  float base_s = 0.0f;
  int runs = maze_count;
  if (runs == 0) {
    runs = 1;
  }
  for (int c = 0; c < config_count; c++) {
    s_config = configs[c];
    float sum_s = 0.0f;
    s_missed_turn_count = 0;
    s_error_count = 0;
    s_new_straight_count = 0;
    s_straight_count = 0;
    s_turn_count = 0;
    s_uturn_count = 0;
    for (int i = 0; i < runs; i++) {
      if (maze_count > 0) {
        make_maze(size, 1000u + (unsigned int)i * 7919u, straight_percent);
      }
      explore(type);
      sum_s += s_time_s;
    }
    if (c == 0) {
      base_s = sum_s;
    }
    printf("  %6.1f 秒 %5.1f%%  直進 %4d・曲がる %4d・Uターン %3d  曲がり損ね %.2f 回  おかしい %d  %s\n", sum_s / runs,
           100.0f * sum_s / base_s, s_straight_count / runs, s_turn_count / runs, s_uturn_count / runs,
           (float)s_missed_turn_count / runs, s_error_count, configs[c].name);
  }
}

int main(int argc, char *argv[])
{
  int maze_count = 10;
  if (argc > 1) {
    maze_count = atoi(argv[1]);
  }
  static const sim_config_t configs[] = {
    {"300mm/s のまま", false, 0, 0, 300.0f, 2000.0f, 0.0f},
    {"今の既知区間加速（600・2000）", true, 0, 0, 600.0f, 2000.0f, 0.0f},
    {"未知・壁センサだけ、読み直しの前から速くする", false, 1, 0, 600.0f, 2000.0f, 0.0f},
    {"未知・壁センサだけ", false, 1, 0, 600.0f, 2000.0f, FRONT_RECHECK_TO_MM},
    {"未知・ToF 見える数 2", false, 2, 0, 600.0f, 2000.0f, FRONT_RECHECK_TO_MM},
    {"未知・ToF 見える数 3", false, 3, 0, 600.0f, 2000.0f, FRONT_RECHECK_TO_MM},
    {"未知・ToF 見える数 3、50% 測れない", false, 3, 50, 600.0f, 2000.0f, FRONT_RECHECK_TO_MM},
    {"未知・ToF 見える数 3、最高 450mm/s", false, 3, 0, 450.0f, 2000.0f, FRONT_RECHECK_TO_MM},
    {"未知・ToF 見える数 3、最高 800mm/s", false, 3, 0, 800.0f, 2000.0f, FRONT_RECHECK_TO_MM},
  };
  int config_count = sizeof(configs) / sizeof(configs[0]);
  static const char *type_names[3] = {"往復（モード0 No.1）", "未知壁探索（No.3）", "全面探索（No.4）"};
  char title[200];
  for (int size = 16; size <= 32; size += 16) {
    for (int straight = 0; straight <= 60; straight += 60) {
      for (int type = 0; type < 3; type++) {
        snprintf(title, sizeof(title), "%dx%d、まっすぐの続きやすさ %d%%、%s、迷路 %d 個", size, size, straight, type_names[type], maze_count);
        compare(title, maze_count, size, straight, (sim_type_t)type, configs, config_count);
      }
    }
  }
  for (int type = 0; type < 3; type++) {
    if (load_maze("mazes/maze32_center2x2.txt")) {
      snprintf(title, sizeof(title), "maze32_center2x2.txt、%s", type_names[type]);
      compare(title, 0, 0, 0, (sim_type_t)type, configs, config_count);
    }
  }
  return 0;
}
