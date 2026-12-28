/*
 * sim_localize.c
 * 自己位置特定の試算（PC だけで動く。テストではない）。
 * 最短走行でぶつかって、位置も向きもわからなくなったあと、何区画走れば「地図のどこにいるか」がわかるかを調べる
 *
 *   make sim_localize && ./sim_localize 20     … 20 は迷路の数（20 個で約 30 秒）
 *
 * 位置の見つけ方は、機体に入れる App/maze/localize.c をそのまま使う（決まりは、そのファイルの先頭のコメント）。
 *
 * ■ 始まり
 * ぶつかったあと、区画のまん中に戻り、どれかの壁にまっすぐ向けた、とする（ここまでは試算に入れていない）。
 * 地図（探索で覚えた壁）はある。自分の位置と向きだけがわからない。始まりの区画では、その場で回って 4 つの壁を全部見る。
 *
 * ■ 読みまちがい
 * 壁を 1 枚見るごとに、決めた割合で、あるなしを逆に読む。ただし、進もうと向きを変えたあとは、前の壁を近くで見直すので、
 * 「なし」とまちがえた壁にはぶつからずに、「あり」に直せるとする（sys/localize_test.c と同じ）。
 * 地図のまちがい（探索で読みまちがえた壁）も入れられる。
 */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "maze/localize.h"
#include "maze/maze_map.h"
#include "maze/search.h"
#include "sim_maze.h"

/* かかる時間（sim_unknown_accel.c と同じ、探索の速さ 300mm/s で、止まらずに走るときの値） */
#define FORWARD_TIME_S  0.300f  /* 1 区画直進 */
#define TURN_TIME_S     0.256f  /* スラローム 90° */
#define UTURN_TIME_S    1.150f  /* 止まる 0.4 ＋ その場で 180° 0.45 ＋ 発進 0.3 */

#define MOVE_LIMIT      20000   /* 探索の動きの上限（ふつうは届かない） */
#define CELL_LIMIT      200     /* これだけ走っても決まらなければ、あきらめる [区画] */
#define START_COUNT     10      /* 1 つの迷路で、ぶつかる場所を変えて試す回数 */

/* 試す条件 */
typedef struct {
  const char *name;
  bool map_is_full;       /* 地図の壁が全部わかっているか（false なら、未知壁探索が終わったときの地図） */
  int margin_walls;       /* 決めるのに要る、2 番目の候補との差 [壁の枚数] */
  int misread_permille;   /* 壁を 1 枚見るごとに、あるなしを読みまちがえる割合 [1/1000] */
  int map_error_count;    /* 地図の中の、まちがった壁の数 */
} condition_t;

static condition_t s_condition;
static unsigned int s_seed;

/* 機体の本当の位置 */
static int s_x;
static int s_y;
static direction_t s_dir;

/* 0〜999 の数 */
static int random_permille(void)
{
  int upper = sim_random_percent(&s_seed);
  int lower = sim_random_percent(&s_seed) / 10;
  return upper * 10 + lower;
}

/* 0〜count-1 の数 */
static int random_below(int count)
{
  return random_permille() * count / 1000;
}

/* ---- 地図を作る（探索がうまく終わった、とする。壁の読みまちがいなし） ---- */

/* 本当の壁を、地図に書く */
static void copy_wall_to_map(int x, int y, direction_t dir)
{
  if (sim_wall[x][y][dir]) {
    maze_map_set_wall(x, y, dir, WALL_EXIST);
  } else {
    maze_map_set_wall(x, y, dir, WALL_NONE);
  }
}

/* 今の区画の壁を、地図に書く */
static void copy_cell_to_map(void)
{
  for (int i = 0; i < 4; i++) {
    copy_wall_to_map(s_x, s_y, (direction_t)i);
  }
  maze_map_set_visited(s_x, s_y, true);
}

/* 目的地へ 1 区画近づく。着いている、または道がないときは false */
static bool explore_one_move(void)
{
  if (search_is_in_target(s_x, s_y)) {
    return false;
  }
  search_update_step_map();
  action_t action = search_decide_action(s_x, s_y, s_dir);
  if (action == ACTION_STOP) {
    return false;
  }
  if (action == ACTION_TURN_LEFT) {
    s_dir = maze_turn_left(s_dir);
  } else if (action == ACTION_TURN_RIGHT) {
    s_dir = maze_turn_right(s_dir);
  } else if (action == ACTION_UTURN) {
    s_dir = maze_turn_back(s_dir);
  }
  s_x = maze_next_x(s_x, s_dir);
  s_y = maze_next_y(s_y, s_dir);
  copy_cell_to_map();
  return true;
}

/* 目的地に着くまで動く */
static void explore_to_target(void)
{
  int count = 0;
  while (explore_one_move() && count < MOVE_LIMIT) {
    count = count + 1;
  }
}

/* 未知壁探索（モード0 No.3）が終わったときの地図を作る */
static void make_map_by_exploring(void)
{
  s_x = 0;
  s_y = 0;
  s_dir = DIR_NORTH;
  copy_cell_to_map();
  search_set_target(sim_goal_x, sim_goal_y, 2, 2);
  explore_to_target();
  search_plan_unknown_walls(sim_goal_x, sim_goal_y, 2, 2);
  for (int i = 0; i < MOVE_LIMIT; i++) {
    int x;
    int y;
    direction_t dir;
    unknown_wall_result_t result = search_check_unknown_walls(&x, &y, &dir);
    if (result == UNKNOWN_WALL_NONE || result == UNKNOWN_WALL_NO_PLAN) {
      break;
    }
    if (result == UNKNOWN_WALL_BLOCKED) {
      search_plan_unknown_walls(sim_goal_x, sim_goal_y, 2, 2);
      continue;
    }
    search_set_target(x, y, 1, 1);
    if (!explore_one_move()) {
      break;
    }
  }
  search_set_target(0, 0, 1, 1);
  explore_to_target();
}

/* 地図の壁を error_count 枚だけ、あるなしを逆にする（探索で読みまちがえた壁）。外の壁と、見ていない壁は変えない */
static void add_map_errors(int error_count)
{
  int done_count = 0;
  while (done_count < error_count) {
    int x = random_below(sim_size);
    int y = random_below(sim_size);
    direction_t dir = (direction_t)random_below(4);
    int next_x = maze_next_x(x, dir);
    int next_y = maze_next_y(y, dir);
    if (next_x < 0 || next_y < 0 || next_x >= sim_size || next_y >= sim_size) {
      continue;
    }
    wall_state_t wall = maze_map_get_wall(x, y, dir);
    if (wall == WALL_UNKNOWN) {
      continue;
    }
    if (wall == WALL_EXIST) {
      maze_map_set_wall(x, y, dir, WALL_NONE);
    } else {
      maze_map_set_wall(x, y, dir, WALL_EXIST);
    }
    done_count = done_count + 1;
  }
}

/* 条件に合わせて、機体が覚えている地図を作る */
static void make_map(void)
{
  maze_map_init();
  maze_map_clear_recent_cells();
  if (s_condition.map_is_full) {
    for (s_x = 0; s_x < sim_size; s_x++) {
      for (s_y = 0; s_y < sim_size; s_y++) {
        copy_cell_to_map();
      }
    }
  } else {
    make_map_by_exploring();
  }
  add_map_errors(s_condition.map_error_count);
}

/* ぶつかった場所を決める：探索で通った区画のどれか（スタートはのぞく）。向きはばらばら */
static void put_mouse(void)
{
  s_x = 0;
  s_y = 0;
  while ((s_x == 0 && s_y == 0) || !maze_map_is_visited(s_x, s_y)) {
    s_x = random_below(sim_size);
    s_y = random_below(sim_size);
  }
  s_dir = (direction_t)random_below(4);
}

/* ---- 1 回ぶんの自己位置特定 ---- */

/* 結果 */
typedef enum { RESULT_CORRECT, RESULT_WRONG, RESULT_NOT_FOUND } localize_result_t;

static int s_moved_cells;       /* 走った区画の数 */
static float s_time_s;          /* 走った時間 */
static bool s_entered_start;    /* 途中でスタート区画に入ったか */

/* 今の区画の 4 つの壁を見る（決めた割合で読みまちがえる） */
static void see_walls(void)
{
  direction_t dir = s_dir;
  for (int i = 0; i < 4; i++) {
    bool wall_seen = sim_wall[s_x][s_y][dir];
    if (random_permille() < s_condition.misread_permille) {
      wall_seen = !wall_seen;
    }
    localize_set_wall((localize_side_t)i, wall_seen);  /* 前に見た壁なら、何もしない */
    dir = maze_turn_right(dir);
  }
}

/* 進む向きを決めて、機体を回す。前に壁があれば（読みまちがい）、直して決め直す */
static void turn_to_next(void)
{
  while (true) {
    action_t action = localize_decide_turn();
    if (action == ACTION_STOP) {
      /* 行ける所がなくなった（壁を「ある」と読みまちがえて、道をふさいだ）。今の区画から、壁を見直してやり直す */
      localize_reset(s_condition.margin_walls);
      see_walls();
      continue;
    }
    localize_turn(action);
    if (action == ACTION_TURN_LEFT) {
      s_dir = maze_turn_left(s_dir);
      s_time_s = s_time_s + TURN_TIME_S;
    } else if (action == ACTION_TURN_RIGHT) {
      s_dir = maze_turn_right(s_dir);
      s_time_s = s_time_s + TURN_TIME_S;
    } else if (action == ACTION_UTURN) {
      s_dir = maze_turn_back(s_dir);
      s_time_s = s_time_s + UTURN_TIME_S;
    } else {
      s_time_s = s_time_s + FORWARD_TIME_S;
    }
    if (!sim_wall[s_x][s_y][s_dir]) {
      return;
    }
    localize_fix_front_wall();
  }
}

/* 位置が決まるまで走る */
static localize_result_t localize(void)
{
  s_moved_cells = 0;
  s_time_s = 0.0f;
  s_entered_start = false;
  localize_reset(s_condition.margin_walls);
  while (s_moved_cells <= CELL_LIMIT) {
    see_walls();
    localize_pose_t pose;
    if (localize_get_pose(&pose)) {
      if (pose.x == s_x && pose.y == s_y && pose.dir == s_dir) {
        return RESULT_CORRECT;
      }
      return RESULT_WRONG;
    }
    turn_to_next();
    s_x = maze_next_x(s_x, s_dir);
    s_y = maze_next_y(s_y, s_dir);
    localize_go_forward();
    s_moved_cells = s_moved_cells + 1;
    if (s_x == 0 && s_y == 0) {
      s_entered_start = true;
    }
  }
  return RESULT_NOT_FOUND;
}

/* 1 つの条件で、迷路 maze_count 個 × START_COUNT 回試して、1 行に出す。maze_count が 0 なら、読み込んである迷路 1 つ */
static void run_condition(const condition_t *condition, int maze_count, int size, int straight_percent)
{
  static int cells_histogram[CELL_LIMIT + 2];  /* 走った区画の数ごとの、回数（9 割が収まる数を出すため） */
  s_condition = *condition;
  for (int i = 0; i < CELL_LIMIT + 2; i++) {
    cells_histogram[i] = 0;
  }
  int runs = maze_count;
  int start_count = START_COUNT;
  if (runs == 0) {
    runs = 1;
    start_count = START_COUNT * 20;
  }
  int total = 0;
  int wrong_count = 0;
  int not_found_count = 0;
  int entered_start_count = 0;
  float cells_sum = 0.0f;
  float time_sum_s = 0.0f;
  for (int m = 0; m < runs; m++) {
    if (maze_count > 0) {
      sim_make_maze(size, 1000u + (unsigned int)m * 7919u, straight_percent);
    }
    s_seed = 77u + (unsigned int)m * 104729u;  /* どの条件でも、同じ乱数から始める */
    make_map();
    for (int i = 0; i < start_count; i++) {
      put_mouse();
      localize_result_t result = localize();
      total = total + 1;
      if (result == RESULT_WRONG) {
        wrong_count = wrong_count + 1;
      }
      if (result == RESULT_NOT_FOUND) {
        not_found_count = not_found_count + 1;
      }
      if (s_entered_start) {
        entered_start_count = entered_start_count + 1;
      }
      cells_sum = cells_sum + s_moved_cells;
      time_sum_s = time_sum_s + s_time_s;
      cells_histogram[s_moved_cells] = cells_histogram[s_moved_cells] + 1;
    }
  }
  int cells_90 = 0;
  int count = cells_histogram[0];
  while (count * 10 < total * 9) {
    cells_90 = cells_90 + 1;
    count = count + cells_histogram[cells_90];
  }
  int cells_max = CELL_LIMIT + 1;
  while (cells_histogram[cells_max] == 0) {
    cells_max = cells_max - 1;
  }
  printf("  平均 %5.1f 区画 %5.1f 秒  9割 %3d  最大 %3d  まちがい %5.1f%%  決まらない %4.1f%%  スタートに入った %4.1f%%  %s\n",
         cells_sum / total, time_sum_s / total, cells_90, cells_max, 100.0f * wrong_count / total,
         100.0f * not_found_count / total, 100.0f * entered_start_count / total, condition->name);
}

int main(int argc, char *argv[])
{
  int maze_count = 20;
  if (argc > 1) {
    maze_count = atoi(argv[1]);
  }
  static const condition_t conditions[] = {
    /* 名前, 地図が全部わかっている, 差, 読みまちがい, 地図のまちがい */
    {"全部の地図、差1", true, 1, 0, 0},
    {"未知壁の地図、差1", false, 1, 0, 0},
    {"未知壁の地図、差1、読み 1%・地図 3 枚まちがい", false, 1, 10, 3},
    {"未知壁の地図、差2、読み 1%・地図 3 枚まちがい", false, 2, 10, 3},
    {"未知壁の地図、差3、読み 1%・地図 3 枚まちがい", false, 3, 10, 3},
    {"未知壁の地図、差4、読み 1%・地図 3 枚まちがい", false, 4, 10, 3},
    {"未知壁の地図、差2、読み 5%・地図 3 枚まちがい", false, 2, 50, 3},
    {"未知壁の地図、差3、読み 5%・地図 3 枚まちがい", false, 3, 50, 3},
  };
  int condition_count = sizeof(conditions) / sizeof(conditions[0]);
  for (int size = 16; size <= 32; size = size + 16) {
    for (int straight = 0; straight <= 60; straight = straight + 60) {
      printf("\n== %dx%d、まっすぐの続きやすさ %d%%、迷路 %d 個 × %d か所 ==\n", size, size, straight, maze_count, START_COUNT);
      for (int i = 0; i < condition_count; i++) {
        run_condition(&conditions[i], maze_count, size, straight);
      }
    }
  }
  if (sim_load_maze("mazes/maze32_center2x2.txt")) {
    printf("\n== maze32_center2x2.txt × %d か所 ==\n", START_COUNT * 20);
    for (int i = 0; i < condition_count; i++) {
      run_condition(&conditions[i], 0, 0, 0);
    }
  }
  return 0;
}
