/*
 * sim_localize.c
 * 自己位置特定の試算（PC だけで動く。テストではない）。
 * 最短走行でぶつかって、位置も向きもわからなくなったあと、何区画走れば「地図のどこにいるか」がわかるかを調べる
 *
 *   make sim_localize && ./sim_localize 20     … 20 は迷路の数（20 個で約 30 秒）
 *
 * ■ 始まり
 * ぶつかったあと、区画のまん中に戻り、どれかの壁にまっすぐ向けた、とする（ここまでは試算に入れていない）。
 * 地図（探索で覚えた壁）はある。自分の位置と向きだけがわからない。
 *
 * ■ 位置の見つけ方
 *   1. 地図の全部の区画 × 4 つの向きを「候補」にして、食い違いの点を 0 にする
 *   2. まわりの壁を見て、候補ごとに「そこにいるなら見えるはずの壁」とくらべ、違っていたら 6 点ふやす（MISS_POINT）。
 *      地図でまだ見ていない壁は、1 点だけふやす（UNKNOWN_POINT）。0 点だと、見ていない所にいるという候補がいつまでも
 *      消えない。くらべる相手がないときは五分五分で当たっただけなので、少しだけ疑う（0.7 ÷ 4.6 ≒ 1/6。確率 1/2 と 1/100 の対数の比）。
 *      同じ壁を 2 回見ても、1 回しか数えない（同じ読みまちがいを何回も数えないため）
 *   3. いちばん点の少ない候補が、2 番目より「差」（壁の枚数 × 6 点）以上少なければ、そこに決める
 *   4. 決まらなければ、となりの区画へ進む。候補も全部、同じように動かす（迷路の外に出た候補は消す）。2 へ戻る。
 *      行ける所がなくなったら（壁の読みまちがいで道をふさいだとき）、その区画で 1 からやり直す
 * 「差」が 1 なら、1 つでも違えば負け（KERISE の記事のやり方に近い）。大きいほど、読みまちがいに強いが、長く走る
 *
 * ■ 次にどこへ進むか
 * 走りながら作った小さな地図の中で、「行けるとわかっていて、まだ行っていない区画」を全部さがし、
 * 次の点をたした「行きたくなさ」がいちばん小さい所へ向かう（1 区画進むたびに選び直す）。
 *   - そこまでの区画の数
 *   - スタート区画かもしれないなら、大きくたす（スタートに入るとリタイアになるため）
 *   - 「適当に進む」なら、乱数（0〜1）。「よく減る方へ」なら、そこで見える壁で候補がどれだけ残りそうか（0〜1）と、
 *     地図でまだ見ていない区画だという候補の割合（見ていない区画では、壁をくらべられない）
 */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "maze/maze_map.h"
#include "maze/search.h"
#include "sim_maze.h"

/* かかる時間（sim_unknown_accel.c と同じ、探索の速さ 300mm/s のときの値） */
#define FORWARD_TIME_S  0.300f  /* 1 区画直進 */
#define TURN_TIME_S     0.256f  /* スラローム 90° */
#define UTURN_TIME_S    1.150f  /* 止まる 0.4 ＋ その場で 180° 0.45 ＋ 発進 0.3 */

#define MOVE_LIMIT      20000   /* 探索の動きの上限（ふつうは届かない） */
#define CELL_LIMIT      200     /* これだけ走っても決まらなければ、あきらめる [区画] */
#define START_COUNT     10      /* 1 つの迷路で、ぶつかる場所を変えて試す回数 */
/* 食い違いの点（先頭のコメント） */
#define MISS_POINT      6
#define UNKNOWN_POINT   1

/* 行きたくなさにたす数 [区画] */
#define START_BEST_COST 30.0f   /* いちばんありそうな候補で、スタート区画かもしれない */
#define START_ANY_COST  10.0f   /* まだ残っている候補で、スタート区画かもしれない */
#define UNVISITED_COST  5.0f    /* 残っている候補の全部で、地図でまだ見ていない区画のとき */
#define LOCAL_SIZE      80      /* 走りながら作る小さな地図の大きさ。まん中から始めれば、32 区画動いてもはみ出さない */

/* 機体から見た向き（今の向きに足す数） */
#define SIDE_FRONT 0
#define SIDE_RIGHT 1
#define SIDE_BACK  2
#define SIDE_LEFT  3

/* 試す条件 */
typedef struct {
  const char *name;
  bool map_is_full;       /* 地図の壁が全部わかっているか（false なら、未知壁探索が終わったときの地図） */
  int margin;             /* 決めるのに要る、2 番目との食い違いの差 [壁の枚数] */
  int misread_permille;   /* 壁を 1 枚見るごとに、あるなしを読みまちがえる割合 [1/1000] */
  int map_error_count;    /* 地図の中の、まちがった壁の数 */
  bool use_tof;           /* 前の壁がないとき、ToF で 2 つ先の境目も見るか */
  bool choose_well;       /* 候補がいちばん減りそうな方へ進むか（false なら適当に選ぶ） */
} condition_t;

/* 位置の候補 */
typedef struct {
  bool alive;       /* false なら、消えた候補 */
  int x;
  int y;
  direction_t dir;
  int miss_point;   /* 食い違いの点 */
} candidate_t;

static condition_t s_condition;
static unsigned int s_seed;

/* 機体の本当の位置 */
static int s_x;
static int s_y;
static direction_t s_dir;

static candidate_t s_candidates[MAZE_SIZE * MAZE_SIZE * 4];
static int s_candidate_count;

/* 走りながら作る小さな地図（はじめの位置をまん中、はじめの向きを北とする） */
static wall_state_t s_local_wall[LOCAL_SIZE][LOCAL_SIZE][4];
static bool s_local_visited[LOCAL_SIZE][LOCAL_SIZE];
static int s_local_x;
static int s_local_y;
static direction_t s_local_dir;

/* 向き dir の機体から見た side（前・右・後ろ・左）が、どの向きかを返す */
static direction_t direction_of_side(direction_t dir, int side)
{
  int result = (int)dir + side;
  if (result >= 4) {
    result = result - 4;
  }
  return (direction_t)result;
}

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

/* ---- 位置の候補 ---- */

/* 地図の上で、どこかに通り道のある区画か（最短走行で通るのは、そういう区画だけ） */
static bool has_known_opening(int x, int y)
{
  for (int i = 0; i < 4; i++) {
    if (maze_map_get_wall(x, y, (direction_t)i) == WALL_NONE) {
      return true;
    }
  }
  return false;
}

/* 通り道のある区画 × 4 つの向きを、全部候補にする */
static void reset_candidates(void)
{
  s_candidate_count = 0;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      if (!has_known_opening(x, y)) {
        continue;
      }
      for (int i = 0; i < 4; i++) {
        candidate_t *candidate = &s_candidates[s_candidate_count];
        candidate->alive = true;
        candidate->x = x;
        candidate->y = y;
        candidate->dir = (direction_t)i;
        candidate->miss_point = 0;
        s_candidate_count = s_candidate_count + 1;
      }
    }
  }
}

/* side の向きに壁が見えたか（wall_seen）を、全部の候補とくらべる。
 * distance は、今の区画の境目なら 0、1 つ先の区画の境目なら 1 */
static void compare_candidates(int side, int distance, bool wall_seen)
{
  for (int i = 0; i < s_candidate_count; i++) {
    candidate_t *candidate = &s_candidates[i];
    if (!candidate->alive) {
      continue;
    }
    direction_t dir = direction_of_side(candidate->dir, side);
    int x = candidate->x;
    int y = candidate->y;
    if (distance == 1) {
      x = maze_next_x(x, dir);
      y = maze_next_y(y, dir);
      if (!maze_is_inside(x, y)) {
        continue;  /* その手前の外の壁で、もう食い違いを数えている */
      }
    }
    wall_state_t wall = maze_map_get_wall(x, y, dir);
    if (wall == WALL_UNKNOWN) {
      candidate->miss_point = candidate->miss_point + UNKNOWN_POINT;
    }
    if (wall == WALL_EXIST && !wall_seen) {
      candidate->miss_point = candidate->miss_point + MISS_POINT;
    }
    if (wall == WALL_NONE && wall_seen) {
      candidate->miss_point = candidate->miss_point + MISS_POINT;
    }
  }
}

/* 全部の候補を、機体と同じように「side の向きに変えて、1 区画進む」 */
static void move_candidates(int side)
{
  for (int i = 0; i < s_candidate_count; i++) {
    candidate_t *candidate = &s_candidates[i];
    if (!candidate->alive) {
      continue;
    }
    candidate->dir = direction_of_side(candidate->dir, side);
    candidate->x = maze_next_x(candidate->x, candidate->dir);
    candidate->y = maze_next_y(candidate->y, candidate->dir);
    if (!maze_is_inside(candidate->x, candidate->y)) {
      candidate->alive = false;
    }
  }
}

/* いちばん食い違いの点の少ない候補の番号（候補がなければ -1） */
static int find_best_candidate(void)
{
  int best = -1;
  for (int i = 0; i < s_candidate_count; i++) {
    if (!s_candidates[i].alive) {
      continue;
    }
    if (best < 0 || s_candidates[i].miss_point < s_candidates[best].miss_point) {
      best = i;
    }
  }
  return best;
}

/* 食い違いの点が max_miss_point 以下の候補の数 */
static int count_candidates(int max_miss_point)
{
  int count = 0;
  for (int i = 0; i < s_candidate_count; i++) {
    if (s_candidates[i].alive && s_candidates[i].miss_point <= max_miss_point) {
      count = count + 1;
    }
  }
  return count;
}

/* ---- 壁を見る ---- */

/* 1 枚の壁を見て、小さな地図に書き、候補とくらべる。前に見た壁なら何もしない */
static void see_wall(int side, int distance)
{
  direction_t true_dir = direction_of_side(s_dir, side);
  direction_t local_dir = direction_of_side(s_local_dir, side);
  int x = s_x;
  int y = s_y;
  int local_x = s_local_x;
  int local_y = s_local_y;
  if (distance == 1) {
    x = maze_next_x(x, true_dir);
    y = maze_next_y(y, true_dir);
    local_x = maze_next_x(local_x, local_dir);
    local_y = maze_next_y(local_y, local_dir);
  }
  if (s_local_wall[local_x][local_y][local_dir] != WALL_UNKNOWN) {
    return;
  }
  bool wall_seen = sim_wall[x][y][true_dir];
  if (random_permille() < s_condition.misread_permille) {
    wall_seen = !wall_seen;
  }
  wall_state_t state = WALL_NONE;
  if (wall_seen) {
    state = WALL_EXIST;
  }
  /* 壁の両側の区画に書く */
  s_local_wall[local_x][local_y][local_dir] = state;
  s_local_wall[maze_next_x(local_x, local_dir)][maze_next_y(local_y, local_dir)][maze_turn_back(local_dir)] = state;
  compare_candidates(side, distance, wall_seen);
}

/* 今の区画の 4 つの壁と、ToF を使うなら、前の 2 つ先の境目を見る。
 * 来た方（後ろ）の壁は、もう見てあるので数えない。始まりの区画だけは、その場で回って 4 つとも見る */
static void see_walls(void)
{
  for (int side = 0; side < 4; side++) {
    see_wall(side, 0);
  }
  if (s_condition.use_tof && s_local_wall[s_local_x][s_local_y][s_local_dir] == WALL_NONE &&
      !sim_wall[s_x][s_y][s_dir]) {
    see_wall(SIDE_FRONT, 1);
  }
}

/* ---- 次に進む向きを決める ---- */

/* 小さな地図で、今の区画からの区画の数（行けないなら -1）と、そこへ行く最初の向き・そこに入る向き */
static int s_distance[LOCAL_SIZE][LOCAL_SIZE];
static int s_first_side[LOCAL_SIZE][LOCAL_SIZE];
static direction_t s_enter_dir[LOCAL_SIZE][LOCAL_SIZE];

/* 今の区画から近い順に広げて、行ける区画を全部調べる（幅優先探索）。行ったことのない区画より先へは広げない */
static void search_local_map(void)
{
  static int queue_x[LOCAL_SIZE * LOCAL_SIZE];
  static int queue_y[LOCAL_SIZE * LOCAL_SIZE];
  for (int x = 0; x < LOCAL_SIZE; x++) {
    for (int y = 0; y < LOCAL_SIZE; y++) {
      s_distance[x][y] = -1;
    }
  }
  s_distance[s_local_x][s_local_y] = 0;
  queue_x[0] = s_local_x;
  queue_y[0] = s_local_y;
  int read_index = 0;
  int write_index = 1;
  while (read_index < write_index) {
    int x = queue_x[read_index];
    int y = queue_y[read_index];
    read_index = read_index + 1;
    if (!s_local_visited[x][y]) {
      continue;
    }
    for (int side = 0; side < 4; side++) {
      direction_t dir = direction_of_side(s_local_dir, side);
      int next_x = maze_next_x(x, dir);
      int next_y = maze_next_y(y, dir);
      if (s_local_wall[x][y][dir] != WALL_NONE || s_distance[next_x][next_y] >= 0) {
        continue;
      }
      s_distance[next_x][next_y] = s_distance[x][y] + 1;
      s_enter_dir[next_x][next_y] = dir;
      s_first_side[next_x][next_y] = s_first_side[x][y];
      if (s_distance[x][y] == 0) {
        s_first_side[next_x][next_y] = side;
      }
      queue_x[write_index] = next_x;
      queue_y[write_index] = next_y;
      write_index = write_index + 1;
    }
  }
}

/* 小さな地図の区画 (local_x, local_y) の「行きたくなさ」（先頭のコメント） */
static float get_cell_cost(int local_x, int local_y, int best_miss_point)
{
  int max_miss_point = best_miss_point + s_condition.margin * MISS_POINT - 1;
  int pattern_count[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  int candidate_count = 0;
  int unvisited_count = 0;
  bool best_may_be_start = false;
  bool any_may_be_start = false;
  for (int i = 0; i < s_candidate_count; i++) {
    const candidate_t *candidate = &s_candidates[i];
    if (!candidate->alive || candidate->miss_point > max_miss_point) {
      continue;
    }
    candidate_count = candidate_count + 1;
    /* 小さな地図での「ここからの差」を、候補の向きに合わせて回す（1 回で右へ 90°） */
    int diff_x = local_x - s_local_x;
    int diff_y = local_y - s_local_y;
    direction_t turned_dir = s_local_dir;
    direction_t enter_dir = s_enter_dir[local_x][local_y];
    while (turned_dir != candidate->dir) {
      int old_x = diff_x;
      diff_x = diff_y;
      diff_y = -old_x;
      turned_dir = maze_turn_right(turned_dir);
      enter_dir = maze_turn_right(enter_dir);
    }
    int x = candidate->x + diff_x;
    int y = candidate->y + diff_y;
    if (x == 0 && y == 0) {
      any_may_be_start = true;
      if (candidate->miss_point == best_miss_point) {
        best_may_be_start = true;
      }
    }
    if (!maze_is_inside(x, y)) {
      continue;
    }
    if (!maze_map_is_visited(x, y)) {
      unvisited_count = unvisited_count + 1;
    }
    /* 見える 3 つの壁は 8 通り。同じ見え方の候補どうしは区別できない */
    int pattern = 0;
    if (maze_map_get_wall(x, y, enter_dir) == WALL_EXIST) {
      pattern = pattern + 4;
    }
    if (maze_map_get_wall(x, y, maze_turn_left(enter_dir)) == WALL_EXIST) {
      pattern = pattern + 2;
    }
    if (maze_map_get_wall(x, y, maze_turn_right(enter_dir)) == WALL_EXIST) {
      pattern = pattern + 1;
    }
    pattern_count[pattern] = pattern_count[pattern] + 1;
  }

  float cost = s_distance[local_x][local_y];
  if (best_may_be_start) {
    cost = cost + START_BEST_COST;
  }
  if (any_may_be_start) {
    cost = cost + START_ANY_COST;
  }
  if (!s_condition.choose_well) {
    return cost + random_permille() / 1000.0f;
  }
  /* 見え方ごとの数の 2 乗をたして、候補の数の 2 乗でわる（全部同じ見え方なら 1、ばらばらなほど 0 に近い） */
  float remaining = 0.0f;
  for (int i = 0; i < 8; i++) {
    remaining = remaining + (float)pattern_count[i] * (float)pattern_count[i];
  }
  cost = cost + remaining / ((float)candidate_count * (float)candidate_count);
  return cost + UNVISITED_COST * (float)unvisited_count / (float)candidate_count;
}

/* 次に進む向き（SIDE_FRONT など）を決める。行っていない区画がどこにもなければ -1 */
static int decide_side(void)
{
  search_local_map();
  int best_miss_point = s_candidates[find_best_candidate()].miss_point;
  int best_side = -1;
  float best_cost = 0.0f;
  for (int x = 0; x < LOCAL_SIZE; x++) {
    for (int y = 0; y < LOCAL_SIZE; y++) {
      if (s_distance[x][y] <= 0 || s_local_visited[x][y]) {
        continue;
      }
      float cost = get_cell_cost(x, y, best_miss_point);
      if (best_side < 0 || cost < best_cost) {
        best_side = s_first_side[x][y];
        best_cost = cost;
      }
    }
  }
  return best_side;
}

/* 今の区画の壁を、本当の壁に直す（近くで見直したとする。食い違いの点は、読みまちがえたときのまま） */
static void reread_walls(void)
{
  for (int side = 0; side < 4; side++) {
    direction_t local_dir = direction_of_side(s_local_dir, side);
    wall_state_t state = WALL_NONE;
    if (sim_wall[s_x][s_y][direction_of_side(s_dir, side)]) {
      state = WALL_EXIST;
    }
    s_local_wall[s_local_x][s_local_y][local_dir] = state;
    s_local_wall[maze_next_x(s_local_x, local_dir)][maze_next_y(s_local_y, local_dir)][maze_turn_back(local_dir)] = state;
  }
}

/* ---- 1 回ぶんの自己位置特定 ---- */

/* 結果 */
typedef enum { RESULT_CORRECT, RESULT_WRONG, RESULT_NOT_FOUND } localize_result_t;

static int s_moved_cells;       /* 走った区画の数 */
static float s_time_s;          /* 走った時間 */
static bool s_entered_start;    /* 途中でスタート区画に入ったか */

/* side の向きに変えて、1 区画進む（機体・小さな地図・候補の全部） */
static void move_one_cell(int side)
{
  if (side == SIDE_FRONT) {
    s_time_s = s_time_s + FORWARD_TIME_S;
  } else if (side == SIDE_BACK) {
    s_time_s = s_time_s + UTURN_TIME_S;
  } else {
    s_time_s = s_time_s + TURN_TIME_S;
  }
  s_dir = direction_of_side(s_dir, side);
  s_x = maze_next_x(s_x, s_dir);
  s_y = maze_next_y(s_y, s_dir);
  s_local_dir = direction_of_side(s_local_dir, side);
  s_local_x = maze_next_x(s_local_x, s_local_dir);
  s_local_y = maze_next_y(s_local_y, s_local_dir);
  s_local_visited[s_local_x][s_local_y] = true;
  move_candidates(side);
  s_moved_cells = s_moved_cells + 1;
  if (s_x == 0 && s_y == 0) {
    s_entered_start = true;
  }
}

/* 小さな地図を空にして、まん中・北向きから始める */
static void reset_local_map(void)
{
  for (int x = 0; x < LOCAL_SIZE; x++) {
    for (int y = 0; y < LOCAL_SIZE; y++) {
      s_local_visited[x][y] = false;
      for (int i = 0; i < 4; i++) {
        s_local_wall[x][y][i] = WALL_UNKNOWN;
      }
    }
  }
  s_local_x = LOCAL_SIZE / 2;
  s_local_y = LOCAL_SIZE / 2;
  s_local_dir = DIR_NORTH;
  s_local_visited[s_local_x][s_local_y] = true;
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

/* 位置が決まるまで走る */
static localize_result_t localize(void)
{
  s_moved_cells = 0;
  s_time_s = 0.0f;
  s_entered_start = false;
  reset_local_map();
  reset_candidates();
  while (s_moved_cells <= CELL_LIMIT) {
    see_walls();
    int best = find_best_candidate();
    if (best < 0) {
      return RESULT_NOT_FOUND;
    }
    if (count_candidates(s_candidates[best].miss_point + s_condition.margin * MISS_POINT - 1) == 1) {
      if (s_candidates[best].x == s_x && s_candidates[best].y == s_y && s_candidates[best].dir == s_dir) {
        return RESULT_CORRECT;
      }
      return RESULT_WRONG;
    }
    int side = decide_side();
    if (side < 0 || sim_wall[s_x][s_y][direction_of_side(s_dir, side)]) {
      /* どこにも行けないように見えた、または、行こうとした先に本当は壁があった（読みまちがい）。見直して決め直す */
      reread_walls();
      side = decide_side();
      if (side < 0) {
        /* 行ける所を全部見ても決まらない（壁を「ある」と読みまちがえて、道をふさいだ）。今の区画から、はじめからやり直す */
        reset_local_map();
        reset_candidates();
        continue;
      }
    }
    move_one_cell(side);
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
    /* 名前, 地図が全部, 差, 読みまちがい, 地図のまちがい, ToF, 選び方 */
    {"全部の地図、差1、適当に進む", true, 1, 0, 0, false, false},
    {"全部の地図、差1", true, 1, 0, 0, false, true},
    {"未知壁の地図、差1、適当に進む", false, 1, 0, 0, false, false},
    {"未知壁の地図、差1", false, 1, 0, 0, false, true},
    {"未知壁の地図、差1、読み 1%・地図 3 枚まちがい", false, 1, 10, 3, false, true},
    {"未知壁の地図、差2、読み 1%・地図 3 枚まちがい", false, 2, 10, 3, false, true},
    {"未知壁の地図、差3、読み 1%・地図 3 枚まちがい", false, 3, 10, 3, false, true},
    {"未知壁の地図、差4、読み 1%・地図 3 枚まちがい", false, 4, 10, 3, false, true},
    {"未知壁の地図、差3、読み 1%・地図 3 枚まちがい、適当に進む", false, 3, 10, 3, false, false},
    {"未知壁の地図、差3、読み 1%・地図 3 枚まちがい、ToF", false, 3, 10, 3, true, true},
    {"未知壁の地図、差2、読み 5%・地図 3 枚まちがい", false, 2, 50, 3, false, true},
    {"未知壁の地図、差3、読み 5%・地図 3 枚まちがい", false, 3, 50, 3, false, true},
    {"未知壁の地図、差4、読み 5%・地図 3 枚まちがい", false, 4, 50, 3, false, true},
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
