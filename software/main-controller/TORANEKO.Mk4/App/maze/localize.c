/*
 * localize.c
 * 自己位置特定（使い方は localize.h）。試算は test/sim_localize.c、結果は docs/next-machine.md の 8
 *
 * ■ 位置の見つけ方
 *   1. 地図の全部の区画 × 4 つの向きを「候補」にして、食い違いの点を 0 にする
 *   2. 壁を 1 枚見るたびに、候補ごとに「そこにいるなら見えるはずの壁」とくらべ、違っていたら 6 点ふやす（MISS_POINT）。
 *      地図でまだ見ていない壁は、1 点だけふやす（UNKNOWN_POINT）。0 点だと、見ていない所にいるという候補がいつまでも
 *      消えない。くらべる相手がないときは五分五分で当たっただけなので、少しだけ疑う。
 *      同じ壁を 2 回見ても、1 回しか数えない（同じ読みまちがいを何回も数えないため）
 *   3. いちばん点の少ない候補が、2 番目より「差」（壁の枚数 × 6 点）以上少なければ、そこに決める
 *   4. 決まらなければ、となりの区画へ進む。候補も全部、同じように動かす（迷路の外に出た候補は消す）。2 へ戻る
 *
 * ■ 小さな地図
 * 走りながら、見た壁と行った区画を「小さな地図」に覚える。本当の位置がわからないので、始めた区画を小さな地図のまん中、
 * 始めたときの向きを北とする。同じ壁を 2 回数えないためと、行っていない区画をさがすために使う
 *
 * ■ 次にどこへ進むか
 * 小さな地図の中で、「行けるとわかっていて、まだ行っていない区画」を全部さがし、次の点をたした「行きたくなさ」が
 * いちばん小さい所へ向かう（1 区画進むたびに選び直す）
 *   - そこまでの区画の数
 *   - スタート区画かもしれないなら、大きくたす（大会では、スタートに入るとリタイアになるため）
 *   - そこで見える壁で、候補がどれだけ残りそうか（0〜1）
 *   - 地図でまだ見ていない区画だという候補の割合（見ていない区画では、壁をくらべられない）
 */
#include "maze/localize.h"

#include <stdint.h>

/* 食い違いの点（先頭のコメント） */
#define MISS_POINT      6
#define UNKNOWN_POINT   1

/* 行きたくなさにたす数 [区画] */
#define START_BEST_COST 30.0f   /* いちばんありそうな候補で、スタート区画かもしれない */
#define START_ANY_COST  10.0f   /* まだ残っている候補で、スタート区画かもしれない */
#define UNVISITED_COST  5.0f    /* 残っている候補の全部で、地図でまだ見ていない区画のとき */

/* 小さな地図の大きさ。まん中（33）から始めて、32×32 の迷路の端から端まで（31 区画）動いても、となりの区画までおさまる */
#define LOCAL_SIZE   67
#define LOCAL_CENTER 33

#define CANDIDATE_MAX (MAZE_SIZE * MAZE_SIZE * 4)

/* 位置の候補。4096 個あるので、小さい型にして RAM を節約する */
typedef struct {
  bool alive;       /* false なら、消えた候補（迷路の外に出た） */
  uint8_t x;
  uint8_t y;
  direction_t dir;
  int16_t point;    /* 食い違いの点 */
} candidate_t;

static candidate_t s_candidates[CANDIDATE_MAX];
static int s_candidate_count = 0;
static int s_margin_walls = 1;    /* 決めるのに要る差 [壁の枚数] */

/* 小さな地図と、その中での機体の位置 */
static wall_state_t s_local_wall[LOCAL_SIZE][LOCAL_SIZE][4];
static bool s_local_visited[LOCAL_SIZE][LOCAL_SIZE];
static int s_local_x = LOCAL_CENTER;
static int s_local_y = LOCAL_CENTER;
static direction_t s_local_dir = DIR_NORTH;

/* 小さな地図で、今の区画からの区画の数（行けないなら -1）、そこへ行くときに最初に進む向き、そこに入るときの向き */
static int16_t s_distance[LOCAL_SIZE][LOCAL_SIZE];
static localize_side_t s_first_side[LOCAL_SIZE][LOCAL_SIZE];
static direction_t s_enter_dir[LOCAL_SIZE][LOCAL_SIZE];

/* 向き dir の機体から見た side が、どの向きかを返す */
static direction_t direction_of_side(direction_t dir, localize_side_t side)
{
  int result = (int)dir + (int)side;
  if (result >= 4) {
    result = result - 4;
  }
  return (direction_t)result;
}

/* ---------------------------------------------------------------------------
 * 始める
 * ------------------------------------------------------------------------- */

/* 地図の上で、どこかに通り道のある区画か（機体がいられるのは、そういう区画だけ） */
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
        candidate->point = 0;
        s_candidate_count = s_candidate_count + 1;
      }
    }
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
  s_local_x = LOCAL_CENTER;
  s_local_y = LOCAL_CENTER;
  s_local_dir = DIR_NORTH;
  s_local_visited[LOCAL_CENTER][LOCAL_CENTER] = true;
}

/* 自己位置特定を始める。margin_walls は、位置を決めるのに要る、2 番目の候補との差 [壁の枚数]（1 以上） */
void localize_reset(int margin_walls)
{
  s_margin_walls = margin_walls;
  reset_candidates();
  reset_local_map();
}

/* 今の区画から、はじめからやり直す（壁を「ある」と読みまちがえて、行ける所がなくなったとき）。
 * 今の区画の、わかっている壁だけは引きつぐ（来た方の壁は「なし」なので、少なくともそこへは進める） */
void localize_restart(void)
{
  wall_state_t walls[4];
  for (int i = 0; i < 4; i++) {
    walls[i] = s_local_wall[s_local_x][s_local_y][direction_of_side(s_local_dir, (localize_side_t)i)];
  }
  localize_reset(s_margin_walls);
  for (int i = 0; i < 4; i++) {
    if (walls[i] != WALL_UNKNOWN) {
      localize_set_wall((localize_side_t)i, walls[i] == WALL_EXIST);
    }
  }
}

/* ---------------------------------------------------------------------------
 * 壁をくらべる
 * ------------------------------------------------------------------------- */

/* 候補がそこにいるとして、side の向きに壁が見えたか（wall_seen）を地図とくらべたときの、食い違いの点 */
static int get_wall_point(const candidate_t *candidate, localize_side_t side, bool wall_seen)
{
  wall_state_t wall = maze_map_get_wall(candidate->x, candidate->y, direction_of_side(candidate->dir, side));
  if (wall == WALL_UNKNOWN) {
    return UNKNOWN_POINT;
  }
  if (wall == WALL_EXIST && !wall_seen) {
    return MISS_POINT;
  }
  if (wall == WALL_NONE && wall_seen) {
    return MISS_POINT;
  }
  return 0;
}

/* 小さな地図の、今の区画の side の壁を書く（となりの区画から見た、同じ壁にも書く） */
static void write_local_wall(localize_side_t side, bool wall_seen)
{
  wall_state_t state = WALL_NONE;
  if (wall_seen) {
    state = WALL_EXIST;
  }
  direction_t dir = direction_of_side(s_local_dir, side);
  int next_x = maze_next_x(s_local_x, dir);
  int next_y = maze_next_y(s_local_y, dir);
  s_local_wall[s_local_x][s_local_y][dir] = state;
  s_local_wall[next_x][next_y][maze_turn_back(dir)] = state;
}

/* 今の区画の side の向きに、壁が見えたか（wall_seen）を教える。前に見た壁なら、何もしない（2 回数えない） */
void localize_set_wall(localize_side_t side, bool wall_seen)
{
  if (s_local_wall[s_local_x][s_local_y][direction_of_side(s_local_dir, side)] != WALL_UNKNOWN) {
    return;
  }
  write_local_wall(side, wall_seen);
  for (int i = 0; i < s_candidate_count; i++) {
    candidate_t *candidate = &s_candidates[i];
    if (candidate->alive) {
      candidate->point = candidate->point + get_wall_point(candidate, side, wall_seen);
    }
  }
}

/* 前の壁を「なし」と読みまちがえていたのを、「あり」に直す。「なし」としてたした点を引いて、「あり」の点をたし直す */
void localize_fix_front_wall(void)
{
  if (s_local_wall[s_local_x][s_local_y][s_local_dir] != WALL_NONE) {
    localize_set_wall(LOCALIZE_FRONT, true);
    return;
  }
  write_local_wall(LOCALIZE_FRONT, true);
  for (int i = 0; i < s_candidate_count; i++) {
    candidate_t *candidate = &s_candidates[i];
    if (candidate->alive) {
      candidate->point = candidate->point - get_wall_point(candidate, LOCALIZE_FRONT, false);
      candidate->point = candidate->point + get_wall_point(candidate, LOCALIZE_FRONT, true);
    }
  }
}

/* いちばん点の少ない候補の番号（候補がなければ -1） */
static int find_best_candidate(void)
{
  int best = -1;
  for (int i = 0; i < s_candidate_count; i++) {
    if (!s_candidates[i].alive) {
      continue;
    }
    if (best < 0 || s_candidates[i].point < s_candidates[best].point) {
      best = i;
    }
  }
  return best;
}

/* まだ残っている候補か（いちばん少ない点 best_point との差が、決めるのに要る差より小さい） */
static bool is_remaining(const candidate_t *candidate, int best_point)
{
  if (!candidate->alive) {
    return false;
  }
  return candidate->point - best_point < s_margin_walls * MISS_POINT;
}

/* まだ残っている候補の数（1 なら、位置が決まった） */
int localize_count_candidates(void)
{
  int best = find_best_candidate();
  if (best < 0) {
    return 0;
  }
  int count = 0;
  for (int i = 0; i < s_candidate_count; i++) {
    if (is_remaining(&s_candidates[i], s_candidates[best].point)) {
      count = count + 1;
    }
  }
  return count;
}

/* 位置が決まっていれば、pose に今の位置と向きを入れて true を返す。まだなら false */
bool localize_get_pose(localize_pose_t *pose)
{
  if (localize_count_candidates() != 1) {
    return false;
  }
  int best = find_best_candidate();
  pose->x = s_candidates[best].x;
  pose->y = s_candidates[best].y;
  pose->dir = s_candidates[best].dir;
  return true;
}

/* ---------------------------------------------------------------------------
 * 次に進む向きを決める
 * ------------------------------------------------------------------------- */

/* 小さな地図で、今の区画から近い順に広げて、行ける区画を全部調べる（幅優先探索）。
 * 行ったことのない区画より先へは広げない（その区画の壁を、まだ全部は見ていないため） */
static void search_local_map(void)
{
  static uint8_t queue_x[LOCAL_SIZE * LOCAL_SIZE];  /* これから広げる区画の列 */
  static uint8_t queue_y[LOCAL_SIZE * LOCAL_SIZE];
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
    for (int i = 0; i < 4; i++) {
      localize_side_t side = (localize_side_t)i;
      direction_t dir = direction_of_side(s_local_dir, side);
      int next_x = maze_next_x(x, dir);
      int next_y = maze_next_y(y, dir);
      if (s_local_wall[x][y][dir] != WALL_NONE || s_distance[next_x][next_y] >= 0) {
        continue;
      }
      s_distance[next_x][next_y] = s_distance[x][y] + 1;
      s_enter_dir[next_x][next_y] = dir;
      if (s_distance[x][y] == 0) {
        s_first_side[next_x][next_y] = side;
      } else {
        s_first_side[next_x][next_y] = s_first_side[x][y];
      }
      queue_x[write_index] = next_x;
      queue_y[write_index] = next_y;
      write_index = write_index + 1;
    }
  }
}

/* 区画 (x, y) に向き enter_dir で入ったときに見える、前・左・右の壁の見え方の番号（0〜7）。壁があるかは地図で見る */
static int get_wall_pattern(int x, int y, direction_t enter_dir)
{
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
  return pattern;
}

/* 小さな地図の区画 (local_x, local_y) の「行きたくなさ」（先頭のコメント）。best_point は、いちばん少ない食い違いの点 */
static float get_cell_cost(int local_x, int local_y, int best_point)
{
  int pattern_count[8] = {0, 0, 0, 0, 0, 0, 0, 0};  /* 見え方ごとの、候補の数 */
  int remaining_count = 0;
  int unvisited_count = 0;
  bool best_may_be_start = false;
  bool any_may_be_start = false;
  for (int i = 0; i < s_candidate_count; i++) {
    const candidate_t *candidate = &s_candidates[i];
    if (!is_remaining(candidate, best_point)) {
      continue;
    }
    remaining_count = remaining_count + 1;

    /* その区画が、候補の位置から見て地図のどこかを求める。小さな地図での「ここからの差」を、
     * 小さな地図での向きが候補の向きと同じになるまで、右へ 90° ずつ回す */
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
    if (!maze_is_inside(x, y)) {
      continue;
    }

    if (x == 0 && y == 0) {
      any_may_be_start = true;
      if (candidate->point == best_point) {
        best_may_be_start = true;
      }
    }
    if (!maze_map_is_visited(x, y)) {
      unvisited_count = unvisited_count + 1;
    }
    int pattern = get_wall_pattern(x, y, enter_dir);
    pattern_count[pattern] = pattern_count[pattern] + 1;
  }

  float cost = s_distance[local_x][local_y];
  if (best_may_be_start) {
    cost = cost + START_BEST_COST;
  }
  if (any_may_be_start) {
    cost = cost + START_ANY_COST;
  }
  /* 同じ見え方の候補どうしは区別できない。見え方ごとの数の 2 乗をたして、候補の数の 2 乗でわる
   * （全部同じ見え方なら 1、ばらばらなほど 0 に近い） */
  float same_pattern_sum = 0.0f;
  for (int i = 0; i < 8; i++) {
    same_pattern_sum = same_pattern_sum + (float)pattern_count[i] * (float)pattern_count[i];
  }
  cost = cost + same_pattern_sum / ((float)remaining_count * (float)remaining_count);
  cost = cost + UNVISITED_COST * (float)unvisited_count / (float)remaining_count;
  return cost;
}

/* 次に進む向きを決める。ACTION_FORWARD・_TURN_LEFT・_TURN_RIGHT・_UTURN のどれか（その向きを向いてから、1 区画進む）。
 * 行っていない区画がもうどこにもなければ ACTION_STOP */
action_t localize_decide_turn(void)
{
  int best = find_best_candidate();
  if (best < 0) {
    return ACTION_STOP;
  }
  search_local_map();
  bool found = false;
  localize_side_t best_side = LOCALIZE_FRONT;
  float best_cost = 0.0f;
  for (int x = 0; x < LOCAL_SIZE; x++) {
    for (int y = 0; y < LOCAL_SIZE; y++) {
      if (s_distance[x][y] < 0 || s_local_visited[x][y]) {
        continue;
      }
      float cost = get_cell_cost(x, y, s_candidates[best].point);
      if (!found || cost < best_cost) {
        found = true;
        best_side = s_first_side[x][y];
        best_cost = cost;
      }
    }
  }
  if (!found) {
    return ACTION_STOP;
  }
  if (best_side == LOCALIZE_LEFT) {
    return ACTION_TURN_LEFT;
  }
  if (best_side == LOCALIZE_RIGHT) {
    return ACTION_TURN_RIGHT;
  }
  if (best_side == LOCALIZE_BACK) {
    return ACTION_UTURN;
  }
  return ACTION_FORWARD;
}

/* ---------------------------------------------------------------------------
 * 動く
 * ------------------------------------------------------------------------- */

/* 機体がその場で向きを変えた。小さな地図と、全部の候補の向きを変える */
void localize_turn(action_t action)
{
  localize_side_t side = LOCALIZE_FRONT;
  if (action == ACTION_TURN_LEFT) {
    side = LOCALIZE_LEFT;
  } else if (action == ACTION_TURN_RIGHT) {
    side = LOCALIZE_RIGHT;
  } else if (action == ACTION_UTURN) {
    side = LOCALIZE_BACK;
  }
  s_local_dir = direction_of_side(s_local_dir, side);
  for (int i = 0; i < s_candidate_count; i++) {
    s_candidates[i].dir = direction_of_side(s_candidates[i].dir, side);
  }
}

/* 機体が 1 区画前へ進んだ。小さな地図の位置と、全部の候補を 1 区画進める。迷路の外に出た候補は消す */
void localize_go_forward(void)
{
  s_local_x = maze_next_x(s_local_x, s_local_dir);
  s_local_y = maze_next_y(s_local_y, s_local_dir);
  s_local_visited[s_local_x][s_local_y] = true;
  for (int i = 0; i < s_candidate_count; i++) {
    candidate_t *candidate = &s_candidates[i];
    if (!candidate->alive) {
      continue;
    }
    int x = maze_next_x(candidate->x, candidate->dir);
    int y = maze_next_y(candidate->y, candidate->dir);
    if (maze_is_inside(x, y)) {
      candidate->x = x;
      candidate->y = y;
    } else {
      candidate->alive = false;
    }
  }
}
