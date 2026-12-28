/*
 * sim_maze.c
 * PC の試算（sim_unknown_accel.c・sim_localize.c）で使う、本当の迷路。乱数で作るか、test/mazes/ のファイルから読む
 */
#include "sim_maze.h"

#include <stdio.h>

bool sim_wall[MAZE_SIZE][MAZE_SIZE][4];
int sim_size;
int sim_goal_x;
int sim_goal_y;

static unsigned int s_seed;  /* 迷路を作る乱数 */

/* 0〜99 の数。% は範囲を決めるために使う */
int sim_random_percent(unsigned int *seed)
{
  *seed = *seed * 1103515245u + 12345u;
  return (int)((*seed / 65536u) % 100u);
}

/* ---- 迷路を作る ---- */
static void set_true_wall(int x, int y, direction_t dir, bool exist)
{
  sim_wall[x][y][dir] = exist;
  int next_x = maze_next_x(x, dir);
  int next_y = maze_next_y(y, dir);
  if (maze_is_inside(next_x, next_y)) {
    sim_wall[next_x][next_y][maze_turn_back(dir)] = exist;
  }
}

static bool in_size(int x, int y)
{
  return x >= 0 && y >= 0 && x < sim_size && y < sim_size;
}

/* 穴掘り法で作り、壁の 10% を壊す。straight_percent の割合で、前と同じ向きに掘り進む（大きいほどまっすぐが長い） */
void sim_make_maze(int size, unsigned int seed, int straight_percent)
{
  static bool dug[MAZE_SIZE][MAZE_SIZE];
  static int stack_x[MAZE_SIZE * MAZE_SIZE];
  static int stack_y[MAZE_SIZE * MAZE_SIZE];
  static direction_t stack_dir[MAZE_SIZE * MAZE_SIZE];
  sim_size = size;
  s_seed = seed;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      dug[x][y] = false;
      for (int i = 0; i < 4; i++) {
        sim_wall[x][y][i] = true;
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
    direction_t dir = can[sim_random_percent(&s_seed) * can_count / 100];
    if (can_straight && sim_random_percent(&s_seed) < straight_percent) {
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
      if (y + 1 < size && sim_random_percent(&s_seed) < 10) {
        set_true_wall(x, y, DIR_NORTH, false);
      }
      if (x + 1 < size && sim_random_percent(&s_seed) < 10) {
        set_true_wall(x, y, DIR_EAST, false);
      }
    }
  }
  sim_goal_x = size / 2 - 1;
  sim_goal_y = size / 2 - 1;
  set_true_wall(sim_goal_x, sim_goal_y, DIR_NORTH, false);
  set_true_wall(sim_goal_x, sim_goal_y, DIR_EAST, false);
  set_true_wall(sim_goal_x + 1, sim_goal_y + 1, DIR_SOUTH, false);
  set_true_wall(sim_goal_x + 1, sim_goal_y + 1, DIR_WEST, false);
  set_true_wall(0, 0, DIR_EAST, true);
  set_true_wall(0, 0, DIR_NORTH, false);
}

/* test/mazes/ の 32×32 のファイルを読む（形は test_maze.c の load_maze_file() と同じ）。ゴールは G の左下 2×2 とする */
bool sim_load_maze(const char *path)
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
  sim_size = MAZE_SIZE;
  sim_goal_x = MAZE_SIZE;
  sim_goal_y = MAZE_SIZE;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      int row = 2 * (MAZE_SIZE - 1 - y) + 1;
      int col = 4 * x + 2;
      sim_wall[x][y][DIR_NORTH] = (lines[row - 1][col] == '-');
      sim_wall[x][y][DIR_SOUTH] = (lines[row + 1][col] == '-');
      sim_wall[x][y][DIR_WEST] = (lines[row][col - 2] == '|');
      sim_wall[x][y][DIR_EAST] = (lines[row][col + 2] == '|');
      if (lines[row][col] == 'G' && x < sim_goal_x) {
        sim_goal_x = x;
      }
      if (lines[row][col] == 'G' && y < sim_goal_y) {
        sim_goal_y = y;
      }
    }
  }
  return true;
}
