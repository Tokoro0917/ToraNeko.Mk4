/*
 * sim_maze.h
 * PC の試算で使う、本当の迷路（機体が覚えている地図は maze/maze_map.c。それとは別のもの）
 */
#ifndef SIM_MAZE_H
#define SIM_MAZE_H

#include <stdbool.h>

#include "maze/maze_map.h"

extern bool sim_wall[MAZE_SIZE][MAZE_SIZE][4];  /* 本当の壁。sim_wall[x][y][向き] */
extern int sim_size;                            /* 迷路の大きさ（16 か 32） */
extern int sim_goal_x;                          /* ゴール（2×2）の左下 */
extern int sim_goal_y;

int sim_random_percent(unsigned int *seed);
void sim_make_maze(int size, unsigned int seed, int straight_percent);
bool sim_load_maze(const char *path);

#endif /* SIM_MAZE_H */
