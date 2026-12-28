/*
 * localize.h
 * 自己位置特定：位置も向きもわからない機体が、まわりの壁を見ながら動いて、地図（maze_map）のどこにいるかを見つける
 *
 * 見つけ方は localize.c の先頭のコメント。機体を動かすのは呼ぶ側（sys/localize_test.c）で、ここは計算だけをする。
 *
 * ■ 使い方（機体は、いつも区画のまん中で止まっているとする）
 *   localize_reset(差)            始める。候補を全部の区画 × 4 つの向きに戻す
 *   くり返し：
 *     localize_set_wall(向き, 壁)  今の区画の壁を教える（見た向きだけでよい）
 *     localize_get_pose(&pose)     位置が決まっていれば true。決まっていれば終わり
 *     localize_decide_turn()       次に進む向きを決める（ACTION_STOP なら localize_restart()）
 *     localize_turn(動き)          機体を回したら呼ぶ
 *     localize_fix_front_wall()    回ってみたら前に壁があった（前に「なし」と読みまちがえた）ときに呼ぶ。向きを決め直す
 *     localize_go_forward()        1 区画前へ進んだら呼ぶ
 *
 * このファイルは HAL もモータも使わない。PC 上でもそのまま動く。地図は読むだけで、書きかえない。
 */
#ifndef MAZE_LOCALIZE_H
#define MAZE_LOCALIZE_H

#include <stdbool.h>

#include "maze/maze_map.h"
#include "maze/search.h"

/* 機体から見た向き（今の向きに、右へ 90° を何回足すか） */
typedef enum {
  LOCALIZE_FRONT = 0,
  LOCALIZE_RIGHT = 1,
  LOCALIZE_BACK  = 2,
  LOCALIZE_LEFT  = 3,
} localize_side_t;

/* 位置と向き */
typedef struct {
  int x;
  int y;
  direction_t dir;
} localize_pose_t;

void localize_reset(int margin_walls);
void localize_restart(void);
void localize_set_wall(localize_side_t side, bool wall_seen);
void localize_fix_front_wall(void);
bool localize_get_pose(localize_pose_t *pose);
action_t localize_decide_turn(void);
void localize_turn(action_t action);
void localize_go_forward(void);
int localize_count_candidates(void);

#endif /* MAZE_LOCALIZE_H */
