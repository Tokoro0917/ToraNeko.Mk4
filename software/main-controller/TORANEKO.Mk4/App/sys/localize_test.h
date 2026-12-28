/*
 * localize_test.h
 * 自己位置特定の試し（モード5 No.10）。くわしくは localize_test.c の先頭のコメント
 */
#ifndef SYS_LOCALIZE_TEST_H
#define SYS_LOCALIZE_TEST_H

#include "maze/localize.h"

/* 結果 */
typedef enum {
  LOCALIZE_RESULT_NONE,       /* まだ走らせていない */
  LOCALIZE_RESULT_FOUND,      /* 位置が決まった */
  LOCALIZE_RESULT_NOT_FOUND,  /* 決めた区画の数だけ走っても、決まらなかった */
  LOCALIZE_RESULT_FAILSAFE,   /* フェイルセーフで止まった */
  LOCALIZE_RESULT_CANNOT_RUN, /* 走れない（地図がない、または、置いたときに前に壁がある） */
} localize_result_t;

void localize_test_run(void);
void localize_test_print(void);
void localize_test_forget(void);
localize_result_t localize_test_get_result(localize_pose_t *pose);

#endif /* SYS_LOCALIZE_TEST_H */
