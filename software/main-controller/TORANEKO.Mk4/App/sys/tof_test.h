/*
 * tof_test.h
 * 走りながら ToF センサの値を確かめるテスト（モード5 No.8・9。中身は tof_test.c）
 */
#ifndef SYS_TOF_TEST_H
#define SYS_TOF_TEST_H

/* 測った値を、本当の壁の位置とくらべて数えたもの（TOF_TEST_SIGHT_MM より近いときの分だけ） */
typedef struct {
  int total;    /* 数えた回数 */
  int good;     /* 壁のある境目を、正しく当てた回数 */
  int far;      /* 本当より 1 つ以上遠いとまちがえた回数（「壁なし」のまちがい。0 でないと、未知区間加速に使えない） */
  int near;     /* 本当より 1 つ以上近いとまちがえた回数（むだに遅くなるだけで、ぶつからない） */
  int unknown;  /* 測れなかった回数（わからないので速くしないだけで、ぶつからない） */
} tof_test_summary_t;

void tof_test_run(int number);
void tof_test_print(void);
void tof_test_forget(void);
tof_test_summary_t tof_test_get_summary(void);

#endif /* SYS_TOF_TEST_H */
