/*
 * tof.h
 * 前の距離を測る ToF センサ VL53L4CD（中身は tof.c）。I2C を使うので、メインの処理からだけ呼ぶ
 */
#ifndef DRV_TOF_H
#define DRV_TOF_H

#include <stdbool.h>
#include <stdint.h>

/* 1 回測った結果 */
typedef struct {
  bool is_valid;         /* ちゃんと測れたら true（false のときは distance_mm を使わない） */
  uint8_t raw_status;    /* IC が返す状態の番号（9 なら測れた。ほかは、戻る光が弱い・遠すぎるなど） */
  uint32_t distance_mm;  /* 距離 [mm] */
  uint32_t signal_kcps;  /* 戻ってきた光の強さ（大きいほどよく見えている） */
} tof_result_t;

bool tof_init(void);
bool tof_read(tof_result_t *result);
void tof_stop(void);

#endif /* DRV_TOF_H */
