/*
 * current.h
 * 左右のモーターの電流と、電池の電圧の読み取り（ADC2。Mk4 で新しく作った）
 *
 * 20kHz の処理（sys/scheduler.c）が current_read_adc() を呼んで値を読む。ほかからは get の関数で読む。
 * 電流は + が「機体が前に進む向きにモーターが回そうとしている」向き。
 */
#ifndef DRV_CURRENT_H
#define DRV_CURRENT_H

#include <stdbool.h>
#include <stdint.h>

void current_init(void);
void current_read_adc(void);

/* 0A のときの値を測り直す（モーターを止めているときに呼ぶ。約 0.1 秒かかる）・測り終わったか */
void current_start_zero_measure(void);
bool current_is_zero_ready(void);

/* モーターの電流 [A]（約 5ms でならした値） */
float current_get_left_a(void);
float current_get_right_a(void);

/* 電池の電圧 [V]（約 5ms でならした値） */
float current_get_battery_v(void);

#endif /* DRV_CURRENT_H */
