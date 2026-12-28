/*
 * fan.h
 * 吸引ファン（中身は fan.c）。昇降圧の電源 IC MP8859 が作る電圧 [V] で強さを決める（電池の電圧が変わっても同じになる）
 *
 * fan_stop()・fan_get_voltage() は、割り込みの中からも呼べる。ほかは I2C を使うので、メインの処理からだけ呼ぶ。
 */
#ifndef DRV_FAN_H
#define DRV_FAN_H

#include <stdbool.h>
#include <stdint.h>

void fan_init(void);
void fan_set_voltage(float voltage_v);
void fan_set_voltage_high_test(float voltage_v);  /* モード6 No.8 だけが使う（上限 14V） */
void fan_stop(void);
float fan_get_voltage(void);

/* MP8859 が返事をしなかった・思った状態にならなかったら true（次に fan_set_voltage() がうまくいくと false に戻る） */
bool fan_has_error(void);

/* MP8859 の状態のレジスタ（意味は fan.c の先頭）。読めなければ false */
bool fan_read_status(uint8_t *status);

#endif /* DRV_FAN_H */
