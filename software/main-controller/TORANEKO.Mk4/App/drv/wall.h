/*
 * wall.h
 * 壁センサ（前 HST9-B400 ×2・横 VEMD2023SLX01 ×2、発光 2 組）の AD 値の読み取りと、電池の電圧
 *
 * 20kHz の処理（sys/scheduler.c）が wall_read_adc() を呼ぶたびに、測定が 1 つずつ進む。10 回（0.5ms）で 1 巡する。
 *   回 0：LED を全部消して、4 つの受光の値を測る（まわりの光の分。点けたときの値から引くと、LED の光の分だけが残る）
 *   回 1：組A の LED（左前向き＋右向き）を点けて、4 つの受光の値を測る
 *   回 2：組A を消して待つ（組A の光が受光に残ったまま、組B を測らないように）
 *   回 3：組B の LED（右前向き＋左向き）を点けて、4 つの受光の値を測る
 *   回 4〜9：LED を消したまま（このあいだに制御の処理が動く）
 * 受光の番号：1 = 左前、2 = 右の壁、3 = 左の壁、4 = 右前（Mk3 と同じ番号。どのピンかは wall.c の先頭）
 * 結果は、次に測り終えるまで get の関数で読める。
 */
#ifndef DRV_WALL_H
#define DRV_WALL_H

#include <stdbool.h>
#include <stdint.h>

#define WALL_SENSOR_COUNT 4  /* 受光の数 */

void wall_init(void);
bool wall_read_adc(void);
void wall_abort(void);
void wall_leds_off(void);
bool wall_is_measuring(void);

/* 受光 num（1〜4）の AD 値（0〜4095）。
 * 組A を点けたとき・組B を点けたとき・全部消したとき */
uint16_t wall_get_lit_a(int num);
uint16_t wall_get_lit_b(int num);
uint16_t wall_get_dark(int num);

/* 受光 num（1〜4）の、点けたときの値 − 全部消したときの値（ON−OFF。LED の光の分だけ。まわりの光は引かれる） */
int32_t wall_get_a_minus_dark(int num);
int32_t wall_get_b_minus_dark(int num);

/* 電池の電圧 [V]（測っているのは drv/current.c。Mk3 からの名前を残した） */
float wall_get_battery_v(void);

#endif /* DRV_WALL_H */
