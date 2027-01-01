/*
 * flash_memory.h
 * Flash の保存場所を消す・書く・読む（HAL の Flash の関数を使うのはここだけ）
 *
 * 何をどの順番で書くか（迷路やゴールの形）は sys/flash.c が決める。ここは、決められた場所に
 * 4 バイトの数（語）を 1 つずつ書く・読むだけ。
 *
 * ■ 保存場所
 * STM32H562RG の Flash（1MB）は、512KB ずつの 2 つのバンクに分かれている。プログラムはバンク 1（0x08000000〜）、
 * 保存はバンク 2（0x08080000〜）に置く。プログラムがバンク 1 に入りきらないときは、リンカがビルドを失敗させるので
 * （STM32H562RGVX_FLASH.ld の LENGTH = 512K）、保存場所と重なることはない。
 *   FLASH_AREA_GOAL  0x08080000〜 128KB：ゴールの位置、会場ごとの感度の倍率、壁制御の目標、大会の迷路の大きさ
 *   FLASH_AREA_MAZE  0x080A0000〜 128KB：迷路
 * ゴールと迷路を別の場所に分けておくと、片方を保存するときに、もう片方を消さずに済む。
 *
 * ■ H562 の Flash の性質（Mk3 の F411 とのちがい）
 *   - 消す単位（セクタ）は 8KB。1 つ約 2ms で消える（F411 は 128KB で 1〜2 秒だった）
 *   - バンク 2 を消す・書くあいだも、バンク 1 のプログラムは止まらない
 *   - 書く単位が 16 バイト。4 バイトの語 1 つに 16 バイトを使い、残りの 12 バイトは空けておく
 *     （そのかわり、sys/flash.c は Mk3 と同じ書き方のままでよい）
 *   - 消すと、どの語も 0xFFFFFFFF になる。書けるのは、消したあとの場所に 1 回だけ
 */
#ifndef DRV_FLASH_MEMORY_H
#define DRV_FLASH_MEMORY_H

#include <stdbool.h>
#include <stdint.h>

/* 保存場所 */
typedef enum {
  FLASH_AREA_GOAL = 0,  /* ゴールの位置など */
  FLASH_AREA_MAZE = 1,  /* 迷路 */
} flash_area_t;

/* 1 つの保存場所に入る語（4 バイト）の数。128KB ÷ 16 バイト（32×32 の迷路は 5123 語なので、十分に入る） */
#define FLASH_AREA_WORD_COUNT 8192

/* 消したあとの語の値 */
#define FLASH_ERASED_WORD 0xFFFFFFFF

bool flash_memory_erase(flash_area_t area);
bool flash_memory_write_word(flash_area_t area, int index, uint32_t value);
uint32_t flash_memory_read_word(flash_area_t area, int index);

/* NMI の割り込み（Core/Src/stm32h5xx_it.c）から呼ぶ（説明は flash_memory.c の「読めない所」） */
bool flash_memory_take_ecc_error(void);

#endif /* DRV_FLASH_MEMORY_H */
