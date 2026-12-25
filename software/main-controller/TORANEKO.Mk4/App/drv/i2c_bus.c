/*
 * i2c_bus.c
 * I2C1 で、つないだ IC のレジスタを読む・書く（使い方は i2c_bus.h）
 *
 * ■ I2C とは
 * 2 本の線（SCL = クロック、SDA = データ）に、いくつもの IC をつなげる通信。はじめに「どの IC と話すか」（アドレス）を送り、
 * その IC が返事（ACK）をしたら、レジスタの番号と中身をやり取りする。HAL の HAL_I2C_Mem_Write・HAL_I2C_Mem_Read が
 * この流れをまとめてやってくれる（Mem は、IC の中のレジスタを「番号の付いたメモリ」と見る、の意味）。
 *
 * ■ アドレス
 * データシートのアドレスは 7 ビット（MP8859 は 0x60、VL53L4CD は 0x29）。HAL は、これを 2 倍した数で渡す決まり
 * （いちばん下の 1 ビットを「読む・書く」の印に使うため）。
 *
 * ■ うまくいかないとき
 * 線がつながっていない・IC に電源が入っていないと、返事がないので、すぐに false で戻る。
 * 途中で止まったときは TIMEOUT_MS であきらめる。どちらのときも、次に使えるように I2C1 を初期化し直しておく。
 */
#include "drv/i2c_bus.h"

#include "i2c.h"

#define TIMEOUT_MS 5  /* 1 回のやり取りを待つ上限 [ms]（91 バイト書いても約 2.2ms） */

/* うまくいったかを true・false で返す。だめだったら、I2C1 を初期化し直す */
static bool finish(HAL_StatusTypeDef status)
{
  if (status == HAL_OK) {
    return true;
  }
  HAL_I2C_DeInit(&hi2c1);
  MX_I2C1_Init();
  return false;
}

/* address の IC の、レジスタ reg（1 バイトの番号）に value を書く */
bool i2c_bus_write_reg8(uint8_t address, uint8_t reg, uint8_t value)
{
  return finish(HAL_I2C_Mem_Write(&hi2c1, address * 2, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, TIMEOUT_MS));
}

/* address の IC の、レジスタ reg（1 バイトの番号）を読んで value に入れる */
bool i2c_bus_read_reg8(uint8_t address, uint8_t reg, uint8_t *value)
{
  return finish(HAL_I2C_Mem_Read(&hi2c1, address * 2, reg, I2C_MEMADD_SIZE_8BIT, value, 1, TIMEOUT_MS));
}

/* address の IC の、レジスタ reg（2 バイトの番号）から順に、data の length バイトを書く */
bool i2c_bus_write_reg16(uint8_t address, uint16_t reg, const uint8_t data[], int length)
{
  /* HAL の関数は、書くだけのときも「書き換えてもよい配列」として受け取る決まりなので、(uint8_t *) を付けて渡す（書き換えられはしない） */
  return finish(HAL_I2C_Mem_Write(&hi2c1, address * 2, reg, I2C_MEMADD_SIZE_16BIT, (uint8_t *)data, length, TIMEOUT_MS));
}

/* address の IC の、レジスタ reg（2 バイトの番号）から順に、length バイトを読んで data に入れる */
bool i2c_bus_read_reg16(uint8_t address, uint16_t reg, uint8_t data[], int length)
{
  return finish(HAL_I2C_Mem_Read(&hi2c1, address * 2, reg, I2C_MEMADD_SIZE_16BIT, data, length, TIMEOUT_MS));
}
