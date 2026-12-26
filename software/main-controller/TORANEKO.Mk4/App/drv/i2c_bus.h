/*
 * i2c_bus.h
 * I2C1（PB8 = SCL、PB9 = SDA、400kHz）で、つないだ IC のレジスタを読む・書く（Mk4 で新しく作った）
 *
 * つないでいるのは、吸引ファンの電源 MP8859（drv/fan.c）と、ToF センサ VL53L4CD（drv/tof.c）。
 * 読み書きが終わるまで待つ（1 バイトで約 0.1ms）ので、メインの処理からだけ呼ぶ。割り込みの中からは呼ばない。
 * うまくいったら true、IC が返事をしないときなどは false を返す。
 *
 * レジスタの番号は、IC によって 1 バイト（MP8859）と 2 バイト（VL53L4CD）がある。関数を分けてある。
 */
#ifndef DRV_I2C_BUS_H
#define DRV_I2C_BUS_H

#include <stdbool.h>
#include <stdint.h>

/* レジスタの番号が 1 バイトの IC */
bool i2c_bus_write_reg8(uint8_t address, uint8_t reg, uint8_t value);
bool i2c_bus_read_reg8(uint8_t address, uint8_t reg, uint8_t *value);

/* レジスタの番号が 2 バイトの IC。data の length バイトを、reg から順に書く・読む */
bool i2c_bus_write_reg16(uint8_t address, uint16_t reg, const uint8_t data[], int length);
bool i2c_bus_read_reg16(uint8_t address, uint16_t reg, uint8_t data[], int length);

#endif /* DRV_I2C_BUS_H */
