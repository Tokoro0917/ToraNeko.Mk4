/*
 * led.h
 * 表示 LED（LED1〜LED7）と、BLE の状態の LED の点灯・消灯
 */
#ifndef DRV_LED_H
#define DRV_LED_H

#include <stdbool.h>
#include <stdint.h>

#define LED_COUNT 7  /* 表示 LED の個数 */

void led_init(void);
void led_set(uint8_t num, bool on);
void led_all_off(void);
void led_set_ble(bool on);

#endif /* DRV_LED_H */
