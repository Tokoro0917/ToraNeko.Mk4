/*
 * tof.c
 * 前の距離を測る ToF センサ VL53L4CD（立てる小さな基板の上。I2C のアドレス 0x29。Mk4 で新しく作った）
 *
 * ■ 測り方
 * 光を出して、壁に当たって戻ってくるまでの時間から距離を出す IC。測る・計算するのは全部 IC の中でやるので、
 * マイコンは「測り終わったか」を聞いて、距離 [mm] を読むだけ。1 回測るのに TIMING_BUDGET_MS かかる
 * （長くすると、ばらつきが減る）。
 *
 * ■ 手順（ST のドライバと同じ順番）
 *   tof_init()：IC が起きるのを待つ → 設定の表を全部書く → 1 回測らせて中の調整をさせる → 測る時間を決める → 測り続けさせる
 *   tof_read()：測り終わっていれば、値を読んで「読んだ」と知らせる（知らせると、次に測り終わったのがわかる）
 *
 * ■ 使っているところ
 * 今は、確かめるモード（モード5 No.7 の sys/part_check.c と、No.8・9 の sys/tof_test.c）だけ。
 * 探索ではまだ使わない（No.8・9 で確かめてから決める。docs/next-machine.md の 4）。
 *
 * ■ 元にしたもの
 * 設定の表（DEFAULT_CONFIG）と手順は、ST の VL53L4CD ULD（https://github.com/stm32duino/VL53L4CD の vl53l4cd_api.cpp）から。
 * レジスタの意味は公開されていないので、表の数は変えない。ST のコードの使ってよい条件は、このファイルのいちばん下に載せてある。
 */
#include "drv/tof.h"

#include "drv/i2c_bus.h"
#include "drv/timebase.h"

#define TOF_ADDRESS        0x29
#define TOF_MODEL_ID       0xEBAA  /* VL53L4CD の名前の番号 */
#define TIMING_BUDGET_MS   30      /* 1 回測る時間 [ms]（10〜200） */
#define WAIT_LIMIT_MS      200     /* IC の返事を待つ上限 [ms] */

/* レジスタの番号（ST のドライバの vl53l4cd_api.h） */
#define REG_OSC_FREQUENCY   0x0006
#define REG_VHV_TIMEOUT     0x0008
#define REG_VHV_START       0x000B
#define REG_ALGO            0x0024
#define REG_CONFIG_FIRST    0x002D  /* 設定の表の先頭 */
#define REG_DATA_READY      0x0031  /* 偶数なら、測り終わっている */
#define REG_RANGE_CONFIG_A  0x005E
#define REG_RANGE_CONFIG_B  0x0061
#define REG_INTERMEASUREMENT 0x006C
#define REG_INTERRUPT_CLEAR 0x0086
#define REG_START           0x0087
#define REG_RANGE_STATUS    0x0089
#define REG_SIGNAL_RATE     0x008E
#define REG_DISTANCE        0x0096
#define REG_FIRMWARE_STATUS 0x00E5
#define REG_MODEL_ID        0x010F

#define START_STOP       0x00  /* 止める */
#define START_ONCE       0x40  /* 1 回だけ測る */
#define START_CONTINUOUS 0x21  /* 測り続ける */
#define FIRMWARE_BOOTED  0x03  /* IC が起きた */
#define RAW_STATUS_OK    9     /* 測れたときの状態の番号（ST のドライバの status_rtn の表で 0 = 正しい、になるもの） */

/* 設定の表：レジスタ 0x2D〜0x87 に書く 91 個（I2C を 400kHz で使うので、先頭は 0x00。ST のドライバの説明どおり） */
#define CONFIG_COUNT 91
static const uint8_t DEFAULT_CONFIG[CONFIG_COUNT] = {
  0x00, 0x00, 0x00, 0x11, 0x02, 0x00, 0x02, 0x08,  /* 0x2D から */
  0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,  /* 0x35 から */
  0x00, 0xFF, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00,  /* 0x3D から */
  0x00, 0x20, 0x0B, 0x00, 0x00, 0x02, 0x14, 0x21,  /* 0x45 から */
  0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8,  /* 0x4D から */
  0x00, 0x00, 0x38, 0xFF, 0x01, 0x00, 0x08, 0x00,  /* 0x55 から */
  0x00, 0x01, 0xCC, 0x07, 0x01, 0xF1, 0x05, 0x00,  /* 0x5D から */
  0xA0, 0x00, 0x80, 0x08, 0x38, 0x00, 0x00, 0x00,  /* 0x65 から */
  0x00, 0x0F, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00,  /* 0x6D から */
  0x00, 0x00, 0x01, 0x07, 0x05, 0x06, 0x06, 0x00,  /* 0x75 から */
  0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00,  /* 0x7D から */
  0x01, 0x00, 0x00,  /* 0x85 から */
};

/* 1 バイト書く */
static bool write_1byte(uint16_t reg, uint8_t value)
{
  return i2c_bus_write_reg16(TOF_ADDRESS, reg, &value, 1);
}

/* 2 バイトの数を書く（上の 1 バイトが先） */
static bool write_2bytes(uint16_t reg, uint32_t value)
{
  uint8_t data[2];
  data[0] = value / 256;
  data[1] = value - data[0] * 256;  /* 256 で割った余り */
  return i2c_bus_write_reg16(TOF_ADDRESS, reg, data, 2);
}

/* 1 バイト読む */
static bool read_1byte(uint16_t reg, uint8_t *value)
{
  return i2c_bus_read_reg16(TOF_ADDRESS, reg, value, 1);
}

/* 2 バイトの数を読む（上の 1 バイトが先に来る） */
static bool read_2bytes(uint16_t reg, uint32_t *value)
{
  uint8_t data[2] = {0, 0};
  if (!i2c_bus_read_reg16(TOF_ADDRESS, reg, data, 2)) {
    return false;
  }
  *value = data[0] * 256 + data[1];
  return true;
}

/* IC が起きる（電源が入ってから約 1.2ms）のを待つ */
static bool wait_boot(void)
{
  uint32_t start_ms = timebase_get_ms();
  while (timebase_get_ms() - start_ms < WAIT_LIMIT_MS) {
    uint8_t status = 0;
    if (read_1byte(REG_FIRMWARE_STATUS, &status) && status == FIRMWARE_BOOTED) {
      return true;
    }
    timebase_wait_ms(1);
  }
  return false;
}

/* 測り終わっていれば true。設定の表で「終わったら Low」にしてあるので、いちばん下のビットが 0（= 偶数）なら終わり */
static bool is_data_ready(void)
{
  uint8_t value = 1;
  if (!read_1byte(REG_DATA_READY, &value)) {
    return false;
  }
  return value / 2 * 2 == value;  /* 2 で割って 2 倍して元に戻れば偶数 */
}

/* 測り終わるのを待つ */
static bool wait_data_ready(void)
{
  uint32_t start_ms = timebase_get_ms();
  while (timebase_get_ms() - start_ms < WAIT_LIMIT_MS) {
    if (is_data_ready()) {
      return true;
    }
    timebase_wait_ms(1);
  }
  return false;
}

/* 測る時間 budget_us [µs] を、IC の中の数え方（macro_period_us が 1 回の長さ、scale は A が 16・B が 12）に直して、reg に書く。
 * IC は「0〜255 の数 × 2 の何乗か」の形で受け取るので、255 をこえるあいだ 2 で割り、割った回数を上の 1 バイトに入れる */
static bool write_range_config(uint16_t reg, uint32_t budget_us, uint32_t macro_period_us, uint32_t scale)
{
  uint32_t unit = macro_period_us * scale / 64;
  uint32_t count = (budget_us * 4096 + unit / 2) / unit - 1;  /* unit / 2 を足して、四捨五入する */
  uint32_t halved = 0;
  while (count > 255) {
    count = count / 2;
    halved = halved + 1;
  }
  return write_2bytes(reg, halved * 256 + count);
}

/* 1 回測る時間を TIMING_BUDGET_MS にする（式は ST のドライバの VL53L4CD_SetRangeTiming） */
static bool set_timing(void)
{
  uint32_t osc_frequency = 0;
  if (!read_2bytes(REG_OSC_FREQUENCY, &osc_frequency) || osc_frequency == 0) {
    return false;
  }
  uint32_t macro_period_us = 2304 * (0x40000000 / osc_frequency) / 64;
  const uint8_t no_interval[4] = {0, 0, 0, 0};  /* 測るあいだを空けない（続けて測る） */
  if (!i2c_bus_write_reg16(TOF_ADDRESS, REG_INTERMEASUREMENT, no_interval, 4)) {
    return false;
  }
  uint32_t budget_us = TIMING_BUDGET_MS * 1000 - 2500;  /* 2500µs は、IC が準備に使う時間 */
  if (!write_range_config(REG_RANGE_CONFIG_A, budget_us, macro_period_us, 16)) {
    return false;
  }
  return write_range_config(REG_RANGE_CONFIG_B, budget_us, macro_period_us, 12);
}

/* 電源を入れたあとの 1 回目の測定をさせる（IC の中の電圧の調整）。そのあと、次からの調整を短くする */
static bool first_calibration(void)
{
  if (!write_1byte(REG_START, START_ONCE)) {
    return false;
  }
  if (!wait_data_ready()) {
    return false;
  }
  if (!write_1byte(REG_INTERRUPT_CLEAR, 1)) {
    return false;
  }
  if (!write_1byte(REG_START, START_STOP)) {
    return false;
  }
  if (!write_1byte(REG_VHV_TIMEOUT, 0x09)) {
    return false;
  }
  if (!write_1byte(REG_VHV_START, 0)) {
    return false;
  }
  return write_2bytes(REG_ALGO, 0x0500);
}

/* VL53L4CD を使えるようにして、測り続けさせる（約 50ms かかる）。つながっていなければ false。
 * メインの処理から呼ぶ。もう一度呼ぶと、始めからやり直す */
bool tof_init(void)
{
  uint32_t model_id = 0;
  if (!read_2bytes(REG_MODEL_ID, &model_id) || model_id != TOF_MODEL_ID) {
    return false;
  }
  if (!wait_boot()) {
    return false;
  }
  if (!i2c_bus_write_reg16(TOF_ADDRESS, REG_CONFIG_FIRST, DEFAULT_CONFIG, CONFIG_COUNT)) {
    return false;
  }
  if (!first_calibration()) {
    return false;
  }
  if (!set_timing()) {
    return false;
  }
  return write_1byte(REG_START, START_CONTINUOUS);
}

/* 新しく測り終わっていれば、値を result に入れて true を返す。まだなら false（result は変えない） */
bool tof_read(tof_result_t *result)
{
  if (!is_data_ready()) {
    return false;
  }
  uint8_t status = 0;
  uint32_t distance_mm = 0;
  uint32_t signal_rate = 0;
  if (!read_1byte(REG_RANGE_STATUS, &status)) {
    return false;
  }
  if (!read_2bytes(REG_DISTANCE, &distance_mm)) {
    return false;
  }
  if (!read_2bytes(REG_SIGNAL_RATE, &signal_rate)) {
    return false;
  }
  if (!write_1byte(REG_INTERRUPT_CLEAR, 1)) {
    return false;
  }
  result->raw_status = status - status / 32 * 32;  /* 下の 5 ビット（32 で割った余り）だけが状態の番号 */
  result->is_valid = false;
  if (result->raw_status == RAW_STATUS_OK) {
    result->is_valid = true;
  }
  result->distance_mm = distance_mm;
  result->signal_kcps = signal_rate * 8;
  return true;
}

/* 測るのをやめる */
void tof_stop(void)
{
  write_1byte(REG_START, START_STOP);
}

/*
 * 元にした ST のコード（VL53L4CD ULD）の使ってよい条件：
 *
 * COPYRIGHT(c) 2021 STMicroelectronics
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *   2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *   3. Neither the name of STMicroelectronics nor the names of its contributors
 *      may be used to endorse or promote products derived from this software
 *      without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
