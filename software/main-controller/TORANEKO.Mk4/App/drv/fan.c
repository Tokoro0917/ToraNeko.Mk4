/*
 * fan.c
 * 吸引ファン（モーター CL-0614-10250-7）の電源、昇降圧 IC MP8859（立てる小さな基板の上。I2C のアドレス 0x60）
 *
 * ■ Mk3 とのちがい
 * Mk3 は電池の電圧を PWM で細かく切ってファンにかけていた（電池より高い電圧は出せない）。Mk4 は MP8859 が
 * 電池から決めた電圧を作る。電池の電圧が下がっても、出る電圧は変わらないので、制御周期ごとの計算し直しは要らない。
 *
 * ■ MP8859 への命令（データシート Rev 1.0 の I2C REGISTER MAP）
 *   0x00 VOUT_L ・0x01 VOUT_H：電圧。10mV を 1 とした 11 ビットの数。H に「数 ÷ 8」、L に「8 で割った余り」を書く
 *   0x02 VOUT_GO ：1 を書くと、VOUT の電圧に変わり始める（1ms に 1V の速さ）
 *   0x03 IOUT_LIM：電流の上限。50mA を 1 とした数
 *   0x04 CTL1    ：いちばん上のビットが出力の ON・OFF。ほかは出荷時の設定のまま（ON = 0xF0、OFF = 0x70）
 *   0x09 STATUS  ：128 の位 = 出力の電圧が正しい、64 = 熱すぎて止まった、32 = 熱い、16 = 電流の上限に当たっている
 *
 * ■ 回し始める流れ（docs/next-machine.md の MP8859 の「動かし方」）
 *   1. EN のピン（PB5）を High にする。MP8859 が目を覚まし、出荷時の設定の 5V で出力を始めようとする（約 0.9ms かけて上がる）
 *   2. I2C が使えるようになったらすぐ、CTL1 で出力を OFF にする（一瞬だけ電圧が出るが、ファンが回り出す前に止まる）
 *   3. 電流の上限と電圧を書いてから、CTL1 で出力を ON にする
 * EN を Low にすると、I2C も止まり、約 55ms あとに設定も出荷時に戻るので、次に回すときはまた 1 から始める。
 *
 * ■ 止める
 * fan_stop() は EN を Low にするだけ。I2C を使わないので、割り込みの中（フェイルセーフ）からでもすぐ止められる。
 * メインの処理が fan_set_voltage() で I2C を使っている途中に、割り込みが fan_stop() を呼ぶことがある。そのまま続けると
 * また回し始めてしまうので、止めた回数（s_stop_count）が始めと変わっていたら、最後にもう一度 EN を Low にする。
 *
 * ■ 上限（Mk3 から）
 * ファンのモーター CL-0614-10250-7 の定格は DC 3.7V（止めたときの電流 1A 以下）。Mk3 で 2026-12-19 に、作者の指示で上限を
 * 7.5V（定格の約 2 倍。発熱は約 4.1 倍）にしたので、同じにする。続けて何回も回さない。熱くなったり、変なにおい・音が
 * したりしたら止める。MP8859 は電池より高い電圧も作れるので、この上限がないと 20V まで出てしまう。
 * 2026-12-28 に、吸引の目標 500g（計算では 12.9〜15.9V）を確かめるため、モード6 No.8 のテストだけが使う
 * fan_set_voltage_high_test() を足した（はじめの上限は 14V）。走るとき（fan_set_voltage()）の上限は 7.5V のまま。
 * 2026-12-30 に、羽根を φ15 にしたので、テストの上限を 14V → 12V に下げた。φ15 は 14.3 万 rpm までにしたい［案］が、
 * スカートがよく閉じていると、12V で約 14.4 万、14V では約 16.7 万 rpm まで上がる計算のため。
 */
#include "drv/fan.h"

#include "drv/i2c_bus.h"
#include "drv/irq.h"
#include "drv/timebase.h"
#include "main.h"

#define FAN_LIMIT_V     7.5f  /* ファンにかける電圧の上限 [V]（先頭のコメント） */
#define FAN_HIGH_TEST_LIMIT_V 12.0f  /* 高い電圧のテスト（モード6 No.8）だけの上限 [V] */
#define FAN_MIN_V       1.0f  /* MP8859 が出せるいちばん低い電圧 [V]。これより低く言われたら 1V にする */
/* 電流の上限 [A]（ファンが詰まって止まったときに、線とモーターを守る）。2026-12-28 に 1.5 → 1.0 にした。
 * 作者：「吸引ファンはなるべく電流を流したくない」。φ15 の羽根は、500g で 0.2〜0.7A の見積もり（スカートの漏れで変わる）。漏れが多いと 1.0A では 500g に届かないが、羽根とモーターを守るため、1.0A までにする */
#define FAN_CURRENT_LIMIT_A 1.0f

#define MP8859_ADDRESS  0x60
#define REG_VOUT_L      0x00
#define REG_VOUT_H      0x01
#define REG_VOUT_GO     0x02
#define REG_IOUT_LIM    0x03
#define REG_CTL1        0x04
#define REG_STATUS      0x09
#define VOUT_GO_START   0x01  /* VOUT の電圧に変わり始める */
#define CTL1_OUTPUT_OFF 0x70
#define CTL1_OUTPUT_ON  0xF0

#define WAKE_LIMIT_US   10000 /* EN を High にしたあと、返事を待つ上限 [µs]（長く待つと、5V のままファンが回ってしまう） */

/* 割り込みの中（fan_stop()）でも書き換える値（volatile の理由は sys/scheduler.c の先頭のコメント） */
static volatile float s_target_v = 0.0f;       /* 今かけている電圧 [V]。0 なら止まっている */
static volatile uint32_t s_stop_count = 0;     /* fan_stop() が呼ばれた回数 */
static bool s_error = false;                   /* 最後の fan_set_voltage() がうまくいかなかったら true */

/* MP8859 のレジスタ reg に value を書く */
static bool write_reg(uint8_t reg, uint8_t value)
{
  return i2c_bus_write_reg8(MP8859_ADDRESS, reg, value);
}

/* EN のピンを High（動かす）・Low（止める）にする */
static void set_enable_pin(bool on)
{
  if (on) {
    HAL_GPIO_WritePin(FAN_EN_GPIO_Port, FAN_EN_Pin, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(FAN_EN_GPIO_Port, FAN_EN_Pin, GPIO_PIN_RESET);
  }
}

/* 起動時に 1 回だけ呼ぶ。止めておく */
void fan_init(void)
{
  fan_stop();
}

/* 電圧 voltage_v を書いて、その電圧に変わり始めさせる */
static bool write_voltage(float voltage_v)
{
  int number = (int)(voltage_v * 100.0f + 0.5f);  /* 10mV を 1 とした数。0.5 を足して四捨五入する。(int) は小数を切り捨てる */
  int high = number / 8;
  int low = number - high * 8;  /* 8 で割った余り */
  if (!write_reg(REG_VOUT_L, low)) {
    return false;
  }
  if (!write_reg(REG_VOUT_H, high)) {
    return false;
  }
  return write_reg(REG_VOUT_GO, VOUT_GO_START);
}

/* EN を High にして、MP8859 が返事をしたらすぐ、出力を OFF にする（先頭のコメントの 1・2） */
static bool wake_up(void)
{
  set_enable_pin(true);
  uint32_t start_us = timebase_get_us();
  while (timebase_get_us() - start_us < WAKE_LIMIT_US) {
    if (write_reg(REG_CTL1, CTL1_OUTPUT_OFF)) {
      return true;
    }
  }
  return false;
}

/* 止まっている MP8859 を起こして、voltage_v [V] で出力を始める（先頭のコメントの 1〜3） */
static bool start_output(float voltage_v)
{
  if (!wake_up()) {
    return false;
  }
  if (!write_reg(REG_IOUT_LIM, (uint8_t)(FAN_CURRENT_LIMIT_A / 0.05f + 0.5f))) {
    return false;
  }
  if (!write_voltage(voltage_v)) {
    return false;
  }
  return write_reg(REG_CTL1, CTL1_OUTPUT_ON);
}

/* ファンにかける電圧を決める [V]。0 で止まる。上限 limit_v より高くはしない。
 * MP8859 が返事をしなければ、止めて fan_has_error() を true にする（fan_get_voltage() も 0 になる） */
static void set_voltage_with_limit(float voltage_v, float limit_v)
{
  if (!(voltage_v > 0.0f)) {  /* 0 以下のとき。NaN（計算できなかった値）のときも、ここで止める */
    fan_stop();
    return;
  }
  if (voltage_v < FAN_MIN_V) {
    voltage_v = FAN_MIN_V;
  }
  if (voltage_v > limit_v) {
    voltage_v = limit_v;
  }

  uint32_t stop_count_at_start = s_stop_count;
  bool ok = false;
  if (s_target_v > 0.0f) {
    ok = write_voltage(voltage_v);   /* もう回っている：電圧だけ変える */
  } else {
    ok = start_output(voltage_v);
  }

  /* 終わったところで、途中で fan_stop() が呼ばれていないかを見る。見てから s_target_v に書くまでのあいだに
   * 割り込みが入らないように、割り込みを止めておく（数命令だけ） */
  irq_disable();
  if (s_stop_count != stop_count_at_start) {
    set_enable_pin(false);  /* 途中で止められた。起こしてしまったかもしれないので、もう一度止める */
  } else if (!ok) {
    set_enable_pin(false);
    s_target_v = 0.0f;
    s_error = true;
  } else {
    s_target_v = voltage_v;
    s_error = false;
  }
  irq_enable();
}

/* ファンにかける電圧を決める [V]。ふつうはこれを使う（上限 7.5V） */
void fan_set_voltage(float voltage_v)
{
  set_voltage_with_limit(voltage_v, FAN_LIMIT_V);
}

/* 高い電圧のテスト（モード6 No.8）だけが使う（上限 12V）。走る動きでは使わない */
void fan_set_voltage_high_test(float voltage_v)
{
  set_voltage_with_limit(voltage_v, FAN_HIGH_TEST_LIMIT_V);
}

/* ファンを止める（EN を Low にするだけ。割り込みの中からも呼べる） */
void fan_stop(void)
{
  set_enable_pin(false);
  s_target_v = 0.0f;
  s_stop_count = s_stop_count + 1;
}

/* 今かけている電圧 [V]（0 なら止まっている） */
float fan_get_voltage(void)
{
  return s_target_v;
}

/* MP8859 が返事をしなかったら true */
bool fan_has_error(void)
{
  return s_error;
}

/* MP8859 の状態のレジスタを読む。止まっている（EN が Low）ときは、I2C も止まっているので読めない */
bool fan_read_status(uint8_t *status)
{
  if (s_target_v <= 0.0f) {
    return false;
  }
  return i2c_bus_read_reg8(MP8859_ADDRESS, REG_STATUS, status);
}
