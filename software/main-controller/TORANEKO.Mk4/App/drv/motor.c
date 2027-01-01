/*
 * motor.c
 * 走行モーターの出力（MP6551 ×2、TIM1 の PWM）
 *
 * ■ PWM
 * TIM1 は 0 → 1200 → 0 と行ったり来たりしながら数える（センターアライン。Core/Src/tim.c）。1 往復が 10µs = 100kHz（Mk3 と同じ）。
 * 比べる数（CCR）より小さいあいだ High、それ以外は Low を出す（PWM1 モード）。Low は、いつも 1200 のところを
 * まん中にして出る。CCR を 1200 より大きくすると、ずっと High になる。
 * TIM1 は、PWM 5 回ごと（20kHz）に、壁センサと電流を測る合図も出す（drv/wall.c・drv/current.c）。
 * なので motor_init() を呼ぶまでは、壁センサも電池の電圧も測れない。
 *
 * ■ MP6551 への出し方（KOGUMA の motor.c と同じ）
 * 1 つのモーターに入力が 2 本（IN1・IN2）あり、次のように動く。
 *   IN1 = High、IN2 = High：ブレーキ（モーターの両端をつなぐ）
 *   IN1 = Low、 IN2 = High：一方向に回す
 *   IN1 = High、IN2 = Low ：反対向きに回す
 * 片方を High のままにして、もう片方を「Low の時間の割合 = かけたい電圧 ÷ 電池の電圧」で PWM する。
 * Low でないあいだはブレーキになる（減速がなめらかになる）。
 *
 * ■ ピン
 *   左：IN1 = PA8（CH1）、IN2 = PA9（CH2）
 *   右：IN1 = PA10（CH3）、IN2 = PA11（CH4）
 *
 * ■ 向き
 * どちら向きが「機体が前に進む向き」かは、モーターの配線で決まる。前に進むときに + になるように、
 * MOTOR_*_SIGN（config/robot_params.h。電流の向きにも使うので、そこに置いた）で合わせる。
 */
#include "drv/motor.h"

#include "config/robot_params.h"
#include "drv/wall.h"
#include "main.h"
#include "tim.h"

#define PWM_PERIOD       1200               /* TIM1 が数える山の高さ（CubeMX の設定の Period。Core/Src/tim.c） */
#define PWM_ALWAYS_HIGH  (PWM_PERIOD + 1)   /* ずっと High にするときの CCR（山の高さと同じだと、いちばん上で一瞬 Low になるかもしれない） */
/* モーターにかける電圧の上限 [V]。はじめはモーター（NFP-D0812-1-3.7）の定格の 3.7V にしていたが、2026-11-04 に
 * 作者と決めて 6.0V に上げた（加速度テストの 18000mm/s² で 4.9V を求めていて、上限で抑えられていた。
 * 800mm/s の大回り 90° は 2.2V までで、上限には当たっていない）。定格より上なので、長くかけ続けるとモーターが熱くなる。かかるのは加速・減速や
 * 曲がり始めの短いあいだだけ。2 セルの電池の下限 7.5V（config/robot_params.h の BATTERY_LOW_2S_V）でも、PWM の割合は 8 割で足りる。
 * 3 セルでも、かける電圧の上限は同じ 6V（電池の電圧で割って PWM の割合を決めるので、割合が小さくなるだけ）。
 * 3 セルの分だけ速くするには、モーターの熱を実機で見てから、この上限を上げる */
#define MOTOR_LIMIT_V    6.0f
#define BATTERY_MIN_V    5.0f  /* 電池の電圧がこれより低く読めたら回さない（まだ測れていない、など） */

/* 起動時に 1 回だけ呼ぶ。4 本とも High（ブレーキ）にしてから、PWM を出し始める。
 * ここから、壁センサと電流を測る合図も出始めるので、wall_init()・current_init() のあとに呼ぶ */
void motor_init(void)
{
  /* デバッガで止めたとき（ブレークポイント）は TIM1 も止める HAL の命令。止めないと、最後の出力のままモーターが回り続ける */
  __HAL_DBGMCU_FREEZE_TIM1();
  motor_stop();
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
}

/* 電圧 voltage_v を、PWM で Low にする数（0〜PWM_PERIOD）に直す。上限を超えないようにする。
 * CCR は PWM_ALWAYS_HIGH からこの数を引いたものにする（0 ならずっと High） */
static int voltage_to_low_count(float voltage_v, float battery_v)
{
  if (voltage_v > MOTOR_LIMIT_V) {
    voltage_v = MOTOR_LIMIT_V;
  }
  int count = voltage_v / battery_v * PWM_PERIOD + 0.5f;  /* 0.5 を足して、四捨五入する */
  if (count > PWM_PERIOD) {
    count = PWM_PERIOD;
  }
  return count;
}

/* 1 つのモーターの 2 本の入力に出す。voltage_v が + なら IN1 側、- なら IN2 側を PWM する */
static void set_one_motor(uint32_t in1_channel, uint32_t in2_channel, float voltage_v, float battery_v)
{
  if (voltage_v >= 0.0f) {
    int low_count = voltage_to_low_count(voltage_v, battery_v);
    __HAL_TIM_SET_COMPARE(&htim1, in1_channel, PWM_ALWAYS_HIGH - low_count);
    __HAL_TIM_SET_COMPARE(&htim1, in2_channel, PWM_ALWAYS_HIGH);
  } else {
    int low_count = voltage_to_low_count(-voltage_v, battery_v);
    __HAL_TIM_SET_COMPARE(&htim1, in1_channel, PWM_ALWAYS_HIGH);
    __HAL_TIM_SET_COMPARE(&htim1, in2_channel, PWM_ALWAYS_HIGH - low_count);
  }
}

/* 左右のモーターに電圧をかける [V]。+ が前に進む向き。電池の電圧が変わっても同じ電圧になるように、
 * 今の電池の電圧で割って PWM の割合を決める */
void motor_set_voltage(float left_v, float right_v)
{
  /* NaN（計算できなかった値）は、どの数とくらべても false になり、上限で抑える処理をすり抜ける。
   * NaN を整数にするのは C では決まっていない動きなので、止める（NaN は自分と等しくない数。2026-12-14） */
  if (left_v != left_v || right_v != right_v) {
    motor_stop();
    return;
  }
  float battery_v = wall_get_battery_v();
  if (battery_v < BATTERY_MIN_V) {
    motor_stop();
    return;
  }
  set_one_motor(TIM_CHANNEL_1, TIM_CHANNEL_2, MOTOR_LEFT_SIGN * left_v, battery_v);
  set_one_motor(TIM_CHANNEL_3, TIM_CHANNEL_4, MOTOR_RIGHT_SIGN * right_v, battery_v);
}

/* モーターを止める（4 本とも High にして、ブレーキをかける） */
void motor_stop(void)
{
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_ALWAYS_HIGH);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, PWM_ALWAYS_HIGH);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, PWM_ALWAYS_HIGH);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, PWM_ALWAYS_HIGH);
}

/* 故障（HardFault など）で止まるときに呼ぶ。TIM1 の初期化の前（htim1 の中身が空）なら、まだ出力が出ていないので何もしない */
void motor_emergency_off(void)
{
  if (htim1.Instance != NULL) {
    motor_stop();
  }
}
