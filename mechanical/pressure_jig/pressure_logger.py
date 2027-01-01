# 負圧を測って、吸う力 [g] に直して出すプログラム（Raspberry Pi Pico H の MicroPython 用）
#
# センサ：秋月の AE-LPS25HB（気圧センサ LPS25HB）。板の裏の箱に入れて、スカートの中の気圧を読む。
# つなぎ方：センサの 1 番と 5 番 → Pico の 3V3、4 番と 8 番 → GND、2 番 → GP5、3 番 → GP4
#
# 使い方：ファンを止めたまま、このプログラムを走らせる。「はじめてよい」と出てからファンを回す。
# Thonny の「表示 → プロッター」を開くと、力のグラフが見える。

from machine import I2C, Pin
import time

# ---- 測る機体に合わせて直す値 ----
SKIRT_AREA_MM2 = 1148.0      # 吸う広さ [mm²]。Mk4 は 1148.0、Mk3 は 730.0

# ---- センサの決まった値（データシートから） ----
SENSOR_ADDRESS = 0x5C        # センサの番地（4 番ピンを GND につないだとき）
REG_WHO_AM_I = 0x0F          # 「自分はだれか」を答えるレジスタ
WHO_AM_I_LPS25HB = 0xBD      # LPS25HB なら、この値が返る
REG_CTRL1 = 0x20             # 動かし方を決めるレジスタ
CTRL1_START_25HZ = 0xC4      # 動かす・1 秒に 25 回測る・読んでいる途中で値を変えない
REG_PRESSURE_LOW = 0x28      # 気圧の値（3 バイトに分かれている）の、下・中・上
REG_PRESSURE_MIDDLE = 0x29
REG_PRESSURE_HIGH = 0x2A
COUNT_PER_HPA = 4096.0       # 気圧 1hPa が、読んだ数でいくつか

ZERO_COUNT = 50              # はじめの気圧を、何回の平均にするか（約 2 秒）
AVERAGE_COUNT = 5            # 1 行を、何回の平均にするか（約 0.2 秒）
SAMPLE_MS = 40               # 1 回測る間隔 [ms]（1 秒に 25 回）
GRAVITY_M_S2 = 9.81


def read_register(i2c, register):
    """レジスタを 1 つ（1 バイト）読む。"""
    data = i2c.readfrom_mem(SENSOR_ADDRESS, register, 1)
    return data[0]


def read_pressure_hpa(i2c):
    """今の気圧 [hPa] を読む。上のバイトを最後に読むと、センサが次の値に進む。"""
    low = read_register(i2c, REG_PRESSURE_LOW)
    middle = read_register(i2c, REG_PRESSURE_MIDDLE)
    high = read_register(i2c, REG_PRESSURE_HIGH)
    count = low + middle * 256 + high * 65536
    return count / COUNT_PER_HPA


def average_pressure_hpa(i2c, times):
    """気圧を times 回読んで、平均を出す。"""
    total = 0.0
    for i in range(times):
        time.sleep_ms(SAMPLE_MS)
        total = total + read_pressure_hpa(i2c)
    return total / times


def force_g(suction_hpa):
    """負圧 [hPa] を、吸う力 [g] に直す。力 = 圧力 × 広さ。"""
    pressure_pa = suction_hpa * 100.0              # 1hPa = 100Pa
    area_m2 = SKIRT_AREA_MM2 / 1000000.0           # 1m² = 1000000mm²
    force_n = pressure_pa * area_m2
    return force_n / GRAVITY_M_S2 * 1000.0         # N → kg → g


def main():
    i2c = I2C(0, sda=Pin(4), scl=Pin(5), freq=100000)
    if SENSOR_ADDRESS not in i2c.scan():
        print("センサが見つからない。つなぎ方と、はんだを見る")
        return
    if read_register(i2c, REG_WHO_AM_I) != WHO_AM_I_LPS25HB:
        print("ちがうセンサがつながっている")
        return
    i2c.writeto_mem(SENSOR_ADDRESS, REG_CTRL1, bytes([CTRL1_START_25HZ]))
    time.sleep_ms(500)                             # はじめの値が落ち着くまで待つ

    print("ファンを止めたまま待つ（約 2 秒）")
    zero_hpa = average_pressure_hpa(i2c, ZERO_COUNT)
    print("はじめてよい。はじめの気圧は", round(zero_hpa, 2), "hPa")

    start_ms = time.ticks_ms()
    while True:
        now_hpa = average_pressure_hpa(i2c, AVERAGE_COUNT)
        suction_hpa = zero_hpa - now_hpa           # 吸うと気圧が下がるので、はじめから引く
        seconds = time.ticks_diff(time.ticks_ms(), start_ms) / 1000.0
        print("time_s:", round(seconds, 1), " suction_hPa:", round(suction_hpa, 2), " force_g:", round(force_g(suction_hpa), 1))


if __name__ == "__main__":
    main()
