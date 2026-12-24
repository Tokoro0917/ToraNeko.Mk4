"""ToraNeko Mk4 のマイコン（STM32H562RGV6、VFQFPN68）のピンの割り当てを、ST のピンのデータで確かめる。

KOGUMA-Mk4 の docs/calc/check_pins.py を元にした（2026-12-23）。
ST が公開しているピンのデータ（STM32CubeMX と同じもの）を使う:
  git clone --depth 1 https://github.com/STMicroelectronics/STM32_open_pin_data
  python3 hardware/mk4/check_pins.py STM32_open_pin_data/mcu/STM32H562RGVx.xml

確かめること:
  - ピンがこの形（VFQFPN68）にあるか
  - そのピンに、割り当てた機能（SPI・I2C・ADC など）があるか
  - 同じピン、同じ ADC の入力、同じタイマーのチャンネルを 2 回使っていないか
  - 使っていないピンの一覧
"""
import sys
import xml.etree.ElementTree as ET

# 割り当て：(ピン, 機能, 線の名前, 何に使うか)
# 機能が GPIO_Output・GPIO_Input のものは、ふつうの出力・入力
ASSIGN = [
    # 発振子と書き込み（KOGUMA Mk4 と同じ）
    ("PH0-OSC_IN(PH0)", "RCC_OSC_IN", "OSC_IN", "発振子 10MHz"),
    ("PH1-OSC_OUT(PH1)", "RCC_OSC_OUT", "OSC_OUT", "発振子 10MHz"),
    ("PA13(JTMS/SWDIO)", "DEBUG_JTMS-SWDIO", "SWDIO", "書き込み"),
    ("PA14(JTCK/SWCLK)", "DEBUG_JTCK-SWCLK", "SWCLK", "書き込み"),
    ("PB6", "USART1_TX", "UART_TX", "パソコンへログを送る（J6 の有線と、BLE の基板）"),
    ("PB7", "USART1_RX", "UART_RX", "パソコンから受け取る（BLE の基板と、有線のパッド TP1。KOGUMA Mk4 と同じ）"),
    # モーター（KOGUMA Mk4 と同じ）
    ("PA8", "TIM1_CH1", "MOT_L_IN1", "左モーター IN1（PWM）"),
    ("PA9", "TIM1_CH2", "MOT_L_IN2", "左モーター IN2（PWM）"),
    ("PA10", "TIM1_CH3", "MOT_R_IN1", "右モーター IN1（PWM）"),
    ("PA11", "TIM1_CH4", "MOT_R_IN2", "右モーター IN2（PWM）"),
    ("PB0", "ADC2_INP9", "MOT_R_I", "右モーターの電流（INA241A3 の出力）"),
    ("PB1", "ADC2_INP5", "MOT_L_I", "左モーターの電流（INA241A3 の出力）"),
    # エンコーダ（KOGUMA Mk4 と同じ）
    ("PA5", "SPI1_SCK", "ENC_SCK", "エンコーダ AS5047P × 2"),
    ("PA6", "SPI1_MISO", "ENC_MISO", "エンコーダ"),
    ("PA7", "SPI1_MOSI", "ENC_MOSI", "エンコーダ"),
    ("PB2", "GPIO_Output", "ENC_L_CS", "左エンコーダの CS"),
    ("PC13", "GPIO_Output", "ENC_R_CS", "右エンコーダの CS（PC13 は弱いピンだが、CS は遅くてよい）"),
    # IMU（KOGUMA Mk4 と同じ。INT は Mk3 と同じくつながない）
    ("PB13", "SPI2_SCK", "IMU_SCK", "IMU LSM6DSR"),
    ("PB14", "SPI2_MISO", "IMU_MISO", "IMU"),
    ("PB15", "SPI2_MOSI", "IMU_MOSI", "IMU"),
    ("PD12", "GPIO_Output", "IMU_CS", "IMU の CS"),
    # 壁センサ（ADC は KOGUMA Mk4 と同じピン）
    ("PC5", "ADC1_INP8", "WALL_FL", "壁センサの受光 左前（HST9-B400）"),
    ("PC1", "ADC1_INP11", "WALL_L", "壁センサの受光 左を見る（VEMD2023SLX01 ＋ オペアンプ）"),
    ("PC4", "ADC1_INP4", "WALL_R", "壁センサの受光 右を見る（VEMD2023SLX01 ＋ オペアンプ）"),
    ("PC0", "ADC1_INP10", "WALL_FR", "壁センサの受光 右前（HST9-B400）"),
    ("PA0", "GPIO_Output", "WALL_LED_A", "壁センサの発光 組A（左前の LED ＋ 右を見る OPV322。NCR321PAS の VEN × 2）"),
    ("PB3(JTDO/TRACESWO)", "GPIO_Output", "WALL_LED_B", "壁センサの発光 組B（右前の LED ＋ 左を見る OPV322。NCR321PAS の VEN × 2）"),
    # 電池
    ("PC3", "ADC2_INP13", "BATT", "電池の電圧（100kΩ と 47kΩ で分ける）"),
    # I2C（ToF と吸引ファンの MP8859）
    ("PB8", "I2C1_SCL", "I2C_SCL", "VL53L4CD（0x29）と MP8859（0x60）"),
    ("PB9", "I2C1_SDA", "I2C_SDA", "VL53L4CD と MP8859"),
    ("PB5", "GPIO_Output", "FAN_EN", "MP8859 の EN（High でファンが動く）"),
    # 操作と表示
    ("PA1", "GPIO_Input", "SW", "スイッチ SW1"),
    ("PB10", "GPIO_Output", "LED1", "表示 LED 1"),
    ("PB11", "GPIO_Output", "LED2", "表示 LED 2"),
    ("PA3", "GPIO_Output", "LED3", "表示 LED 3"),
    ("PA2", "GPIO_Output", "LED4", "表示 LED 4"),
    ("PC2", "GPIO_Output", "LED5", "表示 LED 5"),
    ("PC11", "GPIO_Output", "LED6", "表示 LED 6"),
    ("PC12", "GPIO_Output", "LED7", "表示 LED 7"),
    ("PB12", "GPIO_Output", "LED_BLE", "BLE の状態の LED（KOGUMA Mk4 の状態の LED 0 と同じピン）"),
]


def read_pins(path):
    """ST のデータから、ピンの名前と、そのピンで使える機能の一覧を読む。"""
    ns = {"m": "http://dummy.com"}
    root = ET.parse(path).getroot()
    pins = {}
    for pin in root.findall("m:Pin", ns):
        if pin.get("Type") != "I/O":
            continue
        signals = []
        for signal in pin.findall("m:Signal", ns):
            signals.append(signal.get("Name"))
        pins[pin.get("Name")] = signals
    print(f"{root.get('RefName')}（{root.get('Package')}）：IO {len(pins)} 本")
    return pins


def count_same(values):
    """リストの中で、2 回以上出てくるものを返す。"""
    seen = []
    twice = []
    for value in values:
        if value in seen and value not in twice:
            twice.append(value)
        seen.append(value)
    return twice


def check(pins):
    """割り当てを 1 行ずつ確かめる。まちがいがなければ True。"""
    ok = True
    used_pins = []
    used_functions = []
    for pin, function, net, _use in ASSIGN:
        used_pins.append(pin)
        if function.startswith("TIM") or function.startswith("ADC"):
            used_functions.append(function)
        if pin not in pins:
            print(f"まちがい：{pin} はこの形にない（{net}）")
            ok = False
            continue
        if function.startswith("GPIO_"):
            if "GPIO" not in pins[pin]:
                print(f"まちがい：{pin} はふつうの入出力にできない（{net}）")
                ok = False
        elif function not in pins[pin]:
            print(f"まちがい：{pin} に {function} がない（{net}）")
            ok = False
    for pin in count_same(used_pins):
        print(f"まちがい：{pin} を 2 回使っている")
        ok = False
    for function in count_same(used_functions):
        print(f"まちがい：{function} を 2 回使っている")
        ok = False
    return ok, used_pins


def print_spare(pins, used_pins):
    """使っていないピンと、そのピンで使える ADC を出す（あとで足すときのため）。"""
    spare = []
    for pin in pins:
        if pin not in used_pins:
            spare.append(pin)
    print(f"使う：{len(used_pins)} 本／残り：{len(spare)} 本")
    for pin in spare:
        adc = []
        for signal in pins[pin]:
            if signal.startswith("ADC"):
                adc.append(signal)
        print(f"  残り {pin}：{' '.join(sorted(adc))}")


def main(path):
    pins = read_pins(path)
    ok, used_pins = check(pins)
    print_spare(pins, used_pins)
    if ok:
        print("結果：OK")
    else:
        print("結果：まちがいあり")
        sys.exit(1)


if __name__ == "__main__":
    main(sys.argv[1])
