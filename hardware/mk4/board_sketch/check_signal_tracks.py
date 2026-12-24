"""メイン基板の小さな信号の線が、雑音の出る線の近くを何 mm 並んで通るかを数える。

使い方：python3 check_signal_tracks.py   （shapely が必要）
main_board_4layer_tracks.py の線だけを見る。同じ面の線どうしだけを比べる（表と裏のあいだには GND の面がある）。
"""
from shapely.geometry import LineString

import main_board_4layer_tracks as tracks

NEAR_MM = 0.4         # 線の縁から縁まで、これより近ければ「並んでいる」とみなす
IGNORE_MM = 0.3       # これより短い並びは数えない（横切るだけの所）

# 小さな信号（壁センサの受光、モーターの電流、電池の電圧）
SENSITIVE_NETS = ["PD左", "PD右", "AMP左", "AMP右", "WALL_FL", "WALL_FR", "WALL_L", "WALL_R",
                  "MOT_L_I", "MOT_R_I", "L_IOUT", "R_IOUT", "BATT"]
# 雑音の出る線（通信、PWM、LED の点滅、水晶）
NOISY_NETS = ["IMU_SCK", "IMU_MISO", "IMU_MOSI", "IMU_CS", "ENC_MOSI", "ENC_MISO", "ENC_SCK", "ENC_L_CS", "ENC_R_CS",
              "UART_TX", "SWCLK", "SWDIO", "I2C_SCL", "I2C_SDA", "L_IN1", "L_IN2", "R_IN1", "R_IN2", "LED_A", "LED_B",
              "K前左", "K前右", "K横左", "K横右", "3V3_LED", "OSC_IN", "OSC_OUT"]


def tracks_of(net_name):
    """そのネットの線だけを集める。"""
    result = []
    for net, layer, width_mm, points in tracks.TRACKS:
        if net == net_name:
            result.append((layer, width_mm, LineString(points)))
    return result


def near_length_mm(sensitive_net, noisy_net):
    """小さな信号の線のうち、雑音の線の近くにある長さ [mm]。"""
    total_mm = 0.0
    for layer, width_mm, line in tracks_of(sensitive_net):
        for noisy_layer, noisy_width_mm, noisy_line in tracks_of(noisy_net):
            if layer != noisy_layer:
                continue
            near_area = noisy_line.buffer(noisy_width_mm / 2 + NEAR_MM + width_mm / 2)
            total_mm = total_mm + line.intersection(near_area).length
    return total_mm


def main():
    all_mm = 0.0
    for sensitive_net in SENSITIVE_NETS:
        length_mm = 0.0
        for _layer, _width_mm, line in tracks_of(sensitive_net):
            length_mm = length_mm + line.length
        print(f"{sensitive_net}（長さ {length_mm:.0f}mm）")
        for noisy_net in NOISY_NETS:
            near_mm = near_length_mm(sensitive_net, noisy_net)
            if near_mm > IGNORE_MM:
                print(f"  {noisy_net} と {near_mm:.1f}mm 並ぶ")
                all_mm = all_mm + near_mm
    print(f"並ぶ長さの合計 {all_mm:.1f}mm")


if __name__ == "__main__":
    main()
