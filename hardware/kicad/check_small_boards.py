"""小さい基板のはんだ付けのパッドが、メイン基板の裏のパッドと、同じ順で向かい合うかを確かめる。

使い方:  python3 hardware/kicad/check_small_boards.py   （matplotlib・shapely が必要）

小さい基板は、メイン基板の裏に直角に当てて付ける。左右の向きをまちがえると、パッドの順が逆になる。
そこで、小さい基板の横の位置をメイン基板の座標に直して、すぐそばに同じ信号のパッドがあるかを見る。
"""
import sys
from pathlib import Path

SKETCH = Path(__file__).resolve().parent.parent / "mk4" / "board_sketch"
sys.path.insert(0, str(SKETCH))

import ble_board
import encoder_board
import fan_power_layout
import main_board_4layer as main_board
import tof_board

CENTER_X = 13.4          # 機体の中心線
OVERLAP_MM = 0.3         # 向かい合うパッドが、横にこれだけ重なっていなければまちがい

# 小さい基板での信号の名前 → メイン基板での名前（ちがうものだけ）
MAIN_NAME = {"電池": "VBAT", "SDA": "I2C_SDA", "SCL": "I2C_SCL"}
MAIN_NAME_ENCODER_LEFT = {"CS": "ENC_L_CS", "SCK": "ENC_SCK", "MISO": "ENC_MISO", "MOSI": "ENC_MOSI"}
MAIN_NAME_ENCODER_RIGHT = {"CS": "ENC_R_CS", "SCK": "ENC_SCK", "MISO": "ENC_MISO", "MOSI": "ENC_MOSI"}


def net_of(nets, pad_name):
    """パッドがつながっている信号の名前。つながっていなければ NC。"""
    for net, members in nets.items():
        if pad_name in members:
            return net
    return "NC"


def main_pads(group):
    """メイン基板の、名前が group で始まる部品のパッドの一覧。(x, y, x の幅, y の幅, 信号)"""
    result = []
    for name, part in main_board.PARTS.items():
        if not name.startswith(group):
            continue
        for pad in part["fp"]["pads"]:
            # 裏の部品なので、左右が返る。向きは 0° か 180° だけ
            pad_x = part["x"] - pad[1]
            pad_y = part["y"] + pad[2]
            if part["rot"] == 180:
                pad_x = part["x"] + pad[1]
                pad_y = part["y"] - pad[2]
            result.append((pad_x, pad_y, pad[3], pad[4], net_of(main_board.NETS, name + "." + pad[0])))
    return result


def check(title, board, group, to_main, along, names):
    """小さい基板 1 枚を確かめる。まちがいの数を返す。
    to_main は、小さい基板の横の位置をメイン基板の位置に直す関数。along は、パッドが並ぶ向き（"x" か "y"）。"""
    targets = main_pads(group)
    mistakes = 0
    for name in board["edge_pads"]:
        part = board["parts"][name[:-2]]      # 「GND.1」の「.1」を取ると、部品の名前になる
        position = to_main(part["x"])
        net = net_of(board["nets"], name)
        if net in names:
            net = names[net]
        half_width = part["fp"]["pads"][0][3] / 2
        # 同じ信号のパッドと、横にどれだけ重なっているか（いちばん大きいもの）
        best = -99.0
        for pad_x, pad_y, size_x, size_y, main_net in targets:
            pad_position = pad_x
            pad_half = size_x / 2
            if along == "y":
                pad_position = pad_y
                pad_half = size_y / 2
            if main_net == net:
                left = max(position - half_width, pad_position - pad_half)
                right = min(position + half_width, pad_position + pad_half)
                best = max(best, right - left)
        if best < OVERLAP_MM:
            print(f"  合わない：{title} の {name}（{net}）。メイン基板の {along} {position:.2f} のそばに、同じ信号のパッドがない")
            mistakes += 1
    print(f"{title}：パッド {len(board['edge_pads'])} 個、まちがい {mistakes} 個")
    return mistakes


def fan_to_main(x):
    """機体の前から見た図なので、図の右が機体の左になる。ToF・BLE も同じ。"""
    return CENTER_X - (x - 7.4)


def tof_to_main(x):
    return CENTER_X - (x - 3.1)


def ble_to_main(x):
    return CENTER_X - (x - 5.75)


def encoder_left_to_main(x):
    """左のタイヤの側から見た図なので、図の左が機体の前（y の小さいほう）になる。車を左から見るのと同じ。"""
    return 2.0 + x


def encoder_right_to_main(x):
    """右のタイヤの側から見た図なので、図の右が機体の前（y の小さいほう）になる。"""
    return 8.0 - x


def main():
    mistakes = 0
    mistakes += check("ファンの電源の基板", fan_power_layout.BOARD, "立:", fan_to_main, "x", MAIN_NAME)
    mistakes += check("ToF の基板", tof_board.BOARD, "ToF", tof_to_main, "x", MAIN_NAME)
    mistakes += check("BLE の基板", ble_board.BOARD, "無線:", ble_to_main, "x", MAIN_NAME)
    mistakes += check("エンコーダの基板（左）", encoder_board.BOARD, "ENC左", encoder_left_to_main, "y", MAIN_NAME_ENCODER_LEFT)
    mistakes += check("エンコーダの基板（右）", encoder_board.BOARD, "ENC右", encoder_right_to_main, "y", MAIN_NAME_ENCODER_RIGHT)
    print(f"合わせて、まちがい {mistakes} 個")


if __name__ == "__main__":
    main()
