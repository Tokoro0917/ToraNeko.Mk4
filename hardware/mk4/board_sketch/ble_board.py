"""BLE（無線）モジュール HY0020 の小さな基板に、線を引いたスケッチ（2 層。11.5 × 5.2mm、厚さ 0.8mm）。

このファイルを実行すると、つながりとすき間を確かめて、ble_board.png に図を描く:
  python3 ble_board.py   （matplotlib・shapely が必要）

作者のことば（2026-12-24）
  「基本的にそこ（KOGUMA-Mk4）と同じにして」→ 同じモジュール、同じつなぎ方
  「ちょっと待ってこれも立てない？機体中心裏側」→ メイン基板の裏の真ん中に立てる
  「このパーツ高いからね、別機体で使うときにも使えるようにしたい」→ 無線に要る部品を、この基板だけにまとめる

付け方：メイン基板の裏に、上の縁（y = 0）を直角に当てて、つり下げる。
  信号のパッドは表だけにした。はんだを外すときに、片面ずつ温めればよいようにするため。
  左右の端の NC は、留めるためだけのパッド（表と裏）。
  上の縁のまん中のへこみは、ファンのモーターの線が通る所。
座標（mm）：x は右、y は下が ＋。機体の前から見た図なので、図の右が機体の左になる。
表（F）はモジュールの面で、機体の前を向く。裏（B）はほかの部品の面。裏の図も、表から透かして見た向き。

つなぎ方（KOGUMA-Mk4 の docs/ble.md と同じ）
  TX ：マイコンの UART_TX → モジュールの P0.08（J1）
  RX ：モジュールの P0.06（H1）→ D99 → マイコンの UART_RX。P0.04（F1）は RX を見るだけ
  RST：モジュールの P0.07（K1）→ D101 → マイコンの NRST
  ダイオードは、L に引くだけにして、有線の書き込みとぶつからないようにするもの
  RX を引き上げる 4.7kΩ は、この基板を外しても RX が浮かないように、メイン基板に置く
  TP：モジュールへ最初の 1 回だけ書き込むときの丸いパッド（IO・CK・GND）

アンテナの決まり（HY0020 の Application Note Ver.1.1 の 2.4）
  モジュールは基板の縁に沿って置く。縁の側は、左 0.7mm・右 0.25mm の幅で、どの層にも銅を置かない（KEEPOUTS）。
  その上のふちを、細い GND の線で囲む
"""
import math
from pathlib import Path

import footprints as fp
from sketch import check_and_draw

HERE = Path(__file__).resolve().parent

WIDTH_MM = 11.5
HEIGHT_MM = 5.2
CENTER_X = 5.75          # 基板の真ん中（機体の真ん中と同じ）
MODULE_Y = 3.25          # モジュールの中心。下の端が、基板の下の縁から 0.2mm
TOP_RADIUS_MM = 0.2      # 上の角の丸み（メイン基板に当たる縁を長く残すため、小さくする）
BOTTOM_RADIUS_MM = 0.9   # 下の角の丸み
NOTCH_HALF_MM = 1.0      # ファンの線が通るへこみの、幅の半分
NOTCH_DEPTH_MM = 1.0     # へこみの深さ（線の外の太さ 0.8mm は仮）


def corner(center_x, center_y, radius, start_deg):
    """丸い角の点の並び。start_deg から 90° ぶん、図の上で時計回り。"""
    points = []
    for i in range(13):
        angle = math.radians(start_deg + 7.5 * i)
        points.append((center_x + radius * math.cos(angle), center_y + radius * math.sin(angle)))
    return points


def rounded_outline():
    """基板の外形。左上の角から時計回り。上の縁のまん中に、ファンの線のへこみがある。"""
    top = TOP_RADIUS_MM
    bottom = BOTTOM_RADIUS_MM
    points = corner(top, top, top, 180)
    points.append((CENTER_X - NOTCH_HALF_MM, 0.0))
    points.append((CENTER_X - NOTCH_HALF_MM, NOTCH_DEPTH_MM))
    points.append((CENTER_X + NOTCH_HALF_MM, NOTCH_DEPTH_MM))
    points.append((CENTER_X + NOTCH_HALF_MM, 0.0))
    points = points + corner(WIDTH_MM - top, top, top, 270)
    points = points + corner(WIDTH_MM - bottom, HEIGHT_MM - bottom, bottom, 0)
    points = points + corner(bottom, HEIGHT_MM - bottom, bottom, 90)
    return points


def at(from_center, down_from_module):
    """モジュールの中心からの位置を、基板の座標にする。"""
    return (CENTER_X + from_center, MODULE_Y + down_from_module)


BOARD = {
    "name": "BLE の基板",
    "outline": rounded_outline(),
    "check_bodies": True,
    "via_d": 0.45,            # ビアの外の直径
    "via_drill": 0.2,         # ビアの穴（メイン基板と同じ）
    "clearance": 0.13,        # モジュールの足のあいだ（0.4mm）に線を通すので、メイン基板と同じ 0.13mm
    "zone_clearance": 0.15,
    "edge_clearance": 0.2,
    "edge_pads": ["NC左.1", "GND左.1", "3.3V.1", "RX.1", "TX.1", "RST.1", "GND右.1", "NC右.1", "NC左裏.1", "NC右裏.1"],
    # アンテナのまわり。基板の下の縁まで銅を置かない
    "keepouts": [(0.75, 4.3, 4.15, HEIGHT_MM), (4.15, 4.75, 10.75, HEIGHT_MM)],
    "figsize": (22, 6.2),
}

# はんだ付けのパッド。上の縁ちょうどまで
EDGE_PAD = fp.solder_pad(0.7, 1.05)
HOLD_PAD = fp.solder_pad(0.8, 1.05)
TEST_PAD = fp.solder_pad(1.0, 0.9)

BOARD["parts"] = {
    "U5": {"fp": fp.HY0020, "x": CENTER_X, "y": MODULE_Y, "rot": 0, "side": "F"},
    "NC左": {"fp": HOLD_PAD, "x": 0.7, "y": 0.525, "rot": 0, "side": "F"},
    "GND左": {"fp": EDGE_PAD, "x": 1.95, "y": 0.525, "rot": 0, "side": "F"},
    "3.3V": {"fp": EDGE_PAD, "x": 3.05, "y": 0.525, "rot": 0, "side": "F"},
    "RX": {"fp": EDGE_PAD, "x": 4.15, "y": 0.525, "rot": 0, "side": "F"},
    "TX": {"fp": EDGE_PAD, "x": 7.35, "y": 0.525, "rot": 0, "side": "F"},
    "RST": {"fp": EDGE_PAD, "x": 8.45, "y": 0.525, "rot": 0, "side": "F"},
    "GND右": {"fp": EDGE_PAD, "x": 9.55, "y": 0.525, "rot": 0, "side": "F"},
    "NC右": {"fp": HOLD_PAD, "x": 10.8, "y": 0.525, "rot": 0, "side": "F"},
    "NC左裏": {"fp": HOLD_PAD, "x": 0.7, "y": 0.525, "rot": 0, "side": "B"},
    "NC右裏": {"fp": HOLD_PAD, "x": 10.8, "y": 0.525, "rot": 0, "side": "B"},
    # 裏の部品
    "C92": {"fp": fp.C_0402, "x": 2.45, "y": 2.35, "rot": 0, "side": "B"},     # 0.1uF
    "D99": {"fp": fp.SOD323, "x": 5.35, "y": 2.35, "rot": 0, "side": "B"},     # BAT54WS
    "D101": {"fp": fp.SOD323, "x": 9.05, "y": 2.35, "rot": 180, "side": "B"},  # BAT54WS
    "CK": {"fp": TEST_PAD, "x": 4.95, "y": 3.75, "rot": 0, "side": "B"},
    "IO": {"fp": TEST_PAD, "x": 6.45, "y": 3.75, "rot": 0, "side": "B"},
    "G": {"fp": TEST_PAD, "x": 7.95, "y": 3.75, "rot": 0, "side": "B"},
}

BOARD["nets"] = {
    "GND": ["GND左.1", "GND右.1", "U5.A2", "U5.D3", "U5.E1", "U5.E4", "U5.F4", "U5.N4", "C92.2", "G.1"],
    "+3.3V": ["3.3V.1", "U5.D1", "C92.1"],
    "UART_RX": ["RX.1", "U5.F1", "D99.2"],
    "BLE_TX": ["U5.H1", "D99.1"],
    "UART_TX": ["TX.1", "U5.J1"],
    "BLE_NRST": ["U5.K1", "D101.1"],
    "NRST": ["RST.1", "D101.2"],
    "SWDCLK": ["U5.G4", "CK.1"],
    "SWDIO": ["U5.H4", "IO.1"],
    "ANT": ["U5.A3", "U5.B3"],     # アンテナの足と無線の足をつなぐ（データシートの Figure 5-2）
    "DCC": ["U5.M1", "U5.N1"],     # 中の DC-DC を使うつなぎ方（同じ図）
}

BOARD["tracks"] = [
    ("+3.3V", "F", 0.25, [(3.05, 0.8), (3.05, 1.45), at(-2.1, -1.1)]),
    ("+3.3V", "B", 0.25, [(2.95, 1.5), (2.93, 2.35)]),
    ("UART_RX", "F", 0.15, [(4.15, 0.8), (4.15, 1.45), (4.4, 1.45), at(-0.7, -1.15)]),
    ("UART_RX", "B", 0.15, [(4.15, 1.45), (4.3, 2.35)]),
    ("UART_TX", "F", 0.15, [(7.35, 0.8), (7.35, 1.5), at(1.4, -1.1)]),
    ("BLE_TX", "F", 0.15, [at(0.7, -1.1), (6.6, 1.43)]),
    ("BLE_TX", "B", 0.15, [(6.6, 1.43), (6.4, 2.35)]),
    ("BLE_NRST", "F", 0.15, [at(2.1, -1.1), (7.9, 1.5)]),
    ("BLE_NRST", "B", 0.15, [(7.9, 1.5), (8.0, 2.35)]),
    ("NRST", "F", 0.15, [(8.45, 0.8), (8.75, 1.5)]),
    ("NRST", "B", 0.15, [(8.75, 1.5), (9.6, 1.5), (10.1, 2.35)]),
    # 書き込みの線：モジュールの下を上がって、足のあいだを抜け、ビアで裏のパッドへ
    ("SWDCLK", "F", 0.13, [at(0.0, 0.9), at(0.0, -0.4), at(-0.35, -0.7), at(-0.35, -1.55), (5.25, 1.43)]),
    ("SWDCLK", "B", 0.15, [(5.25, 1.43), (5.25, 3.5)]),
    ("SWDIO", "F", 0.13, [at(0.7, 0.9), at(0.7, -0.4), at(0.35, -0.7), at(0.35, -1.55), (5.85, 1.43)]),
    ("SWDIO", "B", 0.15, [(5.85, 1.43), (5.75, 1.7), (5.75, 2.9), (6.2, 3.5)]),
    ("ANT", "F", 0.3, [at(-4.31, 0.6), at(-3.5, 0.6)]),
    ("DCC", "F", 0.2, [at(3.5, -1.175), at(4.335, -1.175)]),
    # GND：モジュールの足をまとめ、銅を置かない所のふちを細い線で囲む（Application Note の図 2-4）
    ("GND", "F", 0.15, [at(-1.4, -1.1), at(-1.4, 0.9)]),
    ("GND", "F", 0.1, [at(-4.31, -0.275), at(-3.15, -0.275), at(-3.15, 1.0)]),
    ("GND", "F", 0.1, [at(-5.25, 1.0), at(-2.1, 1.0)]),
    ("GND", "F", 0.1, [at(-0.7, 1.45), at(5.25, 1.45), at(5.25, 1.0)]),
    ("GND", "F", 0.15, [at(4.335, 1.1), at(4.335, 1.42)]),
]
BOARD["areas"] = [
    ("GND", "F", [at(-2.25, 0.25), at(-0.55, 0.25), at(-0.55, 1.5), at(-1.6, 1.5), at(-1.6, 1.05), at(-2.25, 1.05)]),
]

BOARD["vias"] = [
    ("+3.3V", 2.95, 1.5), ("UART_RX", 4.15, 1.45), ("BLE_TX", 6.6, 1.43), ("BLE_NRST", 7.9, 1.5), ("NRST", 8.75, 1.5),
    ("SWDCLK", 5.25, 1.43), ("SWDIO", 5.85, 1.43),
    ("GND", 0.5, 4.0), ("GND", 11.0, 4.0), ("GND", 0.5, 2.4), ("GND", 11.0, 2.4), ("GND", 1.9, 1.5), ("GND", 10.2, 1.45),
]
BOARD["zones"] = [("F", "GND"), ("B", "GND")]

if __name__ == "__main__":
    check_and_draw(BOARD, HERE / "ble_board.png")
