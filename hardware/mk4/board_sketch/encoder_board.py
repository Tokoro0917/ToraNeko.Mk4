"""エンコーダ（AS5047P）の小さな基板に、線を引いたスケッチ（2 層。6.0 × 7.29mm、厚さ 0.6mm）。左右で同じ基板を使う。

このファイルを実行すると、つながりとすき間を確かめて、encoder_board.png に図を描く:
  python3 encoder_board.py   （matplotlib・shapely が必要）

付け方：メイン基板の裏に、上の縁（y = 0）を直角に当ててはんだ付けし、モーターマウントのすき間に上から差しこむ。
  メイン基板とつなぐパッド 6 個は、IC のない面（機体の内側を向く面）だけに置く。IC の側には、メイン基板がないため。
  右の基板は、左の基板を上から見て 180° 回したもの。メイン基板のパッドの順も左右で逆にしてあるので、同じ基板で合う。

座標（mm）：x は右、y は下が ＋。IC の面（表 F。タイヤの側）から見た図。裏（B）の図も、表から透かして見た向き。
  IC のまん中（磁石の中心）は、上の縁から 3.69mm 下。CAD（mechanical/mk4_drive/drive.py）の、
  メイン基板の下の面（床から 11.44mm）と、ホイールの中心（7.75mm）の差と同じ。

つなぎ方（Mk3・KOGUMA-Mk4 と同じ）
  3.3V で使うので、VDD（11 番）と VDD3V3（12 番）をつなぐ。0.1uF を 1 個。
  使わない足（6〜10 番・14 番）は、どこにもつながない
"""
import math
from pathlib import Path

import footprints as fp
from sketch import check_and_draw

HERE = Path(__file__).resolve().parent

WIDTH_MM = 6.0
IC_CENTER_Y = 3.69       # 上の縁から、IC のまん中（磁石の中心）まで
HEIGHT_MM = 7.29         # IC のまん中から下へ 3.6mm
TOP_RADIUS_MM = 0.2      # 上の角の丸み（メイン基板に当たる縁を長く残すため、小さくする）
BOTTOM_RADIUS_MM = 0.8   # 下の角の丸み（すき間に差しこみやすくする）


def corner(center_x, center_y, radius, start_deg):
    """丸い角の点の並び。start_deg から 90° ぶん、図の上で時計回り。"""
    points = []
    for i in range(13):
        angle = math.radians(start_deg + 7.5 * i)
        points.append((center_x + radius * math.cos(angle), center_y + radius * math.sin(angle)))
    return points


def rounded_outline():
    """基板の外形。左上の角から、時計回りに 4 つの角をつなぐ。"""
    top = TOP_RADIUS_MM
    bottom = BOTTOM_RADIUS_MM
    points = corner(top, top, top, 180)
    points = points + corner(WIDTH_MM - top, top, top, 270)
    points = points + corner(WIDTH_MM - bottom, HEIGHT_MM - bottom, bottom, 0)
    points = points + corner(bottom, HEIGHT_MM - bottom, bottom, 90)
    return points


BOARD = {
    "name": "エンコーダの基板",
    "outline": rounded_outline(),
    "check_bodies": True,
    "via_d": 0.5,             # ビアの外の直径
    "via_drill": 0.3,         # ビアの穴
    "clearance": 0.15,
    "zone_clearance": 0.15,
    "edge_clearance": 0.2,
    "edge_pads": ["GND.1", "3.3V.1", "CS.1", "SCK.1", "MISO.1", "MOSI.1"],
    "figsize": (15, 9.5),
}

# はんだ付けのパッド。幅 0.6mm・1.0mm ごと。メイン基板の裏のパッド（ENCODER_PADS）と同じ
EDGE_PAD = fp.solder_pad(0.6, 1.0)

BOARD["parts"] = {
    "U1": {"fp": fp.AS5047P, "x": 3.0, "y": IC_CENTER_Y, "rot": 90, "side": "F"},
    "GND": {"fp": EDGE_PAD, "x": 0.5, "y": 0.5, "rot": 0, "side": "B"},
    "3.3V": {"fp": EDGE_PAD, "x": 1.5, "y": 0.5, "rot": 0, "side": "B"},
    "CS": {"fp": EDGE_PAD, "x": 2.5, "y": 0.5, "rot": 0, "side": "B"},
    "SCK": {"fp": EDGE_PAD, "x": 3.5, "y": 0.5, "rot": 0, "side": "B"},
    "MISO": {"fp": EDGE_PAD, "x": 4.5, "y": 0.5, "rot": 0, "side": "B"},
    "MOSI": {"fp": EDGE_PAD, "x": 5.5, "y": 0.5, "rot": 0, "side": "B"},
    # 0.1uF。GND と 3.3V のパッドのすぐ下
    "C1": {"fp": fp.C_0402, "x": 1.0, "y": 1.47, "rot": 0, "side": "B"},
}

BOARD["nets"] = {
    "GND": ["GND.1", "U1.5", "U1.13", "C1.2"],
    "+3.3V": ["3.3V.1", "U1.11", "U1.12", "C1.1"],
    "CS": ["CS.1", "U1.1"],
    "SCK": ["SCK.1", "U1.2"],
    "MISO": ["MISO.1", "U1.3"],
    "MOSI": ["MOSI.1", "U1.4"],
}

BOARD["tracks"] = [
    # 3.3V：裏のパッド → コンデンサ → ビア → 表の 11 番・12 番
    ("+3.3V", "B", 0.3, [(1.5, 0.5), (1.48, 1.47), (2.35, 2.0)]),
    ("+3.3V", "F", 0.25, [(2.35, 1.0), (2.35, 2.0)]),
    ("+3.3V", "F", 0.25, [(3.0, 1.0), (3.0, 1.6), (2.35, 2.0)]),
    # GND：コンデンサ → ビア → 表の 13 番
    ("GND", "B", 0.3, [(0.5, 0.5), (0.52, 1.47), (0.6, 2.3)]),
    ("GND", "F", 0.25, [(1.7, 1.0), (1.7, 1.9), (1.3, 2.3), (0.6, 2.3)]),
    ("GND", "F", 0.25, [(3.65, 6.4), (3.65, 5.3)]),
    # 信号：表の下の足から IC の下へ入り、ビアで裏へ渡って、上のパッドへ
    ("CS", "F", 0.2, [(1.05, 6.4), (1.05, 3.5)]),
    ("CS", "B", 0.2, [(1.05, 3.5), (3.0, 2.25), (3.0, 1.6), (2.5, 1.2), (2.5, 0.5)]),
    ("SCK", "F", 0.2, [(1.7, 6.4), (1.7, 4.0)]),
    ("SCK", "B", 0.2, [(1.7, 4.0), (3.5, 2.6), (3.5, 0.5)]),
    ("MISO", "F", 0.2, [(2.35, 6.4), (2.35, 4.5)]),
    ("MISO", "B", 0.2, [(2.35, 4.5), (4.5, 2.7), (4.5, 0.5)]),
    ("MOSI", "F", 0.2, [(3.0, 6.4), (3.0, 5.0)]),
    ("MOSI", "B", 0.2, [(3.0, 5.0), (5.5, 2.8), (5.5, 0.5)]),
]

BOARD["vias"] = [
    ("+3.3V", 2.35, 2.0), ("GND", 0.6, 2.3), ("GND", 3.65, 5.3), ("GND", 4.8, 5.2), ("GND", 5.5, 3.7), ("GND", 0.5, 5.0),
    ("CS", 1.05, 3.5), ("SCK", 1.7, 4.0), ("MISO", 2.35, 4.5), ("MOSI", 3.0, 5.0),
]
BOARD["zones"] = [("F", "GND"), ("B", "GND")]

if __name__ == "__main__":
    check_and_draw(BOARD, HERE / "encoder_board.png")
