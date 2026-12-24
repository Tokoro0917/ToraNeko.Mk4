"""ToF センサ（VL53L4CD）の小さな基板に、線を引いたスケッチ（2 層。6.2 × 3.0mm、厚さ 0.6mm）。

このファイルを実行すると、つながりとすき間を確かめて、tof_board.png に図を描く:
  python3 tof_board.py   （matplotlib・shapely が必要）

作者のことば（2026-12-24）：「できるだけ小さくして、また角ばっているのは嫌なので、デザインも考えて、
パッドはもっと基板外形びたびたに」。はじめの 7 × 5mm から小さくし、下の角を大きく丸めた。
「TOFの表にもはんだするところを作ってほしい、NC」→ 表のセンサの左右に、どこにもつながらないパッドを 2 個足した（幅 5.4 → 6.2mm）。
表と裏の両側からはんだで留まるので、倒れにくくなる。

付け方：メイン基板の裏に、上の縁（y = 0）を直角に当てて、つり下げる。はんだ付けのパッド 4 個は裏の面の、上の縁ちょうどまで。表の NC のパッドも同じ。
  JLCPCB の決まりは「外形から銅まで 0.2mm 以上」なので、縁の 0.2mm は工場で削られるかもしれない。
  そのときも高さ 0.55mm が残り、はんだ付けできる。注文のときに、縁まで残してほしいと書きそえる
座標（mm）：x は右、y は下が ＋。機体の前から見た図なので、図の右が機体の左になる。
表（F）はセンサの面で、機体の前を向く。裏（B）はパッドとコンデンサの面。裏の図も、表から透かして見た向き。

つなぎ方（データシートの Figure 3 と、docs/mk4-circuit.md の決定）
  - XSHUT（5 番）は 3.3V につなぎっぱなし。GPIO1（7 番）と DNC（8 番）は、どこにもつながない
  - コンデンサは 0.1uF と 4.7uF。センサの真裏に置く
  - I2C のプルアップは、メイン基板にあるので、ここには付けない
"""
import math
from pathlib import Path

import footprints as fp
from sketch import check_and_draw

HERE = Path(__file__).resolve().parent

WIDTH_MM = 6.2
HEIGHT_MM = 3.0
TOP_RADIUS_MM = 0.2      # 上の角の丸み（メイン基板に当たる縁を長く残すため、小さくする）
BOTTOM_RADIUS_MM = 1.2   # 下の角の丸み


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
    "name": "ToF の基板",
    "outline": rounded_outline(),
    "check_bodies": True,
    "via_d": 0.5,             # ビアの外の直径
    "via_drill": 0.3,         # ビアの穴
    "clearance": 0.15,        # 小さくするために、0.2 → 0.15mm にする（メイン基板と同じ）
    "zone_clearance": 0.15,
    "edge_clearance": 0.2,
    "edge_pads": ["3.3V.1", "SCL.1", "SDA.1", "GND.1", "NC左.1", "NC右.1"],
    "figsize": (18, 6.5),
}

# はんだ付けのパッド。横の間隔 1.25mm は、メイン基板の裏のパッド（TOF_PADS）と同じ
EDGE_PAD = fp.solder_pad(0.9, 0.75)
# 表の、留めるためだけのパッド（NC。どこにもつながない）
HOLD_PAD = fp.solder_pad(0.55, 0.75)

BOARD["parts"] = {
    # センサのまん中は、上の縁（メイン基板の下の面）から 1.4mm 下。CAD（main_board.py の TOF_CENTER_Z）と同じ
    "U1": {"fp": fp.VL53L4CD, "x": 3.1, "y": 1.4, "rot": 90, "side": "F"},
    "3.3V": {"fp": EDGE_PAD, "x": 1.225, "y": 0.375, "rot": 0, "side": "B"},
    "SCL": {"fp": EDGE_PAD, "x": 2.475, "y": 0.375, "rot": 0, "side": "B"},
    "SDA": {"fp": EDGE_PAD, "x": 3.725, "y": 0.375, "rot": 0, "side": "B"},
    "GND": {"fp": EDGE_PAD, "x": 4.975, "y": 0.375, "rot": 0, "side": "B"},
    "NC左": {"fp": HOLD_PAD, "x": 0.475, "y": 0.375, "rot": 0, "side": "F"},
    "NC右": {"fp": HOLD_PAD, "x": 5.725, "y": 0.375, "rot": 0, "side": "F"},
    # 2 つとも、GND の側を内側に向ける
    "C1": {"fp": fp.C_0402, "x": 1.7, "y": 2.12, "rot": 180, "side": "B"},   # 0.1uF（センサの 1 番と 11 番の近く）
    "C2": {"fp": fp.C_0402, "x": 4.3, "y": 2.12, "rot": 0, "side": "B"},     # 4.7uF
}

BOARD["nets"] = {
    "+3.3V": ["3.3V.1", "U1.1", "U1.11", "U1.5", "C1.1", "C2.1"],
    "GND": ["GND.1", "U1.2", "U1.3", "U1.4", "U1.6", "U1.12", "C1.2", "C2.2"],
    "SCL": ["SCL.1", "U1.10"],
    "SDA": ["SDA.1", "U1.9"],
}

BOARD["tracks"] = [
    # 3.3V：裏のパッド → 左のビア → 表のセンサの 1 番・11 番、裏の C1
    ("+3.3V", "B", 0.3, [(1., 0.5), (0.85, 1.4), (1.22, 2.12)]),
    ("+3.3V", "F", 0.25, [(1.5, 0.6), (0.85, 1.1), (0.85, 1.7), (1.5, 2.2)]),
    # C1 → 裏の下の縁 → C2 → 右のビア → 表の XSHUT（5 番）
    ("+3.3V", "B", 0.15, [(1.22, 2.12), (1.65, 2.7), (4.5, 2.7), (4.78, 2.12), (5.35, 1.5), (5.35, 1.15)]),
    ("+3.3V", "F", 0.2, [(4.7, 0.6), (5.35, 1.15)]),
    # GND：センサの下でまとめて、まん中の右のビアから裏のパッドとコンデンサへ
    ("GND", "F", 0.25, [(2.3, 0.6), (3.9, 0.6), (3.9, 1.4), (4.7, 1.4)]),
    ("GND", "F", 0.15, [(1.7, 1.25), (2.2, 0.75)]),
    ("GND", "B", 0.3, [(4.8, 0.6), (3.9, 1.4), (3.82, 2.12), (2.18, 2.12)]),
    # I2C：センサの下のビアで裏へ渡って、すぐ上のパッドへ
    ("SCL", "F", 0.2, [(2.3, 2.2), (2.3, 1.4)]),
    ("SCL", "B", 0.2, [(2.3, 1.4), (2.3, 0.6)]),
    ("SDA", "F", 0.2, [(3.1, 2.2), (3.1, 1.4)]),
    ("SDA", "B", 0.2, [(3.1, 1.4), (3.5, 0.65)]),
]

BOARD["vias"] = [
    ("+3.3V", 0.85, 1.4), ("+3.3V", 5.35, 1.15),
    ("SCL", 2.3, 1.4), ("SDA", 3.1, 1.4), ("GND", 3.9, 1.4),
]
BOARD["zones"] = [("F", "GND"), ("B", "GND")]

if __name__ == "__main__":
    check_and_draw(BOARD, HERE / "tof_board.png")
