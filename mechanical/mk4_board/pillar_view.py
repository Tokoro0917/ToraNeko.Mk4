"""横の壁センサ（OPV322）の光が、柱のどこに当たるかの図を描く。

使い方:  python3 pillar_view.py   （main_board.py と同じ道具が必要）
出力:    pillar_view.png … 左：区画の中心に機体を置いて上から見た図、右上：柱の拡大、右下：柱の通路側の面

機体（タイヤの軸のまん中）が区画の中心にいて、まっすぐ前を向いているときの計算。光は水平に出るとしている。実機では確かめていない。
座標は main_board.py と同じ（x は右が＋、y は後ろが＋。単位は mm）
"""
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Polygon, Rectangle

import main_board

HERE = Path(__file__).resolve().parent
plt.rcParams["font.family"] = "IPAGothic"

CELL = 90.0             # 1 区画の長さ
POST = 6.0              # 柱の太さ
WALL_H = 25.0           # 柱と壁の高さ
AXLE_Y = 5.0            # タイヤの軸の y
HALF_BEAM_DEG = 3.0     # OPV322 の光の広がり（明るさが半分になる角度。片側）
WALL_DISTANCE = (CELL - POST) / 2        # 通路のまん中から、柱の通路側の面まで

RIGHT_FACE_X = main_board.CENTER_X + WALL_DISTANCE
LEFT_FACE_X = main_board.CENTER_X - WALL_DISTANCE
FRONT_POST_Y = AXLE_Y - CELL / 2         # 前の柱の中心（機体が区画の中心にいるとき）
REAR_POST_Y = AXLE_Y + CELL / 2          # 後ろの柱の中心


def hit_y(start_x, start_y, angle_deg, face_x):
    """光が、柱の通路側の面（x = face_x）に当たる所の y。角度は、真っすぐ前が 0°で、右へ回すと＋。"""
    side_distance = face_x - start_x
    return start_y - side_distance / math.tan(math.radians(angle_deg))


def draw_beam(ax, sensor, face_x):
    """光を 1 本描いて、面に当たるまん中の y と、当たる範囲の両端の y を返す。"""
    x, y, angle_deg, _name = sensor
    center = hit_y(x, y, angle_deg, face_x)
    edge_a = hit_y(x, y, angle_deg - HALF_BEAM_DEG, face_x)
    edge_b = hit_y(x, y, angle_deg + HALF_BEAM_DEG, face_x)
    ax.add_patch(Polygon([(x, y), (face_x, edge_a), (face_x, edge_b)], color="#ff7a45", alpha=0.4, lw=0))
    ax.plot([x, face_x], [y, center], color="#d4380d", lw=1.2)
    ax.plot(face_x, center, "o", color="#d4380d", ms=5)
    return center, min(edge_a, edge_b), max(edge_a, edge_b)


def draw_posts(ax):
    """機体のいる区画の、四隅の柱を描く。区画の中心は、タイヤの軸のまん中。"""
    for post_x in (LEFT_FACE_X - POST, RIGHT_FACE_X):
        for post_center_y in (FRONT_POST_Y, REAR_POST_Y):
            ax.add_patch(Rectangle((post_x, post_center_y - POST / 2), POST, POST, fc="#c0392b", ec="black"))


def draw_cell(ax, outline):
    """左の図：区画の中心に機体を置いて、上から見る。"""
    draw_posts(ax)
    draw_beam(ax, main_board.WALL_SENSORS[2], RIGHT_FACE_X)
    draw_beam(ax, main_board.WALL_SENSORS[3], LEFT_FACE_X)
    ax.add_patch(Polygon(outline, fc="#357a5b", ec="black", alpha=0.85))
    for tire_x in (-6.3, 29.6):
        ax.add_patch(Rectangle((tire_x, -2.8), 3.5, 15.6, fc="#444444"))

    # 区画の枠（柱の中心を結んだ線）と、区画の中心
    ax.add_patch(Rectangle((main_board.CENTER_X - CELL / 2, FRONT_POST_Y), CELL, CELL, fill=False, ec="gray", ls="--"))
    ax.plot(main_board.CENTER_X, AXLE_Y, "+", color="white", ms=16, mew=2)
    ax.text(main_board.CENTER_X, AXLE_Y + 8, "区画の中心\n＝タイヤの軸", ha="center", va="center", color="white", fontsize=12)
    ax.text(main_board.CENTER_X, FRONT_POST_Y - 6, "↑ 前", ha="center", fontsize=14)
    ax.text(main_board.CENTER_X, REAR_POST_Y + 5, f"1 区画 {CELL:.0f}mm（点線）", ha="center", fontsize=12)

    # 右の図で拡大する所
    ax.add_patch(Rectangle((RIGHT_FACE_X - 6, FRONT_POST_Y - 7), 14, 14, fill=False, ec="#1f5fbf", lw=2))
    ax.text(RIGHT_FACE_X + 8, FRONT_POST_Y + 11, "右上に拡大", ha="right", color="#1f5fbf", fontsize=12)
    ax.set_xlim(LEFT_FACE_X - 10, RIGHT_FACE_X + 10)
    ax.set_ylim(REAR_POST_Y + 10, FRONT_POST_Y - 12)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title("上から見た図", fontsize=15)


def draw_zoom(ax):
    """右上の図：右前の柱のまわりを、上から拡大する。光の当たる範囲（まん中・前の端・後ろの端の y）を返す。"""
    draw_posts(ax)
    center, front, rear = draw_beam(ax, main_board.WALL_SENSORS[2], RIGHT_FACE_X)
    ahead = FRONT_POST_Y - center
    ax.plot([RIGHT_FACE_X - 5, RIGHT_FACE_X + POST + 1], [FRONT_POST_Y, FRONT_POST_Y], color="black", ls="--", lw=1)
    ax.text(RIGHT_FACE_X + POST + 1.2, FRONT_POST_Y, "柱の中心", va="center", fontsize=12)
    ax.text(RIGHT_FACE_X + POST + 1.2, center - 0.3, f"光のまん中は\n柱の中心より\n{ahead:.1f}mm 前", va="bottom", color="#d4380d", fontsize=13)
    ax.text(RIGHT_FACE_X + POST / 2, FRONT_POST_Y + 1.7, "柱", ha="center", va="center", color="white", fontsize=16)
    ax.text(RIGHT_FACE_X - 5.5, FRONT_POST_Y - 6, "↑ 前", fontsize=12)
    ax.set_xlim(RIGHT_FACE_X - 6, RIGHT_FACE_X + 15)
    ax.set_ylim(FRONT_POST_Y + 7, FRONT_POST_Y - 7)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title("右前の柱の拡大（上から）", fontsize=15)
    return center, front, rear


def draw_face(ax, center, front, rear):
    """右下の図：右前の柱の通路側の面を、機体から見る。左が前、右が後ろ。横の 0 は柱の中心。"""
    height = main_board.opv_axis_z()
    x, _y, angle_deg, _name = main_board.WALL_SENSORS[2]
    path_length = (RIGHT_FACE_X - x) / math.sin(math.radians(angle_deg))
    half_height = path_length * math.tan(math.radians(HALF_BEAM_DEG))
    spot_x = (front + rear) / 2 - FRONT_POST_Y

    ax.add_patch(Rectangle((-POST / 2, 0), POST, WALL_H, fc="#eeb4ad", ec="black", lw=1.5))
    ax.add_patch(Ellipse((spot_x, height), rear - front, 2 * half_height, fc="#ff7a45", ec="#d4380d", alpha=0.6))
    ax.plot([0, 0], [-0.8, WALL_H + 0.8], color="black", ls="--", lw=1)
    ax.plot(center - FRONT_POST_Y, height, "o", color="#d4380d", ms=6)
    ax.plot([-13, 13], [0, 0], color="black", lw=2)
    ax.annotate("", (6, 0), (6, height), arrowprops={"arrowstyle": "<->"})
    ax.text(6.5, height / 2, f"床から\n{height:.0f}mm", va="center", fontsize=12)
    ax.annotate("", (-7, 0), (-7, WALL_H), arrowprops={"arrowstyle": "<->"})
    ax.text(-7.5, WALL_H / 2, f"柱の高さ\n{WALL_H:.0f}mm", va="center", ha="right", fontsize=12)
    ax.text(0, -2.6, "床", ha="center", fontsize=12)
    ax.text(-13, WALL_H, "← 前", fontsize=12)
    ax.text(13, WALL_H, "後ろ →", ha="right", fontsize=12)
    ax.set_xlim(-14, 14)
    ax.set_ylim(-4, 28)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title("同じ柱の通路側の面（機体から見た図）", fontsize=15)
    print(f"光のまん中：タイヤの軸から {AXLE_Y - center:.1f}mm 前、柱の中心から {FRONT_POST_Y - center:.1f}mm 前、床から {height:.2f}mm")
    print(f"光の大きさ（明るさが半分になる所まで）：前後 {rear - front:.1f}mm、上下 {2 * half_height:.1f}mm")
    print(f"光の前の端は、柱の前の角より {FRONT_POST_Y - POST / 2 - front:.1f}mm 前")


def main():
    outline = list(main_board.board_shape(main_board.board_solid()).exterior.coords)
    fig = plt.figure(figsize=(14, 9))
    cell_ax = fig.add_axes([0.01, 0.06, 0.56, 0.88])
    zoom_ax = fig.add_axes([0.58, 0.55, 0.41, 0.38])
    face_ax = fig.add_axes([0.58, 0.07, 0.41, 0.41])
    draw_cell(cell_ax, outline)
    center, front, rear = draw_zoom(zoom_ax)
    draw_face(face_ax, center, front, rear)
    fig.text(0.5, 0.02, "オレンジ：横の壁センサ（OPV322）の光。明るさが半分になる所まで（±3°）。計算の値で、実機では未確認",
             ha="center", fontsize=12)
    fig.savefig(HERE / "pillar_view.png", dpi=130)


if __name__ == "__main__":
    main()
