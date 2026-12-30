"""負圧を測る装置の、型紙（A4）・印刷する部品・図を作る。

出力:
    template.pdf   … 板に貼って、穴をあける位置と、機体を置く線をうつす型紙（縮めないで印刷する）
    sensor_box.stl … センサを入れて、板の裏に貼る箱（開いた面が上。そのままの向きで印刷する）
    foot.stl       … 板の足（4 個印刷する）
    setup.png      … 装置の図

使い方: python3 pressure_jig.py
"""

import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、ファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

OUT = Path(__file__).resolve().parent
sys.path.append(str(OUT.parent / "mk4_frame"))
import lower_frame as frame   # 機体の外形・スカートの形は、下フレームの値を使う

# ---- 調整用パラメータ ------------------------------------------------------
HOLE_BEHIND_AXLE = 10.0   # 穴の位置。タイヤの軸から後ろへ [mm]（吸い込みの穴から離す。Mk3 でも Mk4 でもスカートの中に入る）
HOLE_D = 1.5              # 穴の直径 [mm]
MK3_SKIRT_MM2 = 730.0     # Mk3 のスカートの吸う広さ [mm²]
BOX_INNER = 14.0          # 箱の中の縦と横 [mm]（センサの基板は 12 × 12mm）
BOX_DEPTH = 9.0           # 箱の中の深さ [mm]（基板・部品・裏のはんだと線が入る）
BOX_WALL = 6.0            # 箱の横の壁の厚さ [mm]。上の面が、板に貼るのりしろになる
BOX_BOTTOM = 2.0          # 箱の底の厚さ [mm]
WIRE_HOLE_D = 4.0         # 線 4 本を通す穴の直径 [mm]。通したあと、すき間をふさぐ
FOOT_D = 14.0             # 足の直径 [mm]
FOOT_HEIGHT = 15.0        # 足の高さ [mm]（箱の高さ 11mm より高くする）


def grams_per_hpa(area_mm2):
    """負圧 1hPa のときの吸う力 [g]。1hPa = 100Pa。"""
    force_n = 100.0 * area_mm2 / 1000000.0
    return force_n / 9.81 * 1000.0


def sensor_box():
    """センサを入れる箱。上が開いていて、板の裏に貼るとふたになる。"""
    outer = BOX_INNER + 2 * BOX_WALL
    height = BOX_BOTTOM + BOX_DEPTH
    body = cq.Workplane("XY").rect(outer, outer).extrude(height).edges("|Z").fillet(3.0)
    pocket = cq.Workplane("XY", origin=(0, 0, BOX_BOTTOM)).rect(BOX_INNER, BOX_INNER).extrude(BOX_DEPTH)
    wire_hole = (cq.Workplane("YZ", origin=(0, 0, BOX_BOTTOM + WIRE_HOLE_D / 2 + 0.5))
                 .circle(WIRE_HOLE_D / 2).extrude(outer))   # まん中から右の壁の外まで
    return body.cut(pocket).cut(wire_hole)


def foot():
    """板の足。"""
    return cq.Workplane("XY").circle(FOOT_D / 2).extrude(FOOT_HEIGHT)


def draw_template():
    """型紙を、A4 の本当の大きさで PDF に出す。"""
    page_width_mm = 210.0
    page_height_mm = 297.0
    fig = plt.figure(figsize=(page_width_mm / 25.4, page_height_mm / 25.4))   # 1 インチ = 25.4mm
    ax = fig.add_axes([0, 0, 1, 1])   # 紙いっぱいを、mm の目もりで使う
    ax.set_xlim(0, page_width_mm)
    ax.set_ylim(page_height_mm, 0)
    ax.axis("off")
    move_x = 105.0 - frame.CENTER_X   # 機体の中心線を、紙のまん中にする
    move_y = 120.0 - frame.AXLE_Y     # タイヤの軸を、紙の上から 120mm にする

    outline = frame.outline_points()
    outline.append(outline[0])        # 線を閉じるために、最初の点をもう 1 回足す
    xs = []
    ys = []
    for x, y in outline:
        xs.append(x + move_x)
        ys.append(y + move_y)
    ax.plot(xs, ys, color="black", linewidth=0.6)

    xs = []
    ys = []
    for x, y in frame.skirt_inner().exterior.coords:
        xs.append(x + move_x)
        ys.append(y + move_y)
    ax.plot(xs, ys, color="#3c8dbc", linewidth=0.6, linestyle="--")

    hole_y = 120.0 + HOLE_BEHIND_AXLE
    ax.plot([50, 160], [120, 120], color="#888888", linewidth=0.5)       # タイヤの軸の線
    ax.plot([105, 105], [70, 175], color="#888888", linewidth=0.5)       # 機体の中心線
    ax.add_patch(Circle((105, hole_y), HOLE_D / 2, fill=False, edgecolor="#d1495b", linewidth=0.8))
    ax.plot([99, 111], [hole_y, hole_y], color="#d1495b", linewidth=0.4)
    ax.text(105, 30, "負圧を測る板の型紙", ha="center", fontsize=14)
    ax.text(105, 40, "倍率 100% で印刷する。下の線が 50mm なら成功", ha="center", fontsize=10)
    ax.text(105, 66, "前", ha="center", fontsize=10)
    ax.text(162, 121, "タイヤの軸", fontsize=9)
    ax.text(113, hole_y + 1, f"穴 φ{HOLE_D}", fontsize=9, color="#d1495b")
    ax.plot([80, 130], [195, 195], color="black", linewidth=0.8)
    ax.plot([80, 80], [193, 197], color="black", linewidth=0.8)
    ax.plot([130, 130], [193, 197], color="black", linewidth=0.8)
    ax.text(105, 203, "50mm", ha="center", fontsize=9)
    ax.text(105, 216, "黒：Mk4 の外形（機体を置く所）　青：スカートの中　灰：中心線とタイヤの軸", ha="center", fontsize=9)
    ax.text(105, 224, "Mk3 は、中心線とタイヤの軸を合わせて置く", ha="center", fontsize=9)
    fig.savefig(OUT / "template.pdf", metadata={"CreationDate": None})   # 日付を入れない（中身が同じなら、同じファイルになる）


def draw_setup():
    """装置を横から切った図。高さは見やすいようにのばしてある。"""
    fig, ax = plt.subplots(figsize=(12, 7), dpi=100)
    ax.set_xlim(0, 120)
    ax.set_ylim(0, 70)
    ax.axis("off")
    ax.add_patch(Rectangle((4, 4), 112, 3, color="#b08d62"))              # 机
    ax.text(8, 1, "机", fontsize=13)
    ax.add_patch(Rectangle((14, 7), 7, 22, color="#a0a5ad"))              # 足
    ax.add_patch(Rectangle((82, 7), 7, 22, color="#a0a5ad"))
    ax.add_patch(Rectangle((10, 29), 43.2, 4, color="#30343a"))           # 板（穴で 2 つに分かれて見える）
    ax.add_patch(Rectangle((54.8, 29), 38.2, 4, color="#30343a"))
    ax.text(9, 34.5, "平らな板", fontsize=13)
    # センサの箱
    ax.add_patch(Rectangle((40, 12), 28, 17, color="#e0803a"))
    ax.add_patch(Rectangle((46, 15), 16, 14, color="#dff0fa"))
    ax.add_patch(Rectangle((47.5, 19), 13, 1.8, color="#1f7a3c"))
    ax.add_patch(Rectangle((52.7, 20.8), 2.8, 1.5, color="#111111"))
    ax.annotate("気圧センサ", (52.7, 21.5), (25, 21), fontsize=13, va="center", arrowprops={"arrowstyle": "-"})
    ax.text(54, 9, "印刷した箱（板の裏に貼る）", ha="center", fontsize=12)
    ax.plot([60, 74, 78, 96], [18, 18, 14, 14], color="#c02030", linewidth=2.5)
    ax.add_patch(Rectangle((96, 9), 16, 8, color="#2a9d3c"))
    ax.text(104, 13, "Pico H", ha="center", va="center", fontsize=13, color="white")
    ax.plot([112, 118], [13, 13], color="black", linewidth=3)
    ax.text(104, 19, "USB で PC へ", ha="center", fontsize=12)
    # 機体
    ax.add_patch(Rectangle((30, 38), 46, 1.5, color="#4a4c50"))
    ax.add_patch(Circle((50, 41.5), 8, fill=False, edgecolor="#222222", linewidth=6))
    ax.add_patch(Rectangle((37, 50), 32, 7, color="#5b8ed0"))
    ax.plot([34, 30], [38, 33.4], color="#3c8dbc", linewidth=3)
    ax.plot([72, 76], [38, 33.4], color="#3c8dbc", linewidth=3)
    ax.text(79, 46, "機体（ふつうに置くだけ）", fontsize=13)
    ax.annotate("スカートの中の気圧が\n穴を通って箱に伝わる", (54, 32), (79, 38), fontsize=12, va="center", color="#c02030",
                arrowprops={"arrowstyle": "->", "color": "#c02030"})
    ax.set_title("負圧を測る装置（横から切った図。高さはのばして描いた）", fontsize=15)
    fig.tight_layout()
    fig.savefig(OUT / "setup.png")


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    draw_template()
    draw_setup()
    box = sensor_box()
    cq.exporters.export(box, str(OUT / "sensor_box.stl"), tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(foot(), str(OUT / "foot.stl"), tolerance=0.02, angularTolerance=0.1)
    print(f"箱：かたまり {box.solids().size()} 個、形に問題なし {box.val().isValid()}")
    area = frame.skirt_inner().area
    print(f"Mk4：吸う広さ {area:.0f}mm²、1hPa で {grams_per_hpa(area):.2f}g、500g は {500 / grams_per_hpa(area):.1f}hPa")
    print(f"Mk3：吸う広さ {MK3_SKIRT_MM2:.0f}mm²、1hPa で {grams_per_hpa(MK3_SKIRT_MM2):.2f}g、130g は {130 / grams_per_hpa(MK3_SKIRT_MM2):.1f}hPa")
