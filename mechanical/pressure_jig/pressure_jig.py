"""負圧を測る板の、穴の位置と機体の置き場所の型紙（A4）と、装置の図を作る。

出力:
    template.pdf … 板に貼って、穴をあける位置と、機体を置く線をうつす型紙（縮めないで印刷する）
    setup.png    … 装置の全体の図

使い方: python3 pressure_jig.py
"""

import sys
from pathlib import Path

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
WATER_G_PER_CM3 = 1.0     # 水の密度 [g/cm³]
MK3_SKIRT_MM2 = 730.0     # Mk3 のスカートの吸う広さ [mm²]


def grams_per_cm(area_mm2):
    """水が 1cm 上がったときの吸う力 [g]。水の重さ × 高さ 1cm × 吸う広さ。"""
    area_cm2 = area_mm2 / 100.0
    return WATER_G_PER_CM3 * 1.0 * area_cm2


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
    """装置を横から見た図。長さの割合は本物とちがう。"""
    fig, ax = plt.subplots(figsize=(11, 9), dpi=100)
    ax.set_xlim(0, 110)
    ax.set_ylim(0, 92)
    ax.axis("off")
    # 机と板
    ax.add_patch(Rectangle((5, 62), 62, 3, color="#b08d62"))
    ax.add_patch(Rectangle((9, 40), 3, 22, color="#b08d62"))
    ax.text(16, 58, "机（高さ 70cm 以上）", fontsize=13)
    ax.add_patch(Rectangle((30, 65), 3, 5, color="#999999"))
    ax.add_patch(Rectangle((80, 65), 3, 5, color="#999999"))
    ax.add_patch(Rectangle((67, 62), 18, 3, color="#b08d62"))
    ax.add_patch(Rectangle((26, 70), 28.5, 2, color="#30343a"))
    ax.add_patch(Rectangle((55.5, 70), 31.5, 2, color="#30343a"))
    ax.text(24, 70, "平らな板", ha="right", fontsize=13)
    # 機体
    ax.add_patch(Rectangle((38, 75), 34, 1.2, color="#4a4c50"))
    ax.add_patch(Circle((55, 77.5), 5.5, fill=False, edgecolor="#222222", linewidth=5))
    ax.add_patch(Rectangle((43, 82), 24, 5, color="#5b8ed0"))
    ax.plot([41, 38], [75, 72.2], color="#3c8dbc", linewidth=3)
    ax.plot([69, 72], [75, 72.2], color="#3c8dbc", linewidth=3)
    ax.text(74, 80, "機体（ふつうに置くだけ）", fontsize=13)
    # チューブと水
    ax.plot([55, 55, 89, 89, 94, 94], [71.5, 67.5, 67.5, 60, 57, 8], color="#7fb6d8", linewidth=6, solid_joinstyle="round")
    ax.plot([94, 94], [8, 38], color="#c02030", linewidth=4)
    ax.add_patch(Rectangle((87, 4), 14, 9, fill=False, edgecolor="#555555", linewidth=2))
    ax.add_patch(Rectangle((87.3, 4.3), 13.4, 6, color="#c02030", alpha=0.5))
    ax.text(85, 6, "床に置いたコップ\n（色を付けた水）", ha="right", fontsize=13)
    ax.annotate("", (98, 38), (98, 10.3), arrowprops={"arrowstyle": "<->", "color": "black"})
    ax.text(83, 26, "上がった高さを\nものさしで読む", ha="right", fontsize=15, color="#c02030")
    ax.text(83, 18, f"Mk4：1cm ＝ 約 {grams_per_cm(frame.skirt_inner().area):.1f}g\nMk3：1cm ＝ 約 {grams_per_cm(MK3_SKIRT_MM2):.1f}g", ha="right", fontsize=14)
    ax.text(45, 50, "板の裏から透明なチューブ\n（つなぎ目は空気が漏れないようにふさぐ）", ha="center", va="center", fontsize=13)
    ax.set_title("負圧を測る装置（横から見た図。大きさの割合は本物とちがう）", fontsize=15)
    fig.tight_layout()
    fig.savefig(OUT / "setup.png")


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    draw_template()
    draw_setup()
    area = frame.skirt_inner().area
    print(f"Mk4：吸う広さ {area:.0f}mm²、水 1cm で {grams_per_cm(area):.2f}g、500g は {500 / grams_per_cm(area):.1f}cm")
    print(f"Mk3：吸う広さ {MK3_SKIRT_MM2:.0f}mm²、水 1cm で {grams_per_cm(MK3_SKIRT_MM2):.2f}g、130g は {130 / grams_per_cm(MK3_SKIRT_MM2):.1f}cm")
