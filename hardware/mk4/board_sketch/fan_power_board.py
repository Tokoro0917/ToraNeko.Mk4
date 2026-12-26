"""ファンの電源（MP8859）を別の小さな基板にして、メイン基板の裏の後ろに立てるときのスケッチ。

作者の案（2026-12-24）：「昇圧モジュールを裏側の後ろのほうに基板を立てるのはどうですか？」
部品の細かい位置と線は、fan_power_layout.py（2 段階目）のほうが新しい。ここは「入るか」と高さを見るためのもの。
部品を本物の大きさの四角で並べ、重なりとはみ出しがないかを確かめる。線はまだ引いていない。

【並べ方の考え方】電流の流れる順に、右から左へ並べる（作者：「後配線は、電流の流れを意識して、
ICの場所の入れ替えもいとわない」2026-12-24）。
  電池 → 入口のコンデンサ → MP8859 → コイル → MP8859 → 出口のコンデンサ → ファンの線（この基板に直接はんだ付け）
MP8859 は、入口（IN）・コイル（SW1・SW2）・出口（OUT）の足が、別々の辺に出ている（データシート 4 ページ）。
180° 回して置くと、IN が右下、OUT が左下、SW が下、I2C の足が上に来る。
コイルを IC の隣に置くと、入口か出口の道をふさぐ。そこで、コイルは基板の反対の面の、IC の真後ろに置き、
穴（ビア）でつなぐ。

使い方:  python3 fan_power_board.py   （matplotlib が必要）
出力:    fan_power_board.png  … 左が IC の面（機体の前から見た向き）、右が横から見た図

【座標】左の図は、x が基板の左から、z が床からの高さ [mm]。右の図の y は、機体の後ろが＋。
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

plt.rcParams["font.family"] = "IPAGothic"
OUT = Path(__file__).resolve().parent

# ---- まわりの高さ（mechanical/ の CAD の値。床から [mm]）
MAIN_BOARD_TOP_MM = 12.24
MAIN_BOARD_BOTTOM_MM = 11.44
FRAME_TOP_MM = 2.1
FRAME_BOTTOM_MM = 1.5
MOTOR_MOUNT_REAR_Y_MM = 20.0     # モーターマウントの後ろの端
MAIN_BOARD_REAR_Y_MM = 32.0

# ---- 立てる基板
BOARD_WIDTH_MM = 21.0
BOARD_THICKNESS_MM = 0.8
BOARD_FRONT_Y_MM = 22.0          # モーターマウントから 2mm。前の面のコンデンサ（高さ 1.45mm）が入る
FLOOR_GAP_MM = 0.8               # 下フレームとのすき間
PAD_HEIGHT_MM = 1.8              # メイン基板にはんだ付けするパッドの高さ
EDGE_GAP_MM = 0.3                # 部品と基板の縁のあいだ
COIL_HEIGHT_MM = 3.0             # コイル（後ろの面）
CAPACITOR_HEIGHT_MM = 1.45       # 前の面でいちばん背の高い部品

BOARD_BOTTOM_Z_MM = FRAME_TOP_MM + FLOOR_GAP_MM
PAD_BOTTOM_Z_MM = MAIN_BOARD_BOTTOM_MM - PAD_HEIGHT_MM

# ---- 部品：(名前, 左の端 x, 下の端 z, 幅, 高さ)。大きさは main_board_placement.py と同じ（まわりのすき間を入れた値）
# 前の面（IC の面）。右から左へ、電流の順
PARTS = [
    ("Cf入2", 18.3, 4.6, 2.0, 3.4),
    ("Cf入1", 16.2, 4.6, 2.0, 3.4),
    ("Cf0.1", 15.0, 4.6, 1.0, 1.9),
    ("MP8859", 11.2, 4.9, 3.6, 3.6),
    ("Cf0.1出", 10.0, 4.6, 1.0, 1.9),
    ("Cf出1", 7.9, 3.4, 2.0, 3.4),
    ("Cf出2", 5.8, 3.4, 2.0, 3.4),
    ("Cf出3", 3.7, 3.4, 2.0, 3.4),
    ("Cf出4", 1.6, 3.4, 2.0, 3.4),
    ("Cf出5", 4.2, 7.0, 3.4, 2.0),
    # IC の足のすぐそばに置く小さい部品
    ("Cb1", 13.1, 3.6, 1.9, 1.0),
    ("Cb2", 11.0, 3.6, 1.9, 1.0),
    ("Cvcc", 9.1, 7.0, 1.9, 1.0),
    ("Coc", 9.1, 8.2, 1.9, 1.0),
    ("Roc", 11.2, 8.6, 1.9, 1.0),
]
# 後ろの面（コイルの面）。IC の真後ろ
COIL = ("コイル", 10.1, 3.3, 5.8, 5.6)

# ---- つなぐ線：(名前, 左の端 x, 幅)。電池・ファン・GND は電流が大きいので、幅を広くする
PADS = [
    ("GND", 0.4, 7.6),
    ("SDA", 8.6, 1.2),
    ("SCL", 10.3, 1.2),
    ("EN", 12.0, 1.2),
    ("GND", 13.7, 2.8),
    ("電池", 17.0, 3.6),
]

# ---- ファンのモーターの線をはんだ付けするパッド（作者：「ファンのモータの線も立てるほうに」2026-12-24）
WIRE_PADS = [
    ("ファン\n＋", 0.35, 7.1, 1.7, 2.3),
    ("ファン\n−", 2.3, 7.1, 1.7, 2.3),
]


def count_mistakes():
    """重なっている部品と、置ける範囲からはみ出した部品を数える。"""
    mistakes = 0
    items = PARTS + WIRE_PADS
    for index, (name, x, z, width, height) in enumerate(items):
        too_left = x < EDGE_GAP_MM
        too_right = x + width > BOARD_WIDTH_MM - EDGE_GAP_MM
        too_low = z < BOARD_BOTTOM_Z_MM + EDGE_GAP_MM
        too_high = z + height > PAD_BOTTOM_Z_MM
        if too_left or too_right or too_low or too_high:
            print(f"  はみ出し：{name}")
            mistakes += 1
        for other_name, other_x, other_z, other_width, other_height in items[index + 1:]:
            overlap_x = x < other_x + other_width and other_x < x + width
            overlap_z = z < other_z + other_height and other_z < z + height
            if overlap_x and overlap_z:
                print(f"  重なり：{name} と {other_name}")
                mistakes += 1
    return mistakes


def draw_box(ax, x, y, width, height, color, text):
    """四角を 1 つ描いて、真ん中に名前を書く。"""
    ax.add_patch(Rectangle((x, y), width, height, facecolor=color, edgecolor="black", linewidth=0.8))
    ax.text(x + width / 2, y + height / 2, text, ha="center", va="center", fontsize=8)


def draw_arrow(ax, x_from, x_to, z):
    """電流の流れる向きを、太い矢印で描く。"""
    ax.annotate("", xy=(x_to, z), xytext=(x_from, z),
                arrowprops={"arrowstyle": "-|>", "color": "#1f5fbf", "linewidth": 2.5})


def draw_front(ax):
    """IC の面を描く。反対の面のコイルは点線で描く。"""
    board_height = MAIN_BOARD_BOTTOM_MM - BOARD_BOTTOM_Z_MM
    draw_box(ax, 0, BOARD_BOTTOM_Z_MM, BOARD_WIDTH_MM, board_height, "#f4f4ee", "")
    draw_box(ax, -3, MAIN_BOARD_BOTTOM_MM, 27, MAIN_BOARD_TOP_MM - MAIN_BOARD_BOTTOM_MM, "#8fc79f", "メイン基板")
    draw_box(ax, -3, FRAME_BOTTOM_MM, 27, FRAME_TOP_MM - FRAME_BOTTOM_MM, "#999999", "下フレーム")
    for name, x, width in PADS:
        draw_box(ax, x, PAD_BOTTOM_Z_MM, width, PAD_HEIGHT_MM, "#e8c15a", name)
    for name, x, z, width, height in PARTS:
        draw_box(ax, x, z, width, height, "#e07a74", name)
    for name, x, z, width, height in WIRE_PADS:
        draw_box(ax, x, z, width, height, "#e8c15a", name)
    name, x, z, width, height = COIL
    ax.add_patch(Rectangle((x, z), width, height, fill=False, edgecolor="#1f5fbf", linestyle="--", linewidth=2))
    ax.text(x + width / 2, 0.8, "青い点線：反対の面のコイル。青い矢印：大きな電流の向き", ha="center", fontsize=9,
            color="#1f5fbf")
    draw_arrow(ax, 20.6, 15.0, 4.2)
    draw_arrow(ax, 11.0, 1.0, 3.15)
    ax.set_xlim(-3.5, 24.5)
    ax.set_title(f"IC の面（幅 {BOARD_WIDTH_MM:.0f}mm × 高さ {board_height:.1f}mm）")
    ax.set_xlabel("基板の左から [mm]")


def draw_side(ax):
    """横から見た図を描く。"""
    board_height = MAIN_BOARD_BOTTOM_MM - BOARD_BOTTOM_Z_MM
    draw_box(ax, 10, MAIN_BOARD_BOTTOM_MM, MAIN_BOARD_REAR_Y_MM - 10, 0.8, "#8fc79f", "メイン基板")
    draw_box(ax, 10, FRAME_BOTTOM_MM, 27, FRAME_TOP_MM - FRAME_BOTTOM_MM, "#999999", "下フレーム")
    draw_box(ax, 10, FRAME_TOP_MM, MOTOR_MOUNT_REAR_Y_MM - 10, MAIN_BOARD_BOTTOM_MM - FRAME_TOP_MM,
             "#d9a441", "モーター\nマウント")
    draw_box(ax, BOARD_FRONT_Y_MM, BOARD_BOTTOM_Z_MM, BOARD_THICKNESS_MM, board_height, "#6fb487", "")
    draw_box(ax, BOARD_FRONT_Y_MM - CAPACITOR_HEIGHT_MM, 3.4, CAPACITOR_HEIGHT_MM, 5.6, "#e07a74", "")
    coil_y = BOARD_FRONT_Y_MM + BOARD_THICKNESS_MM
    draw_box(ax, coil_y, COIL[2], COIL_HEIGHT_MM, COIL[4], "#e07a74", "コイル")
    ax.set_xlim(9, 38)
    ax.set_title("横から見た図（右が機体の後ろ）")
    ax.set_xlabel("y [mm]")


def main():
    print(f"部品 {len(PARTS) + 1} 個（コイルを入れて）。まちがい {count_mistakes()} 個")
    board_height = MAIN_BOARD_BOTTOM_MM - BOARD_BOTTOM_Z_MM
    weight_g = BOARD_WIDTH_MM * board_height * BOARD_THICKNESS_MM * 1.9 / 1000   # ガラスエポキシは 1.9 g/cm³
    print(f"基板だけの重さ：約 {weight_g:.2f}g")
    rear_y = BOARD_FRONT_Y_MM + BOARD_THICKNESS_MM + COIL_HEIGHT_MM
    front_y = BOARD_FRONT_Y_MM - CAPACITOR_HEIGHT_MM
    print(f"前後に使う所：y {front_y:.2f}〜{rear_y:.1f}mm")

    figure, axes = plt.subplots(1, 2, figsize=(15, 5.5))
    draw_front(axes[0])
    draw_side(axes[1])
    for ax in axes:
        ax.set_ylim(0, 14)
        ax.set_aspect("equal")
        ax.set_ylabel("床からの高さ [mm]")
        ax.grid(True, alpha=0.3)
    figure.tight_layout()
    figure.savefig(OUT / "fan_power_board.png", dpi=130)


if __name__ == "__main__":
    main()
