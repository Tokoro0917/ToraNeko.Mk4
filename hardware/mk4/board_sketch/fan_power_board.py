"""ファンの電源（MP8859）を別の小さな基板にして、メイン基板の裏の後ろに立てる案のスケッチ。

作者の案（2026-12-24）：「昇圧モジュールを裏側の後ろのほうに基板を立てるのはどうですか？」
部品を本物の大きさの四角で並べ、重なりとはみ出しがないかを確かめる。線はまだ引いていない。

使い方:  python3 fan_power_board.py   （matplotlib が必要）
出力:    fan_power_board.png  … 左が部品の面、右が横から見た図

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
BOARD_WIDTH_MM = 24.0
BOARD_THICKNESS_MM = 0.8
BOARD_FRONT_Y_MM = 21.0          # モーターマウントから 1mm あける
FLOOR_GAP_MM = 0.8               # 下フレームとのすき間
PAD_HEIGHT_MM = 1.8              # メイン基板にはんだ付けするパッドの高さ
EDGE_GAP_MM = 0.3                # 部品と基板の縁のあいだ
COIL_HEIGHT_MM = 3.0             # いちばん背の高い部品

BOARD_BOTTOM_Z_MM = FRAME_TOP_MM + FLOOR_GAP_MM
PAD_BOTTOM_Z_MM = MAIN_BOARD_BOTTOM_MM - PAD_HEIGHT_MM

# ---- 部品：(名前, 左の端 x, 下の端 z, 幅, 高さ)。大きさは main_board_placement.py と同じ（まわりのすき間を入れた値）
PARTS = [
    ("Cf入1", 0.4, 3.3, 3.4, 2.0),
    ("Cf0.1", 0.4, 5.4, 1.9, 1.0),
    ("Cvcc", 0.4, 6.5, 1.9, 1.0),
    ("Roc", 0.4, 7.6, 1.9, 1.0),
    ("Coc", 2.4, 7.6, 1.9, 1.0),
    ("MP8859", 4.4, 3.6, 3.6, 3.6),
    ("Cb1", 4.4, 7.6, 1.9, 1.0),
    ("Cb2", 6.4, 7.6, 1.9, 1.0),
    ("コイル", 8.5, 3.4, 5.8, 5.6),
    ("Cf出1", 14.5, 3.3, 3.4, 2.0),
    ("Cf出2", 14.5, 5.4, 3.4, 2.0),
    ("Cf出3", 14.5, 7.5, 3.4, 2.0),
    ("Cf出4", 18.1, 3.3, 3.4, 2.0),
    ("Cf出5", 18.1, 5.4, 3.4, 2.0),
    ("Cf0.1出", 18.1, 7.5, 1.9, 1.0),
]

# ---- つなぐ線：(名前, 左の端 x, 幅)。電池・ファン・GND は電流が大きいので、幅を広くする
PADS = [
    ("電池", 0.5, 4.0),
    ("GND", 5.0, 4.0),
    ("SCL", 9.6, 1.2),
    ("SDA", 11.4, 1.2),
    ("EN", 13.2, 1.2),
    ("GND", 15.0, 4.0),
    ("ファン＋", 19.5, 4.0),
]


def count_mistakes():
    """重なっている部品と、置ける範囲からはみ出した部品を数える。"""
    mistakes = 0
    for index, (name, x, z, width, height) in enumerate(PARTS):
        too_left = x < EDGE_GAP_MM
        too_right = x + width > BOARD_WIDTH_MM - EDGE_GAP_MM
        too_low = z < BOARD_BOTTOM_Z_MM + EDGE_GAP_MM
        too_high = z + height > PAD_BOTTOM_Z_MM
        if too_left or too_right or too_low or too_high:
            print(f"  はみ出し：{name}")
            mistakes += 1
        for other_name, other_x, other_z, other_width, other_height in PARTS[index + 1:]:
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


def draw_front(ax):
    """部品の面を描く。"""
    board_height = MAIN_BOARD_BOTTOM_MM - BOARD_BOTTOM_Z_MM
    draw_box(ax, 0, BOARD_BOTTOM_Z_MM, BOARD_WIDTH_MM, board_height, "#f4f4ee", "")
    draw_box(ax, -3, MAIN_BOARD_BOTTOM_MM, 30, MAIN_BOARD_TOP_MM - MAIN_BOARD_BOTTOM_MM, "#8fc79f", "メイン基板")
    draw_box(ax, -3, FRAME_BOTTOM_MM, 30, FRAME_TOP_MM - FRAME_BOTTOM_MM, "#999999", "下フレーム")
    for name, x, width in PADS:
        draw_box(ax, x, PAD_BOTTOM_Z_MM, width, PAD_HEIGHT_MM, "#e8c15a", name)
    for name, x, z, width, height in PARTS:
        draw_box(ax, x, z, width, height, "#e07a74", name)
    ax.set_xlim(-3.5, 27.5)
    ax.set_title(f"部品の面（幅 {BOARD_WIDTH_MM:.0f}mm × 高さ {board_height:.1f}mm）")
    ax.set_xlabel("基板の左から [mm]")


def draw_side(ax):
    """横から見た図を描く。"""
    board_height = MAIN_BOARD_BOTTOM_MM - BOARD_BOTTOM_Z_MM
    draw_box(ax, 10, MAIN_BOARD_BOTTOM_MM, MAIN_BOARD_REAR_Y_MM - 10, 0.8, "#8fc79f", "メイン基板")
    draw_box(ax, 10, FRAME_BOTTOM_MM, 27, FRAME_TOP_MM - FRAME_BOTTOM_MM, "#999999", "下フレーム")
    draw_box(ax, 10, FRAME_TOP_MM, MOTOR_MOUNT_REAR_Y_MM - 10, MAIN_BOARD_BOTTOM_MM - FRAME_TOP_MM,
             "#d9a441", "モーター\nマウント")
    draw_box(ax, BOARD_FRONT_Y_MM, BOARD_BOTTOM_Z_MM, BOARD_THICKNESS_MM, board_height, "#6fb487", "")
    coil_y = BOARD_FRONT_Y_MM + BOARD_THICKNESS_MM
    draw_box(ax, coil_y, 3.6, COIL_HEIGHT_MM, 5.2, "#e07a74", "コイル")
    ax.set_xlim(9, 38)
    ax.set_title("横から見た図（右が機体の後ろ）")
    ax.set_xlabel("y [mm]")


def main():
    print(f"部品 {len(PARTS)} 個。まちがい {count_mistakes()} 個")
    board_height = MAIN_BOARD_BOTTOM_MM - BOARD_BOTTOM_Z_MM
    weight_g = BOARD_WIDTH_MM * board_height * BOARD_THICKNESS_MM * 1.9 / 1000   # ガラスエポキシは 1.9 g/cm³
    print(f"基板だけの重さ：約 {weight_g:.2f}g")
    rear_y = BOARD_FRONT_Y_MM + BOARD_THICKNESS_MM + COIL_HEIGHT_MM
    print(f"前後に使う所：y {BOARD_FRONT_Y_MM:.1f}〜{rear_y:.1f}mm")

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
