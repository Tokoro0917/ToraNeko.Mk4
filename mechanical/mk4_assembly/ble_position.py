"""BLE の立てる基板が、機体のどこに入るかを見る図を作る（ble_position.png）。

使い方:  python3 ble_position.py   （cadquery・matplotlib が必要）
左の図は、機体を裏（床の側）から透かした図。右の図は、機体の中心の近くを右から見た図。
"""
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt

import assembly

plt.rcParams["font.family"] = "IPAGothic"

# 図に描く部品と色
SHOWN = [
    ("メイン基板（板だけ）", "#2f7d4f", 0.25),
    ("ファンの台", "#3c78b4", 0.5),
    ("モーター（左）", "#8a8f98", 0.9),
    ("モーター（右）", "#8a8f98", 0.9),
    ("ファンの電源の基板", "#2f7d4f", 0.9),
    ("ToF の基板", "#d81b7a", 0.9),
    ("ファンの線", "#e0a020", 1.0),
    ("BLE の基板", "#e5484d", 1.0),
]


def draw(ax, shapes, axis_h, axis_v):
    """選んだ部品を、1 つの向きから見た影で描く。"""
    for name, color, alpha in SHOWN:
        for triangle in assembly.triangles_2d(shapes[name], axis_h, axis_v):
            ax.fill([point[0] for point in triangle], [point[1] for point in triangle], color=color, alpha=alpha, linewidth=0)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)


def main():
    shapes = {}
    for part in assembly.all_parts():
        shapes[part["name"]] = part["shape"]
    fig, (ax_bottom, ax_side) = plt.subplots(1, 2, figsize=(13, 6.5), width_ratios=[1, 1.35])
    draw(ax_bottom, shapes, 0, 1)
    ax_bottom.set_xlim(36, -9)    # 裏から見るので、左右を返す
    ax_bottom.set_ylim(29, -25)
    ax_bottom.set_title("裏から見た図（前が上。左右は返る）")
    ax_bottom.annotate("BLE の基板", (8.5, 5.5), (-1, -1), color="#e5484d", arrowprops={"color": "#e5484d", "arrowstyle": "->"})
    draw(ax_side, shapes, 1, 2)
    ax_side.set_xlim(-24, 29)
    ax_side.set_ylim(1, 20)
    ax_side.set_title("右から見た図（前が左）")
    ax_side.annotate("BLE の基板", (5.5, 6.3), (1, 2.2), color="#e5484d", arrowprops={"color": "#e5484d", "arrowstyle": "->"})
    ax_side.set_xlabel("赤：BLE　灰：走るモーター　青：ファンの台　黄：ファンの線　緑：メイン基板・ファンの電源")
    fig.tight_layout()
    fig.savefig(assembly.OUT / "ble_position.png", dpi=150)


if __name__ == "__main__":
    main()
