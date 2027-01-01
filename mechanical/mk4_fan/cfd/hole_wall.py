"""吸い込み穴の大きさと、外の壁の近さをくらべたグラフ（hole_wall.png）を作る。

数字は sector.py の計算結果を書き写したもの（羽根 φ13.4、500g を吸うとき、粗いマス、広げる前のスカート）。
使い方: python3 hole_wall.py
"""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = "IPAGothic"
OUT = Path(__file__).resolve().parent

LEAK_MM = [0.01, 0.03, 0.05, 0.10]     # スカートと床のすき間
HOLE9_A = [0.35, 0.50, 0.61, 0.94]     # 今まで：穴 φ9、壁まで 3.4mm
HOLE9_NEAR_A = [0.21, 0.42, 0.68, 1.33]   # 穴 φ9、壁まで 0.5mm
HOLE8_A = [0.27, 0.41, 0.55, 0.98]     # 新しい形：穴 φ8、壁まで 3.4mm
HOLE76_NEAR_A = [0.18, 0.39, 0.62, 1.35]  # 穴 φ7.6、壁まで 0.5mm


def main():
    fig, ax = plt.subplots(figsize=(10, 6), dpi=110)
    ax.plot(LEAK_MM, HOLE9_A, "o-", color="#8a8f98", linewidth=2.5, label="今まで：穴 φ9、壁まで 3.4mm")
    ax.plot(LEAK_MM, HOLE8_A, "o-", color="#c8232c", linewidth=4, label="新しい形：穴 φ8、壁まで 3.4mm")
    ax.plot(LEAK_MM, HOLE9_NEAR_A, "s--", color="#e07b1a", linewidth=2, label="穴 φ9、壁まで 0.5mm")
    ax.plot(LEAK_MM, HOLE76_NEAR_A, "^--", color="#2e8b57", linewidth=2, label="穴 φ7.6、壁まで 0.5mm")
    ax.set_xlim(0, 0.105)
    ax.set_ylim(0, 1.5)
    ax.set_xlabel("スカートと床のすき間 [mm]", fontsize=14)
    ax.set_ylabel("500g を吸うときのファンの電流 [A]", fontsize=14)
    ax.set_title("吸い込み穴と外の壁を変えたときの電流（計算。少ないほどよい）", fontsize=15)
    ax.legend(fontsize=13, loc="upper left")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "hole_wall.png")


if __name__ == "__main__":
    main()
