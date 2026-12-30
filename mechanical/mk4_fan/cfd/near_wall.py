"""外の壁を羽根に近づけたときの電流を、グラフにする（near_wall.png）。

数字は sector.py の計算結果を書き写したもの（羽根 φ13.4、500g を吸うとき、広げる前のスカート）。
使い方: python3 near_wall.py
"""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = "IPAGothic"
OUT = Path(__file__).resolve().parent

LEAK_MM = [0.01, 0.03, 0.05, 0.10]             # スカートと床のすき間
NOW_A = [0.35, 0.50, 0.61, 0.94]               # 今の形：回る壁なし、止まった壁まで 3.4mm
NEAR_A = [0.21, 0.42, 0.68, 1.33]              # 今の羽根のまま、止まった壁を 0.5mm まで近づける
KOGUMA_A = [0.23, 0.45, 0.73, 1.42]            # KOGUMA の形：回る壁あり、止まった壁まで 0.5mm


def main():
    fig, ax = plt.subplots(figsize=(10, 6), dpi=110)
    ax.plot(LEAK_MM, NOW_A, "o-", color="#1f6fb5", linewidth=3)
    ax.plot(LEAK_MM, NEAR_A, "s-", color="#e07b1a", linewidth=3)
    ax.plot(LEAK_MM, KOGUMA_A, "^--", color="#2e8b57", linewidth=3)
    ax.text(0.102, 0.94, "今の形\n（壁まで 3.4mm）", color="#1f6fb5", fontsize=13, va="center")
    ax.text(0.102, 1.27, "今の羽根で\n壁まで 0.5mm", color="#e07b1a", fontsize=13, va="center")
    ax.text(0.102, 1.45, "KOGUMA の形\n（壁まで 0.5mm）", color="#2e8b57", fontsize=13, va="center")
    ax.axvline(0.04, color="#888888", linestyle=":", linewidth=2)
    ax.text(0.038, 1.5, "← 壁が近いほうが得", fontsize=14, ha="right")
    ax.text(0.042, 1.5, "壁が遠いほうが得 →", fontsize=14)
    ax.set_xlim(0, 0.128)
    ax.set_ylim(0, 1.6)
    ax.set_xticks([0, 0.02, 0.04, 0.06, 0.08, 0.10])
    ax.set_xlabel("スカートと床のすき間 [mm]", fontsize=14)
    ax.set_ylabel("500g を吸うときのファンの電流 [A]", fontsize=14)
    ax.set_title("外の壁の近さと電流（計算。少ないほどよい）", fontsize=16)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "near_wall.png")


if __name__ == "__main__":
    main()
