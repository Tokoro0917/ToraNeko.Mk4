"""漏れの大きさと、500g を吸うときのファンの電流・回転数の図（leak.png）を描く。
値は results.txt（sector.py の結果。床とのすき間 1.5mm を入れた計算）から書き写した。"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = ["IPAGothic"]
LEAK_MM = [0.03, 0.05, 0.07, 0.10, 0.15]
SHAPES = [
    ("前の羽根 φ14（まっすぐ・外の壁あり）", "#8d93a3", [0.45, 0.65, 0.91, 1.46, 2.94], [14.6, 14.3, 14.3, 16.8, 22.6]),
    ("本番 φ13.4（35°曲げ・壁なし）", "#1f77b4", [0.50, 0.60, 0.71, 0.94, 1.71], [16.2, 15.5, 15.0, 15.6, 19.8]),
    ("控え φ15（35°曲げ・壁なし）", "#e08a1e", [0.50, 0.69, 0.81, 1.10, 1.79], [13.7, 13.1, 12.8, 13.4, 15.7]),
]
fig, (left, right) = plt.subplots(1, 2, figsize=(11, 4.4), dpi=150)
for name, color, current, rpm in SHAPES:
    left.plot(LEAK_MM, current, "o-", color=color, label=name, linewidth=2)
    right.plot(LEAK_MM, rpm, "o-", color=color, label=name, linewidth=2)
left.set_ylabel("ファンの電流 [A]")
right.set_ylabel("回転数 [万 rpm]")
left.set_title("500g を吸うときの電流（計算）")
right.set_title("500g を吸うときの回転数（計算）")
for ax in [left, right]:
    ax.set_xlabel("スカートと床のすき間 [mm]")
    ax.set_ylim(0)
    ax.grid(alpha=0.3)
left.legend(fontsize=8, loc="upper left")
fig.tight_layout()
fig.savefig(Path(__file__).resolve().parent / "leak.png")
