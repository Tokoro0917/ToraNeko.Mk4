"""羽根と、まわりの止まった壁の形を、いっしょに変えながら自動でたくさん試して、500g を吸うときの電流がいちばん少ない形を探す。

使い方:  python3 search_wall.py <作業のフォルダ> <終わりの時刻まで何分> <同時に解く数>      （numpy・scikit-learn・OpenFOAM が必要）
         もう一度動かすと、前の結果（results.jsonl）の続きから探す

流れ：
  1. はじめは、形をばらばらに散らして試す
  2. そのあとは、試した結果から「まだ試していない形の電流」を予想する式（ガウス過程という）を作り、
     よさそうな形と、予想のはっきりしない形を選んで、また計算する。これをくり返す
スカートの漏れは 0.05mm と 0.10mm の 2 通りで計算し、平均の点数で選ぶ（どちらでも強い形にするため）。
"""
import json
import math
import os
import shutil
import sys
import time
import warnings
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED

import numpy as np
from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import ConstantKernel, Matern, WhiteKernel

import post
import sector

WORK = sys.argv[1]
END_TIME = time.time() + float(sys.argv[2]) * 60
RESULTS = os.path.join(WORK, "results.jsonl")
LEAKS = [0.05, 0.10]
WORKERS = int(sys.argv[3])   # 同時に解く数
FIRST_COUNT = 30            # ばらばらに試す数（前の結果の数も入れて）

# 0〜1 の数 9 個から、羽根と止まった壁の形を決める
# （2026-12-29：動かないふた・案内の羽はどれも悪かったので外し、羽の下の板 ＋ 逆流を止める筒と、斜めの壁を足した）
RANGES = {"tip": (6.0, 8.5), "blades": (5, 13), "height": (1.2, 3.0), "sweep": (5, 65), "hole": (3.5, 5.5)}
WALL_R_LIMIT = 12.0          # 止まった輪の半径の上限（前のねじと、左右のモーターマウントがある）
LIP_CLEARANCE = 0.3          # 筒と、羽の下の板の穴のすき間


def shape_from(numbers):
    s = {}
    names = list(RANGES)
    for i in range(len(names)):
        low, high = RANGES[names[i]]
        s[names[i]] = round(low + (high - low) * numbers[i], 2)
    s["blades"] = int(round(s["blades"]))
    s["inner"] = 1.6         # 羽はハブから生やす（離すと割れる）
    s["rim"] = 0
    s["gap"] = 0.5
    s["floor"] = 1
    if numbers[5] > 0.35:    # 羽の下にも板を付け、穴のふちから筒を立てる
        s["lip_h"] = 0.75
        s["shroud"] = round(s["hole"] + 0.4 + LIP_CLEARANCE, 2)
    near = s["tip"] + 1.2
    s["ring"] = round(near + (WALL_R_LIMIT - near) * numbers[6], 2)
    s["ring_h"] = round(1.2 + 4.8 * numbers[7], 2)           # 輪の高さ 1.2〜6.0mm
    s["lift"] = round(max(0.0, 1.2 * numbers[8] - 0.2), 2)   # 斜めの壁の高さ 0〜1.0mm
    return s


def features(numbers):
    """予想の式に入れる数。下の板のあるなしは、離れた点として扱う。"""
    values = list(numbers)
    values[5] = 0.0
    if numbers[5] > 0.35:
        values[5] = 0.7
    return values


def score_of(points):
    """点数（小さいほどよい）。直径を変えて回転数を 15.5 万 rpm にそろえたときの、おおよその電流 [A] の平均。
    よい形どうしでは、電流 × 回転数（＝羽根を回す力）がほぼ同じで、直径でつり合いを選べるため。"""
    total = 0.0
    for point in points:
        total += (point["current"] - post.MOTOR_NO_LOAD_A) * point["rpm"] / 155000
    return round(total / len(points), 4)


def try_shape(name, shape):
    """1 つの形を、漏れ 2 通りで計算して、電流などと点数を返す。"""
    record = {"name": name, "shape": shape, "points": []}
    for leak in LEAKS:
        case = os.path.join(WORK, f"{name}_{int(leak * 100)}")
        s, rows = sector.solve(case, dict(shape, leak=leak, fine=1.25, steps=600))
        pressure, torque, flow = rows.mean(axis=0)
        shutil.rmtree(case)
        rpm, new_torque, current, voltage = post.motor_point(pressure, torque, s["rpm"] * 2 * math.pi / 60, post.TARGET_G)
        record["points"].append({"leak": leak, "rpm": round(rpm), "current": round(current, 3), "voltage": round(voltage, 2),
                                 "spread": round(float(rows[:, 1].std() / torque), 3)})
    record["score"] = score_of(record["points"])
    return record


def choose(done, random):
    """これまでの結果から、次に試す形を 1 つ選ぶ。"""
    x = np.array([features(d["numbers"]) for d in done])
    y = np.log(np.array([min(d["score"], 6.0) for d in done]))
    kernel = ConstantKernel(0.3) * Matern(length_scale=np.full(x.shape[1], 0.6), length_scale_bounds=(0.1, 20), nu=2.5) + WhiteKernel(0.003, (0.0005, 0.05))
    model = GaussianProcessRegressor(kernel, normalize_y=True, n_restarts_optimizer=1, random_state=int(random.integers(1e9)))
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        model.fit(x, y)
    # 候補：でたらめな形と、上位の形を少し変えたもの
    candidates = [random.random(9) for i in range(3000)]
    order = np.argsort(y)
    for i in order[:8]:
        base = np.array(done[i]["numbers"])
        for j in range(400):
            step = random.normal(0, 0.12, 9) * (random.random(9) < 0.5)
            candidates.append(np.clip(base + step, 0, 0.9999))
    mean, spread = model.predict(np.array([features(c) for c in candidates]), return_std=True)
    bravery = random.choice([0.3, 1.0, 2.0])      # 大きいほど、予想のはっきりしない形も試す
    return candidates[int(np.argmin(mean - bravery * spread))]


def main():
    os.makedirs(WORK, exist_ok=True)
    random = np.random.default_rng(int(time.time()))
    done = []
    if os.path.exists(RESULTS):
        for line in open(RESULTS):
            done.append(json.loads(line))
    count = len(done)
    # はじめの散らし方：1 つ 1 つの数が、範囲の中でかたよらないように並べる
    first = []
    if count < FIRST_COUNT:
        columns = []
        for i in range(9):
            columns.append((random.permutation(FIRST_COUNT) + random.random(FIRST_COUNT)) / FIRST_COUNT)
        first = [list(row) for row in np.array(columns).T][: FIRST_COUNT - count]
    running = {}
    with ThreadPoolExecutor(WORKERS) as pool:
        while time.time() < END_TIME or running:
            while len(running) < WORKERS and time.time() < END_TIME:
                if first:
                    numbers = first.pop()
                else:
                    numbers = choose(done + [dict(numbers=n, score=float(np.median([d["score"] for d in done]))) for n in running.values()], random)
                numbers = [float(n) for n in numbers]
                count += 1
                running[pool.submit(try_shape, f"s{count:03d}_{int(time.time()) % 100000}", shape_from(numbers))] = numbers
            finished, _ = wait(running, return_when=FIRST_COMPLETED)
            for job in finished:
                numbers = running.pop(job)
                try:
                    record = job.result()
                except Exception as error:
                    print("計算できなかった形：", shape_from(numbers), repr(error)[:200], flush=True)
                    continue
                if not math.isfinite(record["score"]) or record["score"] <= 0:
                    print("おかしな値：", record, flush=True)
                    continue
                record["numbers"] = numbers
                done.append(record)
                with open(RESULTS, "a") as f:
                    f.write(json.dumps(record) + "\n")


main()
