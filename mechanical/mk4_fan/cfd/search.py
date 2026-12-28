"""羽根の形を、自動でたくさん試して、500g を吸うときの電流がいちばん少ない形を探す。

使い方:  python3 search.py <作業のフォルダ> <終わりの時刻まで何分>      （numpy・scikit-learn・OpenFOAM が必要）
         もう一度動かすと、前の結果（results.jsonl）の続きから探す

流れ：
  1. はじめは、形をばらばらに散らして試す
  2. そのあとは、試した結果から「まだ試していない形の電流」を予想する式（ガウス過程という）を作り、
     よさそうな形と、予想のはっきりしない形を選んで、また計算する。これをくり返す
スカートの漏れは 0.03mm と 0.10mm の 2 通りで計算し、平均の点数で選ぶ（どちらでも強い形にするため）。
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
LEAKS = [0.03, 0.10]
WORKERS = 4
FIRST_COUNT = 48            # ばらばらに試す数
RPM_LIMIT = 145000          # これより速く回す形は減点（モーターの軸受けとブラシのため）
TIP_LIMIT_M_S = 106         # 羽の先がこれより速い形は減点（羽根が割れないため。今の羽根の 14.4 万 rpm と同じ）

# 0〜1 の数 9 個から、形を決める。それぞれの範囲
# （2026-12-28 に、よい形が端に張りついたので、穴を 3.5 → 2.4mm、輪を羽根の外 3 → 7mm まで広げ、すき間も変えるようにした）
RANGES = {"tip": (6.0, 11.0), "blades": (4, 16), "height": (1.0, 3.4), "sweep": (-30, 80), "inner": (0.0, 1.0), "hole": (2.4, 6.0)}
GAP_RANGE = (0.35, 0.6)      # 下フレームとのすき間。0.35 より小さいと、印刷のずれと軸の傾きで当たりそう
RING_RANGE = (0.5, 7.0)      # 羽根の外の端から、止まった輪まで


def shape_from(numbers):
    s = {}
    names = list(RANGES)
    for i in range(len(names)):
        low, high = RANGES[names[i]]
        s[names[i]] = round(low + (high - low) * numbers[i], 2)
    s["blades"] = int(round(s["blades"]))
    # 内の端：0 はハブから、1 は羽の先の 65% の所から
    s["inner"] = round(1.6 + (0.65 * s["tip"] - 1.6) * numbers[4], 2)
    # 外側の作り 3 通り：壁も板もなし／回る外の壁あり／羽の下にも板
    style = min(2, int(numbers[6] * 3))
    s["rim"] = 0
    s["shroud"] = 0
    if style == 1:
        s["rim"] = 1
    if style == 2:
        s["shroud"] = round(max(3.0, min(s["hole"], 0.7 * s["tip"])), 2)
    # 止まった輪：半分は輪なし、半分は羽根の外 0.5〜7mm
    s["ring"] = 0
    if numbers[7] > 0.5:
        s["ring"] = round(s["tip"] + 0.6 * s["rim"] + RING_RANGE[0] + (RING_RANGE[1] - RING_RANGE[0]) * (numbers[7] - 0.5) * 2, 2)
    s["gap"] = round(GAP_RANGE[0] + (GAP_RANGE[1] - GAP_RANGE[0]) * numbers[8], 3)
    # 羽の内の端で、羽どうしがくっつきそうな形は、内の端を外へ動かす
    smallest = s["blades"] * 0.6 / 0.6 / (2 * math.pi)
    s["inner"] = max(s["inner"], round(smallest, 2))
    return s


def features(numbers):
    """予想の式に入れる数。外側の作りと輪のあるなしは、離れた点として扱う。"""
    style = min(2, int(numbers[6] * 3))
    values = list(numbers[:6]) + [0.0, 0.0, 0.0, 0.0, 0.0, numbers[8]]
    values[6 + style] = 0.7
    if numbers[7] > 0.5:
        values[9] = 0.5
        values[10] = (numbers[7] - 0.5) * 2 * 0.5
    return values


def try_shape(name, shape):
    """1 つの形を、漏れ 2 通りで計算して、電流などと点数（小さいほどよい）を返す。"""
    record = {"name": name, "shape": shape, "points": []}
    scores = []
    for leak in LEAKS:
        case = os.path.join(WORK, f"{name}_{int(leak * 100)}")
        wanted = dict(shape, leak=leak, fine=1.25, steps=500)
        s, rows = sector.solve(case, wanted)
        pressure, torque, flow = rows.mean(axis=0)
        shutil.rmtree(case)
        rpm, new_torque, current, voltage = post.motor_point(pressure, torque, s["rpm"] * 2 * math.pi / 60, post.TARGET_G)
        tip_speed = shape["tip"] / 1000 * rpm * 2 * math.pi / 60
        score = current
        score += max(0, rpm - RPM_LIMIT) / 10000 * 0.08
        score += max(0, tip_speed - TIP_LIMIT_M_S) / 10 * 0.08
        scores.append(score)
        record["points"].append({"leak": leak, "rpm": round(rpm), "current": round(current, 3), "voltage": round(voltage, 2),
                                 "tip_speed": round(tip_speed, 1), "flow": round(flow, 1),
                                 "spread": round(float(rows[:, 1].std() / torque), 3)})
    record["score"] = round(sum(scores) / len(scores), 4)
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
