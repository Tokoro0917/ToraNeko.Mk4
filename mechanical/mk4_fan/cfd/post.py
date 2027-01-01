"""流体の計算（make_case.py・run_case.sh）の結果を読んで、このモーターで 500g を吸うときの電流・電圧・回転数を出す。

使い方:  python3 post.py <計算のフォルダ> [...]     （numpy が必要）

計算の中では、吸引の圧力とトルクは、どちらも回転数の 2 乗に比例する（空気の流れの形が同じまま、速さだけ変わるとして）。
そこで、1 つの回転数の結果から、500g になる回転数を求め、モーター（CL-0614）の値で電流と電圧に直す。
残してある回（後ろの半分）の平均を使い、動きの幅も出す。幅が大きいものは、まだ落ち着いていない。
"""
import math
import os
import re
import sys

import numpy as np

AIR_DENSITY = 1.2             # 空気の密度 [kg/m³]
AIR_NU = 1.5e-5               # 空気の動粘度 [m²/s]
SUCTION_AREA_M2 = 930e-6      # 一次スカートの内側の広さ（16.9 × 55.0mm）
TARGET_G = 500.0              # 目標の吸引の力 [g]

# モーター CL-0614（docs/next-machine.md の見積もりと同じ値）
MOTOR_NM_PER_A = 0.74e-3      # 1A あたりのトルク [N·m]
MOTOR_OHM = 3.7
MOTOR_NO_LOAD_A = 0.04


def read_text(path):
    text = open(path).read()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    start = text.find("FoamFile")
    return text[text.index("}", start) + 1:]


def read_list(text, start=0):
    """「個数 ( 中身 )」の形のリストを読む。中身の文字と、そのあとの位置を返す。"""
    found = re.compile(r"\d+\s*\(").search(text, start)
    begin = found.end()
    end = text.index("\n)", begin)
    return text[begin:end], end


def to_vectors(text):
    return np.array(text.replace("(", " ").replace(")", " ").split(), float).reshape(-1, 3)


def read_mesh(case):
    folder = os.path.join(case, "constant/polyMesh")
    points = to_vectors(read_list(read_text(folder + "/points"))[0])
    faces = []
    for found in re.findall(r"\d+\(([^)]*)\)", read_list(read_text(folder + "/faces"))[0]):
        faces.append([int(number) for number in found.split()])
    owner = np.array(read_list(read_text(folder + "/owner"))[0].split(), int)
    neighbour = np.array(read_list(read_text(folder + "/neighbour"))[0].split(), int)
    patches = {}
    for found in re.finditer(r"(\w+)\s*\{[^}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);", read_text(folder + "/boundary")):
        patches[found.group(1)] = (int(found.group(3)), int(found.group(2)))
    return points, faces, owner, neighbour, patches


def face_shapes(points, faces):
    """面の中心と、面積の矢印。面を、真ん中の点からの三角形に分けて足す。"""
    center = np.zeros((len(faces), 3))
    area = np.zeros((len(faces), 3))
    groups = {}
    for i in range(len(faces)):
        groups.setdefault(len(faces[i]), []).append(i)
    for corners in groups:
        index = np.array(groups[corners])
        corner = points[np.array([faces[i] for i in index])]
        middle = corner.mean(axis=1)[:, None, :]
        following = np.roll(corner, -1, axis=1)
        triangle = 0.5 * np.cross(corner - middle, following - middle)
        weight = np.linalg.norm(triangle, axis=2)
        weight = weight / weight.sum(axis=1, keepdims=True)
        center[index] = ((corner + following + middle) / 3 * weight[:, :, None]).sum(axis=1)
        area[index] = triangle.sum(axis=1)
    return center, area


def cell_shapes(center, area, owner, neighbour):
    """マスの体積と、中心のおおよその位置。"""
    count = max(owner.max(), neighbour.max()) + 1
    inside = len(neighbour)
    part = (center * area).sum(axis=1) / 3
    volume = np.bincount(owner, part, count) - np.bincount(neighbour, part[:inside], count)
    number = np.bincount(owner, minlength=count) + np.bincount(neighbour, minlength=count)
    middle = np.zeros((count, 3))
    for axis in range(3):
        total = np.bincount(owner, center[:, axis], count) + np.bincount(neighbour, center[:inside, axis], count)
        middle[:, axis] = total / number
    return volume, middle


def read_inside(case, time, name):
    """マスごとの値と、そのあとの文字（境目の値）。"""
    text = read_text(os.path.join(case, time, name))
    values, end = read_list(text, text.index("internalField"))
    if "(" in values:
        return to_vectors(values), text[end:]
    return np.array(values.split(), float), text[end:]


def read_border(text, patch):
    start = re.search(r"\n\s*" + patch + r"\s*\{", text).start()
    value_start = text.index("value", start)
    # 境目の値がどこも同じときは「value uniform 0;」のように、数 1 つだけで書いてある
    same = re.match(r"value\s+uniform\s+([-+.\deE]+);", text[value_start:])
    if same:
        return float(same.group(1))
    values, _ = read_list(text, value_start)
    return np.array(values.split(), float)


def read_shape(case):
    shape = {}
    for line in open(os.path.join(case, "shape.txt")):
        name, value = line.strip().split("=")
        shape[name] = float(value)
    return shape


def analyse(case):
    """残してある回ごとの、部屋の圧力 [Pa]・トルク [N·m]・漏れ [L/min] のリスト。"""
    omega = read_shape(case)["rpm"] * 2 * math.pi / 60
    points, faces, owner, neighbour, patches = read_mesh(case)
    center, area = face_shapes(points, faces)
    volume, middle = cell_shapes(center, area, owner, neighbour)
    room = (middle[:, 2] > -2.8e-3) & (middle[:, 2] < 0.5e-3) & (np.hypot(middle[:, 0], middle[:, 1]) < 9.5e-3)
    first, count = patches["impeller"]
    index = np.arange(first, first + count)
    cell = owner[index]
    size = np.linalg.norm(area[index], axis=1)
    normal = area[index] / size[:, None]
    wall_speed = np.cross(np.array([0, 0, omega]), center[index])
    distance = np.abs(((middle[cell] - center[index]) * normal).sum(axis=1))
    times = sorted([int(d) for d in os.listdir(case) if d.isdigit() and d != "0"])
    rows = []
    for time in times:
        time = str(time)
        p, _ = read_inside(case, time, "p")
        speed, _ = read_inside(case, time, "U")
        _, nut_border = read_inside(case, time, "nut")
        _, phi_border = read_inside(case, time, "phi")
        pressure = AIR_DENSITY * (p[room] * volume[room]).sum() / volume[room].sum()
        slip = speed[cell] - wall_speed
        slip = slip - (slip * normal).sum(axis=1)[:, None] * normal
        push = AIR_DENSITY * p[cell][:, None] * area[index]
        rub = AIR_DENSITY * ((AIR_NU + read_border(nut_border, "impeller")) * size / distance)[:, None] * slip
        force = push + rub
        torque = -(center[index, 0] * force[:, 1] - center[index, 1] * force[:, 0]).sum()
        leak = 0.0
        if "inlet" in patches:
            leak = -read_border(phi_border, "inlet").sum() * 60000
        rows.append((pressure, torque, leak))
    return np.array(rows)


def motor_point(pressure, torque, omega, target_g):
    """target_g を吸うときの、回転数 [rpm]・トルク [N·m]・電流 [A]・電圧 [V]。"""
    now_g = -pressure * SUCTION_AREA_M2 / 9.81 * 1000
    ratio = target_g / now_g                    # 圧力もトルクも、回転数の 2 乗に比例する
    new_omega = omega * math.sqrt(ratio)
    new_torque = torque * ratio
    current = new_torque / MOTOR_NM_PER_A + MOTOR_NO_LOAD_A
    voltage = current * MOTOR_OHM + MOTOR_NM_PER_A * new_omega
    return new_omega * 60 / (2 * math.pi), new_torque, current, voltage


def report(name, shape, rows):
    """結果を 1 行の文にする。"""
    pressure, torque, leak = rows.mean(axis=0)
    width = (rows[:, 0].max() - rows[:, 0].min()) / abs(pressure) * 100
    torque_width = (rows[:, 1].max() - rows[:, 1].min()) / torque * 100
    rpm, new_torque, current, voltage = motor_point(pressure, torque, shape["rpm"] * 2 * math.pi / 60, TARGET_G)
    tip_speed = shape["tip"] / 1000 * rpm * 2 * math.pi / 60
    now_g = -pressure * SUCTION_AREA_M2 / 9.81 * 1000
    return (f"{name:<14} {now_g:5.0f}g(幅{width:.1f}%・{torque_width:.1f}%) {leak:5.1f}L/min | {TARGET_G:.0f}g:"
            f" {rpm / 10000:5.2f}万rpm {new_torque * 1000:.3f}mNm {current:.2f}A {voltage:.1f}V {tip_speed:.0f}m/s")


if __name__ == "__main__":
    for case in sys.argv[1:]:
        print(report(os.path.basename(case.rstrip("/")), read_shape(case), analyse(case)))
