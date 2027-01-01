"""羽根の形を、羽 1 枚分だけ切り出して、流体の計算（OpenFOAM の simpleFoam）でくらべる。

使い方:  python3 sector.py <計算のフォルダ> [名前=値 ...]      （numpy と OpenFOAM v1912 が必要）
         形を作る → 解く → 500g を吸うときの電流などを 1 行で出す、までを続けてやる（1〜2 分）

【なぜ 1 枚分か】羽は同じ形のくり返しなので、1 枚分を解いて、切り口の両側を「つながっている」ことにすれば、
  全部を解いたのと同じ答えになる（make_case.py は全部を解く。答え合わせに使った）。
【座標】ファンの中心が原点、z は床からの高さ [mm]。マスは、半径・角度・高さの 3 つの向きにきれいに並べる。
  羽の曲がりと厚さに合わせて、角度の線のほうを曲げるので、羽の面とマスの境目がぴったり合う。
【計算する所】スカートの中は、下フレームの穴の下の部屋で表し、底の穴（＝スカートの漏れ）から外の空気が入る。
  上はメイン基板の下の面、横は中心から 16mm で外の空気につながる。
"""
import math
import os
import subprocess
import sys

import numpy as np

import post

# 形の指定。書かなかったものは、この値（2026-12-28 の時点の羽根）になる
DEFAULT = {
    "tip": 7.0,        # 羽の先の半径
    "blades": 9,       # 羽の数
    "height": 2.0,     # 羽の高さ
    "sweep": 0.0,      # 羽の曲がり [度]。内の端から先までに、回る向きと逆へ回る角度（マイナスは回る向きへ曲げる）
    "inner": 1.6,      # 羽の内の端の半径（1.6 はハブから生えている）
    "blade_t": 0.6,    # 羽の厚さ
    "rim": 1,          # 1：羽の先に、一緒に回る外の壁がある　0：ない
    "over": 0,         # 上の板が、羽の先より外へ出る長さ [mm]
    "band_h": 0,       # 0 でなければ、羽の下の端を、一緒に回る細い輪でつなぐ（輪の高さ）。羽の付け根が割れないようにするため
    "band_in": 5.9,    # その輪の内の半径
    "band_out": 6.7,   # その輪の外の半径
    "shroud": 0,       # 0 でなければ、羽の下にも板を付ける（吸い込み口の半径がこの値）
    "lip_h": 0,        # 0 でなければ、下フレームの穴のふちから、動かない短い筒を立てる（高さ）。羽の下の板の穴に差し込んで、逆流を減らす
    "lip_t": 0.4,      # その筒の厚さ
    "gap": 0.5,        # 羽根の下の端と、下フレームのすき間
    "ring": 10.1,      # 止まった輪の内の半径。0 なら輪なし
    "ring_h": 0,       # 止まった輪の高さ（下フレームの上の面から）。0 なら、今の台と同じ（羽根の上の板 ＋ 0.44mm）
    "lift": 0,         # 穴のふちから外へ立ち上がる、動かない斜めの壁の高さ（羽の先の所で）。羽の下の端も、同じだけ斜めに切る
    "lift_curve": 1.0, # その立ち上がり方。1 はまっすぐ、1 より小さいと、穴のふちのすぐ外で急に立ち上がる
    "lift_end": 0,     # 0 でなければ、羽の先の外で、この長さをかけて下フレームまで下がる。0 なら外も同じ高さのまま
    "cover": 0,        # 0 でなければ、羽根の外に、羽の上の端の高さで動かないふたを付ける（この半径まで）
    "vane": 0,         # 0 でなければ、ふたの下に、動かない案内の羽を付ける（半径の線からの傾き [度]。70 くらい）
    "clock": 0.5,      # 案内の羽の置き場所（羽 1 枚分の中で、0〜1）
    "spoke": 0,        # 0 でなければ、輪の上の端に、動かない腕を載せる（輪の内の端で、ぐるりのうち何割をふさぐか。0〜1）。
                       # 実物の腕は 4 本だが、羽 1 枚分に 1 本ずつあるとして、ふさぐ割合だけを合わせる
    "spoke_h": 1.2,    # その腕の高さ
    "hole": 4.5,       # 下フレームの吸い込みの穴の半径
    "floor": 0,        # 1：スカートの中を、実物どおり床から 1.5mm のすき間にする（空気は半径 12mm の細いすき間から入る）
    "leak": 0.10,      # スカートと床のすき間（漏れの大きさ）
    "rpm": 120000,     # 回転数
    "fine": 1.0,       # マスの細かさ。1 がふつう、0.7 なら 0.7 倍の大きさ
    "steps": 600,      # くり返しの回数。後ろの半分の平均を使う（値がゆれ続ける形があるため）
}
SKIRT_LENGTH = 153.4   # 一次スカートのまわりの長さ [mm]
PLATE_T = 0.6          # 上の板（と下の板）の厚さ
RIM_T = 0.6            # 回る外の壁の厚さ
HUB_R = 1.6
SOCKET_R = 4.0         # モーターを差すハブの外の半径
FRAME_TOP_Z = 2.0
BOARD_Z = 11.44
FRAME_BOTTOM_Z = 1.5   # 下フレームの下の面（車高）
SKIRT_R = 12.0         # floor=1 のときの、スカートの半径
AXIS_R = 0.8           # 真ん中のとがった所は解きにくいので、この半径の中は計算しない
OUT_R = 16.0


def make_lines(parts):
    """[(始まり, 終わり, マスの大きさ), ...] から、マスの境目の並びを作る。"""
    lines = [parts[0][0]]
    for start, end, size in parts:
        count = max(1, round((end - start) / size))
        for i in range(1, count + 1):
            lines.append(start + (end - start) * i / count)
    return np.array(lines)


def split_parts(edges, size_of):
    """形の境目 edges のあいだを、size_of(真ん中の位置) の大きさのマスで割る。"""
    edges = sorted(set([round(e, 5) for e in edges]))
    parts = []
    for i in range(len(edges) - 1):
        if edges[i + 1] - edges[i] > 0.02:
            parts.append((edges[i], edges[i + 1], size_of((edges[i] + edges[i + 1]) / 2)))
    return make_lines(parts)


class Grid:
    """マスの並びと、どのマスが空気で、どのマスが羽根・動かない壁か。"""

    def __init__(self, s):
        fine = s["fine"]
        self.blade_bottom = FRAME_TOP_Z + s["gap"]
        body_bottom = self.blade_bottom
        if s["shroud"] > 0:
            self.blade_bottom += PLATE_T
        blade_top = self.blade_bottom + s["height"]
        plate_top = blade_top + PLATE_T
        self.outer_r = s["tip"]
        if s["rim"] == 1:
            self.outer_r += RIM_T
        self.outer_r += s["over"]
        self.zone_r = self.outer_r + 0.3
        zone_bottom = FRAME_TOP_Z + s["gap"] / 2
        zone_top = plate_top + 0.25
        socket_bottom = plate_top + 0.5
        ring_top = plate_top + 0.44
        if s["ring_h"] > 0:
            ring_top = FRAME_TOP_Z + s["ring_h"]
        leak_r = math.sqrt(SKIRT_LENGTH * s["leak"] / math.pi + AXIS_R ** 2)

        def r_size(r):
            if r < self.outer_r + 0.6:
                return 0.14 * fine
            if r < s["cover"]:
                return 0.2 * fine
            if r < self.outer_r + 1.5:
                return 0.2 * fine
            return 0.45 * fine

        def z_size(z):
            if z < -3.7 or z > plate_top + 2:
                return 0.6 * fine
            if z < 0.8 and s["floor"] == 0:
                return 0.35 * fine
            if z < 0:
                return 0.6 * fine
            if z < plate_top + 0.6:
                return 0.1 * fine
            return 0.25 * fine

        r_edges = [AXIS_R, HUB_R, s["tip"], self.outer_r, self.zone_r, self.outer_r + 0.6, self.outer_r + 1.5, s["hole"], SOCKET_R, OUT_R]
        if leak_r > AXIS_R + 0.03:
            r_edges.append(leak_r)
        if s["inner"] > HUB_R:
            r_edges.append(s["inner"])
        if s["shroud"] > 0:
            r_edges.append(s["shroud"])
        if s["ring"] > 0:
            r_edges += [s["ring"], s["ring"] + 0.8]
        cover_in = self.outer_r + 0.45         # ふたは、羽根の外の端から 0.45mm あけて始まる
        if s["cover"] > 0:
            r_edges += [cover_in, s["cover"]]
        z_edges = [-4.6, -3.6, -3.0, 0.8, 1.5, FRAME_TOP_Z, zone_bottom, body_bottom, self.blade_bottom, blade_top, plate_top, zone_top,
                   ring_top, socket_bottom, plate_top + 2, BOARD_Z]
        if s["lip_h"] > 0:
            r_edges.append(s["hole"] + s["lip_t"])
            z_edges.append(FRAME_TOP_Z + s["lip_h"])
        if s["band_h"] > 0:
            r_edges += [s["band_in"], s["band_out"]]
            z_edges.append(self.blade_bottom + s["band_h"])
        if s["spoke"] > 0:
            z_edges.append(ring_top + s["spoke_h"])
        slot_h = SKIRT_LENGTH * s["leak"] / (2 * math.pi * SKIRT_R)      # floor=1 のときの、スカートの下のすき間
        if s["floor"] == 1:
            r_edges += [SKIRT_R, SKIRT_R + 0.6]
            z_edges += [0.0, slot_h]
        self.r = split_parts(r_edges, r_size)
        self.z = split_parts(z_edges, z_size)

        # 角度の向き：羽 1 枚分を 1 として、真ん中の「羽の幅」を blade_cells、残りを gap_cells に分ける
        self.pitch = 2 * math.pi / int(s["blades"])
        pitch_mm = self.pitch * s["tip"] * 0.75
        self.blade_cells = max(3, round(s["blade_t"] / (0.18 * fine)))
        gap_cells = max(10, round((pitch_mm - s["blade_t"]) / (0.18 * fine)))
        if gap_cells % 2 == 1:
            gap_cells += 1          # 羽の両側に同じ数だけ置くので、偶数にする
        self.half_gap = gap_cells // 2
        n_theta = self.blade_cells + gap_cells

        # マスの角の位置
        nr, nz = len(self.r) - 1, len(self.z) - 1
        self.shape = (nz, nr, n_theta)
        theta = np.zeros((nr + 1, n_theta + 1))
        curve = 0.0
        if s["sweep"] != 0:
            curve = -math.radians(s["sweep"]) / math.log(s["tip"] / s["inner"])
        for i in range(nr + 1):
            r = min(max(self.r[i], s["inner"]), s["tip"])
            middle = curve * math.log(r / s["inner"])                       # 羽の真ん中の線の角度
            slant = math.sqrt(1 + curve ** 2)                               # 斜めに切ると厚く見える分
            half = min(s["blade_t"] / 2 * slant / r / self.pitch, 0.36)     # 羽の幅の半分（1 枚分を 1 として）
            steps = [-0.5 + (0.5 - half) * j / self.half_gap for j in range(self.half_gap)]
            steps += [-half + 2 * half * j / self.blade_cells for j in range(self.blade_cells)]
            steps += [half + (0.5 - half) * j / self.half_gap for j in range(self.half_gap + 1)]
            if s["vane"] > 0 and self.r[i] > cover_in:
                # 案内の羽の所は、空気の出る向き（回る向きへ寝た向き）に、角度の線を曲げる
                far = min(self.r[i], s["cover"])
                middle += math.tan(math.radians(s["vane"])) * math.log(far / cover_in)
            theta[i] = middle + np.array(steps) * self.pitch
        x = self.r[:, None] * np.cos(theta)
        y = self.r[:, None] * np.sin(theta)
        self.points = np.zeros((nz + 1, nr + 1, n_theta + 1, 3))
        self.points[..., 0] = x[None]
        self.points[..., 1] = y[None]
        self.points[..., 2] = self.lifted_heights(s, blade_top)[:, :, None]
        self.points *= 0.001        # mm → m

        # マスの種類は、斜めにする前の位置で決める（マスの並びごと持ち上げるので、羽も壁も一緒に斜めになる）
        # マスの真ん中の位置で、空気 0・羽根 1・動かない壁 2 を決める
        rc = ((self.r[1:] + self.r[:-1]) / 2)[None, :, None] * np.ones(self.shape)
        zc = ((self.z[1:] + self.z[:-1]) / 2)[:, None, None] * np.ones(self.shape)
        number = np.arange(n_theta)[None, None, :] * np.ones(self.shape)
        on_blade = (number >= self.half_gap) & (number < self.half_gap + self.blade_cells)
        kind = np.zeros(self.shape, int)
        tall = (zc > body_bottom) & (zc < plate_top)
        kind[tall & (rc < HUB_R)] = 1
        kind[(zc > blade_top) & (zc < plate_top) & (rc < self.outer_r)] = 1
        kind[(zc > self.blade_bottom) & (zc < blade_top) & (rc > s["inner"]) & (rc < s["tip"]) & on_blade] = 1
        if s["rim"] == 1:
            kind[tall & (rc > s["tip"]) & (rc < self.outer_r)] = 1
        if s["band_h"] > 0:
            kind[(zc > self.blade_bottom) & (zc < self.blade_bottom + s["band_h"]) & (rc > s["band_in"]) & (rc < s["band_out"])] = 1
        if s["shroud"] > 0:
            kind[(zc > body_bottom) & (zc < self.blade_bottom) & (rc > s["shroud"]) & (rc < self.outer_r)] = 1
        kind[(zc < FRAME_TOP_Z) & (rc > s["hole"])] = 2
        kind[(zc > -3.6) & (zc < -3.0) & (rc > leak_r)] = 2
        if s["lip_h"] > 0:
            kind[(zc > FRAME_TOP_Z) & (zc < FRAME_TOP_Z + s["lip_h"]) & (rc > s["hole"]) & (rc < s["hole"] + s["lip_t"])] = 2
        if s["leak"] == 0:
            kind[zc < -3.0] = 2
        if s["floor"] == 1:
            kind[zc < FRAME_BOTTOM_Z] = 0
            kind[zc < 0] = 2
            kind[(zc > slot_h) & (zc < FRAME_BOTTOM_Z) & (rc > SKIRT_R) & (rc < SKIRT_R + 0.6)] = 2
        kind[(zc > socket_bottom) & (rc < SOCKET_R)] = 2
        if s["ring"] > 0:
            kind[(zc > FRAME_TOP_Z) & (zc < ring_top) & (rc > s["ring"]) & (rc < s["ring"] + 0.8)] = 2
        if s["spoke"] > 0:
            # 腕：羽 1 枚分の中の位置（0〜1）が、clock を真ん中に spoke の幅に入るマスを、壁にする
            ring_i = int(np.argmin(np.abs(self.r - s["ring"])))
            place = (theta[ring_i] - theta[ring_i][0]) / self.pitch
            place = (place[1:] + place[:-1]) / 2
            far = np.abs(place - s["clock"])
            far = np.minimum(far, 1 - far)               # 切り口の両側はつながっているので、近いほうで測る
            on_spoke = far < s["spoke"] / 2
            self.spoke_share = np.diff(theta[ring_i])[on_spoke].sum() / self.pitch
            kind[(zc > ring_top) & (zc < ring_top + s["spoke_h"]) & (rc > SOCKET_R) & (rc < s["ring"] + 0.8) & on_spoke[None, None, :]] = 2
        if s["cover"] > 0:
            under = (rc > cover_in) & (rc < s["cover"])
            kind[under & (zc > blade_top) & (zc < plate_top)] = 2
            if s["vane"] > 0:
                # 案内の羽：厚さが 0.6mm に近くなる数のマスを、壁にする
                wide = self.pitch * (cover_in + s["cover"]) / 2 * math.cos(math.radians(s["vane"])) / n_theta
                cells = max(2, round(0.6 / wide))
                first = int(s["clock"] * n_theta) - cells // 2
                on_vane = np.zeros(n_theta, bool)
                for j in range(first, first + cells):
                    if j >= n_theta:
                        on_vane[j - n_theta] = True
                    else:
                        on_vane[j] = True
                kind[under & (zc > FRAME_TOP_Z) & (zc < blade_top) & on_vane[None, None, :]] = 2
        self.kind = kind
        self.rotor = (kind == 0) & (rc < self.zone_r) & (zc > zone_bottom) & (zc < zone_top)
        self.cell_number = np.full(self.shape, -1)
        self.cell_number[kind == 0] = np.arange((kind == 0).sum())


    def lifted_heights(self, s, blade_top):
        """マスの角の高さ。斜めの壁の分だけ、下フレームの上の面から羽の上の端までのあいだを持ち上げる。"""
        heights = np.zeros((len(self.z), len(self.r)))
        for i in range(len(self.r)):
            lift = lift_at(s, self.r[i])
            for k in range(len(self.z)):
                z = self.z[k]
                share = 0.0                                   # 持ち上げる割合
                if FRAME_BOTTOM_Z < z <= FRAME_TOP_Z:
                    share = (z - FRAME_BOTTOM_Z) / (FRAME_TOP_Z - FRAME_BOTTOM_Z)
                if FRAME_TOP_Z < z <= self.blade_bottom:
                    share = 1.0                               # 壁と羽のすき間は、どこも gap のまま
                if self.blade_bottom < z < blade_top:
                    share = (blade_top - z) / (blade_top - self.blade_bottom)
                heights[k, i] = z + lift * share
        return heights


def lift_at(s, r):
    """半径 r の所で、斜めの壁が下フレームからどれだけ立ち上がっているか。"""
    if s["lift"] == 0 or r <= s["hole"]:
        return 0.0
    if r <= s["tip"]:
        return s["lift"] * ((r - s["hole"]) / (s["tip"] - s["hole"])) ** s["lift_curve"]
    if s["lift_end"] > 0:
        return s["lift"] * max(0.0, 1 - (r - s["tip"]) / s["lift_end"])
    return s["lift"]


def make_faces(grid):
    """空気のマスの面を全部作る。中の面と、境目の面（名前ごと）に分ける。"""
    nz, nr, nt = grid.shape
    point_number = np.arange(grid.points[..., 0].size).reshape(nz + 1, nr + 1, nt + 1)
    n = point_number
    # 向き（高さ・半径・角度）ごとの、面の 4 つの角。どれも、番号の増える向きを向く
    z_faces = np.stack([n[:, :-1, :-1], n[:, 1:, :-1], n[:, 1:, 1:], n[:, :-1, 1:]], axis=-1)
    r_faces = np.stack([n[:-1, :, :-1], n[:-1, :, 1:], n[1:, :, 1:], n[1:, :, :-1]], axis=-1)
    t_faces = np.stack([n[:-1, :-1, :], n[1:, :-1, :], n[1:, 1:, :], n[:-1, 1:, :]], axis=-1)
    inside = []
    border = {}
    for axis, faces, low_name, high_name in [(0, z_faces, "inlet", "board"), (1, r_faces, "axis", "outlet"), (2, t_faces, "side0", "side1")]:
        cells = np.moveaxis(grid.cell_number, axis, 0)
        kinds = np.moveaxis(grid.kind, axis, 0)
        faces = np.moveaxis(faces, axis, 0)
        count = cells.shape[0]
        low, high = cells[:-1], cells[1:]
        both = (low >= 0) & (high >= 0)
        inside.append(np.column_stack([low[both], high[both], faces[1:-1][both]]))
        for solid, name in [(1, "impeller"), (2, "fixed")]:
            hit = (low >= 0) & (kinds[1:] == solid)
            border.setdefault(name, []).append(np.column_stack([low[hit], faces[1:-1][hit]]))
            hit = (high >= 0) & (kinds[:-1] == solid)
            border[name].append(np.column_stack([high[hit], faces[1:-1][hit][:, [0, 3, 2, 1]]]))
        first = cells[0] >= 0
        border.setdefault(low_name, []).append(np.column_stack([cells[0][first], faces[0][first][:, [0, 3, 2, 1]]]))
        last = cells[count - 1] >= 0
        border.setdefault(high_name, []).append(np.column_stack([cells[count - 1][last], faces[count][last]]))
    inside = np.concatenate(inside)
    inside = inside[np.lexsort((inside[:, 1], inside[:, 0]))]     # OpenFOAM の決まり：マスの番号の順に並べる
    for name in border:
        border[name] = np.concatenate(border[name])
    return inside, border


def write(case, path, kind, text):
    full = os.path.join(case, path)
    os.makedirs(os.path.dirname(full), exist_ok=True)
    with open(full, "w") as f:
        f.write("FoamFile { version 2.0; format ascii; class " + kind + "; object " + os.path.basename(path) + "; }\n" + text)


def write_mesh(case, grid):
    inside, border = make_faces(grid)
    if len(border["inlet"]) == 0:
        del border["inlet"]                  # 漏れ 0 のときは、下の外の空気がない
    folder = "constant/polyMesh/"
    corners = [inside[:, 2:]]
    owner = [inside[:, 0]]
    text = f"{len(border)}\n(\n"
    start = len(inside)
    for name in border:
        kind = "patch"
        extra = ""
        if name in ["impeller", "fixed", "board"]:
            kind = "wall"
        if name in ["side0", "side1"]:
            other = "side1"
            if name == "side1":
                other = "side0"
            kind = "cyclic"
            extra = f"neighbourPatch {other}; transform rotational; rotationAxis (0 0 1); rotationCentre (0 0 0); matchTolerance 0.001; "
        text += f"{name} {{ type {kind}; {extra}nFaces {len(border[name])}; startFace {start}; }}\n"
        start += len(border[name])
        corners.append(border[name][:, 1:])
        owner.append(border[name][:, 0])
    write(case, folder + "boundary", "polyBoundaryMesh", text + ")\n")
    corners = np.concatenate(corners)
    owner = np.concatenate(owner)
    points = grid.points.reshape(-1, 3)
    # 壁の中の、使わない点を取りのぞく
    used = np.unique(corners)
    new_number = np.zeros(len(points), int)
    new_number[used] = np.arange(len(used))
    corners = new_number[corners]
    points = points[used]
    write(case, folder + "points", "vectorField", f"{len(points)}\n(\n" + "\n".join("(%.9g %.9g %.9g)" % tuple(p) for p in points) + "\n)\n")
    write(case, folder + "faces", "faceList", f"{len(corners)}\n(\n" + "\n".join("4(%d %d %d %d)" % tuple(c) for c in corners) + "\n)\n")
    write(case, folder + "owner", "labelList", f"{len(owner)}\n(\n" + "\n".join(map(str, owner)) + "\n)\n")
    write(case, folder + "neighbour", "labelList", f"{len(inside)}\n(\n" + "\n".join(map(str, inside[:, 1])) + "\n)\n")
    zone = np.sort(grid.cell_number[grid.rotor])
    write(case, folder + "cellZones", "regIOobject", f"1\n(\nrotor {{ type cellZone; cellLabels List<label> {len(zone)}\n(\n" + "\n".join(map(str, zone)) + "\n)\n; }\n)\n")
    return len(used), grid.cell_number.max() + 1


def write_settings(case, s):
    omega = s["rpm"] * 2 * math.pi / 60
    write(case, "system/controlDict", "dictionary", f"""
application simpleFoam; startFrom latestTime; startTime 0; stopAt endTime; endTime {int(s["steps"])}; deltaT 1;
writeControl timeStep; writeInterval 25; purgeWrite {int(s["steps"] // 50)}; writeFormat ascii; writePrecision 8; timeFormat general; runTimeModifiable false;
""")
    write(case, "system/fvSchemes", "dictionary", """
ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; grad(U) cellLimited Gauss linear 1; }
divSchemes { default none; div(phi,U) bounded Gauss linearUpwind grad(U); div(phi,k) bounded Gauss upwind; div(phi,omega) bounded Gauss upwind;
  div((nuEff*dev2(T(grad(U))))) Gauss linear; }
laplacianSchemes { default Gauss linear limited corrected 0.5; }
interpolationSchemes { default linear; }
snGradSchemes { default limited corrected 0.5; }
wallDist { method meshWave; }
""")
    write(case, "system/fvSolution", "dictionary", """
solvers {
  p { solver GAMG; smoother GaussSeidel; tolerance 1e-7; relTol 0.05; }
  "(U|k|omega)" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0.1; }
}
SIMPLE { nNonOrthogonalCorrectors 0; consistent no; }
relaxationFactors { fields { p 0.3; } equations { U 0.6; k 0.5; omega 0.5; } }
""")
    write(case, "constant/transportProperties", "dictionary", "transportModel Newtonian; nu 1.5e-05;\n")
    write(case, "constant/turbulenceProperties", "dictionary", "simulationType RAS; RAS { RASModel kOmegaSST; turbulence on; printCoeffs on; }\n")
    write(case, "constant/MRFProperties", "dictionary",
          f"MRF1 {{ cellZone rotor; active yes; nonRotatingPatches (fixed); origin (0 0 0); axis (0 0 1); omega {omega:.4f}; }}\n")
    # はじめの値と、境目の決まり。外の空気（inlet・outlet）は圧力 0、side0・side1 はつながっている
    common = '"side.*" { type cyclic; } axis { type slip; } '
    air = '"(inlet|outlet)"'
    write(case, "0/U", "volVectorField", f"""dimensions [0 1 -1 0 0 0 0]; internalField uniform (0 0 0);
boundaryField {{ {common} "(fixed|board)" {{ type noSlip; }} impeller {{ type fixedValue; value uniform (0 0 0); }}
  {air} {{ type pressureInletOutletVelocity; value uniform (0 0 0); }} }}
""")
    write(case, "0/p", "volScalarField", f"""dimensions [0 2 -2 0 0 0 0]; internalField uniform 0;
boundaryField {{ {common} "(fixed|board|impeller)" {{ type zeroGradient; }} {air} {{ type totalPressure; p0 uniform 0; value uniform 0; }} }}
""")
    for name, dimension, start, wall in [("k", "[0 2 -2 0 0 0 0]", 5, "kqRWallFunction"), ("omega", "[0 0 -1 0 0 0 0]", 10000, "omegaWallFunction")]:
        write(case, "0/" + name, "volScalarField", f"""dimensions {dimension}; internalField uniform {start};
boundaryField {{ {common} "(fixed|board|impeller)" {{ type {wall}; value uniform {start}; }}
  {air} {{ type inletOutlet; inletValue uniform {start}; value uniform {start}; }} }}
""")
    write(case, "0/nut", "volScalarField", f"""dimensions [0 2 -1 0 0 0 0]; internalField uniform 0;
boundaryField {{ {common} "(fixed|board|impeller)" {{ type nutkWallFunction; value uniform 0; }} {air} {{ type calculated; value uniform 0; }} }}
""")


def solve(case, changes):
    """changes の形を計算して、後ろの半分（25 回おき）の、圧力 [Pa]・トルク [N·m]・漏れ [L/min] を返す。"""
    s = dict(DEFAULT)
    s.update(changes)
    write_mesh(case, Grid(s))
    write_settings(case, s)
    with open(os.path.join(case, "shape.txt"), "w") as f:
        for name in s:
            f.write(f"{name}={s[name]}\n")
    environment = dict(os.environ, WM_PROJECT_DIR="/usr/share/openfoam")
    with open(os.path.join(case, "log.simpleFoam"), "w") as log:
        subprocess.run(["simpleFoam", "-case", case], stdout=log, stderr=log, env=environment, check=True)
    rows = post.analyse(case)
    rows[:, 1:] *= int(s["blades"])       # 1 枚分 → 全部
    np.save(os.path.join(case, "rows.npy"), rows)
    return s, rows


if __name__ == "__main__":
    wanted = {}
    for arg in sys.argv[2:]:
        name, value = arg.split("=")
        if name not in DEFAULT:
            raise SystemExit(f"{name} という指定はない（{list(DEFAULT)} のどれか）")
        wanted[name] = float(value)
    used, result = solve(sys.argv[1], wanted)
    print(post.report(os.path.basename(sys.argv[1].rstrip("/")), used, result))
