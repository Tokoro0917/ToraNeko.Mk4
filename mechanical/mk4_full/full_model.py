"""Mk4 の機体まるごとの 3D。機械の部品も、基板の部品も、1 つずつ本当の位置に置く。

使い方:  python3 export_boards.py   （先に 1 回。KiCad の Python）
         python full_model.py       （cadquery が必要。1〜2 分。電池 2 本 = 2S）
         python full_model.py --3s  （電池 3 本 = 3S の形で、ぶつかりと高さだけ確かめる。ファイルは書かない）
出力:    mk4_full.step   … 機体まるごと。Fusion 360 で開くと、部品ごとに名前と色が付いている
         build/mesh.json … ページ（export_viewer.py）で使う、三角形に分けた形
         ターミナルに、ぶつかっている部品・高さ・大きさを出す

【座標】x は機体の右、y は**前**、z は上（床が 0）。x の中心線は 13.4、タイヤの軸は y = −5。
  ほかの CAD（../mk4_frame など）は y が**後ろ**の向きで、そのまま開くと鏡に映した機体になる。
  ここでは、読みこむときに y の符号を逆にして（to_real）、本物と同じ向きに直している。
"""
import json
import math
import sys
from pathlib import Path

import cadquery as cq

OUT = Path(__file__).resolve().parent
BUILD = OUT / "build"
MECH = OUT.parent
sys.path.append(str(MECH / "mk4_drive"))
sys.path.append(str(MECH / "mk4_fan"))
sys.path.append(str(MECH / "mk4_board"))
import drive        # noqa: E402  （上で探す場所を足してから読みこむ）
import fan          # noqa: E402
import main_board   # noqa: E402
import parts_3d     # noqa: E402
from parts_3d import box, cylinder_z, join  # noqa: E402

CENTER_X = 13.4
BOARD_BOTTOM_Z = 11.44
BOARD_TOP_Z = 12.24
FRAME_BOTTOM_Z = 1.5
FRAME_TOP_Z = 2.0

# 電池（ヤシの木 100mAh、12 × 25 × 6mm）。部品の上に絶縁のシートをはさんで置く（専用の台は作らない。2026-12-27 作者：「いらない」）
BATTERIES = [("左", 1.4, 13.2), ("右", 13.6, 25.4)]   # x の範囲
BATTERY_REAR_Y = -22.22
BATTERY_FRONT_Y = 2.78
BATTERY_T = 6.0
SHEET_T = 0.1             # 絶縁のシートの厚さ（仮）
# 3 本目の電池（3S のときだけ。2 本の上のまん中に重ねる案。2026-12-28 作者：「できれば2sでも3sでもいけるように」）
THIRD_BATTERY = ("上", 7.5, 19.3)
# 電池のコネクタ 3 個の x と、プラグの 2 本の線の y（左から J1・J10・J11）
CONNECTOR_X = {"左": 14.25, "右": 17.8, "上": 21.35}
CONNECTOR_WIRE_Y = {"赤い線": -24.35, "黒い線": -25.85}

# ねじ M1.4 × 3（頭の大きさは仮。上は φ2.3 まで、下は高さ 0.6 まで：docs/mk4-mechanical-order.md）
SCREW_D = 1.4
SCREW_L = 3.0
TOP_HEAD_D = 2.3
TOP_HEAD_H = 0.8
BOTTOM_HEAD_D = 2.6
BOTTOM_HEAD_H = 0.6

WIRE_D = 0.8              # 線の太さ（仮）
GEAR_PLAY_MM = 0.03       # 歯の厚さを、これだけ細くする（かみ合いのあそび）
OVERLAP_IGNORE_MM3 = 0.01 # これより小さい重なりは、ぴったり接している所の計算のずれとみなす

COLORS = dict(parts_3d.COLORS)
COLORS.update({
    "カーボン": "#2d2f33", "基板": "#f1f1ec", "アクリル": "#e8edf0", "光造形": "#8fa3b5", "ゴム": "#1c1c1d", "真鍮": "#d2a84a",
    "鉄": "#b8bdc4", "磁石": "#8d9299", "モーター": "#c3c7cc", "樹脂の後ろ": "#3a3d42", "電池": "#3f6fb5", "電池の端": "#d8b44a",
    "シート": "#d9a441", "ねじ": "#9da3ab", "赤い線": "#c8372d", "黒い線": "#222222", "青い線": "#2f62b8",
    "スカートの枠": "#e0803a", "袋": "#5aa0d8",
})

# 走るモーターの線（NFP-D0812 のメーカーの図と写真から。2026-12-27）
MOTOR_WIRE_R = 1.33        # 線が出る所の、軸からの距離（図で 2 本のあいだが約 2.7mm）
MOTOR_WIRE_D = 0.6         # 線の外の太さ（図の線の太さから読んだ。実物で測ったら直す）
MOTOR_WIRE_TURN_Y = -17.8  # モーターの後ろ（y -17.1）を過ぎて、左右へ開く所
MOTOR_PAD_Y = -18.6        # メイン基板の裏のパッド（J3・J4）

# わざと重ねてある組（名前の始まりが合えばよい）
EXPECTED_OVERLAPS = [
    ("ねじ", "モーターマウント", "φ1.1 の下穴に M1.4 をねじ込む"),
    ("ねじ", "ファンの台", "φ1.1 の下穴に M1.4 をねじ込む"),
    ("羽根", "ファンのモーター", "φ0.78 の穴に φ0.8 の軸をきつくさす"),
]


# ---- 部品の一覧 -------------------------------------------------------------------
# 1 つの部品は、名前・なかま・(形, 色) の一覧


def part(name, group, pieces):
    return {"name": name, "group": group, "pieces": pieces}


def to_real(shape):
    """y が後ろ向きの CAD の形を、本物と同じ向き（y が前）に直す。"""
    return shape.mirror("XZ")


def load_old(folder, file_name):
    """ほかの CAD の STEP を読んで、向きを直す。"""
    return to_real(cq.importers.importStep(str(MECH / folder / file_name)))


# ---- 基板 -----------------------------------------------------------------------


def board_plate(board_name, thickness):
    """KiCad から書き出した板。書き出した厚さは銅のぶん薄いので、下の面の形を、本当の厚さに押し出し直す。"""
    step = cq.importers.importStep(str(BUILD / (board_name + ".step")))
    bottom = step.faces("<Z").val()
    return cq.Workplane(obj=cq.Solid.extrudeLinear(bottom, cq.Vector(0, 0, thickness)))


def place_on_board(shape, item, thickness):
    """部品を、基板の上の位置へ動かす。基板の座標では、表の面が z = 0、裏の面が z = −thickness。
    裏の部品は、横の軸のまわりに裏返してから置く（export_boards.py で、パッドの位置が合うことを確かめてある）"""
    if item["side"] == "裏":
        shape = shape.rotate((0, 0, 0), (1, 0, 0), 180)
    shape = shape.rotate((0, 0, 0), (0, 0, 1), item["rot"])
    z = 0.0
    if item["side"] == "裏":
        z = -thickness
    return shape.translate((item["x"], -item["y"], z))


def board_parts(boards, board_name, title, plane):
    """基板 1 枚と、その部品。plane は「基板の座標を、機体のどこに、どの向きで置くか」（cadquery の Plane）。"""
    data = boards[board_name]
    thickness = data["thickness"]
    location = plane.location
    plate = board_plate(board_name, thickness)
    bounds = plate.val().BoundingBox()
    plate = plate.translate((0, 0, -bounds.zmax))
    result = [part(title, "基板", [(plate.val().moved(location), "基板")])]
    # ページで基板の模様（銅・印刷）を貼るために、板の置き方と、板の範囲も覚えておく
    result[0]["board"] = {"name": board_name, "origin": plane.origin.toTuple(), "x": plane.xDir.toTuple(),
                          "y": plane.yDir.toTuple(), "normal": plane.zDir.toTuple(),
                          "range": [bounds.xmin, bounds.xmax, bounds.ymin, bounds.ymax]}
    for item in data["parts"]:
        pieces = []
        for shape, color in parts_3d.part_shapes(item["footprint"], item["value"], item["pads"]):
            placed = place_on_board(shape, item, thickness)
            pieces.append((placed.val().moved(location), color))
        if len(pieces) > 0:
            result.append(part(f"{title} {item['ref']} {item['value']}", "電気の部品", pieces))
    return result


def all_boards():
    """5 種類の基板（エンコーダは左右で 2 枚）。小さい基板は、メイン基板の裏に直角に立つ。"""
    boards = json.loads((BUILD / "boards.json").read_text(encoding="utf-8"))
    down = (0, 0, 1)
    result = board_parts(boards, "TORANEKO.Mk4", "メイン基板", cq.Plane((0, 0, BOARD_TOP_Z)))
    # Plane(原点, 基板の x の向き, 表の面が向く向き)
    result += board_parts(boards, "TORANEKO.Mk4_FanPower", "ファンの電源の基板",
                          cq.Plane((CENTER_X + 7.4, -22.0, BOARD_BOTTOM_Z), (-1, 0, 0), (0, 1, 0)))
    result += board_parts(boards, "TORANEKO.Mk4_BLE", "BLE の基板",
                          cq.Plane((CENTER_X + 5.75, -6.2, BOARD_BOTTOM_Z), (-1, 0, 0), (0, 1, 0)))
    result += board_parts(boards, "TORANEKO.Mk4_ToF", "ToF の基板",
                          cq.Plane((CENTER_X + 3.1, 16.6, BOARD_BOTTOM_Z), (-1, 0, 0), (0, 1, 0)))
    result += board_parts(boards, "TORANEKO.Mk4_Encoder", "エンコーダの基板（左）",
                          cq.Plane((0.3, -2.0, BOARD_BOTTOM_Z), (0, -1, 0), (-1, 0, 0)))
    result += board_parts(boards, "TORANEKO.Mk4_Encoder", "エンコーダの基板（右）",
                          cq.Plane((26.5, -8.0, BOARD_BOTTOM_Z), (0, 1, 0), (1, 0, 0)))
    return result


# ---- 歯車 -----------------------------------------------------------------------


def involute_points(teeth, module, play):
    """歯車 1 まわりの、歯の形の点。歯の横の面はインボリュート曲線（糸を円からほどいたときの、糸の先の道すじ）。圧力角は 20°。"""
    pressure = math.radians(20.0)
    pitch_r = module * teeth / 2
    base_r = pitch_r * math.cos(pressure)
    tip_r = pitch_r + module
    root_r = pitch_r - 1.25 * module
    # ピッチ円の上で、歯の幅の半分の角度。play のぶん細くする
    half_tooth = math.pi / (2 * teeth) - play / (2 * pitch_r)
    spread_at_pitch = math.tan(pressure) - pressure
    flank = []
    start_r = max(base_r, root_r)
    for i in range(5):
        r = start_r + (tip_r - start_r) * i / 4
        roll = math.acos(min(1.0, base_r / r))
        flank.append((r, half_tooth + spread_at_pitch - (math.tan(roll) - roll)))
    if root_r < base_r:
        flank.insert(0, (root_r, flank[0][1]))
    points = []
    for tooth in range(teeth):
        center = 2 * math.pi * tooth / teeth
        for r, angle in flank:
            points.append((r * math.cos(center - angle), r * math.sin(center - angle)))
        for r, angle in reversed(flank):
            points.append((r * math.cos(center + angle), r * math.sin(center + angle)))
    return points


def gear(teeth, bore_d, x0, width, axle_y, axle_z, turn_deg):
    """x の向きに軸がある歯車。turn_deg は、歯を回しておく角度（y から z へ回す向き）。"""
    turn = math.radians(turn_deg)
    points = []
    for a, b in involute_points(teeth, drive.MODULE, GEAR_PLAY_MM):
        points.append((a * math.cos(turn) - b * math.sin(turn), a * math.sin(turn) + b * math.cos(turn)))
    shape = cq.Workplane("YZ", origin=(x0, axle_y, axle_z)).polyline(points).close().circle(bore_d / 2).extrude(width)
    return shape


# ---- 足回り ----------------------------------------------------------------------


def mirrored(pieces):
    """左の部品を、中心線で折り返して右の部品にする。"""
    result = []
    for shape, color in pieces:
        result.append((shape.mirror("YZ", (CENTER_X, 0, 0)), color))
    return result


def bearing(x0):
    """軸受 1 個：内輪・外輪・あいだのふた。"""
    y = -drive.AXLE_Y
    z = drive.AXLE_Z
    inner = drive.tube_x(3.0, 3.3, x0, x0 + 2.0, y, z)
    outer = drive.tube_x(3.7, 4.0, x0, x0 + 2.0, y, z)
    shield = drive.tube_x(3.3, 3.7, x0 + 0.15, x0 + 1.85, y, z)
    return [(join([inner, outer]), "鉄"), (shield, "樹脂の後ろ")]


def drive_motor():
    """走るモーター NFP-D0812（左）。うしろの端は樹脂のふた（形は仮）。"""
    y = -drive.MOTOR_Y
    z = drive.MOTOR_Z
    face = drive.MOTOR_FACE_X
    end = face + drive.MOTOR_L
    can = drive.cyl_x(drive.MOTOR_D / 2, face, end - 1.0, y, z)
    cap = drive.cyl_x(drive.MOTOR_D / 2 - 0.3, end - 1.0, end, y, z)
    boss = drive.cyl_x(drive.MOTOR_BOSS_D / 2, face - 0.5, face, y, z)
    shaft = drive.cyl_x(drive.MOTOR_SHAFT_D / 2, drive.PINION_INNER_X - drive.PINION_W - 0.3, face - 0.5, y, z)
    return [(can, "モーター"), (cap, "樹脂の後ろ"), (join([boss, shaft]), "鉄")]


def drive_parts_left():
    """左の足回り。"""
    y = -drive.AXLE_Y
    z = drive.AXLE_Z
    _outer_d, _thickness, tire_w = drive.stretched_tire(drive.TIRE_INNER_D)
    tire = drive.tube_x(drive.TIRE_INNER_D / 2, drive.TIRE_D / 2, drive.TIRE_OUTER_X, drive.TIRE_OUTER_X + tire_w, y, z)
    tire = tire.edges(cq.selectors.RadiusNthSelector(1)).fillet(0.3)

    # 41T の中心から見た、ピニオンの中心の向き。この向きに 41T の歯を向け、ピニオンは歯と歯のあいだを向ける
    motor_y = -drive.MOTOR_Y
    direction = math.degrees(math.atan2(drive.MOTOR_Z - z, motor_y - y))
    big = gear(drive.GEAR_TEETH, drive.GEAR_BORE, drive.GEAR_OUTER_X, drive.GEAR_W, y, z, direction)
    small = gear(drive.PINION_TEETH, drive.MOTOR_SHAFT_D, drive.PINION_INNER_X - drive.PINION_W, drive.PINION_W,
                 motor_y, drive.MOTOR_Z, direction + 180.0 + 180.0 / drive.PINION_TEETH)
    magnet = drive.cyl_x(drive.MAGNET_D / 2, drive.MAGNET_X0, drive.MAGNET_X1, y, z)
    return {
        "ホイール": [(load_old("mk4_drive", "wheel.step"), "アクリル")],
        "モーターマウント": [(load_old("mk4_drive", "motor_mount_left.step"), "アクリル")],
        "タイヤ": [(tire, "ゴム")],
        "41T": [(big, "真鍮")],
        "ピニオン 11T": [(small, "真鍮")],
        "軸受（外）": bearing(drive.CUP_MOUTH_X),
        "軸受（内）": bearing(drive.CUP_MOUTH_X + drive.BEARING_W),
        "磁石": [(magnet, "磁石")],
        "走るモーター": drive_motor(),
    }


def drive_parts():
    """左右の足回り。"""
    result = []
    for name, pieces in drive_parts_left().items():
        result.append(part(f"{name}（左）", "足回り", pieces))
        result.append(part(f"{name}（右）", "足回り", mirrored(pieces)))
    return result


# ---- フレーム・ファン・ねじ ----------------------------------------------------------


def screw(x, y, face_z, up, head_d, head_h):
    """ねじ 1 本。face_z は頭が当たる面の高さ。up が True なら、下から上へ入れる。"""
    head = cylinder_z(x, y, head_d, 0, head_h)
    head = head.cut(box(x, y, head_d * 0.6, 0.3, -0.01, 0.3)).cut(box(x, y, 0.3, head_d * 0.6, -0.01, 0.3))   # 十字の溝
    thread = cylinder_z(x, y, SCREW_D, head_h, SCREW_L)
    shape = join([head, thread])
    if up:
        return shape.translate((0, 0, face_z - head_h))
    return shape.rotate((x, y, 0), (x + 1, y, 0), 180).translate((0, 0, face_z + head_h))


def screws():
    """ねじ 9 本。マウントを上下から 4 本ずつ、ファンの台の前の耳を下から 1 本。"""
    result = []
    for x_left, y_old in drive.SCREWS:
        for side, x in [("左", x_left), ("右", 2 * CENTER_X - x_left)]:
            where = "後ろ"
            if y_old < drive.AXLE_Y:
                where = "前"
            top = screw(x, -y_old, BOARD_TOP_Z, False, TOP_HEAD_D, TOP_HEAD_H)
            bottom = screw(x, -y_old, FRAME_BOTTOM_Z, True, BOTTOM_HEAD_D, BOTTOM_HEAD_H)
            result.append(part(f"ねじ（上・{side}{where}）", "ねじ", [(top, "ねじ")]))
            result.append(part(f"ねじ（下・{side}{where}）", "ねじ", [(bottom, "ねじ")]))
    ear_x, ear_y = fan.ear_point(270)
    ear = screw(ear_x, -ear_y, FRAME_BOTTOM_Z, True, BOTTOM_HEAD_D, BOTTOM_HEAD_H)
    result.append(part("ねじ（下・ファンの台の耳）", "ねじ", [(ear, "ねじ")]))
    return result


def frame_and_fan():
    """下フレーム・スカート・羽根・ファンの台・ファンのモーター。"""
    y = -fan.FAN_Y
    can = cylinder_z(fan.FAN_X, y, fan.MOTOR_D, fan.MOTOR_BOTTOM_Z, fan.MOTOR_L - 1.0)
    cap = cylinder_z(fan.FAN_X, y, fan.MOTOR_D - 0.5, fan.MOTOR_TOP_Z - 1.0, 1.0)
    boss = cylinder_z(fan.FAN_X, y, fan.MOTOR_BOSS_D, fan.BOSS_BOTTOM_Z, fan.MOTOR_BOSS_H)
    shaft = cylinder_z(fan.FAN_X, y, fan.SHAFT_D, fan.SHAFT_TIP_Z, fan.SHAFT_L)
    return [
        part("下フレーム", "フレーム", [(load_old("mk4_frame", "lower_frame.step"), "カーボン")]),
        part("スカートの枠", "フレーム", [(load_old("mk4_skirt", "skirt_frame.step"), "スカートの枠")]),
        part("スカートの袋", "フレーム", [(load_old("mk4_skirt", "skirt_film.step"), "袋")]),
        part("羽根", "ファン", [(load_old("mk4_fan", "impeller.step"), "光造形")]),
        part("ファンの台", "ファン", [(load_old("mk4_fan", "fan_stand.step"), "光造形")]),
        part("ファンのモーター", "ファン", [(can, "モーター"), (cap, "樹脂の後ろ"), (join([boss, shaft]), "鉄")]),
    ]


# ---- 電池・線 ----------------------------------------------------------------------


def tallest_under_battery(parts):
    """電池の下にある部品の、いちばん高い所（床から）と、その名前。"""
    top_z = BOARD_TOP_Z
    name = "なし"
    for item in parts:
        for shape, _color in item["pieces"]:
            bounds = as_shape(shape).BoundingBox()
            under = bounds.xmax > BATTERIES[0][1] and bounds.xmin < BATTERIES[1][2]
            under = under and bounds.ymax > BATTERY_REAR_Y and bounds.ymin < BATTERY_FRONT_Y
            if under and bounds.zmax > top_z:
                top_z = bounds.zmax
                name = item["name"]
    return top_z, name


def batteries(bottom_z, cell_count):
    """電池と、下にしく絶縁のシート。3S のときは、2 本の上にもう 1 本重ねる。"""
    length = BATTERY_FRONT_Y - BATTERY_REAR_Y
    center_y = (BATTERY_FRONT_Y + BATTERY_REAR_Y) / 2
    sheet = box(CENTER_X, center_y, 24.0, length, bottom_z, SHEET_T)
    result = [part("絶縁のシート（仮）", "電池", [(sheet, "シート")])]
    places = [(side, x0, x1, bottom_z + SHEET_T) for side, x0, x1 in BATTERIES]
    if cell_count == 3:
        side, x0, x1 = THIRD_BATTERY
        places.append((side, x0, x1, bottom_z + SHEET_T + BATTERY_T))
    for side, x0, x1, z0 in places:
        cell = box((x0 + x1) / 2, center_y + 0.75, x1 - x0, length - 1.5, z0, BATTERY_T).edges("|Y").fillet(1.2)
        tab_end = box((x0 + x1) / 2, BATTERY_REAR_Y + 0.75, x1 - x0 - 0.6, 1.5, z0 + 0.6, BATTERY_T - 1.2)
        result.append(part(f"電池（{side}）", "電池", [(cell, "電池"), (tab_end, "電池の端")]))
    return result


def wire(points, diameter):
    """点を順につないだ線。まっすぐな円柱をつなぎ、曲がり角には球を置く。"""
    pieces = []
    for i in range(len(points) - 1):
        start = cq.Vector(*points[i])
        direction = cq.Vector(*points[i + 1]) - start
        pieces.append(cq.Workplane(obj=cq.Solid.makeCylinder(diameter / 2, direction.Length, start, direction)))
        if i > 0:
            pieces.append(cq.Workplane("XY").sphere(diameter / 2).translate(points[i]))
    shape = pieces[0]
    for piece in pieces[1:]:
        shape = shape.union(piece)
    return shape


def motor_wires():
    """走るモーターの線 4 本。左右のモーターのうしろ同士のすき間（1.0mm）を後ろへ抜けて、メイン基板の裏のパッドへ上がる。
    線はモーターのうしろの端の、軸から MOTOR_WIRE_R の所から 2 本出る（メーカーの図）。モーターは丸い穴の中で回せるので、
    左右を 90° ちがえて差すと、4 本の高さが 0.7mm ずつずれて、重ならずに通る"""
    result = []
    rear_left_x = drive.MOTOR_FACE_X + drive.MOTOR_L           # 左のモーターのうしろの端
    center_x = main_board.FAN_X                                # 機体の中心線
    pad_z = BOARD_BOTTOM_Z - 0.35                              # パッドの下（はんだの分だけ下げる）
    # 線の名前、モーターのうしろの端での角度（0° が後ろ、90° が上）、パッドの x、色
    left = [("上", 67.5, 10.2, "赤い線"), ("下", 247.5, 8.2, "青い線")]
    right = [("上", 157.5, 16.6, "赤い線"), ("下", 337.5, 18.6, "青い線")]
    for side, wires_of_side in [("左", left), ("右", right)]:
        rear_x = rear_left_x
        if side == "右":
            rear_x = 2 * center_x - rear_left_x
        for name, angle_deg, pad_x, color in wires_of_side:
            angle = math.radians(angle_deg)
            # CAD の y は後ろが＋、この 3D の y は前が＋なので、符号を逆にする
            exit_y = -(drive.MOTOR_Y + MOTOR_WIRE_R * math.cos(angle))
            exit_z = drive.MOTOR_Z + MOTOR_WIRE_R * math.sin(angle)
            points = [(rear_x, exit_y, exit_z), (center_x, exit_y, exit_z),   # 端から出て、すき間の真ん中へ
                      (center_x, MOTOR_WIRE_TURN_Y, exit_z),                   # すき間を後ろへ抜ける
                      (pad_x, MOTOR_PAD_Y, pad_z - 1.0), (pad_x, MOTOR_PAD_Y, pad_z)]   # 左右へ開いて、パッドへ上がる
            result.append(part(f"走るモーターの線（{side}・{name}）", "線", [(wire(points, MOTOR_WIRE_D), color)]))
    return result


def short_plug():
    """2S のときに J11 へ挿す短絡プラグ。2 本の足を、プラグの上の短い線でつなぐ（プラグ本体は基板の部品として描いてある）。"""
    x = CONNECTOR_X["上"]
    top_z = BOARD_TOP_Z + 5.9
    red_y = CONNECTOR_WIRE_Y["赤い線"]
    black_y = CONNECTOR_WIRE_Y["黒い線"]
    points = [(x, red_y, top_z + 0.01), (x, red_y, top_z + 0.8), (x, black_y, top_z + 0.8), (x, black_y, top_z + 0.01)]
    return part("短絡プラグの線（2S のとき）", "線", [(wire(points, WIRE_D), "赤い線")])


def wires(battery_bottom_z, cell_count):
    """線。通り道は、どれも仮（実物の線の出る所が決まったら直す）。"""
    result = []
    plug_top_z = BOARD_TOP_Z + 5.9
    end_z = battery_bottom_z + SHEET_T + BATTERY_T / 2
    # 電池、線の出る所の x、電池の端での高さ、上を通す高さ（遠い線ほど上を通して、重ならないようにする）
    places = [("左", 7.3, end_z, plug_top_z + 2.0), ("右", 19.5, end_z, plug_top_z + 1.0)]
    if cell_count == 3:
        places.append(("上", 13.4, end_z + BATTERY_T, plug_top_z + 3.4))
    else:
        result.append(short_plug())
    for side, battery_x, cell_z, top_z in places:
        connector_x = CONNECTOR_X[side]
        pieces = []
        for shift, color in [(-0.75, "黒い線"), (0.75, "赤い線")]:
            # プラグの上から出て、電池の後ろの端へ
            wire_y = CONNECTOR_WIRE_Y[color]
            points = [(connector_x, wire_y, plug_top_z + 0.01), (connector_x, wire_y, top_z),
                      (battery_x + shift, -22.75, top_z), (battery_x + shift, -22.75, cell_z),
                      (battery_x + shift, BATTERY_REAR_Y - 0.01, cell_z)]
            pieces.append((wire(points, WIRE_D), color))
        result.append(part(f"電池の線（{side}。仮）", "線", pieces))
    result = result + motor_wires()
    result.append(part("ファンの線（仮）", "線", [(to_real(main_board.fan_wires()), "青い線")]))
    return result


# ---- ぶつかりの確かめ -----------------------------------------------------------------


def as_shape(shape):
    """Workplane でも Shape でも、中の形（Shape）を取り出す。"""
    if isinstance(shape, cq.Workplane):
        return shape.val()
    return shape


def whole_shape(item):
    """部品 1 つの、全部の形をまとめたもの。"""
    shapes = []
    for shape, _color in item["pieces"]:
        shapes.append(as_shape(shape))
    return cq.Compound.makeCompound(shapes)


def boxes_touch(a, b):
    """囲む箱が重なるか。重ならなければ、重い計算を飛ばせる。"""
    if a.xmax < b.xmin or b.xmax < a.xmin:
        return False
    if a.ymax < b.ymin or b.ymax < a.ymin:
        return False
    return a.zmax >= b.zmin and b.zmax >= a.zmin


def overlap_mm3(item_a, item_b):
    """2 つの部品の重なった体積。中の形を 1 つずつ調べて足す。"""
    total = 0.0
    for shape_a, _color_a in item_a["pieces"]:
        for shape_b, _color_b in item_b["pieces"]:
            a = as_shape(shape_a)
            b = as_shape(shape_b)
            if boxes_touch(a.BoundingBox(), b.BoundingBox()):
                total = total + a.intersect(b).Volume()
    return total


def expected_reason(name_a, name_b):
    """わざと重ねてある組なら、そのわけ。そうでなければ空の文字。"""
    for first, second, reason in EXPECTED_OVERLAPS:
        if name_a.startswith(first) and name_b.startswith(second):
            return reason
        if name_a.startswith(second) and name_b.startswith(first):
            return reason
    return ""


def check_overlaps(parts):
    """全部の組で、ぶつかっていないかを見る。ぶつかった組の数を返す。"""
    print("ぶつかりの確かめ")
    boxes = []
    for item in parts:
        boxes.append(whole_shape(item).BoundingBox())
    found = 0
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            if not boxes_touch(boxes[i], boxes[j]):
                continue
            volume = overlap_mm3(parts[i], parts[j])
            if volume <= OVERLAP_IGNORE_MM3:
                continue
            reason = expected_reason(parts[i]["name"], parts[j]["name"])
            if reason != "":
                continue
            print(f"  {parts[i]['name']} と {parts[j]['name']}：{volume:.3f}mm³")
            found = found + 1
    print(f"  わざと重ねた所のほかに、ぶつかっている組 {found} 個")
    return found


def check_beams(parts):
    """壁センサと ToF の光（長さ 40mm の円すい）が、機体の部品に当たらないかを見る。
    円すいは ../mk4_board/main_board.py と同じ。レンズの先から始まるので、自分のセンサとは少し触れる"""
    print("光の通り道の確かめ")
    found = 0
    for name, _shape, beam in main_board.sensor_parts():
        cone = {"name": name, "pieces": [(to_real(beam), "印")]}
        cone_box = whole_shape(cone).BoundingBox()
        for item in parts:
            if not boxes_touch(cone_box, whole_shape(item).BoundingBox()):
                continue
            volume = overlap_mm3(cone, item)
            if volume > OVERLAP_IGNORE_MM3:
                print(f"  {name} の光と {item['name']}：{volume:.3f}mm³")
                found = found + 1
    print(f"  光が触れている部品 {found} 個")


# ---- 出力 ------------------------------------------------------------------------


def export_step(parts):
    """名前と色を付けて、1 つの STEP にまとめる。"""
    assembly = cq.Assembly(name="ToraNeko.Mk4")
    for item in parts:
        child = cq.Assembly(name=item["name"].replace("/", "／"))
        for i in range(len(item["pieces"])):
            shape, color = item["pieces"][i]
            child.add(shape, name=f"{i + 1} {color}", color=cq.Color(COLORS[color]))
        assembly.add(child)
    assembly.save(str(OUT / "mk4_full.step"))


def export_mesh(parts):
    """ページで使うために、面を三角形に分ける。座標は 0.001mm 単位の整数にする。"""
    result = []
    for item in parts:
        pieces = []
        for shape, color in item["pieces"]:
            positions = []
            triangles = []
            for face in as_shape(shape).Faces():
                points, corners = face.tessellate(0.02, 0.35)
                first = len(positions) // 3
                for point in points:
                    positions += [round(point.x * 1000), round(point.y * 1000), round(point.z * 1000)]
                for a, b, c in corners:
                    triangles += [first + a, first + b, first + c]
            pieces.append({"color": color, "positions": positions, "triangles": triangles})
        record = {"name": item["name"], "group": item["group"], "pieces": pieces}
        if "board" in item:
            record["board"] = item["board"]
        result.append(record)
    (BUILD / "mesh.json").write_text(json.dumps({"colors": COLORS, "parts": result}, ensure_ascii=False), encoding="utf-8")


def all_parts(cell_count):
    """機体の部品を全部作る。cell_count は電池の本数（2 か 3）。"""
    boards = all_boards()
    top_z, name = tallest_under_battery(boards)
    print(f"電池の下でいちばん高い部品：{name}（基板から {top_z - BOARD_TOP_Z:.2f}mm）")
    parts = frame_and_fan() + drive_parts() + boards + screws()
    parts = parts + batteries(top_z, cell_count) + wires(top_z, cell_count)
    return parts


if __name__ == "__main__":
    cell_count = 2
    if "--3s" in sys.argv:
        cell_count = 3
    parts = all_parts(cell_count)
    if "--no-check" not in sys.argv:
        check_overlaps(parts)
        check_beams(parts)
    if cell_count == 2:
        export_mesh(parts)
        export_step(parts)
    everything = cq.Compound.makeCompound([whole_shape(item) for item in parts]).BoundingBox()
    print(f"部品 {len(parts)} 個。大きさ：幅 {everything.xlen:.1f}・長さ {everything.ylen:.1f}・高さ {everything.zmax:.1f}mm")
    if cell_count == 2:
        print(f"出力: {OUT}")
