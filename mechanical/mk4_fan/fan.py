"""Mk4 の羽根と、ファンの台を生成する。

使い方:  python3 fan.py   （cadquery と matplotlib が必要: pip install cadquery matplotlib）
         先に ../mk4_frame/lower_frame.py を動かして、下フレームの STEP を作っておく（ぶつかりの確かめに使う）
出力:    同じディレクトリに
         impeller.step / impeller.stl     … 羽根 φ15（光造形で印刷する）
         impeller_134.stl                 … 控えの羽根 φ13.4（スカートが漏れるとき、fan_stand_wide と組で使う）
         fan_stand.step / fan_stand.stl   … ファンの台（止まった輪 ＋ 腕 ＋ モーターを差すハブ ＋ 前の耳 ＋ 左右の当て）
         fan_stand_wide.stl               … 控えの台。輪が羽根から離れている（スカートが漏れるとき用。控えの羽根 φ13.4 と組で使う）
         preview.png                      … 横から切った断面図と、上から見た図
         ターミナルには、部品どうしのすき間・ぶつかりの確かめと、重さを出す

【座標】下フレーム（../mk4_frame/lower_frame.py）と同じ。
  上から見て +x が機体の右、+y が機体の後ろ（前は -y）。z は床からの高さ。ファンの中心は (13.4, -8.0)

【形】KOGUMA Mk4 の「C 案」にならう（2026-12-01 に作者が決めた。docs/next-machine.md の 3 つ目）。
  羽根：φ15・羽の高さ 2.0mm・9 枚・後ろへ 35° 曲げ。羽は真ん中のハブから生やす。上に板。外の壁はない。下（吸い込みの穴の側）は開いている
        （2026-12-28 に、流体の計算で 150 通り以上をくらべて、外の壁のある φ14・まっすぐから替えた。cfd/README.md）
  ファンの台：羽根のすぐ外に、止まった輪（半径 8.0mm。羽根とのすき間 0.5mm）。輪の上に斜めの 4 本の腕を載せ、真ん中のハブ（モーターを差す）を持つ。
             輪の下の端から耳を 3 つ出し、下フレームにねじで留める（2026-12-03 に作者が決めた）
             → 2026-12-11 に、左右の耳をやめた（作者：「モータマウントを使用して，吸引ファンを固定すれば，下板に穴を開けなくて済む」）。
               前の耳だけ、下フレームにねじで留める（羽根の下でフレームがしならないように）。
               左右は、輪の後ろから当てを出し、左右のモーターマウントのあいだにはさむ
               （作者：「モータマウントふたつの間にはさまるようにすれば突起を作らなくてもいいのでは？」）
  空気の流れ：下フレームの穴 → 羽根の真ん中 → 羽の間を外へ → 羽の先から、止まった輪の内側へ
             → 羽根と止まった輪のあいだ（0.5mm）を上へ出る
"""
import math
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from shapely.affinity import scale, translate
from shapely.geometry import LineString, Point
from shapely.geometry import box as shapely_box
from matplotlib.patches import Rectangle, Circle
from matplotlib.patches import Polygon as PolygonPatch

OUT = Path(__file__).resolve().parent
FRAME_STEP = OUT.parent / "mk4_frame" / "lower_frame.step"

# ---- 調整用パラメータ ------------------------------------------------------
FAN_X = 13.4           # ファンの中心（下フレームの吸い込みの穴の中心と同じ）
FAN_Y = -8.0
FRAME_TOP_Z = 2.0      # 下フレームの上の面の、床からの高さ（車高 1.5 ＋ 厚さ 0.5。2026-12-27 に板が薄くなり、ファンは全部 0.1mm 下がった。../mk4_frame/lower_frame.py）

# ファンのモーター（CL-0614）。Mk3 の STEP（MK06-45）から読んだ値（作者が正しいと答えた。2026-12-11）
MOTOR_D = 6.0          # 本体の直径
MOTOR_L = 12.0         # 本体の長さ
MOTOR_BOSS_D = 1.7     # 本体の下の、軸受けの出っ張りの直径
MOTOR_BOSS_H = 0.5     # 出っ張りの高さ
SHAFT_D = 0.8          # 軸の直径
SHAFT_L = 3.0          # 軸の長さ（出っ張りの下の面から先まで）

# 羽根
IMPELLER_GAP = 0.5     # 羽根の下の端と、下フレームの上の面のすき間
BLADE_R = 7.5          # 羽の先の半径（羽根 φ15）。作者：「吸引ファンはなるべく電流を流したくないので
                       # 軽く低負荷でいきたい」「漏れない」。壁を羽根に近づけると、φ13.4 と電力がほぼ同じで、電圧と回転数が下がる（2026-12-30。cfd/README.md）
SPARE_BLADE_R = 6.7    # 控えの羽根（φ13.4）の、羽の先の半径。スカートが漏れるときに、控えの台と組で使う
BLADE_COUNT = 9        # 羽の数
BLADE_SWEEP_DEG = 35.0 # 羽の曲がり。ハブから羽の先までに、回る向きと逆へ回る角度 [度]
BLADE_T = 0.6          # 羽の厚さ（KOGUMA Mk4 と同じ。光造形で割れにくい厚さ）
BLADE_H = 2.0          # 羽の高さ（2026-12-11 に 3.0 から低くした：作者「もっとファンの高さ下げて，壁も低く」）
PLATE_T = 0.6          # 上の板の厚さ
HUB_R = 1.6            # 羽根の真ん中のハブ（軸をさす所）の半径
HUB_ABOVE_PLATE = 0.3  # ハブが上の板より上に出る高さ
SHAFT_HOLE_D = 0.78    # 軸をさす穴（軸 φ0.8 に少しきつく。Mk3 の羽根と同じ）
BOSS_GAP = 0.2         # ハブの上の端と、モーターの出っ張りの下の面のすき間（Mk3 と同じ）

# ファンの台
RING_IN_R = 8.0        # 止まった輪の内の半径。羽根（半径 7.5）とのすき間 0.5mm
                       # （2026-12-30。作者：「外壁はなるべくファンに近かった」「ファンと壁が離れてたら意味ないからね」「漏れない」。cfd/README.md）
WIDE_RING_IN_R = 10.1  # 控えの台の、輪の内の半径（2026-12-29 までの本番）。スカートが漏れるときは、こちらのほうが電流が少ない
RING_T = 0.8           # 止まった輪の厚さ
SPOKE_ANGLES = [45, 135, 245, 295]   # 腕の向き（上から見た角度。0° が +x＝右、90° が +y＝後ろ）
                                     # 前の 2 本は耳（270°）に寄せた。前からぶつかったとき、腕と輪のつなぎ目が割れにくい（2026-12-30）
SPOKE_W = 2.0          # 腕の幅（2026-12-30 に 1.6 から。同じ理由）
SPOKE_GAP = 0.44       # 羽根の上の板の上の面と、腕の下の面のすき間
SPOKE_H = 1.2          # 腕の高さ。腕は止まった輪の上の端に載せる（2026-12-11 に、輪を腕の下までにして低くした）
SOCKET_CLEAR = 0.05    # モーターを差す穴と、モーターの本体のすき間（半径で）
SOCKET_WALL = 0.95     # モーターを差す穴の壁の厚さ
SOCKET_FLOOR_T = 0.5   # モーターの下の床の厚さ（2026-12-27 に 0.3 から厚くした。印刷でつぶれないように 0.5mm 以上）
SOCKET_FLOOR_HOLE_D = 3.6  # 床の真ん中の穴。床が下がって羽根のハブ（φ3.2）に近づいたので、ハブより大きくした
SOCKET_DEPTH = 3.2     # モーターを差す深さ（Mk3 は 3.0）
PLATE_TO_FLOOR = 0.2   # ハブの上の端と、床の下の面のすき間

EAR_ANGLES = [270]     # 耳の向き（下フレームの耳のねじの穴と同じ）。前の 1 つだけ（左右の 20°・160° は 2026-12-11 にやめた）
EAR_SCREW_R = 12.9     # 耳のねじの、ファンの中心からの距離（下フレームの穴と同じ所）
EAR_W = 3.0            # 耳の幅
EAR_T = 1.0            # 耳の板の厚さ
EAR_BOSS_D = 3.0       # ねじを受ける円柱の直径
EAR_BOSS_H = 2.5       # ねじを受ける円柱の高さ（下フレームの上の面から）
EAR_TAP_D = 1.1        # M1.4 のねじを、樹脂に直接ねじ込む下穴

# 左右の当て（左）。右は機体の中心線 x = FAN_X で折り返す。
# 輪の後ろの所は、左右のモーターマウントのあいだに入っている。そこから左右へ当てを出し、
# マウントの前のねじのまわりの出っ張り（../mk4_drive/drive.py の SCREW_BOSS：x 3.0〜3.8・y -2.0〜1.8・床から 5.5 まで）の
# 内の面に当てる。左右のマウントではさんで、台が左右・回る向きに動かないようにする
# （2026-12-11。作者：「モータマウントふたつの間にはさまるようにすれば突起を作らなくてもいいのでは？」）
PAD_X = (3.85, 6.0)    # 当ての x の範囲（出っ張りの内の面 x 3.8 に 0.05mm のすき間）
PAD_Y = (0.25, 1.75)   # 当ての y の範囲（出っ張りの y 0.2〜1.8 の内側）
PAD_ARM_DEG = 134.0    # 輪から左の当てまで伸ばす足の向き（斜め後ろ）
PAD_ARM_R = 12.2       # その足の先の、ファンの中心からの距離（当ての中まで入れる）
PAD_ARM_W = 1.5        # その足の幅

# 角の丸み（2026-12-31。作者：「直して」。つなぎ目が直角だと力が集まって割れやすく、とがった角は欠けやすいため）
SPOKE_FILLET_R = 0.5   # 腕の両はし（ハブと輪とのつなぎ目）の丸みの半径。大きくすると、空気の出口をふさぐ
WALL_FILLET_R = 1.0    # 輪と、左右の当ての足のつなぎ目
EAR_FILLET_R = 1.5     # 輪と、耳のつなぎ目
SPOKE_END_INSET = 0.05 # 腕の先と根元を、輪の外の面・ハブの外の面よりこれだけ内側で止める（面をぴったり重ねると、STL に小さな穴があくため）
PAD_CORNER_R = 0.35    # 左右の当ての角。輪の厚さ 0.8mm の半分より小さくする

RESIN_DENSITY = 1.15   # 光造形の樹脂の密度 [g/cm³]（重さの見積もりに使う）


# ---- 高さ（上のパラメータから決まる。床から [mm]）-------------------------------
IMPELLER_BOTTOM_Z = FRAME_TOP_Z + IMPELLER_GAP          # 羽の下の端 2.50
BLADE_TOP_Z = IMPELLER_BOTTOM_Z + BLADE_H               # 羽の上の端 ＝ 上の板の下の面 4.50
PLATE_TOP_Z = BLADE_TOP_Z + PLATE_T                     # 上の板の上の面 5.10
HUB_TOP_Z = PLATE_TOP_Z + HUB_ABOVE_PLATE               # ハブの上の端 5.40
FLOOR_BOTTOM_Z = HUB_TOP_Z + PLATE_TO_FLOOR             # モーターの下の床の下の面 5.60
MOTOR_BOTTOM_Z = FLOOR_BOTTOM_Z + SOCKET_FLOOR_T        # モーターの本体の下の面 6.10
BOSS_BOTTOM_Z = MOTOR_BOTTOM_Z - MOTOR_BOSS_H           # 出っ張りの下の面 5.60
SHAFT_TIP_Z = BOSS_BOTTOM_Z - SHAFT_L                   # 軸の先 2.60
MOTOR_TOP_Z = MOTOR_BOTTOM_Z + MOTOR_L                  # モーターの上の端 18.10
RING_TOP_Z = PLATE_TOP_Z + SPOKE_GAP                    # 止まった輪の上の端 ＝ 腕の下の面 5.54
SPOKE_TOP_Z = RING_TOP_Z + SPOKE_H                      # 腕の上の端 6.74
SOCKET_TOP_Z = MOTOR_BOTTOM_Z + SOCKET_DEPTH            # モーターを差す穴の上の端
RING_OUT_R = RING_IN_R + RING_T                         # 止まった輪の外の半径 8.8
SOCKET_IN_R = MOTOR_D / 2 + SOCKET_CLEAR                # モーターを差す穴の半径
SOCKET_OUT_R = SOCKET_IN_R + SOCKET_WALL


def cylinder(radius, z0, z1):
    """ファンの中心に立つ円柱（高さ z0〜z1）。"""
    return (cq.Workplane("XY", origin=(FAN_X, FAN_Y, z0))
            .circle(radius).extrude(z1 - z0))


def ring(inner_r, outer_r, z0, z1):
    """ファンの中心の輪（高さ z0〜z1）。"""
    return cylinder(outer_r, z0, z1).cut(cylinder(inner_r, z0 - 1, z1 + 1))


def blade(blade_r, start_angle_deg):
    """羽 1 枚。ハブの中から羽の先まで、外ほど回る向きと逆へ曲がる。
    回る向きは、上から見て時計回り（Mk3 の羽根の曲がりと同じ。モーターの線のつなぎ方も Mk3 と同じにできる）。"""
    points = []
    steps = 24
    for i in range(steps + 1):
        # 羽の先は、あとで円で切りそろえるので、少し長めに作る
        r = HUB_R - 0.4 + (blade_r + 0.5 - (HUB_R - 0.4)) * i / steps
        bend_deg = 0.0
        if r > HUB_R:
            bend_deg = BLADE_SWEEP_DEG * math.log(r / HUB_R) / math.log(blade_r / HUB_R)   # 半径の線からの傾きが、どこも同じになる曲線
        angle = math.radians(start_angle_deg + bend_deg)
        points.append((FAN_X + r * math.cos(angle), FAN_Y + r * math.sin(angle)))
    outline = LineString(points).buffer(BLADE_T / 2, cap_style=2)       # 真ん中の線に、厚さを付ける
    corners = list(outline.exterior.coords)[:-1]
    shape = cq.Workplane("XY", origin=(0, 0, IMPELLER_BOTTOM_Z)).polyline(corners).close().extrude(BLADE_H + 0.1)
    return shape.intersect(cylinder(blade_r, IMPELLER_BOTTOM_Z - 1, PLATE_TOP_Z))


def impeller(blade_r):
    """羽の先の半径が blade_r の羽根：曲がった羽 ＋ 上の板 ＋ ハブ。外の壁はない。軸の穴は下まで抜ける。"""
    body = cylinder(blade_r, BLADE_TOP_Z, PLATE_TOP_Z)                               # 上の板
    body = body.union(cylinder(HUB_R, IMPELLER_BOTTOM_Z, HUB_TOP_Z))                 # ハブ
    for i in range(BLADE_COUNT):
        body = body.union(blade(blade_r, 360.0 / BLADE_COUNT * i))
    body = body.cut(cylinder(SHAFT_HOLE_D / 2, IMPELLER_BOTTOM_Z - 1, HUB_TOP_Z + 1))  # 軸の穴
    return body


def flat_circle(radius):
    """上から見た円（中心はファンの中心）。"""
    return Point(FAN_X, FAN_Y).buffer(radius, quad_segs=24)


def flat_bar(angle_deg, r0, r1, width):
    """上から見た棒（ファンの中心から angle_deg の向き、中心から r0〜r1、幅 width）。"""
    angle = math.radians(angle_deg)
    start = (FAN_X + r0 * math.cos(angle), FAN_Y + r0 * math.sin(angle))
    end = (FAN_X + r1 * math.cos(angle), FAN_Y + r1 * math.sin(angle))
    return LineString([start, end]).buffer(width / 2, cap_style=2)


def fill_inner_corners(shape, radius):
    """上から見た形の、へこんだ角（つなぎ目）を、半径 radius の丸みで埋める。いったん太らせてから、同じだけ細くする。"""
    return shape.buffer(radius, quad_segs=6).buffer(-radius, quad_segs=6)


def round_outer_corners(shape, radius):
    """上から見た形の、出っぱった角を、半径 radius で丸める。いったん細くしてから、同じだけ太らせる。
    幅が radius の 2 倍より細い所は消えるので、radius は輪の厚さの半分より小さくする"""
    return shape.buffer(-radius, quad_segs=6).buffer(radius, quad_segs=6)


def thicken(shape, z0, z1):
    """上から見た形に、高さ z0〜z1 の厚みを付けて立体にする。"""
    outline = list(shape.exterior.coords)[:-1]
    solid = cq.Workplane("XY", origin=(0, 0, z0)).polyline(outline).close().extrude(z1 - z0)
    for hole in shape.interiors:
        hole_outline = list(hole.coords)[:-1]
        solid = solid.cut(cq.Workplane("XY", origin=(0, 0, z0 - 1)).polyline(hole_outline).close().extrude(z1 - z0 + 2))
    return solid


def wall_shape(ring_in_r):
    """上から見た、輪と、左右の当て（足つき）の形。つなぎ目に丸みを付ける。"""
    ring_out_r = ring_in_r + RING_T
    left = shapely_box(PAD_X[0], PAD_Y[0], PAD_X[1], PAD_Y[1])                       # 左の当ての箱
    left = left.union(flat_bar(PAD_ARM_DEG, ring_in_r, PAD_ARM_R, PAD_ARM_W))         # 輪から箱までの足
    # 足の角が、マウントの出っ張りの面より外や、当ての後ろへ出ないように切る
    left = left.intersection(shapely_box(PAD_X[0], FAN_Y, FAN_X, PAD_Y[1]))
    right = scale(left, xfact=-1, yfact=1, origin=(FAN_X, 0))                         # 右は、中心線で折り返す
    shape = flat_circle(ring_out_r).union(left).union(right)
    shape = fill_inner_corners(shape, WALL_FILLET_R)
    shape = round_outer_corners(shape, PAD_CORNER_R)
    return shape.difference(flat_circle(ring_in_r))                                   # 羽根が回る所をあける


def spoke_shape(ring_in_r):
    """上から見た、腕 4 本と、まん中のハブの形。腕の両はしを、丸みを付けて広げる。腕の先は、輪の外の円で切りそろえる。"""
    ring_out_r = ring_in_r + RING_T
    hub = flat_circle(SOCKET_OUT_R - SPOKE_END_INSET)   # あとで重ねる円柱より、少し小さくする
    shape = hub
    wide_bars = hub
    for angle in SPOKE_ANGLES:
        shape = shape.union(flat_bar(angle, 0, ring_out_r + 1, SPOKE_W))
        wide_bars = wide_bars.union(flat_bar(angle, 0, ring_out_r + 1, SPOKE_W + 2 * SPOKE_FILLET_R))
    # 輪も入れて角を埋めると、腕の先が輪へ向かって広がる。そのあと、腕の近くだけを残す（輪の上の端は低いまま）
    outer_ring = flat_circle(ring_out_r).difference(flat_circle(ring_in_r))
    shape = fill_inner_corners(shape.union(outer_ring), SPOKE_FILLET_R)
    shape = shape.intersection(wide_bars.union(flat_circle(SOCKET_OUT_R + SPOKE_FILLET_R)))
    shape = shape.intersection(flat_circle(ring_out_r - SPOKE_END_INSET))
    return round_outer_corners(shape, PAD_CORNER_R)


def ear_shape(ring_in_r, angle_deg):
    """上から見た、耳の形。先はねじの円柱に合わせて丸くし、輪とのつなぎ目は丸みを付けて広げる。"""
    ring_out_r = ring_in_r + RING_T
    x, y = ear_point(angle_deg)
    shape = flat_bar(angle_deg, ring_in_r, EAR_SCREW_R, EAR_W).union(Point(x, y).buffer(EAR_W / 2, quad_segs=12))
    shape = fill_inner_corners(shape.union(flat_circle(ring_out_r)), EAR_FILLET_R)
    return shape.difference(flat_circle(ring_in_r))


def fan_stand(ring_in_r):
    """輪の内の半径が ring_in_r のファンの台：止まった輪 ＋ 腕 4 本 ＋ モーターを差すハブ（床付き）＋ 前の耳 ＋ 左右の当て。"""
    # 耳の高さまでは、輪と耳を上から見た形で 1 つにしてから厚みを付ける（別々の立体を重ねると、STL に小さな穴があくため）
    wall = wall_shape(ring_in_r)
    wall_with_ears = wall
    for angle in EAR_ANGLES:
        wall_with_ears = wall_with_ears.union(ear_shape(ring_in_r, angle))
    ear_top_z = FRAME_TOP_Z + EAR_T
    body = thicken(wall_with_ears, FRAME_TOP_Z, ear_top_z)                           # 輪・左右の当て・耳の板
    body = body.union(thicken(wall, ear_top_z, RING_TOP_Z))                          # その上の、輪と左右の当て
    body = body.union(thicken(spoke_shape(ring_in_r), RING_TOP_Z, SPOKE_TOP_Z))      # 腕（輪の上の端に載せる）
    body = body.union(cylinder(SOCKET_OUT_R, FLOOR_BOTTOM_Z, SOCKET_TOP_Z))         # モーターを差すハブ
    body = body.cut(cylinder(SOCKET_IN_R, MOTOR_BOTTOM_Z, SOCKET_TOP_Z + 1))         # モーターを差す穴
    body = body.cut(cylinder(SOCKET_FLOOR_HOLE_D / 2, FLOOR_BOTTOM_Z - 1, MOTOR_BOTTOM_Z + 0.1))  # 床の穴
    for angle in EAR_ANGLES:
        boss = ear_point(angle)
        body = body.union(cq.Workplane("XY", origin=(boss[0], boss[1], FRAME_TOP_Z))
                          .circle(EAR_BOSS_D / 2).extrude(EAR_BOSS_H))              # ねじを受ける円柱
        body = body.cut(cq.Workplane("XY", origin=(boss[0], boss[1], FRAME_TOP_Z - 1))
                        .circle(EAR_TAP_D / 2).extrude(EAR_BOSS_H + 2))             # ねじの下穴
    return body


def ear_point(angle_deg):
    """耳のねじの位置 (x, y)。"""
    angle = math.radians(angle_deg)
    return (FAN_X + EAR_SCREW_R * math.cos(angle), FAN_Y + EAR_SCREW_R * math.sin(angle))


def motor():
    """確かめ用のファンのモーター（本体 ＋ 出っ張り ＋ 軸）。"""
    body = cylinder(MOTOR_D / 2, MOTOR_BOTTOM_Z, MOTOR_TOP_Z)
    body = body.union(cylinder(MOTOR_BOSS_D / 2, BOSS_BOTTOM_Z, MOTOR_BOTTOM_Z))
    body = body.union(cylinder(SHAFT_D / 2, SHAFT_TIP_Z, BOSS_BOTTOM_Z))
    return body


def overlap_volume(a, b):
    """2 つの部品の重なった体積 [mm³]。0 ならぶつかっていない。"""
    common = a.intersect(b)
    if len(common.vals()) == 0:
        return 0.0
    return common.val().Volume()


def check_parts(imp, stand):
    """部品どうしがぶつかっていないか、すき間はいくつかを出す。"""
    print("高さ（床から）")
    print(f"  下フレームの上 {FRAME_TOP_Z:.2f} → 羽の下 {IMPELLER_BOTTOM_Z:.2f} → 上の板の上 {PLATE_TOP_Z:.2f}"
          f" → ハブの上 {HUB_TOP_Z:.2f} → 台の床 {FLOOR_BOTTOM_Z:.2f}〜{MOTOR_BOTTOM_Z:.2f}")
    print(f"  モーター {MOTOR_BOTTOM_Z:.2f}〜{MOTOR_TOP_Z:.2f}、軸の先 {SHAFT_TIP_Z:.2f}"
          f"（ハブにかかる長さ {HUB_TOP_Z - SHAFT_TIP_Z:.2f}mm）")
    print(f"  止まった輪 半径 {RING_IN_R:.2f}〜{RING_OUT_R:.2f}、高さ {FRAME_TOP_Z:.2f}〜{RING_TOP_Z:.2f}。"
          f"腕 {RING_TOP_Z:.2f}〜{SPOKE_TOP_Z:.2f}、モーターを差すハブの上 {SOCKET_TOP_Z:.2f}")
    print("ぶつかりの確かめ（重なった体積。0 ならよい）")
    motor_without_shaft = cylinder(MOTOR_D / 2, MOTOR_BOTTOM_Z, MOTOR_TOP_Z).union(
        cylinder(MOTOR_BOSS_D / 2, BOSS_BOTTOM_Z, MOTOR_BOTTOM_Z))
    print(f"  羽根 と ファンの台: {overlap_volume(imp, stand):.3f}mm³")
    print(f"  羽根 と モーター（軸を除く）: {overlap_volume(imp, motor_without_shaft):.3f}mm³")
    print(f"  ファンの台 と モーター（軸を除く）: {overlap_volume(stand, motor_without_shaft):.3f}mm³")
    if FRAME_STEP.exists():
        frame = cq.importers.importStep(str(FRAME_STEP))
        print(f"  羽根 と 下フレーム: {overlap_volume(imp, frame):.3f}mm³")
        print(f"  ファンの台 と 下フレーム: {overlap_volume(stand, frame):.3f}mm³")
    else:
        print(f"  （{FRAME_STEP} がないので、下フレームとは確かめていない）")


def print_weight(name, part):
    """体積と樹脂の密度から、重さの見積もりを出す。"""
    volume_mm3 = part.val().Volume()
    weight_g = volume_mm3 / 1000.0 * RESIN_DENSITY   # 1cm³ = 1000mm³
    print(f"  {name}：体積 {volume_mm3:.0f}mm³ → 約 {weight_g:.2f}g（樹脂 {RESIN_DENSITY}g/cm³）")


def draw_shape(axes, shape, color):
    """上から見た形を、図に塗る。穴は、あとから白で塗る。図は、ファンの中心を 0 にして描く。"""
    moved = translate(shape, -FAN_X, -FAN_Y)
    axes.add_patch(PolygonPatch(list(moved.exterior.coords), facecolor=color, edgecolor="black", linewidth=0.5))
    for hole in moved.interiors:
        hole_color = "white"
        if color == "#5b616e":      # 腕のあいだからは、下の羽根が見える
            hole_color = "none"
        axes.add_patch(PolygonPatch(list(hole.coords), facecolor=hole_color, edgecolor="black", linewidth=0.5))


def draw_preview():
    """左：ファンの中心を通る、横から切った断面（左右の向き）。右：上から見た図。"""
    fig, (side, top) = plt.subplots(1, 2, figsize=(11, 5), dpi=150, gridspec_kw={"width_ratios": [1.4, 1]})
    # 断面：x はファンの中心からの距離。左右対称なので、両側を描く
    for sign in [-1, 1]:
        def rect(r0, r1, z0, z1, color):
            x0 = sign * r0
            x1 = sign * r1
            side.add_patch(Rectangle((min(x0, x1), z0), abs(x1 - x0), z1 - z0, facecolor=color, edgecolor="black", linewidth=0.4))
        rect(4.0, 16.0, FRAME_TOP_Z - 0.5, FRAME_TOP_Z, "#2b2e33")                           # 下フレーム（穴 φ8 の外）
        rect(SHAFT_HOLE_D / 2, BLADE_R, BLADE_TOP_Z, PLATE_TOP_Z, "#8fd0f0")         # 上の板
        rect(SHAFT_HOLE_D / 2, HUB_R, IMPELLER_BOTTOM_Z, HUB_TOP_Z, "#8fd0f0")                # ハブ
        rect(HUB_R, BLADE_R, IMPELLER_BOTTOM_Z, BLADE_TOP_Z, "#cdeaf7")                       # 羽（切り口の奥に見える）
        rect(RING_IN_R, RING_OUT_R, FRAME_TOP_Z, RING_TOP_Z, "#8d93a3")                       # 止まった輪
        rect(SOCKET_OUT_R, RING_OUT_R, RING_TOP_Z, SPOKE_TOP_Z, "#b9bdc7")                    # 腕（奥に見える。輪の上に載る）
        rect(SOCKET_IN_R, SOCKET_OUT_R, FLOOR_BOTTOM_Z, SOCKET_TOP_Z, "#8d93a3")              # モーターを差すハブ
        rect(SOCKET_FLOOR_HOLE_D / 2, SOCKET_IN_R, FLOOR_BOTTOM_Z, MOTOR_BOTTOM_Z, "#8d93a3")  # 床
        rect(RING_OUT_R - 0.3, EAR_SCREW_R + EAR_W / 2, FRAME_TOP_Z, FRAME_TOP_Z + EAR_T, "#b9bdc7")  # 耳（奥に見える）
    side.add_patch(Rectangle((-MOTOR_D / 2, MOTOR_BOTTOM_Z), MOTOR_D, MOTOR_TOP_Z - MOTOR_BOTTOM_Z, facecolor="#e3e6ea", edgecolor="black", linewidth=0.5))
    side.add_patch(Rectangle((-MOTOR_BOSS_D / 2, BOSS_BOTTOM_Z), MOTOR_BOSS_D, MOTOR_BOSS_H, facecolor="#e3e6ea", edgecolor="black", linewidth=0.5))
    side.add_patch(Rectangle((-SHAFT_D / 2, SHAFT_TIP_Z), SHAFT_D, BOSS_BOTTOM_Z - SHAFT_TIP_Z, facecolor="#9aa0a8", edgecolor="black", linewidth=0.5))
    side.annotate("", xy=(0, FRAME_TOP_Z - 0.3), xytext=(0, 0.6), arrowprops=dict(arrowstyle="->", color="#d1495b"))
    side.text(0.4, 0.8, "空気", color="#d1495b", fontsize=8)
    side.set_xlim(-17, 17)
    side.set_ylim(0, 21)
    side.set_aspect("equal")
    side.set_xlabel("ファンの中心から [mm]")
    side.set_ylabel("床からの高さ [mm]")
    side.set_title("横から切った断面（水色：羽根　灰色：ファンの台　白：モーター）", fontsize=9)
    # 上から見た図
    # 輪・左右の当て・耳（立体を作るのと同じ形を、そのまま塗る）
    draw_shape(top, wall_shape(RING_IN_R).union(ear_shape(RING_IN_R, 270)), "#8d93a3")
    top.add_patch(Circle((0, 0), BLADE_R, facecolor="#8fd0f0", edgecolor="black", linewidth=0.5))
    for i in range(BLADE_COUNT):
        # 羽の真ん中の線を、点をつないで描く（blade() と同じ曲線）
        xs = []
        ys = []
        for step in range(21):
            r = HUB_R + (BLADE_R - HUB_R) * step / 20
            bend_deg = BLADE_SWEEP_DEG * math.log(r / HUB_R) / math.log(BLADE_R / HUB_R)
            angle = math.radians(360.0 / BLADE_COUNT * i + bend_deg)
            xs.append(r * math.cos(angle))
            ys.append(-r * math.sin(angle))   # この図は y を下向きに描くので、ひっくり返して、実物を上から見た曲がりにする
        top.plot(xs, ys, color="#3a7ca5", linewidth=1.0, linestyle="--")
    draw_shape(top, spoke_shape(RING_IN_R), "#5b616e")
    for angle_deg in EAR_ANGLES:
        x, y = ear_point(angle_deg)
        top.add_patch(Circle((x - FAN_X, y - FAN_Y), EAR_BOSS_D / 2, facecolor="#8d93a3", edgecolor="black", linewidth=0.5))
    top.add_patch(Circle((0, 0), SOCKET_OUT_R, facecolor="#8d93a3", edgecolor="black", linewidth=0.5))
    top.add_patch(Circle((0, 0), MOTOR_D / 2, facecolor="#e3e6ea", edgecolor="black", linewidth=0.5))
    # 回る向きの矢印（上から見て時計回り）
    top.annotate("", xy=(6.5, -12.2), xytext=(-6.5, -12.2),
                 arrowprops=dict(arrowstyle="->", color="#d1495b", linewidth=1.5, connectionstyle="arc3,rad=-0.45"))
    top.text(0, -15.6, "回る向き", color="#d1495b", fontsize=8, ha="center")
    top.set_xlim(-17, 17)
    top.set_ylim(17, -17)   # 前（-y）を上にする
    top.set_aspect("equal")
    top.set_title("上から見た図（上が前。点線は羽、濃い灰色は腕）", fontsize=9)
    top.set_xlabel("x [mm]（+ が機体の右）")
    fig.tight_layout()
    fig.savefig(OUT / "preview.png")


def export(part, name, print_bottom_z):
    """STEP は機体の座標のまま、STL は印刷しやすい高さ（いちばん下を 0）にずらして出す。"""
    cq.exporters.export(part, str(OUT / f"{name}.step"))
    moved = part.translate((0, 0, -print_bottom_z))
    cq.exporters.export(moved, str(OUT / f"{name}.stl"), tolerance=0.01, angularTolerance=0.1)


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    imp = impeller(BLADE_R)
    spare_imp = impeller(SPARE_BLADE_R)
    stand = fan_stand(RING_IN_R)
    wide_stand = fan_stand(WIDE_RING_IN_R)
    export(imp, "impeller", IMPELLER_BOTTOM_Z)
    # 控えの羽根は、印刷用の STL だけ出す
    spare_moved = spare_imp.translate((0, 0, -IMPELLER_BOTTOM_Z))
    cq.exporters.export(spare_moved, str(OUT / "impeller_134.stl"), tolerance=0.01, angularTolerance=0.1)
    export(stand, "fan_stand", FRAME_TOP_Z)
    # 控えの台も、印刷用の STL だけ出す
    wide_moved = wide_stand.translate((0, 0, -FRAME_TOP_Z))
    cq.exporters.export(wide_moved, str(OUT / "fan_stand_wide.stl"), tolerance=0.01, angularTolerance=0.1)
    draw_preview()
    check_parts(imp, stand)
    print("重さの見積もり")
    print_weight("羽根 φ15", imp)
    print_weight("控えの羽根 φ13.4", spare_imp)
    print_weight("ファンの台", stand)
    print_weight("控えの台（輪が広い）", wide_stand)
    print(f"出力: {OUT}")
