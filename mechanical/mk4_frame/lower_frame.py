"""Mk4 の下フレーム（カーボン 0.5mm）を生成する。

使い方:  python3 lower_frame.py   （cadquery・matplotlib・shapely が必要: pip install cadquery matplotlib shapely）
出力:    同じディレクトリに
         lower_frame.step  … Fusion 360 で読み込む 3D（床からの高さに置いてある）
         lower_frame.dxf   … 外形と穴の線（カーボンの切り出しを頼むときに使う）
         preview.png       … 上から見た確認図（タイヤ・ファン・スカートなどを重ねて描く）
         skirt_film.pdf    … フィルムを切る型紙（A4 に、縮めないで印刷する）
         ターミナルには、穴がフレームの縁に近すぎないかの確かめと、窓の数・重さを出す

【座標】Mk3 の配置ガイド DXF（KiCad）と同じ。docs/mk4/mk4_concept.html（暫定の 3D）とも同じ。
  上から見て、+x が機体の右、+y が機体の後ろ（前は -y）
  機体の中心線は x = 13.4、タイヤの軸は y = 5
  z は床からの高さ。下フレームは z = 1.5〜2.0（車高 1.5mm）
  （Mk3 の STEP の座標〈右が -X、z = 0 がメイン基板の下の面〉とは違うので、Mk3 の機体とは重ねない）

【形】KOGUMA Mk4 の形にならう（2026-12-01 に作者が決めた。docs/next-machine.md の 3 つ目）。
  縦 64mm、タイヤの所の幅 41mm、前後の端の幅 28mm。前後の端を斜めに細くし、タイヤの所を切り欠く。
  一次スカートは、前後いっぱいまでの長方形（2026-12-27 に作者が決めた。その前は Mk3 と同じ長方形）。
  肉抜きの窓は、スカートの外にだけあける（2026-12-11 に作者が決めた）。スカートの内側と、ファンの台の輪の内側は、
  窓をあけると空気が漏れて吸う力が落ちるので、あけない。
  モーターマウントは ../mk4_drive/drive.py で作った（2026-12-11）。ねじの位置とマウントの壁は、それに合わせてある。
"""
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Polygon
from shapely.geometry import Point, box
from shapely.geometry import Polygon as ShapelyPolygon

OUT = Path(__file__).resolve().parent

# ---- 調整用パラメータ ------------------------------------------------------
CENTER_X = 13.4        # 機体の中心線の x
AXLE_Y = 5.0           # タイヤの軸の y
FRAME_BOTTOM_Z = 1.5   # 下フレームの下の面の、床からの高さ＝車高（2026-12-11 に作者が決めた：「1.5mmにしてみて」。
                       # はじめは Mk3 のメイン基板の下の面と同じ 2.36。さくらねずみ玄3 は断面図から約 1.3）
FRAME_T = 0.5          # 下フレームの厚さ（カーボン 0.5mm。2026-12-27 に 0.6 から。作者：「0.5mmしか無理みたい」）

LENGTH = 64.0          # 縦（前の端から後ろの端まで）
WIDTH = 41.0           # いちばん広い所（タイヤの所）の幅。タイヤの外側より 0.8mm 外
END_WIDTH = 28.0       # 前の端と後ろの端の幅
SLANT_FROM_AXLE = 15.0 # 斜めの辺が始まる所（タイヤの軸から前へ・後ろへ 15mm。そこから端へ細くなる）
CUT_DEPTH = 7.1        # タイヤの所の切り欠きの深さ（横の縁から内へ）
CUT_LENGTH = 13.0      # タイヤの所の切り欠きの長さ（前後。タイヤの軸をまん中に）
CORNER_R = 1.0         # 角の丸み（外の角も、切り欠きの内の角も）

FAN_X = 13.4           # 吸い込みの穴・ファンの中心（Mk3 より 1.75mm 前）
FAN_Y = -8.0
SUCTION_HOLE_D = 9.0   # 吸い込みの穴（羽根 φ18 に φ9。KOGUMA Mk4 の φ30 に φ15 と同じ割合。2026-12-11 に羽根を φ20 から小さくしたので φ10 から）

SCREW_HOLE_D = 1.7     # M1.4 のねじを通す穴（Mk3 のバッテリーホルダーと同じ）

# ねじの穴の位置 (x, y, 何のねじか)。モーターマウントは ../mk4_drive/drive.py の SCREWS と同じ位置（右は中心線で折り返す）。
# 前のねじは、Mk3 の (1.5, 1.25) だとタイヤの切り欠きの縁から 0.65mm しかないので、内へ・前へ寄せた（2026-12-11）
# 前の支柱のねじの穴 2 つ（3.0, -21.0）・（23.8, -21.0）は、支柱をなくしたので 2026-12-11 に消した（作者：「消して」）
MOUNT_SCREWS = [
    (2.1, 0.8, "左のモーターマウント（前）"),
    (24.7, 0.8, "右のモーターマウント（前）"),
    (1.5, 18.75, "左のモーターマウント（後ろ）"),
    (25.3, 18.75, "右のモーターマウント（後ろ）"),
]
# ファンの台の耳。ファンの中心から 12.9mm（2026-12-11 に、輪を小さくしたので 14mm から寄せた）、DXF の角度で 270°（前）。ねじはスカートの枠の外に出る
# （2026-12-03 に 20°・160°・270° の 3 か所に決めたが、2026-12-11 に左右の 2 か所をやめた。
#   作者：「モータマウントを使用して，吸引ファンを固定すれば，下板に穴を開けなくて済む」。
#   左右は、ファンの台の後ろの足を、モーターマウントの前の端の横穴に差しこむ。../mk4_fan/fan.py）
FAN_EAR_SCREWS = [
    (FAN_X, FAN_Y - 12.9, "ファンの台の耳（前、270°）"),
]

# 一次スカート（吸う所を囲む長方形）の外側 x0, x1, y0, y1。
# 2026-12-27 に、Mk3 と同じ長方形 (3.15, 23.65, -14.1, 28.7) から、前後いっぱいまで長くした（作者：「なるべく広くしたい」「Dで」）。
# 横は、前のマウントのねじの頭（x = 3.55 まで）に重ならないように、両側を 0.6mm ずつ内へ寄せた
SKIRT = (3.75, 23.05, -23.7, 33.7)
SKIRT_WALL = 1.2       # 一次スカートのふちの幅（フィルムを貼る所）[mm]
FILM_FLAP = 3.0        # フィルムが、一次スカートの外へ広がる幅（仮。貼って吸う力を測って決める）[mm]
SCREW_HEAD_D = 2.9     # 裏に出るねじの頭の直径（仮）[mm]
FAN_RING_R = 10.9      # ファンの台の止まった輪の外の半径（フレームの上に載る。2026-12-11 に 12.3 から小さくした）
# モーターマウントが下フレームに載る所 x0, x1, y0, y1（../mk4_drive/drive.py の壁と、前のねじのまわりの出っ張り）
MOTOR_WALLS = [(0.0, 3.0, -0.5, 20.0), (23.8, 26.8, -0.5, 20.0), (3.0, 3.8, 0.2, 1.8), (23.0, 23.8, 0.2, 1.8)]

# 肉抜きの窓
WINDOW_RIB = 2.0       # 窓のまわりに残す幅（外の縁・スカート・輪・マウントの壁から）[mm]。柱に当たっても割れにくいように、2026-12-27 に 1.5 から太くした
FRONT_RIB = 3.0        # 前の窓だけは、外の縁をこの幅まで太く残す [mm]。柱に当たりやすいので（2026-12-27。作者：「いい感じに前も肉抜きして」）
SCREW_KEEP_R = 2.5     # ねじの中心から、この半径の中には窓をあけない（ねじの頭 φ2.9 ＋ 残す幅）[mm]
WINDOW_MIN_WIDTH = 2.0 # これより細い所は窓にしない（角もこの半分の半径で丸まる）[mm]
WINDOW_MIN_AREA = 4.0  # これより小さい窓は捨てる [mm²]
# 窓を区切る橋（ここには窓をあけない）x0, x1, y0, y1。窓が大きくつながると、外の縁が細い輪だけになって弱いので、
# 外の縁と真ん中の板をつなぐ
BRIDGES = [
    (12.4, 14.4, 28.0, 37.0),     # 後ろの真ん中（スカートの後ろから、後ろの端へ）
    (12.4, 14.4, -28.0, -20.0),   # 前の真ん中（ファンの台の耳のねじから、前の端へ。2026-12-11 に輪を小さくしたら、前の窓が U 字につながったので足した）
    (-7.1, 1.5, 18.0, 19.5),      # 左の後ろのマウントのねじから、左の縁へ
    (25.3, 33.9, 18.0, 19.5),     # 右の後ろのマウントのねじから、右の縁へ
    # 前の桟 2 本。前の窓を左右 3 つずつに分ける（2026-12-27。作者：「桟2本の形にして」）
    (-7.1, 33.9, -15.75, -13.25), # 前のほうの桟（幅 2.5mm）
    (-7.1, 33.9, -10.25, -7.75),  # 後ろのほうの桟（幅 2.5mm）
]

# 確かめ用（重ねて描くだけ。フレームの形には使わない）。値は暫定の 3D と同じ
TIRE_RADIUS = 7.75     # タイヤの半径（軸の高さ）。φ15.5（2026-12-11 に作者が決めた）
TIRE_X = [(-6.3, -2.8), (29.6, 33.1)]               # 左右のタイヤの x の範囲

EDGE_MIN = 1.0         # 穴の縁から、フレームの縁まで、これより近いと知らせる [mm]
CARBON_DENSITY = 1.55  # カーボン板の密度 [g/cm³]（ふつう 1.5〜1.6。重さの見積もりに使う）


def outline_points():
    """下フレームの外形の角の点（丸める前）を、左前から右回りに並べる。
    左半分を考えて、右半分は中心線で折り返した位置にする"""
    left = CENTER_X - WIDTH / 2           # 左の縁 -7.1
    right = CENTER_X + WIDTH / 2          # 右の縁 33.9
    end_left = CENTER_X - END_WIDTH / 2   # 前後の端の左 -0.6
    end_right = CENTER_X + END_WIDTH / 2  # 前後の端の右 27.4
    front = AXLE_Y - LENGTH / 2           # 前の端 -27
    rear = AXLE_Y + LENGTH / 2            # 後ろの端 37
    slant_front = AXLE_Y - SLANT_FROM_AXLE   # 斜めの辺の始まり（前） -10
    slant_rear = AXLE_Y + SLANT_FROM_AXLE    # 斜めの辺の始まり（後ろ） 20
    cut_front = AXLE_Y - CUT_LENGTH / 2      # 切り欠きの前 -1.5
    cut_rear = AXLE_Y + CUT_LENGTH / 2       # 切り欠きの後ろ 11.5
    cut_left = left + CUT_DEPTH              # 左の切り欠きの奥 0
    cut_right = right - CUT_DEPTH            # 右の切り欠きの奥 26.8
    return [
        (end_left, front),      # 前の端の左
        (end_right, front),     # 前の端の右
        (right, slant_front),   # 右の斜めの辺の終わり
        (right, cut_front),     # 右の切り欠きの前
        (cut_right, cut_front),
        (cut_right, cut_rear),
        (right, cut_rear),      # 右の切り欠きの後ろ
        (right, slant_rear),
        (end_right, rear),      # 後ろの端の右
        (end_left, rear),       # 後ろの端の左
        (left, slant_rear),
        (left, cut_rear),       # 左の切り欠きの後ろ
        (cut_left, cut_rear),
        (cut_left, cut_front),
        (left, cut_front),      # 左の切り欠きの前
        (left, slant_front),
    ]


def all_holes():
    """穴の一覧 (x, y, 直径, 何の穴か)。"""
    holes = [(FAN_X, FAN_Y, SUCTION_HOLE_D, "吸い込みの穴")]
    for x, y, name in MOUNT_SCREWS:
        holes.append((x, y, SCREW_HOLE_D, name))
    for x, y, name in FAN_EAR_SCREWS:
        holes.append((x, y, SCREW_HOLE_D, name))
    return holes


def window_shapes():
    """肉抜きの窓の形の一覧を作る（shapely の多角形）。次の順で、上から見た 2D の形を足したり引いたりする。
    1) 外形を、内へ WINDOW_RIB 縮める（外の縁を残す。壁に当たる所なので）
    2) 窓をあけてはいけない所を引く：スカート・ファンの台の輪・モーターマウントの壁（まわりに WINDOW_RIB 足す）、
       ねじ（半径 SCREW_KEEP_R）、窓を区切る橋（BRIDGES）
    3) いったん内へ縮めて、外へ戻す。これで WINDOW_MIN_WIDTH より細い所が消え、角が丸まる
    4) WINDOW_MIN_AREA より小さい窓は捨てる
    buffer(d) は「形のまわりを d だけ太らせる（d がマイナスならやせさせる）」shapely の機能"""
    region = ShapelyPolygon(outline_points()).buffer(-WINDOW_RIB, join_style=2)   # join_style=2：角をとがらせたまま縮める
    # タイヤの切り欠きより前は、外の縁を FRONT_RIB まで太く残す
    front_y = AXLE_Y - CUT_LENGTH / 2
    front_plate = ShapelyPolygon(outline_points()).intersection(box(-100, -100, 100, front_y))
    front_rim = front_plate.difference(front_plate.buffer(-FRONT_RIB, join_style=2))
    region = region.difference(front_rim)
    x0, x1, y0, y1 = SKIRT
    region = region.difference(box(x0, y0, x1, y1).buffer(WINDOW_RIB))
    region = region.difference(Point(FAN_X, FAN_Y).buffer(FAN_RING_R + WINDOW_RIB))
    for x0, x1, y0, y1 in MOTOR_WALLS:
        region = region.difference(box(x0, y0, x1, y1).buffer(WINDOW_RIB))
    for x, y, diameter, _name in all_holes():
        region = region.difference(Point(x, y).buffer(SCREW_KEEP_R))
    for x0, x1, y0, y1 in BRIDGES:
        region = region.difference(box(x0, y0, x1, y1))
    region = region.buffer(-WINDOW_MIN_WIDTH / 2).buffer(WINDOW_MIN_WIDTH / 2)
    # 引いた結果は、窓が 1 つなら Polygon、いくつもあれば MultiPolygon（Polygon の集まり）になる
    if region.geom_type == "Polygon":
        parts = [region]
    else:
        parts = list(region.geoms)
    windows = []
    for part in parts:
        if part.area >= WINDOW_MIN_AREA:
            windows.append(part)
    return windows


def frame_solid(windows):
    """外形の板を作り、縦の角を丸め、穴と窓をあける。"""
    plate = (cq.Workplane("XY", origin=(0, 0, FRAME_BOTTOM_Z))
             .polyline(outline_points()).close()
             .extrude(FRAME_T))
    plate = plate.edges("|Z").fillet(CORNER_R)   # 縦の辺（上から見た角）を丸める
    for x, y, diameter, _name in all_holes():
        hole = (cq.Workplane("XY", origin=(x, y, FRAME_BOTTOM_Z - 1))
                .circle(diameter / 2).extrude(FRAME_T + 2))
        plate = plate.cut(hole)
    for window in windows:
        points = list(window.exterior.coords)[:-1]   # 最後の点は最初の点と同じなので除く
        cutter = (cq.Workplane("XY", origin=(0, 0, FRAME_BOTTOM_Z - 1))
                  .polyline(points).close().extrude(FRAME_T + 2))
        plate = plate.cut(cutter)
    return plate


def distance_to_segment(px, py, ax, ay, bx, by):
    """点 (px, py) から、線分 a–b までのいちばん近い距離。"""
    dx = bx - ax
    dy = by - ay
    length2 = dx * dx + dy * dy
    t = ((px - ax) * dx + (py - ay) * dy) / length2
    if t < 0.0:
        t = 0.0
    if t > 1.0:
        t = 1.0
    cx = ax + t * dx
    cy = ay + t * dy
    return ((px - cx) ** 2 + (py - cy) ** 2) ** 0.5


def check_hole_edges():
    """穴の縁から、フレームの外形までの距離を出す。EDGE_MIN より近いと「近い」と出す。
    外形は丸める前の角で測る（丸めると、角の所は少し遠くなる）"""
    points = outline_points()
    print("穴の縁から、フレームの縁までの距離（丸める前の外形で）")
    for x, y, diameter, name in all_holes():
        nearest = 1000.0
        for i in range(len(points)):
            a = points[i]
            j = i + 1
            if j >= len(points):
                j = 0
            b = points[j]
            d = distance_to_segment(x, y, a[0], a[1], b[0], b[1])
            if d < nearest:
                nearest = d
        edge = nearest - diameter / 2
        mark = ""
        if edge < EDGE_MIN:
            mark = f"  ← 近い（{EDGE_MIN}mm より近い）"
        print(f"  {name}（{x:.2f}, {y:.2f}、φ{diameter}）: {edge:.2f}mm{mark}")


def check_tire_cut():
    """タイヤが、フレームの上の面の高さで、切り欠きに入っているかを出す。
    タイヤは円なので、軸より低い所ほど前後に短い。フレームの上の面の高さでの前後の長さを求める"""
    top_z = FRAME_BOTTOM_Z + FRAME_T
    below_axle = TIRE_RADIUS - top_z
    half = (TIRE_RADIUS ** 2 - below_axle ** 2) ** 0.5
    cut_half = CUT_LENGTH / 2
    print(f"タイヤ：フレームの上の面（床から {top_z:.2f}mm）の高さで、前後 ±{half:.2f}mm。"
          f"切り欠きは ±{cut_half:.2f}mm（すき間 {cut_half - half:.2f}mm）")


def skirt_inside():
    """一次スカートの内側（吸う所）の x0, x1, y0, y1。"""
    x0, x1, y0, y1 = SKIRT
    return x0 + SKIRT_WALL, x1 - SKIRT_WALL, y0 + SKIRT_WALL, y1 - SKIRT_WALL


def film_outside():
    """フィルムの外のふちの x0, x1, y0, y1。"""
    x0, x1, y0, y1 = SKIRT
    return x0 - FILM_FLAP, x1 + FILM_FLAP, y0 - FILM_FLAP, y1 + FILM_FLAP


def check_skirt():
    """吸う所の広さと、スカートがねじの頭に重ならないか・フィルムが板からはみ出さないかを出す。"""
    x0, x1, y0, y1 = skirt_inside()
    print(f"一次スカート：内側 {x1 - x0:.1f} × {y1 - y0:.1f}mm ＝ {(x1 - x0) * (y1 - y0):.0f}mm²")
    x0, x1, y0, y1 = SKIRT
    skirt = box(x0, y0, x1, y1)
    for x, y, name in MOUNT_SCREWS:
        gap = skirt.distance(Point(x, y)) - SCREW_HEAD_D / 2
        print(f"  {name}のねじの頭まで {gap:.2f}mm")
    x0, x1, y0, y1 = film_outside()
    outside = box(x0, y0, x1, y1).difference(ShapelyPolygon(outline_points()))
    print(f"フィルム：外の大きさ {x1 - x0:.1f} × {y1 - y0:.1f}mm、板からはみ出す広さ {outside.area:.1f}mm²")


def draw_film_template():
    """フィルムを切る型紙を、A4 の本当の大きさで PDF に出す。"""
    page_width_mm = 210.0
    page_height_mm = 297.0
    fig = plt.figure(figsize=(page_width_mm / 25.4, page_height_mm / 25.4))   # 1 インチ = 25.4mm
    ax = fig.add_axes([0, 0, 1, 1])   # 紙いっぱいを、mm の目もりで使う
    ax.set_xlim(0, page_width_mm)
    ax.set_ylim(page_height_mm, 0)
    ax.axis("off")
    # 底板の中心（CENTER_X, AXLE_Y）を、紙の (105, 110) に置く
    move_x = 105.0 - CENTER_X
    move_y = 110.0 - AXLE_Y
    frame_points = []
    for x, y in outline_points():
        frame_points.append((x + move_x, y + move_y))
    ax.add_patch(Polygon(frame_points, closed=True, fill=False, edgecolor="#999999", linewidth=0.4, linestyle="--"))
    x0, x1, y0, y1 = film_outside()
    ax.add_patch(Rectangle((x0 + move_x, y0 + move_y), x1 - x0, y1 - y0, fill=False, edgecolor="black", linewidth=0.5))
    x0, x1, y0, y1 = skirt_inside()
    ax.add_patch(Rectangle((x0 + move_x, y0 + move_y), x1 - x0, y1 - y0, fill=False, edgecolor="black", linewidth=0.5))
    x0, x1, y0, y1 = SKIRT
    ax.add_patch(Rectangle((x0 + move_x, y0 + move_y), x1 - x0, y1 - y0, fill=False, edgecolor="#d1495b", linewidth=0.4))
    ax.text(105, 35, "Mk4 スカートのフィルムの型紙", ha="center", fontsize=14)
    ax.text(105, 45, "倍率 100% で印刷する。下の線が 50mm なら成功", ha="center", fontsize=10)
    ax.text(105, 72, "前", ha="center", fontsize=10)
    ax.plot([80, 130], [165, 165], color="black", linewidth=0.8)
    ax.plot([80, 80], [163, 167], color="black", linewidth=0.8)
    ax.plot([130, 130], [163, 167], color="black", linewidth=0.8)
    ax.text(105, 172, "50mm", ha="center", fontsize=9)
    ax.text(105, 185, "黒い線：切る（外のふちと、中の穴）　赤い線：ここから内側を底板に貼る　灰色の破線：底板", ha="center", fontsize=9)
    ax.text(105, 193, f"外へ広がる幅は {FILM_FLAP:.0f}mm（仮）", ha="center", fontsize=9)
    # 日付を入れない（中身が同じなら、同じファイルになるように）
    fig.savefig(OUT / "skirt_film.pdf", metadata={"CreationDate": None})


def print_weight(solid):
    """体積と密度から、重さの見積もりを出す（25g の目標の見積もりに使う）。"""
    volume_mm3 = solid.val().Volume()
    weight_g = volume_mm3 / 1000.0 * CARBON_DENSITY   # 1cm³ = 1000mm³
    print(f"重さの見積もり：体積 {volume_mm3:.0f}mm³ × 密度 {CARBON_DENSITY}g/cm³ ＝ 約 {weight_g:.2f}g")


def export_dxf(solid):
    """上から見た外形と穴の線を DXF に出す（フレームの下の面の線）。"""
    bottom = solid.faces("<Z").wires().toPending()
    section = cq.Workplane("XY").add(bottom.vals())
    cq.exporters.export(section, str(OUT / "lower_frame.dxf"), "DXF")


def draw_preview(windows):
    """上から見た確認図。前（-y）を上に描く。"""
    fig, ax = plt.subplots(figsize=(6, 8), dpi=150)
    frame_shape = Polygon(outline_points(), closed=True, facecolor="#2b2e33", edgecolor="black", alpha=0.85)
    ax.add_patch(frame_shape)
    for x, y, diameter, _name in all_holes():
        ax.add_patch(Circle((x, y), diameter / 2, facecolor="white", edgecolor="black", linewidth=0.6))
    for window in windows:
        ax.add_patch(Polygon(list(window.exterior.coords), closed=True, facecolor="white", edgecolor="black", linewidth=0.6))
    # 重ねて描くもの（線だけ）
    for x0, x1 in TIRE_X:
        ax.add_patch(Rectangle((x0, AXLE_Y - TIRE_RADIUS), x1 - x0, 2 * TIRE_RADIUS,
                               fill=False, edgecolor="#d1495b", linewidth=1.2))
    x0, x1, y0, y1 = SKIRT
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor="#3c8dbc", linewidth=1.4))
    x0, x1, y0, y1 = film_outside()
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor="#d070a0", linewidth=1.2, linestyle="--"))
    for x, y, _name in MOUNT_SCREWS:
        ax.add_patch(Circle((x, y), SCREW_HEAD_D / 2, fill=False, edgecolor="#d1495b", linewidth=0.8))
    ax.add_patch(Circle((FAN_X, FAN_Y), FAN_RING_R, fill=False, edgecolor="#f0a202", linewidth=1.2))
    for x0, x1, y0, y1 in MOTOR_WALLS:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor="#7a7f8c", linewidth=1.0, linestyle=":"))
    ax.plot([CENTER_X, CENTER_X], [AXLE_Y - 34, AXLE_Y + 34], color="#888888", linewidth=0.5, linestyle="-.")
    ax.text(CENTER_X, AXLE_Y - 35.5, "前", ha="center", fontsize=10)
    ax.set_xlim(-12, 39)
    ax.set_ylim(AXLE_Y + 38, AXLE_Y - 38)   # 前（-y）を上にする
    ax.set_aspect("equal")
    ax.set_xlabel("x [mm]（+ が機体の右）")
    ax.set_ylabel("y [mm]（- が前）")
    ax.set_title("Mk4 下フレーム（カーボン 0.5mm）", fontsize=11)
    note = ("黒：下フレーム（3D では角を 1mm 丸めてある）　白：穴と肉抜きの窓　赤：タイヤ　橙：ファンの台の輪\n"
            "青：一次スカート　桃の破線：フィルムの外のふち　赤い丸：ねじの頭　灰の点線：モーターマウントが載る所")
    fig.text(0.5, 0.01, note, ha="center", fontsize=8)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(OUT / "preview.png")


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    windows = window_shapes()
    frame = frame_solid(windows)
    cq.exporters.export(frame, str(OUT / "lower_frame.step"))
    export_dxf(frame)
    draw_preview(windows)
    draw_film_template()
    check_hole_edges()
    check_tire_cut()
    check_skirt()
    window_area = 0.0
    for window in windows:
        window_area += window.area
    print(f"肉抜きの窓：{len(windows)} 個、合わせて {window_area:.0f}mm²")
    print_weight(frame)
    print(f"出力: {OUT}")
