"""スカートの枠（袋を斜め下へ向けて貼るための、薄い枠）と、袋を切る型紙を作る。

出力:
    skirt_frame.stl   … 印刷する用（滑りも付いている）。底板に貼る平らな面が下
    skirt_frame.step  … 機体の座標（下フレームと同じ。z は床から）
    skirt_film.step   … 袋の形（ファンを回す前の、斜めにのびた形。機体の座標。3D で見る用）
    skirt_film.pdf    … 袋を切る型紙（A4 に、縮めないで印刷する）

なぜ枠がいるか:
    底板から床まで 1.5mm ある。袋を底板に平らに貼ると、すき間が大きくて吸う力が出ず、袋が床まで下がらないことがある。
    枠の下の面を、外へ行くほど低くなる斜めにすると、袋の先がはじめから床のすぐ上（約 0.2mm）まで下がるので、吸い始めですぐ閉じる。

滑り（前 2 つ・後ろ 2 つの丸い出っ張り）:
    タイヤは 2 つなので、機体は前か後ろへ傾く。そのとき枠や袋が床につぶれる前に、滑りが床に当たって支える。
    吸っている間に前と後ろの滑りが両方とも床に着くと、吸う力が滑りに乗って、タイヤの荷重が減る。
    タイヤの沈みと底板のたわみを引いてもすき間が残るように、高めに作る（SLIDER_GAP）。

使い方: python3 skirt.py   （先に ../mk4_frame/lower_frame.py の寸法を直しておく）
"""

import math
import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、ファイルだけ作る
import matplotlib.pyplot as plt
from shapely.geometry import Point

OUT = Path(__file__).resolve().parent
sys.path.append(str(OUT.parent / "mk4_frame"))
import lower_frame as frame   # 一次スカートの位置（SKIRT）と車高は、下フレームの値を使う

# ---- 調整用パラメータ ------------------------------------------------------
INNER_T = 0.25         # 枠の内のふちの厚さ [mm]
OUTER_T = 0.55         # 枠の外のふちの厚さ [mm]。内より厚いので、下の面が外へ向かって下がる
GLUE_T = 0.05          # 枠を底板に貼る接着剤の厚さ（仮）[mm]
FILM_WIDTH = frame.FILM_FLAP   # 袋が、枠の外へ広がる幅 [mm]
SLIT_KEEP = 0.5        # 角の切れ目を、枠の外のふちからこれだけ手前で止める [mm]（枠まで切ると、そこから漏れる）
FILM_T = 0.04          # 袋の厚さ（仮。Mk3 の袋を測ったら直す）[mm]
SLIDER_GAP = 0.7       # 滑りの下から床まで（ファンを止めているとき）[mm]
SLIDER_R = 1.5         # 滑りの半径 [mm]
SLIDER_SIDE_X = 4.5    # 滑りの、機体の中心線からの左右の位置 [mm]（前の真ん中には、ファンの台のねじの頭がある）
SLIDER_OVERLAP = 0.3   # 滑りを、枠の内のふちに重ねる深さ [mm]
PLA_DENSITY = 1.24     # 枠の材料（PLA）の密度 [g/cm³]


def outer_face(z):
    """枠の外側の形の面を、高さ z に作る。角の点をつないだ板を作り、縦の辺を丸めて、下の面を取り出す。"""
    plate = cq.Workplane("XY", origin=(0, 0, z)).polyline(frame.skirt_points()).close().extrude(1.0)
    # へこんだ角は、右半分の点の 3 番目と 4 番目（くびれの前と後ろ）。左にも同じ角がある
    narrow_x, narrow_front_y = frame.SKIRT_HALF[2]
    narrow_back_y = frame.SKIRT_HALF[3][1]
    hollow_edges = []
    corner_edges = []
    for edge in plate.edges("|Z").vals():
        point = edge.Center()
        on_narrow_x = abs(abs(point.x - frame.CENTER_X) - narrow_x) < 0.01
        on_narrow_y = abs(point.y - narrow_front_y) < 0.01 or abs(point.y - narrow_back_y) < 0.01
        if on_narrow_x and on_narrow_y:
            hollow_edges.append(edge)
        else:
            corner_edges.append(edge)
    solid = plate.val().fillet(frame.SKIRT_IN_R, hollow_edges)
    # 1 回丸めると辺が作り直されるので、残りの角は、同じ位置の辺を探し直して丸める
    remaining = []
    for edge in cq.Workplane(solid).edges("|Z").vals():
        for corner in corner_edges:
            if (edge.Center() - corner.Center()).Length < 0.01:
                remaining.append(edge)
    solid = solid.fillet(frame.SKIRT_OUT_R, remaining)
    return cq.Workplane(solid).faces("<Z").val()


def ring_wire(offset, z):
    """枠の外側から offset だけ外へ（マイナスなら内へ）ずらした、ひと回りの線。"""
    wire = outer_face(z).outerWire()
    if offset == 0:
        return wire
    return wire.offset2D(offset, "arc")[0]


def slope_solid(inner_offset, outer_offset, inner_z, outer_z):
    """内のふちの線と外のふちの線を、まっすぐな斜めの面でつないだ、台の形。"""
    inner_wire = ring_wire(inner_offset, inner_z)
    outer_wire = ring_wire(outer_offset, outer_z)
    return cq.Workplane(cq.Solid.makeLoft([inner_wire, outer_wire], True))


def slider_centers():
    """滑りの中心の x, y。前の壁と後ろの壁の、内のふちに付ける。"""
    front_y = frame.SKIRT_HALF[0][1] + frame.SKIRT_WALL + SLIDER_R - SLIDER_OVERLAP
    back_y = frame.SKIRT_HALF[-1][1] - frame.SKIRT_WALL - SLIDER_R + SLIDER_OVERLAP
    left_x = frame.CENTER_X - SLIDER_SIDE_X
    right_x = frame.CENTER_X + SLIDER_SIDE_X
    return [(left_x, front_y), (right_x, front_y), (left_x, back_y), (right_x, back_y)]


def skirt_solid():
    """枠の形。底板に貼る面が z = 0、床の側が +z（印刷する向き）。"""
    wall = frame.SKIRT_WALL
    outside = cq.Workplane(cq.Solid.extrudeLinear(ring_wire(0, 0), [], cq.Vector(0, 0, OUTER_T)))
    hole = cq.Workplane(cq.Solid.extrudeLinear(ring_wire(-wall, 0), [], cq.Vector(0, 0, OUTER_T)))
    # 内のふちの高さから上へ、外へ広がる形をくり抜くと、斜めの面が残る
    funnel = slope_solid(-wall, 0, INNER_T, OUTER_T)
    solid = outside.cut(hole).cut(funnel)
    slider_height = frame.FRAME_BOTTOM_Z - GLUE_T - SLIDER_GAP
    for x, y in slider_centers():
        slider = cq.Workplane("XY").center(x, y).circle(SLIDER_R).extrude(slider_height)
        slider = slider.faces(">Z").edges().fillet(0.3)   # 床に引っかからないように、先の角を丸める
        solid = solid.union(slider)
    return solid


def in_robot(solid):
    """印刷する向きの枠を、裏返して底板の下に置く。"""
    flipped = solid.mirror("XY")
    return flipped.translate((0, 0, frame.FRAME_BOTTOM_Z - GLUE_T))


def film_solid():
    """袋の形（機体の座標）。枠の斜めの面から、そのまままっすぐ外へのびた形。"""
    wall = frame.SKIRT_WALL
    top_z = frame.FRAME_BOTTOM_Z - GLUE_T - INNER_T          # 袋の内のふちの高さ
    drop = (wall + FILM_WIDTH) * (OUTER_T - INNER_T) / wall  # 内のふちから外のふちまでに下がる高さ
    # 下へ行くほど広がる台の形から、袋の厚さだけ下へずらした同じ形を引くと、うすい斜めの皮が残る
    cone = slope_solid(-wall, FILM_WIDTH, top_z, top_z - drop)
    hole = cq.Workplane(cq.Solid.extrudeLinear(ring_wire(-wall, top_z), [], cq.Vector(0, 0, -drop)))
    skin = cone.cut(cone.translate((0, 0, -FILM_T))).cut(hole)
    for x, y in slider_centers():
        # 滑りの所は、袋を丸く切り欠く
        notch = cq.Workplane("XY", origin=(0, 0, 0)).center(x, y).circle(SLIDER_R + 0.1).extrude(frame.FRAME_BOTTOM_Z)
        skin = skin.cut(notch)
    return skin


def slit_lines():
    """出っぱった 8 つの角の切れ目（始まりと終わりの点）。角の丸みの中心から、角の向きへのびる線の上にある。
    へこんだ 4 つの角は、袋が余らずに引っぱられる所なので、切らない（切るとすき間が開く）"""
    points = frame.skirt_points()
    radius = frame.SKIRT_OUT_R
    lines = []
    for i in range(len(points)):
        before = points[i - 1]     # i が 0 のとき、-1 は最後の点になる（Python の決まり）
        corner = points[i]
        next_i = i + 1
        if next_i >= len(points):
            next_i = 0
        after = points[next_i]
        # 角から、前の点・次の点への向き（長さ 1）
        length_a = math.dist(before, corner)
        length_b = math.dist(after, corner)
        ax = (before[0] - corner[0]) / length_a
        ay = (before[1] - corner[1]) / length_a
        bx = (after[0] - corner[0]) / length_b
        by = (after[1] - corner[1]) / length_b
        # 2 つの向きを足すと、角のまん中を通る向きになる
        half_length = math.hypot(ax + bx, ay + by)
        mid_x = (ax + bx) / half_length
        mid_y = (ay + by) / half_length
        # へこんだ角では、この向きが枠の外を指すので、とばす
        if not frame.skirt_outer().contains(Point(corner[0] + mid_x * 5.0, corner[1] + mid_y * 5.0)):
            continue
        half_angle = math.acos(ax * mid_x + ay * mid_y)
        center_distance = radius / math.sin(half_angle)   # 角から、丸みの中心まで
        start = center_distance - radius - SLIT_KEEP
        end = center_distance - radius - FILM_WIDTH
        lines.append(((corner[0] + mid_x * start, corner[1] + mid_y * start),
                      (corner[0] + mid_x * end, corner[1] + mid_y * end)))
    return lines


def draw_outline(ax, shape, move_x, move_y, color, style):
    """形の外の線を、紙の上に描く。"""
    xs = []
    ys = []
    for x, y in shape.exterior.coords:
        xs.append(x + move_x)
        ys.append(y + move_y)
    ax.plot(xs, ys, color=color, linewidth=0.5, linestyle=style)


def draw_film_template():
    """袋を切る型紙を、A4 の本当の大きさで PDF に出す。"""
    page_width_mm = 210.0
    page_height_mm = 297.0
    fig = plt.figure(figsize=(page_width_mm / 25.4, page_height_mm / 25.4))   # 1 インチ = 25.4mm
    ax = fig.add_axes([0, 0, 1, 1])   # 紙いっぱいを、mm の目もりで使う
    ax.set_xlim(0, page_width_mm)
    ax.set_ylim(page_height_mm, 0)
    ax.axis("off")
    move_x = 105.0 - frame.CENTER_X
    move_y = 110.0 - frame.AXLE_Y
    inner = frame.skirt_inner()
    outer = frame.skirt_outer()
    film = frame.film_outer()
    for x, y in slider_centers():
        inner = inner.union(Point(x, y).buffer(SLIDER_R + 0.1))   # 滑りの所の切り欠き
    draw_outline(ax, film, move_x, move_y, "black", "-")
    draw_outline(ax, inner, move_x, move_y, "black", "-")
    draw_outline(ax, outer, move_x, move_y, "#d1495b", "--")
    for start, end in slit_lines():
        ax.plot([start[0] + move_x, end[0] + move_x], [start[1] + move_y, end[1] + move_y], color="black", linewidth=0.5)
    ax.text(105, 35, "Mk4 スカートの袋の型紙", ha="center", fontsize=14)
    ax.text(105, 45, "倍率 100% で印刷する。下の線が 50mm なら成功", ha="center", fontsize=10)
    ax.text(105, 72, "前", ha="center", fontsize=10)
    ax.plot([80, 130], [165, 165], color="black", linewidth=0.8)
    ax.plot([80, 80], [163, 167], color="black", linewidth=0.8)
    ax.plot([130, 130], [163, 167], color="black", linewidth=0.8)
    ax.text(105, 172, "50mm", ha="center", fontsize=9)
    ax.text(105, 185, "黒い線：切る（外のふち・中の穴・8 つの角の短い切れ目）", ha="center", fontsize=9)
    ax.text(105, 193, "赤い破線：枠の外のふち。黒い中の穴との間を、枠に貼る", ha="center", fontsize=9)
    fig.savefig(OUT / "skirt_film.pdf", metadata={"CreationDate": None})   # 日付を入れない（中身が同じなら、同じファイルになる）


def print_numbers(solid):
    """大きさ・重さ・床からの高さ・吸う広さを出す。"""
    inner = frame.skirt_inner()
    outer = frame.skirt_outer()
    film = frame.film_outer()
    volume_mm3 = solid.val().Volume()
    slope_deg = math.degrees(math.atan((OUTER_T - INNER_T) / frame.SKIRT_WALL))
    print(f"枠：かたまり {solid.solids().size()} 個、形に問題なし {solid.val().isValid()}")
    print(f"  重さ 約 {volume_mm3 / 1000 * PLA_DENSITY:.3f}g、下の面の傾き {slope_deg:.1f}°")
    print(f"  枠のいちばん低い所：床から {frame.FRAME_BOTTOM_Z - GLUE_T - OUTER_T:.2f}mm")
    box_size = solid.val().BoundingBox()
    print(f"  大きさ {box_size.xlen:.1f} × {box_size.ylen:.1f} × {box_size.zlen:.2f}mm、滑りの下から床まで {SLIDER_GAP:.2f}mm")
    print(f"  前の滑り y {slider_centers()[0][1]:.1f}・後ろの滑り y {slider_centers()[2][1]:.1f}（タイヤの軸 y {frame.AXLE_Y}）")
    print(f"  CAD の外側の広さ {cq.Workplane(outer_face(0)).val().Area():.1f}mm²、型紙の外側の広さ {outer.area:.1f}mm²（同じなら合っている）")
    print(f"  吸う広さ（枠の内側） {inner.area:.0f}mm²、枠の外のまわり {outer.length:.1f}mm")
    for x, y, name in frame.MOUNT_SCREWS:
        gap = outer.distance(frame.Point(x, y)) - frame.SCREW_HEAD_D / 2
        print(f"  {name}のねじの頭まで {gap:.2f}mm")
    plate = frame.ShapelyPolygon(frame.outline_points())
    print(f"袋：底板からはみ出す広さ {film.difference(plate).area:.1f}mm²")


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    skirt = skirt_solid()
    cq.exporters.export(skirt, str(OUT / "skirt_frame.stl"), tolerance=0.01, angularTolerance=0.1)
    cq.exporters.export(in_robot(skirt), str(OUT / "skirt_frame.step"))
    film = film_solid()
    cq.exporters.export(film, str(OUT / "skirt_film.step"))
    film_box = film.val().BoundingBox()
    print(f"袋の形：かたまり {film.solids().size()} 個、床から {film_box.zmin:.2f}〜{film_box.zmax:.2f}mm")
    draw_film_template()
    print_numbers(skirt)
