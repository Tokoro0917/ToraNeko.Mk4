"""スカートの枠（袋を斜め下へ向けて貼るための、薄い枠）と、袋を切る型紙を作る。

出力:
    skirt_frame.stl   … 印刷する用。底板に貼る平らな面が下
    skirt_frame.step  … 機体の座標（下フレームと同じ。z は床から）
    skirt_film.step   … 袋の形（ファンを回す前の、斜めにのびた形。機体の座標。3D で見る用）
    skirt_film.pdf    … 袋を切る型紙（A4 に、縮めないで印刷する）

なぜ枠がいるか:
    底板から床まで 1.5mm ある。袋を底板に平らに貼ると、すき間が大きくて吸う力が出ず、袋が床まで下がらないことがある。
    枠の下の面を、外へ行くほど低くなる斜めにすると、袋の先がはじめから床のすぐ上（約 0.2mm）まで下がるので、吸い始めですぐ閉じる。

使い方: python3 skirt.py   （先に ../mk4_frame/lower_frame.py の寸法を直しておく）
"""

import math
import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、ファイルだけ作る
import matplotlib.pyplot as plt
from shapely.geometry import box

OUT = Path(__file__).resolve().parent
sys.path.append(str(OUT.parent / "mk4_frame"))
import lower_frame as frame   # 一次スカートの位置（SKIRT）と車高は、下フレームの値を使う

# ---- 調整用パラメータ ------------------------------------------------------
INNER_T = 0.25         # 枠の内のふちの厚さ [mm]
OUTER_T = 0.55         # 枠の外のふちの厚さ [mm]。内より厚いので、下の面が外へ向かって下がる
GLUE_T = 0.05          # 枠を底板に貼る接着剤の厚さ（仮）[mm]
CORNER_R = 3.0         # 枠の外の角の丸み [mm]。丸いほど、袋の余りが広く散って、しわが小さくなる
FILM_WIDTH = 3.0       # 袋が、枠の外へ広がる幅 [mm]
SLIT_KEEP = 0.5        # 角の切れ目を、枠の外のふちからこれだけ手前で止める [mm]（枠まで切ると、そこから漏れる）
FILM_T = 0.04          # 袋の厚さ（仮。Mk3 の袋を測ったら直す）[mm]
PLA_DENSITY = 1.24     # 枠の材料（PLA）の密度 [g/cm³]


def rounded_box(x0, x1, y0, y1, radius):
    """角の丸い長方形（shapely の形）。"""
    small = box(x0 + radius, y0 + radius, x1 - radius, y1 - radius)
    return small.buffer(radius, quad_segs=32)


def skirt_shapes():
    """枠の内のふち・枠の外のふち・袋の外のふち、の 3 つの形。"""
    x0, x1, y0, y1 = frame.SKIRT
    wall = frame.SKIRT_WALL
    inner = rounded_box(x0 + wall, x1 - wall, y0 + wall, y1 - wall, CORNER_R - wall)
    outer = rounded_box(x0, x1, y0, y1, CORNER_R)
    film = rounded_box(x0 - FILM_WIDTH, x1 + FILM_WIDTH, y0 - FILM_WIDTH, y1 + FILM_WIDTH, CORNER_R + FILM_WIDTH)
    return inner, outer, film


def skirt_solid():
    """枠の形。底板に貼る面が z = 0、床の側が +z（印刷する向き）。"""
    x0, x1, y0, y1 = frame.SKIRT
    wall = frame.SKIRT_WALL
    center_x = (x0 + x1) / 2
    center_y = (y0 + y1) / 2
    outside = (cq.Workplane("XY").center(center_x, center_y).rect(x1 - x0, y1 - y0)
               .extrude(OUTER_T).edges("|Z").fillet(CORNER_R))
    # 内のふちの高さから上へ、外へ広がる形をくり抜くと、斜めの面が残る
    slope_deg = math.degrees(math.atan(wall / (OUTER_T - INNER_T)))
    inside_width = x1 - x0 - 2 * wall
    inside_length = y1 - y0 - 2 * wall
    hole = (cq.Workplane("XY").center(center_x, center_y).rect(inside_width, inside_length)
            .extrude(OUTER_T).edges("|Z").fillet(CORNER_R - wall))
    funnel_sketch = cq.Sketch().rect(inside_width, inside_length).vertices().fillet(CORNER_R - wall)
    funnel = (cq.Workplane("XY", origin=(center_x, center_y, INNER_T)).placeSketch(funnel_sketch)
              .extrude(OUTER_T - INNER_T, taper=-slope_deg))
    return outside.cut(hole).cut(funnel)


def in_robot(solid):
    """印刷する向きの枠を、裏返して底板の下に置く。"""
    flipped = solid.mirror("XY")
    return flipped.translate((0, 0, frame.FRAME_BOTTOM_Z - GLUE_T))


def film_solid():
    """袋の形（機体の座標）。枠の斜めの面から、そのまままっすぐ外へのびた形。"""
    x0, x1, y0, y1 = frame.SKIRT
    wall = frame.SKIRT_WALL
    center = ((x0 + x1) / 2, (y0 + y1) / 2)
    top_z = frame.FRAME_BOTTOM_Z - GLUE_T - INNER_T          # 袋の内のふちの高さ
    drop = (wall + FILM_WIDTH) * (OUTER_T - INNER_T) / wall  # 内のふちから外のふちまでに下がる高さ
    slope_deg = math.degrees(math.atan(wall / (OUTER_T - INNER_T)))
    sketch = cq.Sketch().rect(x1 - x0 - 2 * wall, y1 - y0 - 2 * wall).vertices().fillet(CORNER_R - wall)
    # 下へ行くほど広がる台の形から、袋の厚さだけ下へずらした同じ形を引くと、うすい斜めの皮が残る
    cone = (cq.Workplane("XY", origin=(center[0], center[1], top_z)).placeSketch(sketch)
            .extrude(-drop, taper=-slope_deg))
    hole = (cq.Workplane("XY", origin=(center[0], center[1], top_z)).placeSketch(sketch).extrude(-drop))
    return cone.cut(cone.translate((0, 0, -FILM_T))).cut(hole)


def slit_lines():
    """4 つの角の切れ目（始まりと終わりの点）。角の丸みの中心から、斜め 45° の線の上にある。"""
    x0, x1, y0, y1 = frame.SKIRT
    start = (CORNER_R + SLIT_KEEP) * math.cos(math.radians(45))
    end = (CORNER_R + FILM_WIDTH) * math.cos(math.radians(45))
    left = x0 + CORNER_R
    right = x1 - CORNER_R
    front = y0 + CORNER_R
    back = y1 - CORNER_R
    return [
        ((left - start, front - start), (left - end, front - end)),
        ((right + start, front - start), (right + end, front - end)),
        ((left - start, back + start), (left - end, back + end)),
        ((right + start, back + start), (right + end, back + end)),
    ]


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
    inner, outer, film = skirt_shapes()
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
    ax.text(105, 185, "黒い線：切る（外のふち・中の穴・4 つの角の斜めの切れ目）", ha="center", fontsize=9)
    ax.text(105, 193, "赤い破線：枠の外のふち。黒い中の穴との間を、枠に貼る", ha="center", fontsize=9)
    fig.savefig(OUT / "skirt_film.pdf", metadata={"CreationDate": None})   # 日付を入れない（中身が同じなら、同じファイルになる）


def print_numbers(solid):
    """大きさ・重さ・床からの高さ・吸う広さを出す。"""
    inner, outer, film = skirt_shapes()
    volume_mm3 = solid.val().Volume()
    slope_deg = math.degrees(math.atan((OUTER_T - INNER_T) / frame.SKIRT_WALL))
    print(f"枠：かたまり {solid.solids().size()} 個、形に問題なし {solid.val().isValid()}")
    print(f"  重さ 約 {volume_mm3 / 1000 * PLA_DENSITY:.3f}g、下の面の傾き {slope_deg:.1f}°")
    print(f"  枠のいちばん低い所：床から {frame.FRAME_BOTTOM_Z - GLUE_T - OUTER_T:.2f}mm")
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
