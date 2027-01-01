"""メイン基板に部品を置ける広さを、表と裏に分けて見積もる。

使い方:  python3 board_space.py   （cadquery・matplotlib・shapely が必要。1 分くらい）
         先に ../mk4_frame・../mk4_fan・../mk4_drive・../mk4_board のスクリプトを動かして、STEP を作っておく
出力:    board_space.png … 表と裏の、部品を置ける所の図
         ターミナルには、置ける広さ [mm²] の表を出す

【考え方】
  表：壁センサ・ファンのモーターの穴・ねじの頭を除いた残りが、置ける所になる。
      電池の下にも置く（2026-12-24 に作者が決めた：「バッテリーの下においていいよ」）。
      そのぶん電池を持ち上げるので、電池の下には背の低い部品だけを置く。
      そこで「電池の下」と「電池の外」に分けて広さを出す。
  裏：モーター・モーターマウント・ファンの台などが、すぐ下にある。
      基板の下の面から「部品の高さ ＋ すき間」のあいだに何かある所を除いた残りが、置ける所になる。
      背の高い部品ほど、置ける所がせまくなる。
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
import cadquery as cq
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union

import assembly      # 組み上がった部品の一覧を使う（同じディレクトリの assembly.py）

main_board = assembly.main_board

# ---- 調整用パラメータ ------------------------------------------------------
PART_HEIGHTS_MM = [0.6, 1.0, 1.2, 1.6, 2.0, 2.5, 3.0]   # 調べる部品の高さ
DRAW_HEIGHTS_MM = [1.0, 2.0]    # 裏の図を描く高さ
HEIGHT_GAP_MM = 0.3             # 部品の先と、下にある物とのすき間
SIDE_GAP_MM = 0.3               # 横のすき間（部品と、じゃまな物のあいだ）
EDGE_GAP_MM = 0.5               # 基板の縁と、部品のあいだ
OPV_JIG_GAP_MM = 0.8            # レーザー（OPV322）のまわり（はんだ付けの治具が来る。../mk4_board/README.md）
SCREW_HEAD_D_MM = 2.8           # M1.4 のねじの頭の直径（仮）
MIN_WIDTH_MM = 1.6              # これより細い所は、部品が入らないので数えない


def shadow(shape):
    """形を上から見た影（2D の形）にする。表面を細かい三角形に分けて、上から見た三角形を全部重ねる。"""
    vertices, triangles = shape.tessellate(0.1)
    polygons = []
    for a, b, c in triangles:
        points = [(vertices[a].x, vertices[a].y), (vertices[b].x, vertices[b].y), (vertices[c].x, vertices[c].y)]
        triangle = Polygon(points)
        if triangle.area > 0.000001:      # 真横を向いた三角形は、上から見ると線になるので飛ばす
            polygons.append(triangle)
    return unary_union(polygons)


def remove_thin_places(area):
    """細い所を消す。いちど内へ縮めて、同じだけ太らせると、細い所だけがなくなる。"""
    return area.buffer(-MIN_WIDTH_MM / 2).buffer(MIN_WIDTH_MM / 2)


def usable_board(outline):
    """基板の縁とねじの穴を除いた、部品を置けるかもしれない所。"""
    area = outline.buffer(-EDGE_GAP_MM)
    for x, y, diameter, name in main_board.all_holes():
        if name == "ファンのモーターを通す穴":
            keep_radius = diameter / 2 + EDGE_GAP_MM
        else:
            keep_radius = SCREW_HEAD_D_MM / 2 + SIDE_GAP_MM
        area = area.difference(Point(x, y).buffer(keep_radius))
    return area


def battery_area():
    """上から見て、電池 2 本がある所（あいだの細いすき間もうめる）。"""
    areas = []
    for x0, x1, y0, y1 in main_board.BATTERIES:
        areas.append(box(x0, y0, x1, y1).buffer(SIDE_GAP_MM, join_style=2))
    return unary_union(areas)


def top_space(outline):
    """表で、部品を置ける所（電池の下も入れる）。"""
    area = usable_board(outline)
    for name, shape, beam in main_board.sensor_parts():
        if name.startswith("LED"):
            area = area.difference(shadow(shape.val()).buffer(SIDE_GAP_MM))
        if name.startswith("OPV322"):
            area = area.difference(shadow(shape.val()).buffer(OPV_JIG_GAP_MM))
            area = area.difference(shadow(beam.val()).buffer(SIDE_GAP_MM))
    return remove_thin_places(area)


def parts_near_bottom():
    """基板の裏のすぐ下にあるかもしれない部品の形を集める（いちばん背の高い部品の高さまで見る）。"""
    lowest_z = main_board.BOARD_BOTTOM_Z - max(PART_HEIGHTS_MM) - HEIGHT_GAP_MM
    shapes = []
    for part in assembly.all_parts():
        if part["shape"] is None or part["name"].startswith("メイン基板") or part["name"].startswith("電池"):
            continue
        limits = part["shape"].val().BoundingBox()
        if limits.zmax > lowest_z and limits.zmin < main_board.BOARD_BOTTOM_Z:
            shapes.append(part["shape"])
    return shapes


def bottom_space(outline, near_parts, height_mm):
    """裏で、高さ height_mm の部品を置ける所。基板の下の面から「高さ ＋ すき間」の厚さの板と、
    下にある部品が重なる所（影）を除く。"""
    depth = height_mm + HEIGHT_GAP_MM
    slab = cq.Workplane("XY").box(80, 100, depth, centered=(True, True, False))
    slab = slab.translate((main_board.CENTER_X, 4.0, main_board.BOARD_BOTTOM_Z - depth))
    area = usable_board(outline)
    for shape in near_parts:
        overlap = shape.intersect(slab)
        if overlap.size() == 0:
            continue
        for solid in overlap.solids().vals():
            area = area.difference(shadow(solid).buffer(SIDE_GAP_MM))
    return remove_thin_places(area)


def pieces(area):
    """つながった 1 つずつの形の一覧。"""
    if area.is_empty:
        return []
    if area.geom_type == "Polygon":
        return [area]
    return list(area.geoms)


def region_text(area):
    """前（タイヤより前）・真ん中・後ろの 3 つに分けた広さ。"""
    front = area.intersection(box(-50, -50, 80, main_board.CUT_FRONT_Y)).area
    middle = area.intersection(box(-50, main_board.CUT_FRONT_Y, 80, main_board.FLARE_REAR_Y)).area
    rear = area.intersection(box(-50, main_board.FLARE_REAR_Y, 80, 80)).area
    return f"{area.area:6.0f}   {front:5.0f}   {middle:5.0f}   {rear:5.0f}"


def draw(axis, outline, area, title):
    """1 つの面の図を描く。緑が、部品を置ける所。"""
    x, y = outline.exterior.xy
    axis.plot(x, y, color="black", linewidth=1)
    for piece in pieces(area):
        x, y = piece.exterior.xy
        axis.fill(x, y, color="#8fcf8f")
        for hole in piece.interiors:
            x, y = hole.xy
            axis.fill(x, y, color="white")
    for x0, x1, y0, y1 in main_board.BATTERIES:
        axis.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], color="#b44a3c", linewidth=0.8, linestyle="--")
    fan_hole = plt.Circle((main_board.FAN_X, main_board.FAN_Y), main_board.FAN_HOLE_D / 2, fill=False, color="black")
    axis.add_patch(fan_hole)
    axis.set_title(title)
    axis.set_aspect("equal")
    axis.invert_yaxis()      # 前（-y）を上にする
    axis.set_xlabel("x [mm]")


def main():
    outline = main_board.board_shape(main_board.board_solid())
    near_parts = parts_near_bottom()
    print("部品を置ける広さ [mm²]")
    print("面・部品の高さ     全部     前   真ん中   後ろ")
    top = top_space(outline)
    top_outside = remove_thin_places(top.difference(battery_area()))
    top_under = remove_thin_places(top.intersection(battery_area()))
    print(f"表 電池の外      {region_text(top_outside)}")
    print(f"表 電池の下      {region_text(top_under)}   （背の低い部品だけ）")
    figure, axes = plt.subplots(1, 1 + len(DRAW_HEIGHTS_MM), figsize=(13, 7))
    draw(axes[0], outline, top, f"Top: {top.area:.0f} mm2")
    draw_index = 1
    for height_mm in PART_HEIGHTS_MM:
        area = bottom_space(outline, near_parts, height_mm)
        print(f"裏 高さ {height_mm:.1f}mm   {region_text(area)}")
        if height_mm in DRAW_HEIGHTS_MM:
            draw(axes[draw_index], outline, area, f"Bottom (part h={height_mm}mm): {area.area:.0f} mm2")
            draw_index = draw_index + 1
    figure.tight_layout()
    figure.savefig(assembly.OUT / "board_space.png", dpi=110)


if __name__ == "__main__":
    main()
