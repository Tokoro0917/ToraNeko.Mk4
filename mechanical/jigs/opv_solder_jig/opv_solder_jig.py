"""Mk4 の、レーザー（OPV322）はんだ付け治具を生成する。

OPV322 をメイン基板の上の面に寝かせてはんだ付けするときに、2 個のレーザーを、決めた位置・向き
（横の壁へ、前へ 24.3°）に、上から押さえておく治具。OPV322 は光の広がりが ±3° と細いので、向きのずれが、そのまま光のずれになる。

使い方:  python3 opv_solder_jig.py   （cadquery・shapely・matplotlib が必要）
出力:    同じディレクトリに
         opv_solder_jig.stl  … 印刷用（光造形。上の面を下にして置く）
         opv_solder_jig.step … Fusion 360 で、メイン基板の STEP と重ねて見る（同じ座標。z は床からの高さ）
         preview.png         … 上から見た図と、レーザーのまわりの断面
         ターミナルには、メイン基板・レーザー・ほかのセンサとのぶつかりを確かめた結果を出す

【座標】メイン基板（../../mk4_board/main_board.py）と同じ。+x が機体の右、+y が後ろ（前は -y）、z は床からの高さ。

【治具の位置の決め方】ねじは使わない。メイン基板の形で決める。
  - 下へ出た丸い凸（ボス）を、ファンのモーターを通す穴（φ6.8）に入れる → 左右（x）の位置が決まる
  - 前の 2 つの「当て」を、メイン基板の前の端の真っすぐな縁に、うしろへ押し当てる → 前後（y）の位置と、上から見た向きが決まる
  - ボスは穴より 0.1mm 細い。前後は当てで決めるので、ボスは穴に当たらない
【レーザーの持ち方】
  - 押さえの下の面に、レーザーの向きの V 字の溝がある。上から押すと、筒が溝のまん中に寄り、向きがそろう
  - 溝は、いちばん細い品（φ1.47）にも当たる深さにした。太い品（φ1.57）では、治具の前が約 0.14mm 浮く（これでよい）
  - 溝のうしろに壁があり、レーザーのうしろの端をここに当てて、前後の位置を決める
  - 押さえは筒の上のほうだけに当たる。左右の耳（アノード）とうしろの筒の横腹（カソード）は、横からこてが届く
"""
import math
from pathlib import Path
import sys

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon
from shapely.geometry import LineString

OUT = Path(__file__).resolve().parent
sys.path.append(str(OUT.parent.parent / "mk4_board"))
import main_board   # メイン基板の形と、レーザーの位置・大きさを、同じ値で使う

# ---- 調整用パラメータ ------------------------------------------------------
V_BODY_D = 1.45          # V 字の溝が当たる筒の直径。いちばん細い品（1.47）より少し細くして、かならず溝に当たるようにする
HOLDER_W = 1.8           # 押さえの幅（光軸に直角）。広いと、こてが入らない
HOLDER_FRONT = 0.45      # 押さえの前の端（レンズの先からうしろへ）。レンズの丸い所にさわらない
HOLDER_LOW = 1.2         # 押さえの下の端の高さ（メイン基板の上の面から）。耳の上の端（1.09）より上
REAR_STOP_C = 0.05       # レーザーのうしろの端と、うしろの壁のすき間
REAR_STOP_T = 0.8        # うしろの壁の厚さ
REAR_STOP_W = 1.0        # うしろの壁の幅（横腹のはんだにかからないように、筒より細く）
REAR_STOP_LOW = 0.4      # うしろの壁の下の端の高さ（メイン基板の上の面から）
TOP_H = 5.0              # 治具の上の面の高さ（メイン基板の上の面から）
BAR_T = 2.0              # 上の板の厚さ
BAR_W = 3.0              # ボスから前へのびる腕の幅
BOSS_C = 0.1             # ボスと、ファンのモーターを通す穴のすき間（半径で）
BOSS_DEPTH = 0.7         # ボスを穴に入れる深さ（メイン基板の厚さ 0.8 より少し浅く。下へ出ない）
COLLAR_R = 4.5           # ボスの上の肩（メイン基板の上の面に乗る輪）の半径
STOP_DEPTH = 2.0         # 前の当ての、前後の厚さ
STOP_END_TRIM = 0.4      # 当てを、前の端の真っすぐな所の両端から、これだけ内側で止める（角の丸みにかけない）
CROSS_REAR_Y = -17.5     # 前の当てどうしと押さえをつなぐ板の、うしろの縁の y

# ---- メイン基板から持ってくる値 ------------------------------------------------
BOARD_TOP_Z = main_board.BOARD_BOTTOM_Z + main_board.BOARD_T   # メイン基板の上の面（床から）
FRONT_Y = main_board.FRONT_Y                                   # メイン基板の前の端
FAN_X = main_board.FAN_X
FAN_Y = main_board.FAN_Y
FAN_HOLE_R = main_board.FAN_HOLE_D / 2
LASER_REAR = main_board.opv_rear_y()                           # レンズの先から、レーザーのうしろの端まで


def side_sensors():
    """横の壁を見る 2 つ（OPV322）の、レンズの先の点と向きの一覧。"""
    sensors = []
    for index in range(len(main_board.WALL_SENSORS)):
        if main_board.is_side_sensor(index):
            x, y, angle_deg, name = main_board.WALL_SENSORS[index]
            sensors.append((x, y, angle_deg, name))
    return sensors


def to_board_xy(tip_x, tip_y, angle_deg, across, back):
    """OPV322 の向きに合わせた座標（across：光軸に直角の横、back：レンズの先からうしろへ）を、メイン基板の x, y にする。
    main_board.opv_shape() と同じく、前（-y）を向いた形を angle_deg だけ回す（上から見て左回りがプラス）"""
    angle_rad = math.radians(angle_deg)
    turned_x = across * math.cos(angle_rad) - back * math.sin(angle_rad)
    turned_y = across * math.sin(angle_rad) + back * math.cos(angle_rad)
    return tip_x + turned_x, tip_y + turned_y


def local_box(tip_x, tip_y, angle_deg, across_half, back0, back1, low, high):
    """OPV322 の向きの座標で、横 ±across_half・うしろ back0〜back1、高さ low〜high（メイン基板の上の面から）の箱。"""
    corners = [(-across_half, back0), (across_half, back0), (across_half, back1), (-across_half, back1)]
    points = []
    for across, back in corners:
        points.append(to_board_xy(tip_x, tip_y, angle_deg, across, back))
    return prism(points, BOARD_TOP_Z + low, BOARD_TOP_Z + high)


def prism(points, z0, z1):
    """上から見た多角形を、高さ z0〜z1 の柱にする。"""
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(points).close().extrude(z1 - z0)


def groove_top():
    """V 字の溝のいちばん奥の高さ（メイン基板の上の面から）。
    斜め 45° の面が直径 V_BODY_D の筒に当たるとき、奥は、筒の中心から 半径 × √2 上に来る"""
    radius = V_BODY_D / 2
    return radius + radius * math.sqrt(2)


def v_groove(tip_x, tip_y, angle_deg):
    """押さえの下の面に入れる、90° の V 字の溝（くり抜く形）。レーザーの向きに、前からうしろの端まで通す。"""
    top = groove_top()
    half_w = HOLDER_W     # 溝の下の端の半分の幅（押さえより広くしておく）
    low = top - half_w    # 45° なので、幅と深さが同じ
    length = LASER_REAR + REAR_STOP_C + 1.0
    # XZ 面に三角形を描いて +y の向きにのばす（cadquery の XZ 面は、のばす向きが -y なので、マイナスを付ける）
    groove = cq.Workplane("XZ").polyline([(-half_w, low), (0, top), (half_w, low)]).close().extrude(-length)
    groove = groove.translate((0, -1.0, 0)).rotate((0, 0, 0), (0, 0, 1), angle_deg)
    return groove.translate((tip_x, tip_y, BOARD_TOP_Z))


def holder(tip_x, tip_y, angle_deg):
    """レーザー 1 個の押さえ：V 字の溝の付いた棒と、うしろの端を当てる壁。"""
    stop_front = LASER_REAR + REAR_STOP_C
    stop_rear = stop_front + REAR_STOP_T
    press = local_box(tip_x, tip_y, angle_deg, HOLDER_W / 2, HOLDER_FRONT, stop_rear, HOLDER_LOW, TOP_H)
    press = press.cut(v_groove(tip_x, tip_y, angle_deg))
    rear_stop = local_box(tip_x, tip_y, angle_deg, REAR_STOP_W / 2, stop_front, stop_rear, REAR_STOP_LOW, TOP_H)
    return press.union(rear_stop)


def front_edge_segments(shape):
    """メイン基板の前の端（y = FRONT_Y）の、真っすぐな所の x の範囲の一覧（えぐりで左右に分かれる）。"""
    line = LineString([(-50, FRONT_Y + 0.001), (80, FRONT_Y + 0.001)])
    common = shape.intersection(line)
    pieces = []
    if common.geom_type == "LineString":
        pieces.append(common)
    else:
        for piece in common.geoms:
            pieces.append(piece)
    segments = []
    for piece in pieces:
        xs = [point[0] for point in piece.coords]
        segments.append((min(xs), max(xs)))
    segments.sort()
    return segments


def stops(segments):
    """前の当て（メイン基板の前の端に、前からうしろへ押し当てる所）。前の端の真っすぐな所ごとに 1 つ。
    当てる面は y = FRONT_Y。メイン基板の上の面から下の面まで、縁の厚さ全部に当たる"""
    result = None
    for x0, x1 in segments:
        points = [(x0 + STOP_END_TRIM, FRONT_Y - STOP_DEPTH), (x1 - STOP_END_TRIM, FRONT_Y - STOP_DEPTH),
                  (x1 - STOP_END_TRIM, FRONT_Y), (x0 + STOP_END_TRIM, FRONT_Y)]
        block = prism(points, main_board.BOARD_BOTTOM_Z, BOARD_TOP_Z + TOP_H)
        if result is None:
            result = block
        else:
            result = result.union(block)
    return result


def boss_and_collar():
    """ファンのモーターを通す穴に入れるボスと、その上の肩（メイン基板の上の面に乗る）。"""
    boss = cq.Workplane("XY", origin=(FAN_X, FAN_Y, BOARD_TOP_Z - BOSS_DEPTH)).circle(FAN_HOLE_R - BOSS_C).extrude(BOSS_DEPTH)
    collar = cq.Workplane("XY", origin=(FAN_X, FAN_Y, BOARD_TOP_Z)).circle(COLLAR_R).extrude(TOP_H)
    return boss.union(collar)


def top_plates(segments):
    """上の板：ボスから前へのびる腕と、前の当てどうし・押さえをつなぐ板（メイン基板の上の面から TOP_H − BAR_T 〜 TOP_H）。"""
    z0 = BOARD_TOP_Z + TOP_H - BAR_T
    z1 = BOARD_TOP_Z + TOP_H
    arm = prism([(FAN_X - BAR_W / 2, FAN_Y), (FAN_X + BAR_W / 2, FAN_Y),
                 (FAN_X + BAR_W / 2, CROSS_REAR_Y), (FAN_X - BAR_W / 2, CROSS_REAR_Y)], z0, z1)
    left_x = segments[0][0] + STOP_END_TRIM
    right_x = segments[-1][1] - STOP_END_TRIM
    cross = prism([(left_x, FRONT_Y - STOP_DEPTH), (right_x, FRONT_Y - STOP_DEPTH),
                   (right_x, CROSS_REAR_Y), (left_x, CROSS_REAR_Y)], z0, z1)
    return arm.union(cross)


def build_jig(shape):
    """治具の全体：ボスと肩 ＋ 上の板 ＋ 前の当て ＋ レーザーの押さえ 2 つ。"""
    segments = front_edge_segments(shape)
    jig = boss_and_collar().union(top_plates(segments)).union(stops(segments))
    for tip_x, tip_y, angle_deg, _name in side_sensors():
        jig = jig.union(holder(tip_x, tip_y, angle_deg))
    return jig, segments


def lift_for_largest():
    """いちばん太い品（main_board.OPV_BODY_D）を押さえたときに、押さえが浮く高さ。"""
    largest_r = main_board.OPV_BODY_D / 2
    return largest_r + largest_r * math.sqrt(2) - groove_top()


def overlap_volume(a, b):
    """2 つの形の重なった体積 [mm³]。0 ならぶつかっていない。"""
    common = a.intersect(b)
    if len(common.vals()) == 0:
        return 0.0
    return common.val().Volume()


def check(jig, board, segments):
    """メイン基板・レーザー・ほかのセンサとのぶつかりを確かめる。"""
    lift_mm = lift_for_largest()
    raised = jig.translate((0, 0, lift_mm + 0.001))   # いちばん太い品を押さえている高さ
    print(f"いちばん太い品（φ{main_board.OPV_BODY_D}）で、治具の前が浮く高さ：{lift_mm:.2f}mm")
    print("ぶつかりの確かめ（重なった体積。0 ならよい）")
    print(f"  治具 と メイン基板：{overlap_volume(jig, board):.3f}mm³")
    for name, shape, _beam in main_board.sensor_parts():
        print(f"  治具 と {name}：{overlap_volume(raised, shape):.3f}mm³")
    for x0, x1 in segments:
        print(f"前の当て：前の端の x {x0 + STOP_END_TRIM:.2f}〜{x1 - STOP_END_TRIM:.2f}")
    print(f"治具の形の数：{jig.solids().size()}（1 なら、全部つながっている）")


def cut_faces(solid, origin, normal):
    """solid を、origin を通り normal に直角な面で切った切り口の面の一覧。
    うすい板（厚さ 0.02mm）と重ねて、その板の normal の向きの面だけを取り出す"""
    plane = cq.Plane(origin=origin, normal=normal)
    slab = cq.Workplane(plane).rect(200, 200).extrude(0.02)
    common = solid.intersect(slab)
    faces = []
    for face in common.faces().vals():
        face_normal = face.normalAt()
        if face_normal.dot(cq.Vector(normal)) > 0.99:
            faces.append(face)
    return faces


def face_outline(face):
    """面の外の輪郭を、点の並びにする。"""
    return face.outerWire().positions([i / 400 for i in range(400)])


def draw_top(ax, jig, shape):
    """上から見た図。治具（青）、レーザー（桃）、光（橙）、こてを入れる所（矢印）。"""
    ax.add_patch(Polygon(list(shape.exterior.coords), closed=True, facecolor="#f4f4f0", edgecolor="black", linewidth=0.8))
    ax.add_patch(Circle((FAN_X, FAN_Y), FAN_HOLE_R, facecolor="white", edgecolor="black", linewidth=0.6))
    for face in cut_faces(jig, (0, 0, BOARD_TOP_Z + TOP_H - 0.5), (0, 0, 1)):   # 上の板の高さで切った形
        outline = [(point.x, point.y) for point in face_outline(face)]
        ax.add_patch(Polygon(outline, closed=True, facecolor="#7aa6d8", edgecolor="#2d5f9a", linewidth=0.6, alpha=0.5))
    for tip_x, tip_y, angle_deg, _name in side_sensors():
        footprint = main_board.opv_footprint(tip_x, tip_y, angle_deg)
        ax.add_patch(Polygon(list(footprint.exterior.coords), closed=True, facecolor="#ffd6e7", edgecolor="#b0306a", linewidth=0.6))
        dir_x, dir_y = main_board.light_direction(angle_deg)
        ax.plot([tip_x, tip_x + 12 * dir_x], [tip_y, tip_y + 12 * dir_y], color="#ff6a3d", linewidth=0.8)
    ax.set_xlim(-8, 35)
    ax.set_ylim(0, -30)   # 前（-y）を上にする
    ax.set_aspect("equal")
    ax.set_title("上から見た図（前が上）", fontsize=9)
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]（- が前）")


def draw_cut(ax, solids, origin, normal, across_dir, title):
    """origin を通り normal に直角な面で切った断面。across_dir は、図の右の向き（メイン基板の x, y）。"""
    for solid, color in solids:
        for face in cut_faces(solid, origin, normal):
            outline = []
            for point in face_outline(face):
                across = (point.x - origin[0]) * across_dir[0] + (point.y - origin[1]) * across_dir[1]
                outline.append((across, point.z - BOARD_TOP_Z))
            ax.add_patch(Polygon(outline, closed=True, facecolor=color, edgecolor="#333333", linewidth=0.5))
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=9)
    ax.set_ylabel("メイン基板の上の面からの高さ [mm]")


def draw_preview(jig, board, shape):
    """上から見た図と、左のレーザーの断面 2 枚（光軸に沿って・光軸に直角に）。"""
    fig, axes = plt.subplots(1, 3, figsize=(14, 5.5), dpi=150, gridspec_kw={"width_ratios": [1.4, 1, 1]})
    draw_top(axes[0], jig, shape)
    tip_x, tip_y, angle_deg, _name = side_sensors()[0]
    dir_x, dir_y = main_board.light_direction(angle_deg)
    raised = jig.translate((0, 0, lift_for_largest()))
    solids = [(board, "#cfd8c8"), (raised, "#7aa6d8"), (main_board.opv_shape(tip_x, tip_y, angle_deg), "#ffd6e7")]
    draw_cut(axes[1], solids, (tip_x, tip_y, 0), (-dir_y, dir_x, 0), (-dir_x, -dir_y), "左のレーザーを、光軸に沿って切った断面\n（左がレンズの側）")
    axes[1].set_xlim(-2, 6)
    axes[1].set_ylim(-1.5, TOP_H + 0.5)
    axes[1].set_xlabel("レンズの先からうしろへ [mm]")
    rear_x, rear_y = to_board_xy(tip_x, tip_y, angle_deg, 0, 2.7)   # カソードのパッドのまん中
    draw_cut(axes[2], solids, (rear_x, rear_y, 0), (dir_x, dir_y, 0), (-dir_y, dir_x), "うしろの筒の所で、光軸に直角に切った断面")
    for side in (-1, 1):
        axes[2].annotate("こて", xy=(side * 0.8, 0.3), xytext=(side * 2.8, 1.6), fontsize=8, ha="center",
                         arrowprops={"arrowstyle": "->", "color": "#444444", "linewidth": 0.8})
    axes[2].set_xlim(-4, 4)
    axes[2].set_ylim(-1.5, TOP_H + 0.5)
    axes[2].set_xlabel("横 [mm]")
    fig.text(0.5, 0.01, "灰緑：メイン基板　桃：レーザー OPV322　青：治具　橙の線：光", ha="center", fontsize=8)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(OUT / "preview.png")


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    board = main_board.board_solid()
    shape = main_board.board_shape(board)
    jig, segments = build_jig(shape)
    cq.exporters.export(jig, str(OUT / "opv_solder_jig.step"))
    cq.exporters.export(jig, str(OUT / "opv_solder_jig.stl"), tolerance=0.01, angularTolerance=0.1)
    check(jig, board, segments)
    volume_mm3 = jig.val().Volume()
    print(f"治具の体積 {volume_mm3:.0f}mm³（光造形の樹脂 1.15g/cm³ で 約 {volume_mm3 / 1000 * 1.15:.2f}g）")
    draw_preview(jig, board, shape)
    print(f"出力: {OUT}")
