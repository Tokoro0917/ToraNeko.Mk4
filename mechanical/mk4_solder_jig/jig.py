"""エンコーダの基板 2 枚を、メイン基板の裏に直角にはんだ付けするための治具（Mk4）を生成する。

使い方:  python3 jig.py   （cadquery と matplotlib が必要）
出力:    同じディレクトリに
         encoder_solder_jig.step … メイン基板の STEP（../mk4_board/main_board.step）と同じ座標。重ねて見る
         encoder_solder_jig.stl  … 印刷用（印刷するときの向きに置いてある）
         preview.png             … 真上から見た図と、断面
         ターミナルには、ぶつかりと、はんだこてのすき間を出す

【座標】機体と同じ。+x が機体の右、+y が後ろ、z は床からの高さ。
  下の「深さ」は、メイン基板の裏の面から下（床の側）へ測った長さ。
  使うときは裏返すので、治具はメイン基板の上に乗り、深さは「基板からの高さ」になる。
  治具は左を作り、右は機体の中心線で折り返す。エンコーダの基板は、右だけ 180° 回した向きで確かめる。

【形】
  - 足 4 本の先のピンを、メイン基板のモーターマウントのねじ穴（φ1.7）に差す → 位置と向きが決まる
  - エンコーダの基板は、前後の縁を溝にはさむ → 直角になる。メイン基板をのせる前に、ピンのある側から入れる
    （反対の側から入れると、コンデンサのはんだが溝の壁に当たる）
  - パッドのある内側は、溝の口より基板に近い所（深さ 0〜2.5mm）をあけてある → こてが入る
  - 下の端（深さ 7.3mm）は全部そろえて平ら → そこを下にして、支えなしで印刷できる
"""
import math
import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(OUT.parent / "mk4_drive"))
import drive   # エンコーダの基板・IC の形と位置を読む

MAIN_BOARD_STEP = OUT.parent / "mk4_board" / "main_board.step"

CENTER_X = drive.CENTER_X              # 機体の中心線
BOARD_BOTTOM_Z = drive.BOARD_BOTTOM_Z  # メイン基板の裏の面
AXLE_Y = drive.AXLE_Y                  # エンコーダの基板のまん中の y

# エンコーダの基板（左）。x は IC の側の面と、パッドの側の面
ENC_X0 = drive.ENCODER_X0 + drive.ENCODER_IC[0]
ENC_X1 = ENC_X0 + drive.ENCODER_BOARD_T
ENC_Y0 = AXLE_Y - drive.ENCODER_BOARD_W / 2
ENC_Y1 = AXLE_Y + drive.ENCODER_BOARD_W / 2

# ---- 調整用パラメータ ------------------------------------------------------------
GROOVE_GAP_T = 0.05      # 溝と、エンコーダの基板の面のすき間（片側）。きつくて入らなければ大きくする
GROOVE_GAP_W = 0.05      # 溝と、エンコーダの基板の縁のすき間（片側）
GROOVE_DEPTH = 0.35      # 溝が基板の縁をくわえる深さ（IC とコンデンサに当たらないように、浅くする）
PIN_D = 1.6              # 位置を決めるピン（ねじ穴は φ1.7）。入らなければ細くする
PIN_L = 0.6              # ピンの長さ（基板の厚さ 0.8mm より短く。表の部品に当たらない）

OPEN_DEPTH = 2.5         # ここまでは、パッドの側をあけておく（コンデンサは深さ 1.75mm まで）
OUTER_LIP_DEPTH = 1.0    # IC の側の溝は、ここから始まる
JIG_DEPTH = 7.3          # 治具の下の端。エンコーダの基板（7.29mm）とそろえる（机の上で、両方の高さがそろう）
BAR_DEPTH = 3.5          # 左右をつなぐ棒は、基板からこれだけ離す

BODY_X0 = -2.6           # 治具の外の面
BODY_X1 = 3.2            # 足と前後のブロックの内の面
LINK_X1 = -1.15          # IC の側の壁の内の面（IC の外の面 -0.9 から 0.25mm）
LIP_X1 = 1.6             # パッドの側の、溝の壁の内の面
FRONT_Y = -3.0           # 前の端（メイン基板の切り欠きの前の端 -3.9 より後ろ）
REAR_Y = 19.55           # 後ろの端（電源スイッチ・押しボタンの手前まで）

# メイン基板のモーターマウントのねじ穴（左の前と後ろ。KiCad の H1・H3）
PIN_POINTS = [(2.1, 0.8), (1.5, 18.75)]

# メイン基板の裏のパッド（左。KiCad の J5。右はこの折り返し）
PAD_X = 1.1
PAD_YS = [2.5, 3.5, 4.5, 5.5, 6.5, 7.5]
PAD_L = 1.0
PAD_W = 0.6

# 裏の部品のうち、足に近いもの（KiCad の部品の外わく。角の点の並び）と、仮の高さ
BACK_PARTS = {
    "押しボタン SW1": [(4.16, 24.45), (1.74, 26.38), (-1.86, 21.85), (0.56, 19.92)],
    "電源スイッチ SW2": [(28.53, 20.01), (28.03, 20.64), (29.59, 21.88), (25.3, 27.28), (23.74, 26.03), (23.36, 26.5),
                         (22.59, 25.89), (23.43, 24.83), (22.65, 24.21), (26.0, 19.99), (26.79, 20.61), (27.75, 19.4)],
    "左モーターのパッド J3": [(11.09, 17.56), (11.09, 19.64), (7.31, 19.64), (7.31, 17.56)],
    "右モーターのパッド J4": [(19.5, 17.56), (19.5, 19.64), (15.7, 19.64), (15.7, 17.56)],
}
BACK_PART_H = 4.0

# エンコーダの基板のコンデンサ C1 の、はんだまで入れた大きさ（左。KiCad のパッドの外わくに、深さだけ 0.1mm 足した）
CAPACITOR_Y = (6.24, 7.76)
CAPACITOR_DEPTH = (1.06, 1.88)
CAPACITOR_T = 0.55       # 基板の面からの高さ

# はんだこての先（細い円すい形の仮の形）
IRON_TIP_D = 0.8         # 先の直径
IRON_TAPER_DEG = 8.0     # 太くなっていく角度（片側）
IRON_L = 30.0            # 確かめる長さ（反対側の壁の上を越える所まで）
IRON_ANGLES_DEG = [30, 35, 40, 45]   # メイン基板の面からの角度。機体の内側から外へ向けて当てる
IRON_YAW_DEG = [25, 10, 0, 0, -10, -25]   # 6 個のパッドごとに、こてを真ん中（y 5）の側へ振る角度。端のパッドほど振る


def box(x0, x1, y0, y1, depth0, depth1):
    """深さ depth0 から depth1 までの直方体。"""
    height = depth1 - depth0
    return (cq.Workplane("XY").box(x1 - x0, y1 - y0, height, centered=False)
            .translate((x0, y0, BOARD_BOTTOM_Z - depth1)))


def mirror_right(shape):
    """左の形を、機体の中心線で折り返して右の形にする。"""
    return shape.mirror("YZ", (CENTER_X, 0, 0))


def turn_right(shape):
    """左のエンコーダの基板を、上から見て 180° 回して右に置く（左右で同じ基板を使うので、折り返しではない）。"""
    return shape.rotate((CENTER_X, AXLE_Y, 0), (CENTER_X, AXLE_Y, 1), 180)


def left_side():
    """治具の左半分（棒はのぞく）。"""
    # 前：足、溝の前の柱
    body = box(BODY_X0, BODY_X1, FRONT_Y, 1.3, OPEN_DEPTH, JIG_DEPTH)
    body = body.union(box(0.6, BODY_X1, FRONT_Y, 1.6, 0, OPEN_DEPTH + 0.5))
    body = body.union(box(BODY_X0, LIP_X1, 1.0, ENC_Y0 + GROOVE_DEPTH, OPEN_DEPTH, JIG_DEPTH))
    # 後ろ：溝の後ろの柱、足
    body = body.union(box(BODY_X0, LIP_X1, ENC_Y1 - GROOVE_DEPTH, 9.0, OPEN_DEPTH, JIG_DEPTH))
    body = body.union(box(BODY_X0, BODY_X1, 8.7, 14.5, OPEN_DEPTH, JIG_DEPTH))
    body = body.union(box(0.2, BODY_X1, 13.5, REAR_Y, 0, JIG_DEPTH))
    # IC の側：前後の柱をつなぐ壁と、溝の外の側
    body = body.union(box(BODY_X0, LINK_X1, FRONT_Y, 14.5, OUTER_LIP_DEPTH, JIG_DEPTH))
    body = body.union(box(BODY_X0, ENC_X0, 1.0, ENC_Y0 + GROOVE_DEPTH, OUTER_LIP_DEPTH, JIG_DEPTH))
    body = body.union(box(BODY_X0, ENC_X0, ENC_Y1 - GROOVE_DEPTH, 9.0, OUTER_LIP_DEPTH, JIG_DEPTH))
    # エンコーダの基板が通る溝をあける
    body = body.cut(box(ENC_X0 - GROOVE_GAP_T, ENC_X1 + GROOVE_GAP_T, ENC_Y0 - GROOVE_GAP_W, ENC_Y1 + GROOVE_GAP_W,
                        -1, JIG_DEPTH + 1))
    # 足の先のピン
    for x, y in PIN_POINTS:
        pin = (cq.Workplane("XY").circle(PIN_D / 2).extrude(PIN_L + 0.5).faces(">Z").chamfer(0.2)
               .translate((x, y, BOARD_BOTTOM_Z - 0.5)))
        body = body.union(pin)
    return body


def make_jig():
    """治具の全体。左右と、2 本の棒。"""
    left = left_side()
    right_x = 2 * CENTER_X
    jig = left.union(mirror_right(left))
    jig = jig.union(box(BODY_X1 - 1, right_x - BODY_X1 + 1, FRONT_Y, -0.8, BAR_DEPTH, JIG_DEPTH))
    jig = jig.union(box(BODY_X1 - 1, right_x - BODY_X1 + 1, 11.0, 14.5, BAR_DEPTH, JIG_DEPTH))
    return jig


def pad_boxes():
    """メイン基板のパッド（左）に、はんだが 0.5mm の高さまで盛られた形。"""
    pads = None
    for y in PAD_YS:
        pad = box(ENC_X1, PAD_X + PAD_L / 2, y - PAD_W / 2, y + PAD_W / 2, 0, 0.5)
        if pads is None:
            pads = pad
        else:
            pads = pads.union(pad)
    return pads


def iron_tip(index, angle_deg):
    """はんだこての先（左の、前から index 番目のパッド用。0 から数える）。先を、メイン基板とエンコーダの基板の角の手前に当てる。

    先の円の下の端が基板に、奥の端がエンコーダの基板にさわらないように、0.05mm ずつ離して置く。
    """
    angle = math.radians(angle_deg)
    yaw = math.radians(IRON_YAW_DEG[index])
    # 先から手元へ向かう向き：内側・下（裏返すと上）・真ん中寄り
    direction = cq.Vector(math.cos(angle) * math.cos(yaw), math.cos(angle) * math.sin(yaw), -math.sin(angle))
    radius = IRON_TIP_D / 2
    start = cq.Vector(ENC_X1 + radius + 0.05, PAD_YS[index],
                      BOARD_BOTTOM_Z - radius * math.cos(angle) - 0.05)
    end_radius = radius + IRON_L * math.tan(math.radians(IRON_TAPER_DEG))
    return cq.Workplane(obj=cq.Solid.makeCone(radius, end_radius, IRON_L, start, direction))


def overlap(a, b):
    """2 つの形の重なった体積 [mm³]。"""
    total = 0.0
    for solid in a.intersect(b).solids().vals():
        total = total + solid.Volume()
    return total


def distance(a, b):
    """2 つの形のいちばん近い距離 [mm]。"""
    return a.val().distance(b.val())


def back_part(points):
    """裏の部品の仮の形（外わくを、裏の面から BACK_PART_H だけ伸ばしたもの）。"""
    return cq.Workplane("XY").polyline(points).close().extrude(-BACK_PART_H).translate((0, 0, BOARD_BOTTOM_Z))


def worst_overlap_on_path(jig, left, right, step_mm):
    """エンコーダの部品を上下に step_mm ずつ 8mm ずらして、治具との重なりのいちばん大きい値を返す。

    プラス：メイン基板の側から入れる道（はんだ付けのあと、治具を外す道も同じ）。マイナス：反対の側から入れる道。
    """
    worst = 0.0
    for i in range(1, 17):
        moved_left = left.translate((0, 0, step_mm * i))
        moved_right = right.translate((0, 0, step_mm * i))
        worst = max(worst, overlap(jig, moved_left), overlap(jig, moved_right))
    return worst


def print_iron_gaps(jig, parts, side):
    """こての先と、治具・コンデンサのすき間を出す。side は「左」か「右」。"""
    capacitor = parts["エンコーダのコンデンサ"]
    if side == "右":
        capacitor = turn_right(capacitor)
    print(f"はんだこての先と、治具のすき間 [mm]（{side}。前のパッドから順に）")
    for angle_deg in IRON_ANGLES_DEG:
        line = f"  基板から {angle_deg}°："
        capacitor_gap = 99.0
        for i in range(len(PAD_YS)):
            iron = iron_tip(i, angle_deg)
            if side == "右":
                iron = mirror_right(iron)
            line = line + f" {distance(jig, iron):.2f}"
            capacitor_gap = min(capacitor_gap, distance(iron, capacitor))
        print(line + f"　コンデンサまで {capacitor_gap:.2f}")


def check(jig, main_board):
    """ぶつかりと、すき間を確かめて、ターミナルに出す。"""
    parts = drive.drive_parts()
    # drive.py のコンデンサは部品だけの大きさなので、はんだまで入れた大きさに置きかえる
    parts["エンコーダのコンデンサ"] = box(ENC_X1, ENC_X1 + CAPACITOR_T, CAPACITOR_Y[0], CAPACITOR_Y[1],
                                          CAPACITOR_DEPTH[0], CAPACITOR_DEPTH[1])
    names = ["エンコーダの基板", "エンコーダの IC", "エンコーダのコンデンサ"]
    print(f"治具の体積 {jig.val().Volume():.0f}mm³、かたまりの数 {len(jig.solids().vals())}")
    print(f"治具とメイン基板：重なり {overlap(jig, main_board):.4f}mm³")
    for name in names:
        left = parts[name]
        right = turn_right(left)
        print(f"治具と{name}：重なり 左 {overlap(jig, left):.4f}・右 {overlap(jig, right):.4f}mm³、"
              f"すき間 左 {distance(jig, left):.2f}・右 {distance(jig, right):.2f}mm")
        print(f"  メイン基板の側から入れる・外す道での重なり {worst_overlap_on_path(jig, left, right, 0.5):.4f}mm³"
              f"（反対の側から入れると {worst_overlap_on_path(jig, left, right, -0.5):.4f}mm³）")
    for name, points in BACK_PARTS.items():
        part = back_part(points)
        print(f"治具と裏の{name}：重なり {overlap(jig, part):.4f}mm³、すき間 {distance(jig, part):.2f}mm")
    print(f"治具と、はんだ（パッド）：すき間 {distance(jig, pad_boxes()):.2f}mm")
    print_iron_gaps(jig, parts, "左")
    print_iron_gaps(jig, parts, "右")
    # いちばんずれたときの傾き：溝の長さのあいだで、上下のすき間をいっぱいに使ったとき
    groove_length = JIG_DEPTH - OPEN_DEPTH
    tilt_deg = math.degrees(math.atan(2 * GROOVE_GAP_T / groove_length))
    print(f"溝のすき間だけで傾くとき：{tilt_deg:.1f}° まで。位置のずれは x・y とも約 {GROOVE_GAP_T + (1.7 - PIN_D) / 2:.2f}mm まで")


def fill_faces(axis, section, color, u_index, v_index, flip):
    """断面の面を塗る。u_index・v_index は、横・縦に使う座標（0:x、1:y、2:z）。"""
    for face in section.faces().vals():
        points = []
        for vertex in face.outerWire().Vertices():
            points.append(vertex.toTuple())
        axis.fill([p[u_index] for p in points], [flip * p[v_index] for p in points], color=color, ec="#333333", lw=0.6)


def draw_section_y(axis, shape, y, color):
    """y の面で切った断面を、裏返した向き（メイン基板が下）で描く。"""
    thin = cq.Workplane("XY").box(80, 0.02, 60).translate((CENTER_X, y, BOARD_BOTTOM_Z))
    cut = shape.intersect(thin)
    for solid in cut.solids().vals():
        fill_faces(axis, cq.Workplane(obj=solid).faces("<Y"), color, 0, 2, -1)


def draw_from_above(axis, shape, color, alpha):
    """真上から見た形を塗る。形の表面を小さな三角形に分けて、1 つずつ塗る（窓や穴は、あいたまま見える）。"""
    vertices, triangles = shape.val().tessellate(0.05)
    for a, b, c in triangles:
        p, q, r = vertices[a], vertices[b], vertices[c]
        axis.fill([p.x, q.x, r.x], [p.y, q.y, r.y], color=color, alpha=alpha, lw=0)


def draw_preview(jig, main_board):
    """真上から見た図（使うときの、裏返した向き）と、断面 2 枚。"""
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    figure, axes = plt.subplots(1, 3, figsize=(17, 8.5), gridspec_kw={"width_ratios": [1.25, 1, 1]})
    left_encoder = drive.drive_parts()

    # 1. 裏から見た図（裏返すと左右が入れ替わるので、x を逆にする）
    axis = axes[0]
    for shape, color, alpha in [(main_board, "#8ab59b", 1.0), (jig, "#f0b35a", 1.0)]:
        draw_from_above(axis, shape, color, alpha)
    for x0, x1 in [(ENC_X0, ENC_X1), (2 * CENTER_X - ENC_X1, 2 * CENTER_X - ENC_X0)]:
        axis.fill([x0, x1, x1, x0], [ENC_Y0, ENC_Y0, ENC_Y1, ENC_Y1], color="#1b4fa0")
    for y in PAD_YS:
        for x in [PAD_X, 2 * CENTER_X - PAD_X]:
            axis.fill([x - 0.5, x + 0.5, x + 0.5, x - 0.5], [y - 0.3, y - 0.3, y + 0.3, y + 0.3], color="#c0392b")
    for name, points in BACK_PARTS.items():
        axis.fill([p[0] for p in points], [p[1] for p in points], fill=False, ec="#555555", ls="--")
    for x, y in PIN_POINTS:
        axis.plot([x, 2 * CENTER_X - x], [y, y], "k+", ms=10)
    for x in [8.0, 2 * CENTER_X - 8.0]:
        end_x = 2.0
        if x > CENTER_X:
            end_x = 2 * CENTER_X - 2.0
        axis.annotate("", (end_x, 5), (x, 5), arrowprops={"arrowstyle": "->", "color": "#c0392b", "lw": 2})
    axis.text(CENTER_X, 5, "こては\n内側から", ha="center", va="center", color="#c0392b", fontsize=12)
    axis.text(CENTER_X, -20.5, "前", ha="center", fontsize=13)
    axis.text(CENTER_X, 24.5, "後ろ", ha="center", fontsize=13)
    axis.set_xlim(35, -8)
    axis.set_ylim(28, -24)
    axis.set_aspect("equal")
    axis.set_title("裏返して、真上から見た図\n橙＝治具　青＝エンコーダの基板　赤＝はんだ付けするパッド\n＋＝ピン　点線＝裏のスイッチ")

    # 2・3. 断面
    sections = [(ENC_Y0 + 0.2, "溝の所（y 2.2）：基板の縁を両側からはさむ"),
                (4.5, "まん中（y 4.5）：内側はあいていて、こてが入る")]
    for axis, (y, title) in zip(axes[1:], sections):
        draw_section_y(axis, main_board, y, "#2e7d4f")
        draw_section_y(axis, left_encoder["エンコーダの基板"], y, "#1b4fa0")
        draw_section_y(axis, left_encoder["エンコーダの IC"], y, "#f4b6c2")
        draw_section_y(axis, jig, y, "#f0b35a")
        if y == 4.5:
            draw_section_y(axis, iron_tip(2, 40), y, "#b0b0b0")
            axis.text(4.6, -7.0, "こて（40°）", fontsize=12)
        axis.set_xlim(-4, 9)
        axis.set_ylim(-BOARD_BOTTOM_Z - 2, -BOARD_BOTTOM_Z + 9.5)
        axis.set_aspect("equal")
        axis.set_title(title)
        axis.axis("off")
    axes[1].text(4.2, -BOARD_BOTTOM_Z - 1.6, "緑＝メイン基板（裏が上）", fontsize=11)
    figure.tight_layout()
    figure.savefig(OUT / "preview.png", dpi=110)


def main():
    main_board = cq.importers.importStep(str(MAIN_BOARD_STEP))
    jig = make_jig()
    check(jig, main_board)
    cq.exporters.export(jig, str(OUT / "encoder_solder_jig.step"))
    # 印刷用：下の端（平らな面）を z = 0 に置く
    printing = jig.translate((-CENTER_X, 0, -(BOARD_BOTTOM_Z - JIG_DEPTH)))
    cq.exporters.export(printing, str(OUT / "encoder_solder_jig.stl"))
    draw_preview(jig, main_board)


if __name__ == "__main__":
    main()
