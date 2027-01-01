"""Mk4 の足回り（車軸なし。さくらねずみ玄3 と同じ作り）の、ホイールとモーターマウントを生成する。

使い方:  python3 drive.py   （cadquery と matplotlib が必要）
         先に ../mk4_frame/lower_frame.py と ../mk4_fan/fan.py を動かしておく（ぶつかりの確かめに使う）
出力:    同じディレクトリに
         wheel.step / wheel.stl                     … ホイール（DMM.make の高精細アクリル）。左右で同じ部品
         motor_mount_left / motor_mount_right（.step と .stl） … モーターマウント（軸受を入れるカップつき）
         drive_parts.step                           … 確かめ用の部品（タイヤ・歯車・軸受・モーター・磁石・エンコーダ。左右）
         preview.png                                … ホイールの中心を通る断面
         ターミナルには、部品どうしのぶつかりと、重さを出す

【座標】下フレーム（../mk4_frame/lower_frame.py）と同じ。+x が機体の右、+y が後ろ、z は床からの高さ。
  左の足回りで作り、右は機体の中心線 x = 13.4 で折り返す。

【形】さくらねずみ玄3 と同じ作り（2026-12-11 に作者が決めた：「さくらねずみのようなものにするんだよ」）。
  - モーターマウントの壁から外（タイヤの側）へ「カップ」が出て、その中に軸受を 2 個入れる（外輪をマウントが持つ）。
    軸受は玄3 と同じ 内径 6・外径 8・厚さ 2（作者が決めた：「ベアリングもさくらねずみに」）
  - ホイールの真ん中から内へ「ハブ」（φ6 の棒）が伸び、軸受の内輪に入る。ハブとホイールは 1 つの部品
  - ハブの先の穴に、φ4 の磁石を入れる（玄3 と同じ φ4。作者が決めた：「磁石はΦ４つかう」）。
    エンコーダの IC は、マウントの壁の中のすき間（上から差しこむ）にあり、すぐ後ろから磁石に向く
  - カップはホイールの中に入りこむ。大きい歯車はホイールの出っ張り（カップのまわり）にはめるので、穴を φ10.4 にする
    （作者が選んだ：「ホイールの出っ張りにはめる」）。余っている Mk3 の 41T の穴を φ8 から φ10.4 に広げて使う
    （2026-12-28 に作者が決めた：「41の方が金かからない」。歯の根元まで残る真鍮は 0.57mm。それまでは 43T だった）
  - 歯車は m0.3 11:41（どちらも Mk3 と同じ物。玄3 のような歯車と一体のホイールにはしない）。タイヤは φ15.5
  - 軸受は、外輪をカップに、内輪をハブに接着する（玄3 と同じ。分解はできなくなる）
"""
import math
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

OUT = Path(__file__).resolve().parent
FRAME_STEP = OUT.parent / "mk4_frame" / "lower_frame.step"
FAN_STAND_STEP = OUT.parent / "mk4_fan" / "fan_stand.step"

# ---- 調整用パラメータ（左の足回り）----------------------------------------------
CENTER_X = 13.4          # 機体の中心線
AXLE_Y = 5.0             # ホイールの中心の y
FRAME_TOP_Z = 2.0        # 下フレームの上の面（車高 1.5 ＋ 厚さ 0.5。2026-12-27 に板が 0.1mm 薄くなり、マウントの足を 0.1mm 下へ伸ばした。../mk4_frame/lower_frame.py）
BOARD_BOTTOM_Z = 11.44   # メイン基板の下の面（マウントの上の面）。車高を 2.36 → 1.5 にしたので、12.3 から 0.86 下げた

# タイヤ（2026-12-11 に作者が決めた φ15.5）。RT のマイクロマウス用タイヤ 30 度（Mk3 と同じ。2026-12-11 に作者が決めた）
# 買ったときの大きさ（アールティのお店の値）：外径 12.2・内径 8.6・幅 3.8・厚さ 1.8
TIRE_FREE_ID = 8.6
TIRE_FREE_T = 1.8
TIRE_FREE_W = 3.8
TIRE_D = 15.5            # はめたあとの外径（目標）
TIRE_INNER_D = 12.4      # ホイールのタイヤを付ける所の直径。RT のタイヤ（内径 8.6）を、ここまで伸ばしてはめる。
                         # 伸ばすと厚さと幅が細くなり、外径は約 15.5 になる（stretched_tire() で計算した。
                         # 同じ計算で Mk3 の 11.5 は 14.7 になり、Mk3 で走って合わせた 14.65 とほぼ同じ）
TIRE_OUTER_X = -6.3      # タイヤの外の面（Mk3 と同じ。下フレームの幅 41mm はこれから決めた）
TIRE_W = 3.5             # タイヤを付ける所（ホイールの輪）の幅。Mk3 と同じ。伸ばしたタイヤの幅は約 3.3
AXLE_Z = TIRE_D / 2      # ホイールの中心の高さ（タイヤの半径）

# 歯車（m0.3。ピニオンは Mk3 と同じ 11T、大きい歯車も Mk3 と同じ 41T。余っている物を使う。2026-12-28 に作者：「41は余ってる」「41の方が金かからない」）
MODULE = 0.3
GEAR_TEETH = 41          # 2026-12-11〜12-27 は 43 枚だった。41 枚だと、穴 φ10.4 から歯の根元までの真鍮は 0.57mm（43 枚なら 0.88mm）
PINION_TEETH = 11
GEAR_W = 2.0             # 41T の厚さ（Mk3 の STEP）
GEAR_INNER_X = -0.8      # 41T の内側の面（Mk3 と同じ）
GEAR_BORE = 10.4         # 41T の穴（余っている Mk3 の 41T は φ8 なので、旋盤で広げる）。カップ φ9 ＋ すき間 0.2 ＋ ホイールの出っ張りの壁 0.5 が入る大きさ
PINION_W = 2.0
PINION_INNER_X = -0.4    # ピニオンの内側の面（Mk3 と同じ）
CENTER_DISTANCE = 7.86   # 歯車の軸のあいだ。かみ合いの 7.80 より 0.06mm 広くして、あそびをつける（Mk3 の STEP と同じ）

# 軸受（2 個並べる）。玄3 と同じ 内径 6・外径 8・厚さ 2（2026-12-11 に作者が決めた）
BEARING_ID = 6.0
BEARING_OD = 8.0
BEARING_W = 2.0
BEARING_COUNT = 2

# 走るモーター（NFP-D0812。Mk3 の STEP の値）
MOTOR_D = 8.1            # 本体の直径
MOTOR_FACE_X = 0.4       # 本体の前の面（Mk3 と同じ）
MOTOR_L = 12.5           # 本体の長さ
MOTOR_BOSS_D = 2.0       # 前の出っ張り（軸受）の直径
MOTOR_SHAFT_D = 1.0
MOTOR_Z = 6.40           # モーターの軸の高さ（モーターの下は下フレームの 0.25mm 上）。車高を下げたので 7.26 から 0.86 下げた

# モーターマウント
WALL_X0 = 0.0            # 壁の外の面
WALL_X1 = 3.0            # 壁の内の面
WALL_Y0 = -2.0           # 壁の前の端。前のねじのまわりの柱を太くするため、-0.5 から前へ伸ばした（2027-01-01。前は空いている）
WALL_Y1 = 20.0           # 壁の後ろの端。後ろのねじの下穴（y 18.75、φ1.1）の縁から 0.7mm（軽くするため 20.5 から縮めた）
CUP_WALL = 0.5           # カップの壁の厚さ（DMM の「支えられた壁」0.5mm）
CUP_GAP = 0.2            # カップの外の面と、ホイールの出っ張りの内の面のすき間（DMM のすき間は 0.1mm 以上）
CUP_STEP_D = 7.0         # カップの奥の段の穴（外輪だけを止める。内輪にはさわらない。内輪の外径は 6.6 くらい、外輪の内径は 7.4 くらい）
CUP_STEP_T = 0.5         # 段の厚さ
SLOT_CLEARANCE = 0.2     # エンコーダの基板と、すき間の後ろの面のあいだ
ENCODER_SLOT_W = 6.3     # エンコーダの基板を差しこむすき間の幅（y の向き）
ENCODER_SLOT_DOWN = 3.7  # すき間の下の端（ホイールの中心から下へ）。基板の下の端 3.6mm ＋ 0.1mm
# すき間のうち、IC が入る外の側は、IC の大きさに合わせて狭く・浅くする。カップの付け根が太く残り、割れにくい（2026-12-27）
ENCODER_IC_SLOT_W = 5.6     # IC が入る所の幅。IC の幅 5.0mm ＋ 左右 0.3mm
ENCODER_IC_SLOT_DOWN = 3.4  # IC が入る所の下の端（ホイールの中心から下へ）。IC の足の先 3.2mm ＋ 0.2mm
ENCODER_IC_SLOT_GAP = 0.1   # 狭い所の終わりと、エンコーダの基板の IC の面のすき間
MOTOR_LIP_HOLE_D = 4.5   # モーターの前の出っ張りを通す穴（Mk3 と同じ）
# モーターの前の面が当たる壁は、x 0〜0.4 の 0.4mm しかなく、DMM の決まり（0.5mm 以上）より薄かった。
# モーターのまわりだけ、壁を外へ厚くして 0.5mm にする（2026-12-27）。ピニオンまでは 0.3mm 残る
MOTOR_PAD_T = 0.1        # 外へ厚くする量
MOTOR_PAD_HALF = 4.65    # 厚くする所の、モーターの軸からの広がり（穴の半径 4.05 ＋ 0.6）
MOTOR_BORE_D = 8.1       # モーターを差す穴（Mk3 と同じ。きつめ）
MOTOR_SLOT_W = 6.0       # モーターの穴の下を、この幅で下まで抜く（下フレームとのあいだが 0.25mm しかないため）
FINGER_X1 = 5.0          # モーターを上から押さえる爪の内側の端（Mk3 と同じ）
FINGER_T = 1.0           # 爪の厚さ（半径の向き）
FINGER_ANGLES = [(30, 70), (110, 150), (-35, -5), (185, 215)]   # 爪の範囲 [度]（モーターの中心から見て、0° が後ろ、90° が上）
                         # 上の 2 本と、横の下寄りの 2 本で 4 本（Mk3 と同じ本数）。下の 2 本は、真下寄りにすると
                         # 下フレームに当たるので、横寄り（水平から 5〜35° 下）にした。爪のいちばん低い所は床から 3.50mm（下フレームの上の面から 1.50mm）
TAP_D = 1.1              # M1.4 のねじを樹脂に直接ねじ込む下穴（ファンの台と同じ）
TAP_DEPTH = 3.0
SCREWS = [(2.1, 0.8), (1.5, 18.75)]      # ねじの位置 (x, y)。下フレームの裏からと、メイン基板の上から、同じ位置に入れる
                                         # 前は Mk3 の (1.5, 1.25) だと下フレームの切り欠きの縁から 0.65mm しかないので、内へ寄せた
SCREW_BOSS = (3.0, 3.8, -2.0, 1.8)       # 前のねじのまわりを厚くする出っ張り x0, x1, y0, y1（下から上まで。2026-12-27。前は下の 3.5mm だけで、上のねじの下穴と壁の面が 0.35mm しかなかった）
                                         # 内の面（x 3.8）に、ファンの台の左右の当てが当たる（../mk4_fan/fan.py。左右のマウントで台をはさむ）
# 横からぶつかったとき、上に載る電池と基板の重さで、ねじのまわりの柱が割れやすい。柱を前へ伸ばし、うしろに足を足した
# （2027-01-01。作者：「ハード面をもっと強化して」）。足は x0, x1, y0, y1。下から上まで。モーターの爪（y 18.0 まで）には触らない
REAR_FOOT = (3.0, 4.5, 18.5, 20.0)
REAR_FOOT_TOP_GAP = 0.2  # 足の上の端と、メイン基板の裏のすき間
# カップの付け根を太くする輪（2026-12-11 に作者が選んだ「カップのつながり」）。
# カップの上は、エンコーダのすき間で切れているので、付け根（壁の外の面のすぐ外）を大きな輪にして、横と下を太くする。
# 41T の内側の面（x -0.8）から 0.2mm あけた所から、壁までを埋める。半径はピニオンの歯先（ホイールの中心から 5.91mm）に当たらない大きさ
CUP_ROOT_R = 5.5
CUP_ROOT_X0 = -0.6
# 角の丸み（2026-12-27。作者：「割れにくい形に直して」）。とがった内側の角には力が集まり、そこから割れるので丸める
# （同じ日に、壁の内の面の「軽くするくぼみ」もやめて、壁を厚いままにした）
IC_SLOT_ROUND_R = 0.4    # エンコーダのすき間の角（IC が入る外の側）
SLOT_ROUND_R = 0.3       # エンコーダのすき間の角（基板が入る内の側）。0.4 だと基板の角が少し当たった
CUP_ROUND_R = 0.2        # カップと付け根の輪のあいだ。ホイールの出っ張りの角と 0.2mm のすき間が残る、いちばん大きい丸み
ROOT_ROUND_R = 0.3       # 付け根の輪と、壁のあいだ。ピニオンの歯先まで 0.41mm 残る
FINGER_ROUND_R = 0.4     # モーターの爪の外の面と、壁のあいだ
# エンコーダの基板とメイン基板を、直角にはんだ付けする所（Mk3 と同じやり方。2026-12-11 に作者が決めた）。
# メイン基板の縁は x = 0 で終わるので、パッドは 6 個とも、エンコーダの基板の内側の面（IC のない面）に並べる。
# メイン基板の裏のパッドは、エンコーダの基板の面から内へ 1.0mm。そこにはんだが盛れるように、マウントの壁の上の端をくぼませる
SOLDER_RELIEF_W = 0.9    # くぼみの幅（すき間の内側の面から、内へ）。メイン基板のパッドの端（x 1.6）の 0.4mm 先まで
SOLDER_RELIEF_H = 2.1    # くぼみの深さ（メイン基板の裏から下へ）。エンコーダの基板の、パッド（上から 1.0mm）と、その下のコンデンサ（1.8mm まで）が入る

# ホイール
DISC_T = 0.6             # 外の面の板の厚さのうち、タイヤの外の面より内の分
DISC_OUT_T = 0.6         # 板を、タイヤの外の面より外へ厚くする分（2026-12-27。横から押されたときに、板がいちばん弱かった）。
                         # 2027-01-01 に 0.4 から厚くした。外の面は x -6.9 で、下フレームのいちばん外（-7.1）より 0.2mm 内
RING_STEP_D = 6.5        # 板の内の面から出す段の直径。軸受の内輪だけに当てて接着し、首（板と軸受のあいだ）に力が集まらないようにする（2027-01-01）
WHEEL_ROUND_R = 0.2      # 板の内の角の丸み。カップの口と軸受は板から 0.2mm はなれているので当たらない
DISC_GAP = 0.2           # 外の面の板と、カップの口のすき間
HUB_HOLE_D = 4.0         # ハブを外の面から中空にする穴（軽くするため。玄3 もハブは中空）。ハブの壁は 1mm
MAGNET_FLOOR_T = 0.6     # 中空の穴と磁石の穴のあいだに残す床の厚さ
MAGNET_D = 4.0           # 磁石 φ4（玄3 と同じ。2026-12-11 に作者が決めた）。ハブの先の穴に接着する（ハブの壁は 1mm 残る）
MAGNET_L = 1.0           # 磁石の厚さ（仮。買う磁石が決まったら直す）
ENCODER_GAP = 0.5        # 磁石とエンコーダの IC のすき間（Mk3 と同じ）
ACRYLIC_DENSITY = 1.19   # DMM の高精細アクリル（ProJet2500）の密度 [g/cm³]（DMM の物性表）

# エンコーダ（確かめ用。AS5047P、TSSOP14）。足は上下に出る
# 2026-12-25 に直した：前は 1.0 × 4.0 × 5.0 と小さく書いていて、足の先（上下 6.4mm）と、いちばん厚いときの 1.2mm が入っていなかった
ENCODER_IC = (1.2, 5.0, 4.4)   # IC の本体の厚さ（x。いちばん厚いとき）・幅（y）・高さ（z）
ENCODER_LEADS_H = 6.4          # 足の先から足の先まで（z）
ENCODER_LEADS_W = 4.2          # 足が並ぶ幅（y）
ENCODER_LEADS_T = 0.65         # 足の高さ（基板の面から。x）
ENCODER_BOARD_T = 0.6
ENCODER_BOARD_W = 6.0          # 基板の幅（y）
ENCODER_BOARD_DOWN = 3.6       # 基板の下の端（ホイールの中心から下へ）。足のパッドの先が 3.4mm
ENCODER_IC_GAP = 0.1           # いちばん厚い IC と、カップの奥の段のすき間（差しこむときにこすらないように）


# ---- ここから下は、上の値から決まる -------------------------------------------
GEAR_TIP_R = MODULE * (GEAR_TEETH + 2) / 2
GEAR_ROOT_R = MODULE * (GEAR_TEETH - 2.5) / 2
GEAR_PITCH_R = MODULE * GEAR_TEETH / 2
PINION_PITCH_R = MODULE * PINION_TEETH / 2
GEAR_OUTER_X = GEAR_INNER_X - GEAR_W                         # 41T の外側の面 -2.8
TIRE_INNER_X = TIRE_OUTER_X + TIRE_W                         # タイヤの内側の面 -2.8
DISC_INNER_X = TIRE_OUTER_X + DISC_T                         # ホイールの外の板の内側の面 -5.7
CUP_MOUTH_X = DISC_INNER_X + DISC_GAP                        # カップの口（外の端）-5.5
CUP_OUT_R = BEARING_OD / 2 + CUP_WALL                        # カップの外の半径 4.5
BOSS_IN_R = CUP_OUT_R + CUP_GAP                              # ホイールの出っ張りの内の半径 4.7
BEARINGS_INNER_X = CUP_MOUTH_X + BEARING_W * BEARING_COUNT   # 軸受の奥の面 -1.5
# 磁石は軸受の中に入れる（玄3 と同じ。2026-12-11 に作者が決めた：「磁石はベアリングの中に」）。
# ハブの先を内側の軸受の奥の面にそろえ、磁石はその先の穴に入れる。IC は段のすぐ内側で磁石に向く
HUB_END_X = BEARINGS_INNER_X                                 # ハブの先（磁石の内側の面）-1.5
MAGNET_X1 = HUB_END_X
MAGNET_X0 = HUB_END_X - MAGNET_L
SLOT_X0 = BEARINGS_INNER_X + CUP_STEP_T                      # エンコーダを差しこむすき間の外側の面 -1.0
ENCODER_X0 = MAGNET_X1 + ENCODER_GAP + ENCODER_IC_GAP        # IC の磁石側の面 -0.9（いちばん厚いとき。ふつうは -0.8 くらい）
SLOT_X1 = ENCODER_X0 + ENCODER_IC[0] + ENCODER_BOARD_T + SLOT_CLEARANCE   # すき間の内側の面
# モーターの軸の位置：ホイールの中心から CENTER_DISTANCE はなれた所で、高さが MOTOR_Z
MOTOR_Y = AXLE_Y + math.sqrt(CENTER_DISTANCE ** 2 - (AXLE_Z - MOTOR_Z) ** 2)


def stretched_tire(seat_d):
    """RT のタイヤを、直径 seat_d の所にはめたときの、外径・厚さ・幅を出す。
    ゴムは体積が変わらないとして、まわりの向きに「伸び」倍に伸びると、厚さと幅はどちらも 1/√伸び 倍になるとした。
    伸びは厚さで変わる（厚さの真ん中の直径で決める）ので、10 回くり返して合わせる"""
    free_mean_d = TIRE_FREE_ID + TIRE_FREE_T     # 買ったときの、厚さの真ん中の直径
    thickness = TIRE_FREE_T
    stretch = 1.0
    for i in range(10):
        stretch = (seat_d + thickness) / free_mean_d
        thickness = TIRE_FREE_T / math.sqrt(stretch)
    width = TIRE_FREE_W / math.sqrt(stretch)
    outer_d = seat_d + 2 * thickness
    return outer_d, thickness, width


def cyl_x(radius, x0, x1, y=AXLE_Y, z=AXLE_Z):
    """x の向きの円柱（x0〜x1）。中心は (y, z)。"""
    return cq.Workplane("YZ", origin=(x0, y, z)).circle(radius).extrude(x1 - x0)


def tube_x(inner_r, outer_r, x0, x1, y=AXLE_Y, z=AXLE_Z):
    """x の向きの筒（x0〜x1）。"""
    return cyl_x(outer_r, x0, x1, y, z).cut(cyl_x(inner_r, x0 - 1, x1 + 1, y, z))


def box(x0, x1, y0, y1, z0, z1):
    """x0〜x1、y0〜y1、z0〜z1 の箱。"""
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(x1 - x0, y1 - y0, z1 - z0, centered=False)


def sector_x(inner_r, outer_r, deg0, deg1, x0, x1, y, z):
    """x の向きの、扇形の板（モーターの爪）。角度は 0° が +y（後ろ）、90° が +z（上）。
    円弧は細かい直線でつなぐ（4° ずつ）"""
    points = []
    steps = int((deg1 - deg0) / 4) + 1
    for i in range(steps + 1):
        angle = math.radians(deg0 + (deg1 - deg0) * i / steps)
        points.append((y + outer_r * math.cos(angle), z + outer_r * math.sin(angle)))
    for i in range(steps + 1):
        angle = math.radians(deg1 - (deg1 - deg0) * i / steps)
        points.append((y + inner_r * math.cos(angle), z + inner_r * math.sin(angle)))
    # "YZ" の作業面では、面の上の横が y、縦が z になる
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0)


def cup_outside():
    """カップの外の形（中はまだ詰まっている）。カップの筒・付け根の輪・2 か所の角の丸みを、1 つの断面で描いて、
    ホイールの中心の線のまわりに 1 回転させる。
    丸みを別の輪として足すと、エラーも出さずに消えることがあったので、はじめから 1 つの形にした（2026-12-27）"""
    inside_x = WALL_X0 + 0.5        # 壁の中へ 0.5mm 入れて、しっかり重ねる
    wall_x = WALL_X0
    arc = math.sqrt(0.5)            # 円の 4 分の 1 の、真ん中の点を出すための値（cos 45°）
    # 断面。横が x、縦がホイールの中心からの距離
    section = cq.Workplane("XY").moveTo(CUP_MOUTH_X, 0).lineTo(CUP_MOUTH_X, CUP_OUT_R)
    section = section.lineTo(CUP_ROOT_X0 - CUP_ROUND_R, CUP_OUT_R)
    # カップと、付け根の輪のあいだの丸み
    section = section.threePointArc((CUP_ROOT_X0 - CUP_ROUND_R + CUP_ROUND_R * arc, CUP_OUT_R + CUP_ROUND_R - CUP_ROUND_R * arc),
                                    (CUP_ROOT_X0, CUP_OUT_R + CUP_ROUND_R))
    section = section.lineTo(CUP_ROOT_X0, CUP_ROOT_R).lineTo(wall_x - ROOT_ROUND_R, CUP_ROOT_R)
    # 付け根の輪と、壁のあいだの丸み
    section = section.threePointArc((wall_x - ROOT_ROUND_R + ROOT_ROUND_R * arc, CUP_ROOT_R + ROOT_ROUND_R - ROOT_ROUND_R * arc),
                                    (wall_x, CUP_ROOT_R + ROOT_ROUND_R))
    section = section.lineTo(inside_x, CUP_ROOT_R + ROOT_ROUND_R).lineTo(inside_x, 0).close()
    cup = section.revolve(360, (0, 0, 0), (1, 0, 0)).translate((0, AXLE_Y, AXLE_Z))
    # 付け根の輪のはみ出しを切る：上（メイン基板の下の面）・下（下フレームの上の面）・前（壁の前の端）
    # カップの筒はメイン基板の下の面より 0.8mm 高い（基板はタイヤの切り欠きでよけている）ので、筒は切らない
    cut_x = CUP_ROOT_X0 - CUP_ROUND_R - 0.1     # 付け根の丸みの、すぐ外
    cup = cup.cut(box(cut_x, inside_x + 1, -10, 30, BOARD_BOTTOM_Z, BOARD_BOTTOM_Z + 10))
    cup = cup.cut(box(cut_x, inside_x + 1, -10, 30, FRAME_TOP_Z - 10, FRAME_TOP_Z))
    return cup.cut(box(cut_x, inside_x + 1, -10, WALL_Y0, -10, 30))


def wheel():
    """ホイール：外の面の板 ＋ タイヤと 41T を付ける輪 ＋ 真ん中のハブ（先に磁石の穴）。
    半分の断面を 1 枚描いて、ホイールの中心の線のまわりに 1 回転させる。断面は、横が x、縦が中心からの距離"""
    outer_x = TIRE_OUTER_X - DISC_OUT_T           # 外の板の外の面
    seat_r = TIRE_INNER_D / 2
    hub_r = BEARING_ID / 2
    hole_end_x = MAGNET_X0 - MAGNET_FLOOR_T       # ハブの中空の穴の底
    k = WHEEL_ROUND_R
    near = k * (1 - math.sqrt(0.5))               # 丸みの真ん中の点が、角からどれだけ離れるか
    section = cq.Workplane("XY").moveTo(hole_end_x, 0)
    section = section.lineTo(hole_end_x, HUB_HOLE_D / 2).lineTo(outer_x, HUB_HOLE_D / 2)       # ハブの中空の穴
    section = section.lineTo(outer_x, seat_r).lineTo(TIRE_INNER_X, seat_r)                     # 外の面と、タイヤを付ける所
    section = section.lineTo(TIRE_INNER_X, GEAR_BORE / 2).lineTo(GEAR_INNER_X, GEAR_BORE / 2)  # 41T をはめる所
    section = section.lineTo(GEAR_INNER_X, BOSS_IN_R).lineTo(DISC_INNER_X + k, BOSS_IN_R)      # 41T をはめる所の内側
    section = section.threePointArc((DISC_INNER_X + near, BOSS_IN_R - near), (DISC_INNER_X, BOSS_IN_R - k))
    section = section.lineTo(DISC_INNER_X, RING_STEP_D / 2)                                    # 板の内の面
    section = section.lineTo(CUP_MOUTH_X, RING_STEP_D / 2).lineTo(CUP_MOUTH_X, hub_r)          # 軸受の内輪に当たる段
    section = section.lineTo(HUB_END_X, hub_r).lineTo(HUB_END_X, MAGNET_D / 2)                 # ハブの外の面と先
    section = section.lineTo(MAGNET_X0, MAGNET_D / 2).lineTo(MAGNET_X0, 0).close()             # 磁石を入れる穴
    return section.revolve(360, (0, 0, 0), (1, 0, 0)).translate((0, AXLE_Y, AXLE_Z))


def finger_foot(deg0, deg1):
    """爪の根元を太くする足。壁に近いほど外へ太くなるように、薄い扇形を 4 段重ねて、丸みに近い形にする。"""
    foot = None
    step_x = FINGER_ROUND_R / 4
    for i in range(4):
        # 壁からの距離（その段の真ん中）で、丸みの円の、外への広がりを出す
        from_wall = step_x * (i + 0.5)
        rest = FINGER_ROUND_R - from_wall
        wide = FINGER_ROUND_R - math.sqrt(FINGER_ROUND_R ** 2 - rest ** 2)
        step = sector_x(MOTOR_BORE_D / 2 - 0.1, MOTOR_BORE_D / 2 + FINGER_T + wide, deg0, deg1,
                        WALL_X1 - 0.1, WALL_X1 + step_x * (i + 1), MOTOR_Y, MOTOR_Z)
        if foot is None:
            foot = step
        else:
            foot = foot.union(step)
    return foot


def slot_cutter(x0, x1, width, down, round_r):
    """エンコーダのすき間をくりぬく箱。縦の辺（"|Z"）と底の辺（"<Z" の面の辺）を先に丸めておくと、すき間の角が丸くなる。"""
    slot = box(x0, x1, AXLE_Y - width / 2, AXLE_Y + width / 2, AXLE_Z - down, BOARD_BOTTOM_Z + 1)
    slot = slot.edges("|Z").fillet(round_r)
    return slot.faces("<Z").edges().fillet(round_r - 0.01)   # 縦の丸みと同じ半径だと、形を作れないことがある


def motor_mount():
    """モーターマウント（左）：壁 ＋ 軸受を入れるカップ ＋ エンコーダを差しこむすき間 ＋ はんだを盛るくぼみ ＋ モーターを差す穴 ＋ 爪 ＋ ねじの下穴。"""
    body = box(WALL_X0, WALL_X1, WALL_Y0, WALL_Y1, FRAME_TOP_Z, BOARD_BOTTOM_Z)
    # モーターの前の面が当たる壁を、外へ少し厚くする。
    body = body.union(box(WALL_X0 - MOTOR_PAD_T, WALL_X0 + 0.1, MOTOR_Y - MOTOR_PAD_HALF, MOTOR_Y + MOTOR_PAD_HALF,
                          FRAME_TOP_Z, MOTOR_Z + MOTOR_PAD_HALF))
    body = body.union(box(SCREW_BOSS[0], SCREW_BOSS[1], SCREW_BOSS[2], SCREW_BOSS[3], FRAME_TOP_Z, BOARD_BOTTOM_Z))
    body = body.union(box(REAR_FOOT[0] - 0.1, REAR_FOOT[1], REAR_FOOT[2], REAR_FOOT[3], FRAME_TOP_Z, BOARD_BOTTOM_Z - REAR_FOOT_TOP_GAP))
    # カップ：壁から外へ出す。中に軸受を 2 個入れ、奥の段で外輪を止める
    body = body.union(cup_outside())
    body = body.cut(cyl_x(BEARING_OD / 2, CUP_MOUTH_X - 1, BEARINGS_INNER_X))
    body = body.cut(cyl_x(CUP_STEP_D / 2, BEARINGS_INNER_X - 0.1, SLOT_X0 + 0.1))     # 段の穴（ハブと磁石が通る）
    # エンコーダの基板を上から差しこむすき間（カップの奥。IC が磁石のすぐ後ろに来る）。
    # カップの上の部分は、このすき間で切れる。カップは、下と横の残りと、段の輪で壁につながる
    # 外の側は IC の幅、内の側は基板の幅。段をつけて 2 回くりぬく
    board_face_x = ENCODER_X0 + ENCODER_IC[0]     # 基板の IC の面
    step_x = board_face_x - ENCODER_IC_SLOT_GAP   # ここから内は、基板の幅
    body = body.cut(slot_cutter(SLOT_X0, step_x + 0.5, ENCODER_IC_SLOT_W, ENCODER_IC_SLOT_DOWN, IC_SLOT_ROUND_R))
    body = body.cut(slot_cutter(step_x, SLOT_X1, ENCODER_SLOT_W, ENCODER_SLOT_DOWN, SLOT_ROUND_R))
    # はんだを盛るくぼみ（すき間の内側の面から内へ、上の端を下げる）。y はエンコーダの基板の幅だけ
    body = body.cut(box(SLOT_X1 - 0.1, SLOT_X1 + SOLDER_RELIEF_W, AXLE_Y - ENCODER_BOARD_W / 2, AXLE_Y + ENCODER_BOARD_W / 2,
                        BOARD_BOTTOM_Z - SOLDER_RELIEF_H, BOARD_BOTTOM_Z + 1))
    # モーター：前の出っ張りの穴
    body = body.cut(cyl_x(MOTOR_LIP_HOLE_D / 2, WALL_X0 - 1, MOTOR_FACE_X + 0.01, MOTOR_Y, MOTOR_Z))
    # 上からモーターを押さえる爪（下の 2 本は、下フレームにぶつかるので付けない）。
    # 爪の内側の円弧は細かい直線なので、少し内へはみ出す。あとでモーターの穴を爪ごと抜いて、きれいな円にする
    for deg0, deg1 in FINGER_ANGLES:
        body = body.union(sector_x(MOTOR_BORE_D / 2 - 0.1, MOTOR_BORE_D / 2 + FINGER_T, deg0, deg1,
                                   WALL_X1 - 0.1, FINGER_X1, MOTOR_Y, MOTOR_Z))
        body = body.union(finger_foot(deg0, deg1))
    body = body.cut(cyl_x(MOTOR_BORE_D / 2, MOTOR_FACE_X, FINGER_X1 + 1, MOTOR_Y, MOTOR_Z))
    body = body.cut(box(MOTOR_FACE_X, WALL_X1 + 1, MOTOR_Y - MOTOR_SLOT_W / 2, MOTOR_Y + MOTOR_SLOT_W / 2,
                        FRAME_TOP_Z - 1, MOTOR_Z))
    # ねじの下穴（下から・上から）
    for x, y in SCREWS:
        body = body.cut(cq.Workplane("XY", origin=(x, y, FRAME_TOP_Z - 1)).circle(TAP_D / 2).extrude(TAP_DEPTH + 1))
        body = body.cut(cq.Workplane("XY", origin=(x, y, BOARD_BOTTOM_Z - TAP_DEPTH)).circle(TAP_D / 2).extrude(TAP_DEPTH + 1))
    return body


def drive_parts():
    """確かめ用の部品。名前と形の一覧を返す（歯車は歯を描かず、ピッチ円の円柱にする）。"""
    parts = {}
    _outer_d, _thickness, tire_width = stretched_tire(TIRE_INNER_D)
    parts["タイヤ"] = tube_x(TIRE_INNER_D / 2, TIRE_D / 2, TIRE_OUTER_X, TIRE_OUTER_X + tire_width)
    parts["41T"] = tube_x(GEAR_BORE / 2, GEAR_PITCH_R, GEAR_OUTER_X, GEAR_INNER_X)
    for i in range(BEARING_COUNT):
        x0 = CUP_MOUTH_X + BEARING_W * i
        parts[f"軸受 {i + 1}"] = tube_x(BEARING_ID / 2, BEARING_OD / 2, x0, x0 + BEARING_W)
    parts["磁石"] = cyl_x(MAGNET_D / 2, MAGNET_X0, MAGNET_X1)
    pinion = cyl_x(PINION_PITCH_R, PINION_INNER_X - PINION_W, PINION_INNER_X, MOTOR_Y, MOTOR_Z)
    parts["ピニオン"] = pinion.cut(cyl_x(MOTOR_SHAFT_D / 2, -10, 10, MOTOR_Y, MOTOR_Z))
    motor = cyl_x(MOTOR_D / 2, MOTOR_FACE_X, MOTOR_FACE_X + MOTOR_L, MOTOR_Y, MOTOR_Z)
    motor = motor.union(cyl_x(MOTOR_BOSS_D / 2, MOTOR_FACE_X - 0.5, MOTOR_FACE_X, MOTOR_Y, MOTOR_Z))
    parts["モーター"] = motor.union(cyl_x(MOTOR_SHAFT_D / 2, PINION_INNER_X - PINION_W - 0.3, MOTOR_FACE_X - 0.5, MOTOR_Y, MOTOR_Z))
    ic_t, ic_w, ic_h = ENCODER_IC
    parts["エンコーダの IC"] = box(ENCODER_X0, ENCODER_X0 + ic_t, AXLE_Y - ic_w / 2, AXLE_Y + ic_w / 2,
                                   AXLE_Z - ic_h / 2, AXLE_Z + ic_h / 2)
    board_x0 = ENCODER_X0 + ic_t
    leads = box(board_x0 - ENCODER_LEADS_T, board_x0, AXLE_Y - ENCODER_LEADS_W / 2, AXLE_Y + ENCODER_LEADS_W / 2,
                AXLE_Z - ENCODER_LEADS_H / 2, AXLE_Z + ENCODER_LEADS_H / 2)
    parts["エンコーダの IC"] = parts["エンコーダの IC"].union(leads)
    # 0.1µF のコンデンサ（1005。後ろ寄りのパッド 2 個の下、内側の面）
    parts["エンコーダのコンデンサ"] = box(board_x0 + ENCODER_BOARD_T, board_x0 + ENCODER_BOARD_T + 0.55,
                                          AXLE_Y + 1.5, AXLE_Y + 2.5, BOARD_BOTTOM_Z - 1.75, BOARD_BOTTOM_Z - 1.2)
    parts["エンコーダの基板"] = box(board_x0, board_x0 + ENCODER_BOARD_T,
                                    AXLE_Y - ENCODER_BOARD_W / 2, AXLE_Y + ENCODER_BOARD_W / 2,
                                    AXLE_Z - ENCODER_BOARD_DOWN, BOARD_BOTTOM_Z)
    return parts


def overlap_volume(a, b):
    """2 つの部品の重なった体積 [mm³]。0 ならぶつかっていない。"""
    common = a.intersect(b)
    if len(common.vals()) == 0:
        return 0.0
    return common.val().Volume()


def check(wheel_shape, mount, parts):
    """ホイール・マウントと、ほかの部品がぶつかっていないかを出す。"""
    print("ぶつかりの確かめ（重なった体積。0 ならよい）")
    for part_name, part in parts.items():
        print(f"  ホイール と {part_name}: {overlap_volume(wheel_shape, part):.3f}mm³")
    for part_name, part in parts.items():
        print(f"  マウント と {part_name}: {overlap_volume(mount, part):.3f}mm³")
    print(f"  ホイール と マウント: {overlap_volume(wheel_shape, mount):.3f}mm³")
    right_mount = mount.mirror("YZ", (CENTER_X, 0, 0))
    right_wheel = wheel_shape.mirror("YZ", (CENTER_X, 0, 0))
    for step_path, name in [(FRAME_STEP, "下フレーム"), (FAN_STAND_STEP, "ファンの台")]:
        if step_path.exists():
            other = cq.importers.importStep(str(step_path))
            volume = 0.0
            for shape in [mount, right_mount, wheel_shape, right_wheel]:
                volume = volume + overlap_volume(shape, other)
            print(f"  マウント・ホイール（左右） と {name}: {volume:.3f}mm³")
        else:
            print(f"  （{step_path} がないので、{name}とは確かめていない）")


def print_numbers():
    """高さ・すき間など、確かめたい数を出す。"""
    print(f"ホイールの中心の高さ {AXLE_Z:.2f}、モーターの軸 (y {MOTOR_Y:.2f}, z {MOTOR_Z:.2f})、"
          f"歯車の軸のあいだ {CENTER_DISTANCE}（かみ合いは {GEAR_PITCH_R + PINION_PITCH_R:.2f}）")
    print(f"41T：穴 φ{GEAR_BORE}、歯の根元 φ{2 * GEAR_ROOT_R:.2f}（あいだに残る真鍮 {GEAR_ROOT_R - GEAR_BORE / 2:.2f}mm）、"
          f"歯先と床 {AXLE_Z - GEAR_TIP_R:.2f}mm")
    print(f"カップ：外 φ{2 * CUP_OUT_R:.1f}、x {CUP_MOUTH_X:.2f}〜{WALL_X0:.2f}。"
          f"軸受 {BEARING_COUNT} 個 x {CUP_MOUTH_X:.2f}〜{BEARINGS_INNER_X:.2f}")
    # モーターの軸の 3mm 上で、できあがりの形から細い棒を抜き出して、壁の厚さを測る（足した壁が消えていないかの確かめ）
    probe = motor_mount().intersect(box(-3, 3, MOTOR_Y - 0.05, MOTOR_Y + 0.05, MOTOR_Z + 2.95, MOTOR_Z + 3.05)).val().BoundingBox()
    print(f"モーターの前の面が当たる壁：{probe.xmax - probe.xmin:.2f}mm（0.5mm 以上ならよい）、"
          f"ピニオンまで {-MOTOR_PAD_T - PINION_INNER_X:.2f}mm")
    print(f"モーターの下と下フレーム：{MOTOR_Z - MOTOR_D / 2 - FRAME_TOP_Z:.2f}mm、"
          f"カップの下と下フレーム：{AXLE_Z - CUP_OUT_R - FRAME_TOP_Z:.2f}mm")
    slot_to_motor = (MOTOR_Y - MOTOR_BORE_D / 2) - (AXLE_Y + ENCODER_SLOT_W / 2)
    print(f"エンコーダのすき間と、モーターの穴のあいだの壁：{slot_to_motor:.2f}mm")
    pinion_tip_r = MODULE * (PINION_TEETH + 2) / 2
    print(f"カップの付け根の輪：φ{2 * CUP_ROOT_R:.1f}、x {CUP_ROOT_X0}〜{WALL_X0}。"
          f"ピニオンの歯先まで {CENTER_DISTANCE - pinion_tip_r - CUP_ROOT_R:.2f}mm、41T の内の面まで {CUP_ROOT_X0 - GEAR_INNER_X:.2f}mm")
    lowest_finger_z = MOTOR_Z
    for deg0, deg1 in FINGER_ANGLES:
        for deg in [deg0, deg1]:
            z = MOTOR_Z + (MOTOR_BORE_D / 2 + FINGER_T) * math.sin(math.radians(deg))
            if z < lowest_finger_z:
                lowest_finger_z = z
    print(f"モーターの爪 {len(FINGER_ANGLES)} 本、x {WALL_X1}〜{FINGER_X1}。いちばん低い所は床から {lowest_finger_z:.2f}mm"
          f"（下フレームの上の面から {lowest_finger_z - FRAME_TOP_Z:.2f}mm）")
    print(f"壁の後ろの端と、後ろのねじの下穴：{WALL_Y1 - SCREWS[1][1] - TAP_D / 2:.2f}mm")
    outer_d, thickness, width = stretched_tire(TIRE_INNER_D)
    mk3_outer_d, _mk3_thickness, _mk3_width = stretched_tire(11.5)
    print(f"タイヤ：φ{TIRE_INNER_D} の所にはめると、外径 {outer_d:.2f}・厚さ {thickness:.2f}・幅 {width:.2f}mm"
          f"（内径 8.6 を {TIRE_INNER_D / TIRE_FREE_ID:.2f} 倍に伸ばす）。"
          f"同じ計算で Mk3 の φ11.5 は {mk3_outer_d:.2f}（Mk3 で合わせた値 14.65）")
    half = math.sqrt((TIRE_D / 2) ** 2 - (AXLE_Z - FRAME_TOP_Z) ** 2)
    print(f"タイヤ：下フレームの上の面の高さで、前後 ±{half:.2f}mm（下フレームの切り欠きは ±6.50mm）")
    print(f"磁石 x {MAGNET_X0:.2f}〜{MAGNET_X1:.2f}、エンコーダの IC は x {ENCODER_X0:.2f} から（すき間 {ENCODER_X0 - MAGNET_X1:.1f}mm）")
    # はんだを盛るくぼみの角と、前のねじの下穴の縁のあいだ（壁がどれだけ残るか）
    front_screw_x, front_screw_y = SCREWS[0]
    relief_corner_x = SLOT_X1 + SOLDER_RELIEF_W
    relief_corner_y = AXLE_Y - ENCODER_BOARD_W / 2
    corner_to_hole = math.hypot(relief_corner_x - front_screw_x, relief_corner_y - front_screw_y) - TAP_D / 2
    print(f"はんだのくぼみ：x {SLOT_X1:.2f}〜{relief_corner_x:.2f}、上から {SOLDER_RELIEF_H}mm。"
          f"前のねじの下穴とのあいだの壁 {corner_to_hole:.2f}mm、壁の内の面まで {WALL_X1 - relief_corner_x:.2f}mm")


def print_weight(name, part):
    volume_mm3 = part.val().Volume()
    print(f"  {name}：体積 {volume_mm3:.0f}mm³ → 約 {volume_mm3 / 1000.0 * ACRYLIC_DENSITY:.2f}g（{ACRYLIC_DENSITY}g/cm³ として）")


def draw_section(ax, wheel_shape, mount, parts):
    """ホイールの中心を通る y の面（y = AXLE_Y）で切った断面を描く。
    部品を薄い板と重ねて（intersect）、切り口の面の輪郭を、点の並びにして塗る"""
    colors = {"タイヤ": "#1b1c1e", "41T": "#c8a55a", "軸受 1": "#d9a0e8", "軸受 2": "#d9a0e8", "磁石": "#9b7fd4",
              "ピニオン": "#c8a55a", "モーター": "#e3e6ea", "エンコーダの IC": "#f4b6c2", "エンコーダの基板": "#2a8a5f",
              "エンコーダのコンデンサ": "#b08d57"}
    shapes = [("ホイール", wheel_shape, "#f5d488"), ("マウント", mount, "#b6e3c6")]
    for part_name, part in parts.items():
        shapes.append((part_name, part, colors[part_name]))
    slab = box(-20, 40, AXLE_Y - 0.005, AXLE_Y + 0.005, -5, 30)
    for _part_name, shape, color in shapes:
        cut = shape.intersect(slab)
        for face in cut.faces().vals():
            if abs(face.normalAt().y) < 0.9:   # 板の横の面は使わない（切り口の面だけ）
                continue
            points = []
            for point in face.outerWire().positions([i / 3000 for i in range(3001)]):
                points.append((point.x, point.z))
            ax.fill([p[0] for p in points], [p[1] for p in points], color=color, edgecolor="black", linewidth=0.4)
    ax.add_patch(Rectangle((-8, FRAME_TOP_Z - 0.5), 30, 0.5, facecolor="none", edgecolor="#555555", linestyle=":"))
    ax.axhline(0, color="#888888", linewidth=0.6)
    ax.set_xlim(-7.5, 6.0)
    ax.set_ylim(-0.5, 16.5)
    ax.set_aspect("equal")
    ax.set_xlabel("x [mm]（左が機体の外）")
    ax.set_ylabel("床からの高さ [mm]")


def draw_preview(wheel_shape, mount, parts):
    fig, ax = plt.subplots(figsize=(7, 8), dpi=150)
    draw_section(ax, wheel_shape, mount, parts)
    ax.set_title("Mk4 の足回り（左）：ホイールの中心を通る断面（さくらねずみ玄3 と同じ作り）", fontsize=9)
    labels = [(-6.0, 14.4, "タイヤ"), (-2.6, 13.2, "41T"), (-6.1, 12.9, "ホイール"), (-5.0, 10.3, "軸受 ×2"),
              (-2.45, 8.6, "磁石"), (0.9, 11.6, "マウント"), (1.0, 4.0, "エンコーダ")]
    for x, z, text in labels:
        ax.text(x, z, text, fontsize=7, bbox={"facecolor": "white", "edgecolor": "none", "pad": 1})
    note = ("黄：ホイール（DMM の高精細アクリル）　緑：モーターマウント　金：41T　紫：軸受・磁石\n"
            "桃：エンコーダの IC　深緑：エンコーダの基板　点線：下フレーム（ここは切り欠き）\n"
            f"モーターとピニオンは y = {MOTOR_Y:.1f} にあるので、この断面には出ない")
    fig.text(0.5, 0.01, note, ha="center", fontsize=6.5)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(OUT / "preview.png")


def export_stl(part, name):
    """STL は、本物と同じ向きに直して、いちばん下が 0 になるようにずらして出す。
    この CAD は y が後ろの向きなので、そのまま出すと鏡に映した形になり、マウントの左右が入れかわる
    （2026-12-27 に直した。STEP は、ほかの CAD と重ねるので、もとの座標のまま）"""
    part = part.mirror("XZ")
    bounds = part.val().BoundingBox()
    moved = part.translate((-bounds.xmin, -bounds.ymin, -bounds.zmin))
    cq.exporters.export(moved, str(OUT / f"{name}.stl"), tolerance=0.01, angularTolerance=0.1)


def export_parts(parts):
    """確かめ用の部品を、左右まとめて 1 つの STEP にする（Fusion 360 で重ねて見るため）。"""
    assembly = cq.Assembly()
    for part_name, part in parts.items():
        assembly.add(part, name=f"左 {part_name}")
        assembly.add(part.mirror("YZ", (CENTER_X, 0, 0)), name=f"右 {part_name}")
    assembly.save(str(OUT / "drive_parts.step"))


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    wheel_shape = wheel()
    mount = motor_mount()
    parts = drive_parts()
    cq.exporters.export(wheel_shape, str(OUT / "wheel.step"))
    cq.exporters.export(mount, str(OUT / "motor_mount_left.step"))
    cq.exporters.export(mount.mirror("YZ", (CENTER_X, 0, 0)), str(OUT / "motor_mount_right.step"))
    export_stl(wheel_shape, "wheel")
    export_stl(mount, "motor_mount_left")
    export_stl(mount.mirror("YZ", (CENTER_X, 0, 0)), "motor_mount_right")
    export_parts(parts)
    draw_preview(wheel_shape, mount, parts)
    print_numbers()
    check(wheel_shape, mount, parts)
    print("重さの見積もり（1 つぶん）")
    print_weight("ホイール", wheel_shape)
    print_weight("モーターマウント", mount)
    print(f"出力: {OUT}")
