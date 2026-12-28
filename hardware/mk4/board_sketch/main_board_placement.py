"""Mk4 のメイン基板の、部品の置き方のスケッチ（1 段階目。線はまだ引かない）。

使い方:  python3 main_board_placement.py   （cadquery・matplotlib・shapely が必要）
出力:    main_board_placement.png … 表と裏の図
         ターミナルには、置き方のまちがい（重なり・はみ出し・高さ）と、マイコンの向きごとの線の長さを出す

座標（mm）は機体の CAD（mechanical/mk4_board/main_board.py）と同じ。x は右、y は後ろが ＋（前が図の上）。
部品は「まわりのすき間を入れた四角」で表す。外形がまだ決まっていない部品は、名前のうしろに「仮」と書く。
"""
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from shapely.affinity import rotate, translate
from shapely.geometry import Point, box

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parents[2] / "mechanical" / "mk4_board"))
import main_board   # noqa: E402  （基板の外形・穴・電池・壁センサの位置を、同じ値で使う）

plt.rcParams["font.family"] = "IPAGothic"

# ---- 調整用パラメータ ------------------------------------------------------
BATTERY_LIFT_MM = 1.5        # 電池を基板から持ち上げる高さ（2026-12-24 に作者が決めた）
UNDER_BATTERY_MAX_MM = 1.1   # 電池の下に置ける部品の高さ（残りの 0.4mm は、すき間と絶縁のシート）
EDGE_GAP_MM = 0.5            # 基板の縁から部品まで
BATTERY_CAP_EDGE_GAP_MM = 0.1    # 電池のコンデンサは、LED から離すため少し前に置いた（銅は縁から 0.48mm）
LED_EDGE_GAP_MM = 0.18       # 表示 LED だけは、縁に沿わせるので近くてよい（部品のまわりのすき間を入れた大きさで）
SCREW_KEEP_R_MM = 1.6        # ねじの穴の中心から、部品を置かない半径（頭の半分 1.4 ＋ 0.2）
FAN_KEEP_R_MM = 4.5          # ファンの穴の中心から（レーザーのはんだ付けの治具が来る）
OPV_JIG_GAP_MM = 0.8         # レーザー（OPV322）のまわり（同じ治具とこてが来る）

# 部品の大きさ：(幅, 奥行き, 高さ)。幅と奥行きは、足とまわりのすき間を入れた大きさ
SIZE_0402 = (1.9, 1.0, 0.55)     # 抵抗・小さいコンデンサ（Mk3 と同じ）
SIZE_SOD323 = (3.0, 1.5, 1.1)    # ダイオード BAT54WS
SIZE_0603 = (2.9, 1.5, 0.9)      # 22uF（3.3V・モーターの電源）・シャント
SIZE_0805 = (3.4, 2.0, 1.45)     # 22uF など
SIZE_1206 = (4.5, 2.3, 1.8)      # 47uF
SIZE_MCU = (8.8, 8.8, 1.0)       # STM32H562RGV6（VFQFPN68）
SIZE_IMU = (3.5, 4.0, 0.9)       # LSM6DSR
SIZE_XTAL = (3.7, 2.4, 1.0)      # 発振子 CSTNE10M0G52（Mk3 と同じ。高さは仮）
SIZE_MP6551 = (3.1, 3.6, 1.0)    # モータードライバ
SIZE_SOT23_8 = (4.0, 3.4, 1.1)   # INA241A3・TLV9062
SIZE_OPAMP = (4.0, 3.0, 1.1)      # TLV9062。前の LED とファンの穴のあいだに入れるので、前後のすき間だけ小さく見る
SIZE_NCR321 = (2.6, 2.8, 0.65)   # LED の定電流
SIZE_FAN_BOARD = (14.8, 3.1, 7.5)   # ファンの電源の立てる基板（前のコンデンサの出っぱりと、裏のパッドまで）
SIZE_FAN_COIL = (5.4, 2.2, 5.2)     # その後ろの面のコイル。メイン基板の裏との間は 1.26mm
SIZE_TPS82130 = (3.6, 3.4, 1.5)  # 3.3V の電源 TPS82130（コイル入り）
SIZE_MOSFET = (3.8, 3.8, 1.0)    # 電源スイッチの MOSFET AONR21357
SIZE_SLIDE_SW_LEGS = (5.2, 1.2, 0.2)   # その足（本体から内側へ出るパッド）
SIZE_SLIDE_SW = (6.7, 2.6, 1.9)  # スライドスイッチ SSSS810701（Mk3 と同じ）。つまみは、さらに 1.5mm 横へ出る
SIZE_BUTTON = (5.2, 2.9, 2.0)    # 押しボタン SKRK（Mk3 と同じ。高さは仮）。横押しの品に替える案はやめた
SIZE_SWD = (3.9, 2.6, 6.0)       # 書き込みのコネクタ（Mk3 と同じ。1.27mm の 2 × 3 ピン。高さは仮）
SIZE_ZH = (4.5, 3.5, 6.0)        # 電池のコネクタ JST ZH B2B-ZR（Mk3 と同じ。電池 1 本に 1 個。高さは仮）
SIZE_WIRE2 = (4.0, 2.0, 1.0)     # 線を 2 本はんだ付けするパッド
SIZE_LED = (1.9, 1.0, 0.6)       # 表示 LED（0402。Mk3 と同じ）
SIZE_STAND = (3.0, 1.4, 1.5)     # 電池の台（仮）

LED_NAMES = ["L1", "L2", "L3", "L4", "L5", "L6", "L7", "L8", "L9"]   # 表示 LED（L8 は電源、L9 は BLE の状態）

# 部品の一覧：名前 → (大きさ, x, y, 向き [°]（90 で縦向き）, 面 F か B, なかま)
PARTS = {}


def put(name, size, x, y, rot, side, group):
    """部品を 1 つ置く。"""
    PARTS[name] = {"size": size, "x": x, "y": y, "rot": rot, "side": side, "group": group}


# ---- マイコンのまわり（電池の下・前より）
put("マイコン", SIZE_MCU, 13.4, 4.2, 0, "F", "マイコン")
put("発振子", SIZE_XTAL, 15.6, -1.8, 0, "F", "マイコン")
put("IMU", SIZE_IMU, 13.4, 13.4, 90, "F", "マイコン")
put("Cm1", SIZE_0402, 8.0, 1.2, 90, "F", "マイコン")
put("Cm2", SIZE_0402, 8.0, 7.4, 90, "F", "マイコン")
put("Cm3", SIZE_0402, 18.8, 0.8, 90, "F", "マイコン")
put("Cm4", SIZE_0402, 18.8, 2.8, 90, "F", "マイコン")
put("Cm5", SIZE_0402, 18.6, 9.4, 0, "F", "マイコン")
put("Cm6", SIZE_0402, 8.0, 5.4, 90, "F", "マイコン")
put("Cm7", SIZE_0402, 11.9, -1.2, 0, "F", "マイコン")
put("Cm8", SIZE_0402, 18.2, -1.2, 90, "F", "マイコン")
put("Cm9", SIZE_0603, 22.6, 9.6, 0, "F", "マイコン")
put("Cm10", SIZE_0402, 11.8, -2.4, 0, "F", "マイコン")
put("Cnrst", SIZE_0402, 18.45, -5.2, 180, "F", "マイコン")
put("Cimu2", SIZE_0402, 14.8, 11.0, 180, "F", "マイコン")
put("Rsw", SIZE_0402, 3.5, -3.0, 0, "F", "マイコン")
put("Cimu", SIZE_0402, 15.9, 14.9, 90, "F", "マイコン")
# 小さい抵抗。電池の下の左右のあいた所に並べる（RL は表示 LED の抵抗、Rp は VEN のプルダウン）
put("RL1", SIZE_0402, 4.8, 6.6, 0, "F", "操作と表示")
put("RL2", SIZE_0402, 4.8, 8.1, 0, "F", "操作と表示")
put("RL3", SIZE_0402, 7.6, -3.6, 0, "F", "操作と表示")
put("RL4", SIZE_0402, 7.4, -4.9, 0, "F", "操作と表示")
put("RL5", SIZE_0402, 17.4, -12.2, 0, "F", "操作と表示")
put("RL6", SIZE_0402, 21.6, 4.6, 0, "F", "操作と表示")
put("RL7", SIZE_0402, 21.6, 6.2, 0, "F", "操作と表示")
put("I2C 1", SIZE_0402, 24.6, 4.6, 0, "F", "マイコン")
put("I2C 2", SIZE_0402, 24.6, 6.2, 0, "F", "マイコン")
put("R101", SIZE_0402, 21.6, 7.7, 0, "F", "マイコン")
put("D100", SIZE_SOD323, 24.6, 7.8, 0, "F", "マイコン")
put("RpA", SIZE_0402, 5.0, -12.0, 0, "F", "壁センサ")
put("RpB", SIZE_0402, 21.8, -12.0, 0, "F", "壁センサ")
put("分圧1", SIZE_0402, 9.4, -1.0, 0, "F", "電源")
put("分圧2", SIZE_0402, 9.4, -2.3, 0, "F", "電源")

# ---- モーター（電池の下・後ろより）。左右で鏡の形
put("ドライバ左", SIZE_MP6551, 6.0, 13.0, 0, "F", "モーター")
put("電流左", SIZE_SOT23_8, 5.8, 17.4, 90, "F", "モーター")
put("シャント左", SIZE_0603, 2.4, 15.7, 90, "F", "モーター")
put("Cd左1", SIZE_0603, 9.3, 13.0, 0, "F", "モーター")
put("Cd左2", SIZE_0402, 9.0, 11.7, 0, "F", "モーター")
put("Ci左", SIZE_0402, 9.1, 16.9, 0, "F", "モーター")
put("RC左1", SIZE_0402, 9.1, 18.5, 0, "F", "モーター")
put("RC左2", SIZE_0402, 9.1, 19.9, 0, "F", "モーター")
put("モーター線左", SIZE_WIRE2, 9.2, 18.6, 0, "B", "モーター")
put("ドライバ右", SIZE_MP6551, 20.8, 13.0, 0, "F", "モーター")
put("電流右", SIZE_SOT23_8, 21.0, 17.4, 90, "F", "モーター")
put("シャント右", SIZE_0603, 24.4, 15.7, 90, "F", "モーター")
put("Cd右1", SIZE_0603, 17.5, 13.0, 0, "F", "モーター")
put("Cd右2", SIZE_0402, 17.8, 11.7, 0, "F", "モーター")
put("Ci右", SIZE_0402, 17.7, 15.6, 0, "F", "モーター")
put("RC右1", SIZE_0402, 17.7, 17.05, 0, "F", "モーター")
put("RC右2", SIZE_0402, 17.7, 18.5, 0, "F", "モーター")
put("モーター線右", SIZE_WIRE2, 17.6, 18.6, 0, "B", "モーター")

# ---- ファンの電源は、別の基板にして裏に立てる（中の並びは fan_power_board.py）。ここでは、裏で使う広さだけを置く
put("立てる基板", SIZE_FAN_BOARD, 13.4, 22.1, 0, "B", "ファンの電源")
put("コイル", SIZE_FAN_COIL, 12.2, 24.75, 0, "B", "ファンの電源")

# ---- 電源（後ろ）。電池のコネクタ → MOSFET → 立てる基板・モーター・3.3V の順に、左から右へ流す
put("3.3V 電源", SIZE_TPS82130, 10.72, 24.3, 90, "F", "電源")
put("電源 MOSFET", SIZE_MOSFET, 13.0, 18.0, 0, "F", "電源")
# 電源スイッチと押しボタンは、裏の斜めの縁に左右対称に置く（2026-12-24 に作者：
# 「電源スイッチと押しボタンは後ろのほうに持ってくる。斜めになってるところに、対象において、裏側に」、
# 左右は「電源とスイッチ逆にして」で、電源スイッチが右、押しボタンが左）
put("電源スイッチ", SIZE_SLIDE_SW, 26.36, 23.71, 51.5, "B", "電源")
put("足", SIZE_SLIDE_SW_LEGS, 24.87, 22.53, 51.5, "B", "電源")
# 作者：「バッテリのコネクタはZHコネクタ、」「前は貫通タイプ使ってた」
# 3 個を右後ろに並べる（作者：「電池のコネクタは並べて」「できれば2sでも3sでもいけるように」）
put("電池1", SIZE_ZH, 14.25, 25.1, -90, "F", "電源")
put("電池2", SIZE_ZH, 17.8, 25.1, -90, "F", "電源")
put("電池3", SIZE_ZH, 21.35, 25.1, -90, "F", "電源")
put("C3V 入", SIZE_0603, 8.5, 24.3, 90, "F", "電源")
# 出口のコンデンサ 2 個は、低いので電池の下に入れる
put("C3V 出", SIZE_0603, 15.0, 21.4, 0, "F", "電源")
put("C3V 出2", SIZE_0603, 17.98, 21.4, 0, "F", "電源")
# 3.3V の電圧を決める抵抗 2 本と、ゆっくり立ち上げるコンデンサ
put("R3V 上", SIZE_0402, 12.5, 21.7, 0, "F", "電源")
put("R3V 下", SIZE_0402, 10.6, 21.7, 0, "F", "電源")
put("Css", SIZE_0402, 8.7, 21.7, 0, "F", "電源")
put("Rg1", SIZE_0402, 15.6, 19.4, 90, "F", "電源")
put("Rg2", SIZE_0402, 15.6, 17.2, 90, "F", "電源")
put("電池の C 左", SIZE_1206, -1.95, 16.12, 90, "F", "電源")
put("電池の C 右", SIZE_1206, 28.75, 16.12, 90, "F", "電源")

# ---- 壁センサの回路（前）。左右で鏡の形
put("定電流 前左", SIZE_NCR321, 1.0, -9.0, 0, "F", "壁センサ")
put("定電流 前右", SIZE_NCR321, 25.8, -9.0, 0, "F", "壁センサ")
put("定電流 横左", SIZE_NCR321, 0.6, -14.2, 0, "F", "壁センサ")
put("定電流 横右", SIZE_NCR321, 26.2, -14.2, 0, "F", "壁センサ")
put("Rx前左", SIZE_0402, 3.4, -9.0, 90, "F", "壁センサ")
put("Rx前右", SIZE_0402, 23.4, -9.02, 90, "F", "壁センサ")
put("Rx横左", SIZE_0402, 3.0, -14.2, 90, "F", "壁センサ")
put("Rx横右", SIZE_0402, 23.8, -14.2, 90, "F", "壁センサ")
put("47uF 左", SIZE_1206, -2.4, -5.6, 0, "F", "壁センサ")
put("47uF 右", SIZE_1206, 29.2, -5.6, 0, "F", "壁センサ")
put("オペアンプ", SIZE_OPAMP, 13.4, -14.24, 0, "F", "壁センサ")
put("Ra左1", SIZE_0402, 10.4, -14.6, 90, "F", "壁センサ")
put("Ra左2", SIZE_0402, 8.8, -14.6, 90, "F", "壁センサ")
put("Ra左3", SIZE_0402, 7.2, -14.6, 90, "F", "壁センサ")
put("Ra右1", SIZE_0402, 16.4, -14.6, 90, "F", "壁センサ")
put("Ra右2", SIZE_0402, 18.0, -14.6, 90, "F", "壁センサ")
put("Ra右3", SIZE_0402, 19.6, -14.6, 90, "F", "壁センサ")
put("Ca", SIZE_0402, 7.2, -11.2, 90, "F", "壁センサ")
put("FB アンプ", SIZE_0402, 19.6, -11.2, 90, "F", "壁センサ")
put("FB LED", SIZE_0402, 26.7, -11.6, 0, "F", "壁センサ")
put("R受光左", SIZE_0402, 5.2, -9.0, 90, "F", "壁センサ")
put("R受光右", SIZE_0402, 21.6, -9.0, 90, "F", "壁センサ")

# ---- 操作と表示
put("押しボタン", SIZE_BUTTON, 1.15, 23.15, -51.5, "B", "操作と表示")
# 作者：「理想を言えば、書き込みケーブルも後ろがいいんだけど、」
# 作者：「ほか部品からなるべく話して（離して）」。裏の押しボタンに足が当たらない、いちばん左の所
put("書き込み", SIZE_SWD, 6.1, 25.0, 0, "F", "操作と表示")
# 2026-12-24 に作者が決めた（「Dだね」）：No. の 4 個は後ろの斜めの縁に 2 個ずつ、モードの 3 個は前の弧に沿わせる
# 電源（L8）と BLE の状態（L9）も足した（「POWERはいる、BLEの状態もいる　これ二つ追加」）
put("RL8", SIZE_0402, 24.1, 21.6, 0, "F", "操作と表示")
put("RL9", SIZE_0402, 4.8, 9.6, 0, "F", "操作と表示")
put("L1", SIZE_LED, -2.47, 19.47, -51.5, "F", "操作と表示")
put("L2", SIZE_LED, -1.2, 21.08, -51.5, "F", "操作と表示")
put("L3", SIZE_LED, 11.12, -16.55, -12.5, "F", "操作と表示")
put("L4", SIZE_LED, 13.4, -16.34, 0.0, "F", "操作と表示")
put("L5", SIZE_LED, 15.68, -16.55, 12.5, "F", "操作と表示")
put("L6", SIZE_LED, 28.0, 21.08, 51.5, "F", "操作と表示")
put("L7", SIZE_LED, 29.27, 19.47, 51.5, "F", "操作と表示")
put("L8", SIZE_LED, 23.85, 25.66, 90, "F", "操作と表示")
put("L9", SIZE_LED, 2.95, 25.66, 90, "F", "操作と表示")

# ---- 電池の台（仮）
put("台1", SIZE_STAND, 6.0, -1.9, 0, "F", "電池の台")
put("台2", SIZE_STAND, 20.8, -1.9, 0, "F", "電池の台")
put("台3", SIZE_STAND, 5.8, 21.3, 0, "F", "電池の台")
put("台4", SIZE_STAND, 21.0, 21.3, 0, "F", "電池の台")

# ---- 裏（メイン基板につながる小さな基板）
put("エンコーダ左", (1.2, 6.2, 1.0), 1.2, 5.0, 0, "B", "センサ")
put("エンコーダ右", (1.2, 6.2, 1.0), 25.6, 5.0, 0, "B", "センサ")
put("ToF", (7.2, 1.8, 5.0), 13.4, -15.6, 0, "B", "センサ")

# 位置が決まっている部品（発光・受光）：(大きさ, レンズの先から四角の真ん中までの距離, 面)
SIZE_FRONT_LED = (3.6, 1.6, 1.2)
SIZE_OPV = (3.6, 3.5, 1.6)        # 寝かせた OPV322 と、左右のパッド
SIZE_FRONT_RX = (3.8, 1.8, 1.6)
SIZE_SIDE_RX = (4.4, 1.8, 2.3)


def put_sensor(name, size, distance, position, side):
    """壁センサを置く。position は main_board.py の (x, y, 向き, 名前)。レンズの先から、光と反対の向きへ下げた所が四角の真ん中。"""
    tip_x, tip_y, angle_deg, _label = position
    dir_x, dir_y = main_board.light_direction(angle_deg)
    put(name, size, tip_x - dir_x * distance, tip_y - dir_y * distance, -angle_deg, side, "センサ")


SIDES = ["前左", "前右", "横（右向き）", "横（左向き）"]
for index in range(4):
    if main_board.is_side_sensor(index):
        put_sensor("OPV " + SIDES[index], SIZE_OPV, 1.75, main_board.WALL_SENSORS[index], "F")
        put_sensor("受光 " + SIDES[index], SIZE_SIDE_RX, 1.7, main_board.WALL_RECEIVERS[index], "B")
    else:
        put_sensor("発光 " + SIDES[index], SIZE_FRONT_LED, 2.1, main_board.WALL_SENSORS[index], "F")
        put_sensor("受光 " + SIDES[index], SIZE_FRONT_RX, 1.9, main_board.WALL_RECEIVERS[index], "B")

# マイコンからの線：(ピンの番号, つなぐ部品, 線の名前)。番号は ST のデータの VFQFPN68 の番号
MCU_LINES = [
    (5, "発振子", "OSC"), (6, "発振子", "OSC"),
    (44, "ドライバ左", "MOT_L"), (45, "ドライバ左", "MOT_L"),
    (46, "ドライバ右", "MOT_R"), (47, "ドライバ右", "MOT_R"),
    (26, "RC右1", "MOT_R_I"), (27, "RC左1", "MOT_L_I"),
    (21, "エンコーダ左", "ENC"), (22, "エンコーダ左", "ENC"), (23, "エンコーダ左", "ENC"),
    (21, "エンコーダ右", "ENC"), (22, "エンコーダ右", "ENC"), (23, "エンコーダ右", "ENC"),
    (28, "エンコーダ左", "ENC_L_CS"), (2, "エンコーダ右", "ENC_R_CS"),
    (35, "IMU", "IMU"), (36, "IMU", "IMU"), (37, "IMU", "IMU"), (39, "IMU", "IMU_CS"),
    (25, "R受光左", "WALL_FL"), (8, "R受光右", "WALL_FR"),
    (9, "オペアンプ", "WALL_L"), (24, "オペアンプ", "WALL_R"),
    (14, "定電流 前左", "LED_A"), (14, "定電流 横左", "LED_A"),
    (61, "定電流 前右", "LED_B"), (61, "定電流 横右", "LED_B"),
    (11, "分圧1", "BATT"),
    (63, "ToF", "I2C"), (64, "ToF", "I2C"), (63, "立てる基板", "I2C"), (64, "立てる基板", "I2C"),
    (59, "立てる基板", "FAN_EN"), (15, "押しボタン", "SW"),
    (49, "書き込み", "SWD"), (52, "書き込み", "SWD"), (60, "書き込み", "UART"),
    (29, "RL1", "LED"), (30, "RL2", "LED"), (17, "RL3", "LED"), (16, "RL4", "LED"),
    (10, "RL5", "LED"), (34, "RL9", "LED"), (55, "RL6", "LED"), (56, "RL7", "LED"),
]
MCU_PINS_PER_SIDE = 17

# 足が基板の裏へ出る部品。裏の部品（立てる基板など）と重ならないように置く
# 部品の名前 → 足の位置（部品の真ん中から。図の向きのまま）
THROUGH_HOLES = {
    "書き込み": [(-1.27, -0.635), (0.0, -0.635), (1.27, -0.635), (-1.27, 0.635), (0.0, 0.635), (1.27, 0.635)],
    "電池1": [(-0.75, 0.45), (0.75, 0.45)],
    "電池2": [(-0.75, 0.45), (0.75, 0.45)],
    "電池3": [(-0.75, 0.45), (0.75, 0.45)],
}
THROUGH_HOLE_KEEP_R_MM = 0.7   # 足の中心から、裏の部品を置かない半径（パッドの半分 ＋ すき間）
# モーターマウント（裏にぴったり付く）。この中には裏の部品を置けない：x0, y0, x1, y1
MOUNTS = [(0.0, -0.5, 3.0, 20.0), (23.8, -0.5, 26.8, 20.0)]
MCU_PITCH_MM = 0.4
MCU_PAD_FROM_CENTER_MM = 3.9

GROUP_COLORS = {
    "マイコン": "#4f8fe0", "モーター": "#e0914f", "ファンの電源": "#d9534f", "電源": "#d8b83a",
    "壁センサ": "#4fb37a", "操作と表示": "#9a78d0", "センサ": "#d060a8", "電池の台": "#8a8f96",
}


# ---- 形 --------------------------------------------------------------------


def part_shape(part):
    """部品の四角。rotate は y が上向きのときの回し方なので、図（y が下向き）に合わせて符号を逆にする。"""
    width, depth, _height = part["size"]
    shape = box(-width / 2, -depth / 2, width / 2, depth / 2)
    shape = rotate(shape, -part["rot"], origin=(0, 0))
    return translate(shape, part["x"], part["y"])


def battery_shapes():
    """電池 2 本を上から見た四角。"""
    shapes = []
    for x0, x1, y0, y1 in main_board.BATTERIES:
        shapes.append(box(x0, y0, x1, y1))
    return shapes


def mcu_pin_position(pin, rot):
    """マイコンのピンの位置。向き 0° では、1 番が左の辺の前の端。番号は、上から見て反時計回りに増える。
    rot は、図の上で反時計回りに回す角度。"""
    side = (pin - 1) // MCU_PINS_PER_SIDE                      # 0 左、1 後ろ、2 右、3 前
    index_on_side = (pin - 1) - side * MCU_PINS_PER_SIDE
    along = (index_on_side - (MCU_PINS_PER_SIDE - 1) / 2) * MCU_PITCH_MM
    far = MCU_PAD_FROM_CENTER_MM
    if side == 0:
        x, y = -far, along
    elif side == 1:
        x, y = along, far
    elif side == 2:
        x, y = far, -along
    else:
        x, y = -along, -far
    angle = math.radians(rot)
    turned_x = x * math.cos(angle) + y * math.sin(angle)
    turned_y = -x * math.sin(angle) + y * math.cos(angle)
    return PARTS["マイコン"]["x"] + turned_x, PARTS["マイコン"]["y"] + turned_y


# ---- 確かめ -----------------------------------------------------------------


def check_overlap():
    """同じ面の部品どうしの重なり。レーザーのまわりは、治具のぶんのすき間も見る。"""
    problems = []
    names = list(PARTS)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            first = PARTS[names[i]]
            second = PARTS[names[j]]
            if first["side"] != second["side"]:
                continue
            gap_needed = 0.0
            if names[i].startswith("OPV") or names[j].startswith("OPV"):
                gap_needed = OPV_JIG_GAP_MM
            shape_a = part_shape(first)
            shape_b = part_shape(second)
            overlap = shape_a.intersection(shape_b).area
            if overlap > 0.02:
                problems.append(f"重なり：{names[i]} と {names[j]}（{overlap:.1f}mm²）")
            elif gap_needed > 0 and shape_a.distance(shape_b) < gap_needed - 0.01:
                problems.append(f"治具に近い：{names[i]} と {names[j]}（{shape_a.distance(shape_b):.2f}mm）")
    return problems


def check_through_hole():
    """裏へ出る足と、裏の部品の重なり。"""
    problems = []
    for hole_part, holes in THROUGH_HOLES.items():
        for hole_x, hole_y in holes:
            leg = Point(PARTS[hole_part]["x"] + hole_x, PARTS[hole_part]["y"] + hole_y)
            for name, part in PARTS.items():
                if part["side"] == "B" and part_shape(part).distance(leg) < THROUGH_HOLE_KEEP_R_MM - 0.02:
                    problems.append(f"裏へ出る足に当たる：{hole_part} と {name}")
    # 斜めの縁のスイッチとボタンが、モーターマウントに当たらないか
    for name in ["電源スイッチ", "足", "押しボタン"]:
        for x0, y0, x1, y1 in MOUNTS:
            if part_shape(PARTS[name]).intersection(box(x0, y0, x1, y1)).area > 0.02:
                problems.append(f"モーターマウントに当たる：{name}")
    return problems


def check_board(outline):
    """基板の縁・ねじの頭・ファンの穴・電池の下の高さ。"""
    problems = []
    inside = outline.buffer(-EDGE_GAP_MM)
    for name, part in PARTS.items():
        shape = part_shape(part)
        # 発光・受光と、つまみが横へ出る電源スイッチ・押しボタンは、縁に置くと決まっている
        fixed = part["group"] == "センサ" or name == "電源スイッチ" or name == "押しボタン"
        if name in LED_NAMES:
            allowed = outline.buffer(-LED_EDGE_GAP_MM)
        elif name == "電池の C 左" or name == "電池の C 右":
            allowed = outline.buffer(-BATTERY_CAP_EDGE_GAP_MM)
        else:
            allowed = inside
        if not fixed and shape.difference(allowed).area > 0.02:
            problems.append(f"縁に近い：{name}")
        for x, y, _diameter, hole_name in main_board.all_holes():
            keep_radius = SCREW_KEEP_R_MM
            if hole_name == "ファンのモーターを通す穴":
                keep_radius = FAN_KEEP_R_MM
            if part["side"] == "F" and shape.distance(Point(x, y)) < keep_radius - 0.01:
                problems.append(f"穴に近い：{name} と {hole_name}（{shape.distance(Point(x, y)):.2f}mm）")
        if part["side"] == "F" and part["group"] != "電池の台" and part["size"][2] > UNDER_BATTERY_MAX_MM:
            for battery in battery_shapes():
                if shape.intersection(battery).area > 0.02:
                    problems.append(f"電池に当たる：{name}（高さ {part['size'][2]}mm）")
    return problems


def line_length(rot):
    """マイコンを rot 度回したときの、マイコンからの線の長さの合計（まっすぐ結んだ長さ）。"""
    total = 0.0
    for pin, part_name, _net in MCU_LINES:
        x, y = mcu_pin_position(pin, rot)
        total = total + math.hypot(PARTS[part_name]["x"] - x, PARTS[part_name]["y"] - y)
    return total


def crossing_count(rot):
    """まっすぐ結んだ線どうしが交わる数。少ないほど、線を引きやすい。"""
    ends = []
    for pin, part_name, _net in MCU_LINES:
        x, y = mcu_pin_position(pin, rot)
        ends.append((x, y, PARTS[part_name]["x"], PARTS[part_name]["y"]))
    count = 0
    for i in range(len(ends)):
        for j in range(i + 1, len(ends)):
            if segments_cross(ends[i], ends[j]):
                count = count + 1
    return count


def turn(ax, ay, bx, by, cx, cy):
    """a → b → c の曲がる向き（＋か−か）。"""
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def segments_cross(first, second):
    """2 本のまっすぐな線が、途中で交わるか。端が同じ所のときは、交わるとは数えない。"""
    ax, ay, bx, by = first
    cx, cy, dx, dy = second
    side_1 = turn(ax, ay, bx, by, cx, cy) * turn(ax, ay, bx, by, dx, dy)
    side_2 = turn(cx, cy, dx, dy, ax, ay) * turn(cx, cy, dx, dy, bx, by)
    return side_1 < -0.000001 and side_2 < -0.000001


# ---- 図 --------------------------------------------------------------------


def draw_side(axis, outline, side, rot, title):
    """片方の面を描く。裏も、表から透かして見た向き。"""
    x, y = outline.exterior.xy
    axis.fill(x, y, color="#f4f4f0")
    axis.plot(x, y, color="black", linewidth=1.2)
    for hole_x, hole_y, diameter, _name in main_board.all_holes():
        axis.add_patch(plt.Circle((hole_x, hole_y), diameter / 2, facecolor="white", edgecolor="black", zorder=5))
    for battery in battery_shapes():
        x, y = battery.exterior.xy
        axis.plot(x, y, color="#b44a3c", linestyle="--", linewidth=1.0, zorder=6)
    for name, part in PARTS.items():
        if part["side"] != side:
            continue
        x, y = part_shape(part).exterior.xy
        axis.fill(x, y, facecolor=GROUP_COLORS[part["group"]], edgecolor="black", linewidth=0.5, alpha=0.75, zorder=3)
        small = min(part["size"][0], part["size"][1]) < 1.9
        font_size = 7
        if small:
            font_size = 5.5
        text_rot = 0
        if part["rot"] == 90:
            text_rot = 90
        axis.text(part["x"], part["y"], name, fontsize=font_size, ha="center", va="center", rotation=text_rot, zorder=8)
    if side == "F":
        for pin, part_name, _net in MCU_LINES:
            pin_x, pin_y = mcu_pin_position(pin, rot)
            axis.plot([pin_x, PARTS[part_name]["x"]], [pin_y, PARTS[part_name]["y"]],
                      color="#555555", linewidth=0.4, alpha=0.6, zorder=7)
        pin_x, pin_y = mcu_pin_position(1, rot)
        axis.plot([pin_x], [pin_y], marker="o", color="red", markersize=5, zorder=9)
    axis.set_title(title, fontsize=12)
    axis.set_aspect("equal")
    axis.set_xlim(-7, 34)
    axis.set_ylim(33, -26)       # 前（-y）を上にする
    axis.grid(color="#dddddd", linewidth=0.4)


def main():
    outline = main_board.board_shape(main_board.board_solid())
    problems = check_overlap() + check_through_hole() + check_board(outline)
    print(f"部品 {len(PARTS)} 個。置き方のまちがい {len(problems)} 個")
    for problem in problems:
        print("  " + problem)

    print("マイコンの向きごとの、線の長さと交わる数")
    best_rot = 0
    for rot in [0, 90, 180, 270]:
        print(f"  {rot:3d}°：{line_length(rot):.0f}mm、交わる数 {crossing_count(rot)}")
        if line_length(rot) < line_length(best_rot):
            best_rot = rot
    print(f"  → いちばん短いのは {best_rot}°")

    used = 0.0
    for part in PARTS.values():
        if part["side"] == "F":
            used = used + part_shape(part).area
    print(f"表の部品の広さの合計：{used:.0f}mm²")

    figure, axes = plt.subplots(1, 2, figsize=(17, 12.5))
    draw_side(axes[0], outline, "F", best_rot, f"表（赤い丸がマイコンの 1 番ピン。マイコンの向き {best_rot}°）")
    draw_side(axes[1], outline, "B", best_rot, "裏（表から透かして見た向き）")
    figure.tight_layout()
    figure.savefig(HERE / "main_board_placement.png", dpi=110)


if __name__ == "__main__":
    main()
