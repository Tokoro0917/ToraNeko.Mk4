"""メイン基板の全部の線を、2 層で引いてみたもの（2026-12-24 に作者：「2 層で引いてみる」）。

【途中】電源とモーターの道と、つなぎ方だけができている。信号の線はまだ引けていない
（main_board_2layer_tracks.py はまだない）。後ろの外形を小さくする相談のあとで、部品の場所を直して引き直す。
マイコンのピンを 5 本、線が短くなるように仮に移した（下の「つながり」）。docs/mk4-circuit.md と check_pins.py には、まだ書いていない。

このファイルを実行すると、つながりとすき間を確かめて、main_board_2layer.png に図を描く:
  python3 main_board_2layer.py   （cadquery・matplotlib・shapely が必要）

ファイルの分け方：
  main_board_2layer.py         部品・つながり・電池やモーターの大きな電流の道（手で決めたもの）
  main_board_2layer_tracks.py  細い信号の線とビア（道を探すプログラムが出した座標。手では直さない）

座標（mm）：機体と同じ。x は右、y は後ろが ＋。裏の図も、表から透かして見た向き。
層の使い方：F 部品と信号、B 信号と電源の道。どちらも、あいた所は GND
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parents[2] / "mechanical" / "mk4_board"))
import main_board   # noqa: E402  （基板の外形・穴・壁センサの位置を、CAD と同じ値で使う）

import footprints as fp   # noqa: E402
import main_board_power as power   # noqa: E402  （電源とモーターの部品と線を、そのまま使う）
from sketch import check_and_draw   # noqa: E402

BOARD = {
    "name": "メイン基板 2 層",
    "outline": power.BOARD["outline"],
    "holes": power.BOARD["holes"],
    "check_bodies": True,
    "via_d": 0.5,             # ビアの外の直径
    "via_drill": 0.3,         # ビアの穴（Mk3 と同じ）
    "clearance": 0.15,        # マイコンの足が 0.4mm ごとなので、すき間を 0.2 → 0.15mm にする
    "zone_clearance": 0.2,
    "panels": [("F", "表"), ("B", "裏（透かした向き）")],
    "figsize": (22, 14),
}

# ---------------------------------------------------------------- 部品
PARTS = dict(power.BOARD["parts"])


def put(name, footprint, x, y, rot, side):
    """部品を 1 つ置く。"""
    PARTS[name] = {"fp": footprint, "x": x, "y": y, "rot": rot, "side": side}


# ---- 電池のコンデンサ：＋を後ろへ向ける（電池の道が後ろを通るため）
put("C電池左", fp.C_1206, -1.95, 16.6, 90, "F")
put("C電池右", fp.C_1206, 28.75, 16.8, 90, "F")

# ---- マイコンのまわり。マイコンの向き 270°：1 番が右前、18 番が左前、35 番が左後ろ、52 番が右後ろ
put("U1", fp.VFQFPN68, 13.4, 4.2, 270, "F")
put("Y1", fp.CSTNE10M, 15.2, -1.45, 0, "F")
put("IMU", fp.LSM6DSR, 13.4, 13.4, 0, "F")
put("Cimu", fp.C_0402, 13.4, 15.7, 0, "F")
put("Cm1", fp.C_0402, 8.0, 1.2, 90, "F")       # VDD（19 番）
put("Cm2", fp.C_0402, 8.0, 7.4, 90, "F")       # VDD（33 番）
put("Cm3", fp.C_0402, 18.8, 0.8, 90, "F")      # VDD（68 番）
put("Cm4", fp.C_0402, 18.8, 2.8, 90, "F")      # VCAP（66 番）2.2uF
put("Cm5", fp.C_0402, 18.6, 9.4, 0, "F")       # VDD（51 番）
put("Cm6", fp.C_0402, 8.0, 5.4, 90, "F")       # VCAP（31 番）2.2uF
put("Cm7", fp.C_0402, 11.9, -1.2, 0, "F")      # VDDA（13 番）
put("Cm8", fp.C_0402, 18.2, -1.2, 90, "F")     # VBAT の足（1 番）
put("Cm9", fp.C_0603, 22.6, 9.6, 0, "F")       # 3.3V の入口
put("RL1", fp.C_0402, 5.0, 3.0, 0, "F")
put("RL2", fp.C_0402, 5.0, 4.6, 0, "F")
put("RL3", fp.C_0402, 5.0, 6.2, 0, "F")
put("RL4", fp.C_0402, 5.0, 7.8, 0, "F")
put("RL5", fp.C_0402, 21.6, 3.0, 0, "F")
put("RL6", fp.C_0402, 21.6, 4.6, 0, "F")
put("RL7", fp.C_0402, 21.6, 6.2, 0, "F")
put("Ri1", fp.C_0402, 2.0, 4.6, 0, "F")        # SCL のプルアップ 4.7kΩ
put("Ri2", fp.C_0402, 2.0, 6.2, 0, "F")        # SDA のプルアップ 4.7kΩ
put("RpA", fp.C_0402, 2.0, 7.8, 0, "F")
put("RpB", fp.C_0402, 24.6, 7.8, 0, "F")
put("Rb1", fp.C_0402, 24.6, 4.6, 0, "F")       # 電池の電圧を分ける 100kΩ
put("Rb2", fp.C_0402, 24.6, 6.2, 0, "F")       # 47kΩ

# ---- モーターの電流（INA241A3 のまわり）
put("Ci左", fp.C_0402, 9.1, 16.9, 0, "F")      # INA の電源の 0.1uF
put("Rf左", fp.C_0402, 9.1, 18.5, 0, "F")      # 100Ω
put("Cf左", fp.C_0402, 9.1, 19.9, 0, "F")      # 1nF
put("Ci右", fp.C_0402, 17.7, 16.9, 0, "F")
put("Rf右", fp.C_0402, 17.7, 18.5, 0, "F")
put("Cf右", fp.C_0402, 17.7, 19.9, 0, "F")

# ---- 壁センサの回路（前）
put("Q前左", fp.NCR321PAS, 1.0, -9.0, 0, "F")
put("Q前右", fp.NCR321PAS, 25.8, -9.0, 0, "F")
put("Q横左", fp.NCR321PAS, 0.6, -14.2, 0, "F")
put("Q横右", fp.NCR321PAS, 26.2, -14.2, 0, "F")
put("Rx前左", fp.C_0402, 3.4, -9.0, 90, "F")
put("Rx前右", fp.C_0402, 23.4, -9.0, 90, "F")
put("Rx横左", fp.C_0402, 3.0, -14.2, 90, "F")
put("Rx横右", fp.C_0402, 23.8, -14.2, 90, "F")
put("C発光左", fp.C_1206, -2.4, -5.6, 0, "F")
put("C発光右", fp.C_1206, 29.2, -5.6, 0, "F")
put("UA", fp.TLV9062, 13.4, -14.3, 0, "F")
put("Ra左1", fp.C_0402, 10.4, -14.6, 90, "F")  # 82kΩ（出力 → −入力）
put("Ra左2", fp.C_0402, 8.8, -14.6, 90, "F")   # 10kΩ（−入力 → GND）
put("Ra左3", fp.C_0402, 7.2, -14.6, 90, "F")   # 330kΩ（受光 → GND）
put("Ra右1", fp.C_0402, 16.4, -14.6, 90, "F")
put("Ra右2", fp.C_0402, 18.0, -14.6, 90, "F")
put("Ra右3", fp.C_0402, 19.6, -14.6, 90, "F")
put("Ca", fp.C_0402, 7.2, -11.2, 90, "F")      # オペアンプの電源の 0.1uF
put("FBアンプ", fp.C_0402, 19.6, -11.2, 90, "F")
put("FB発光", fp.C_0402, 26.7, -11.6, 0, "F")
put("Rr左", fp.C_0402, 5.2, -9.0, 90, "F")
put("Rr右", fp.C_0402, 21.6, -9.0, 90, "F")

# ---- 操作と表示（前）
put("SW1", fp.SKRK, 3.0, -5.2, 0, "F")
put("J6", fp.HEADER_2X3, 21.6, -5.0, 0, "F")
LED_PLACES = [(0.1, -11.6), (-3.0, -11.6), (-1.2, -16.4), (-0.65, -17.95), (27.45, -17.95), (28.0, -16.4), (29.8, -11.6)]
for index in range(7):
    put(f"L{index + 1}", fp.C_0402, LED_PLACES[index][0], LED_PLACES[index][1], 0, "F")

# ---- 裏につながる小さな基板
put("ENC左", fp.ENCODER_PADS, 1.1, 5.0, 0, "B")
put("ENC右", fp.ENCODER_PADS, 25.7, 5.0, 0, "B")
put("ToF", fp.TOF_PADS, 13.4, -15.6, 0, "B")


def put_sensor(name, footprint, distance, position, side):
    """壁センサを置く。レンズの先（CAD の位置）から、光と反対の向きへ distance だけ下げた所がパッドの真ん中。"""
    tip_x, tip_y, angle_deg, _label = position
    dir_x, dir_y = main_board.light_direction(angle_deg)
    put(name, footprint, tip_x - dir_x * distance, tip_y - dir_y * distance, -angle_deg, side)


put_sensor("D前左", fp.SFH4045N, 2.25, main_board.WALL_SENSORS[0], "F")
put_sensor("D前右", fp.SFH4045N, 2.25, main_board.WALL_SENSORS[1], "F")
put_sensor("D横左", fp.OPV_STAND, 1.99, main_board.WALL_SENSORS[2], "F")   # 左の角。右の壁を見る
put_sensor("D横右", fp.OPV_STAND, 1.99, main_board.WALL_SENSORS[3], "F")   # 右の角。左の壁を見る
put_sensor("P前左", fp.HST9_B400, 2.35, main_board.WALL_RECEIVERS[0], "B")
put_sensor("P前右", fp.HST9_B400, 2.35, main_board.WALL_RECEIVERS[1], "B")
put_sensor("P横左", fp.VEMD2023SLX01, 1.7, main_board.WALL_RECEIVERS[2], "B")
put_sensor("P横右", fp.VEMD2023SLX01, 1.7, main_board.WALL_RECEIVERS[3], "B")
BOARD["parts"] = PARTS

# ---------------------------------------------------------------- つながり
NETS = {}
for net_name, members in power.BOARD["nets"].items():
    NETS[net_name] = list(members)


def connect(net_name, *members):
    """ネットに、パッドを足す。"""
    if net_name not in NETS:
        NETS[net_name] = []
    NETS[net_name].extend(members)


# 電源
connect("GND", "U1.EP", "U1.12", "U1.18", "U1.32", "U1.50", "U1.67", "U1.62", "Y1.2", "IMU.2", "IMU.3", "IMU.6", "IMU.7",
        "Cimu.2", "Cm1.2", "Cm2.2", "Cm3.2", "Cm4.2", "Cm5.2", "Cm6.2", "Cm7.2", "Cm8.2", "Cm9.2", "RpA.2", "RpB.2",
        "Rb2.2", "Ci左.2", "Cf左.2", "Ci右.2", "Cf右.2", "Q前左.5", "Q前右.5", "Q横左.5", "Q横右.5",
        "Rx前左.2", "Rx前右.2", "Rx横左.2", "Rx横右.2", "C発光左.2", "C発光右.2", "UA.4", "Ra左2.2", "Ra左3.2",
        "Ra右2.2", "Ra右3.2", "Ca.2", "Rr左.2", "Rr右.2", "J6.5", "L1.2", "L2.2", "L3.2", "L4.2", "L5.2", "L6.2", "L7.2",
        "ENC左.6", "ENC右.1", "ToF.2")
connect("+3.3V", "U1.19", "U1.33", "U1.51", "U1.68", "U1.1", "IMU.5", "IMU.8", "Cimu.1", "Cm1.1", "Cm2.1", "Cm3.1",
        "Cm5.1", "Cm8.1", "Cm9.1", "Ri1.2", "Ri2.2", "FBアンプ.1", "FB発光.1", "SW1.2", "J6.1",
        "ENC左.5", "ENC右.2", "ToF.1")
connect("VCAP1", "U1.31", "Cm6.1")
connect("VCAP2", "U1.66", "Cm4.1")
# 測る回路のための、分けた 3.3V（オペアンプ・受光・INA241A3・マイコンの VDDA）
connect("3V3A", "FBアンプ.2", "U1.13", "Cm7.1", "UA.8", "Ca.1", "P前左.C", "P前右.C", "P横左.K", "P横右.K",
        "U左.6", "U左.7", "Ci左.1", "U右.6", "U右.7", "Ci右.1")
connect("3V3_LED", "FB発光.2", "C発光左.1", "C発光右.1", "D前左.2", "D前右.2")
connect("VBAT", "Rb1.1", "D横左.A", "D横右.A")   # OPV322 の電源は、仮に電池
# マイコンのまわり
connect("OSC_IN", "U1.5", "Y1.3")
connect("OSC_OUT", "U1.6", "Y1.1")
connect("NRST", "U1.7", "J6.3")
connect("SWCLK", "U1.52", "J6.4")
connect("SWDIO", "U1.49", "J6.6")
connect("UART_TX", "U1.60", "J6.2")
connect("IMU_SCK", "U1.35", "IMU.13")
connect("IMU_MISO", "U1.36", "IMU.1")
connect("IMU_MOSI", "U1.37", "IMU.14")
connect("IMU_CS", "U1.39", "IMU.12")
connect("I2C_SCL", "U1.63", "Ri1.1", "ToF.3", "立:SCL.1")
connect("I2C_SDA", "U1.64", "Ri2.1", "ToF.4", "立:SDA.1")
connect("FAN_EN", "U1.59", "立:EN.1")
connect("BATT", "U1.8", "Rb1.2", "Rb2.1")
connect("SW", "U1.9", "SW1.1")   # PC14 → PC1（前の左よりの空きピン）
# モーター
connect("L_IN1", "U1.44", "IC1.13")
connect("L_IN2", "U1.45", "IC1.5")
connect("R_IN1", "U1.46", "IC2.13")
connect("R_IN2", "U1.47", "IC2.5")
connect("L_IOUT", "U左.5", "Rf左.1")
connect("R_IOUT", "U右.5", "Rf右.1")
connect("MOT_L_I", "Rf左.2", "Cf左.1", "U1.27")
connect("MOT_R_I", "Rf右.2", "Cf右.1", "U1.26")
# エンコーダ。左右の基板は同じものを向かい合わせに付けるので、右は並びが前後で逆になる
connect("ENC_MOSI", "U1.23", "ENC左.1", "ENC右.6")
connect("ENC_MISO", "U1.22", "ENC左.2", "ENC右.5")
connect("ENC_SCK", "U1.21", "ENC左.3", "ENC右.4")
connect("ENC_L_CS", "U1.28", "ENC左.4")   # PC6 → PB2（左側の空きピン）
connect("ENC_R_CS", "U1.2", "ENC右.3")
# 壁センサの発光。組A は左前と左の角（右の壁を見る）、組B は右前と右の角（左の壁を見る）
connect("LED_A", "U1.14", "Q前左.1", "Q横左.1", "RpA.1")
connect("LED_B", "U1.15", "Q前右.1", "Q横右.1", "RpB.1")
connect("K前左", "D前左.1", "Q前左.6", "Q前左.7")
connect("K前右", "D前右.1", "Q前右.6", "Q前右.7")
connect("K横左", "D横左.K", "Q横左.6", "Q横左.7")
connect("K横右", "D横右.K", "Q横右.6", "Q横右.7")
connect("REXT前左", "Q前左.2", "Rx前左.1")
connect("REXT前右", "Q前右.2", "Rx前右.1")
connect("REXT横左", "Q横左.2", "Rx横左.1")
connect("REXT横右", "Q横右.2", "Rx横右.1")
# 壁センサの受光
connect("WALL_FL", "P前左.E", "Rr左.1", "U1.25")
connect("WALL_FR", "P前右.E", "Rr右.1", "U1.11")
connect("PD左", "P横左.A", "Ra左3.1", "UA.3")
connect("PD右", "P横右.A", "Ra右3.1", "UA.5")
connect("AMP左", "UA.2", "Ra左1.2", "Ra左2.1")
connect("AMP右", "UA.6", "Ra右1.2", "Ra右2.1")
connect("WALL_R", "UA.1", "Ra左1.1", "U1.24")    # 左の角の受光が、右の壁を見る
connect("WALL_L", "UA.7", "Ra右1.1", "U1.10")
# 表示 LED
LED_PINS = ["16", "17", "20", "29", "54", "55", "56"]   # 5〜7 は右側の空きピン（PC10・PC11・PC12）へ移した
for index in range(7):
    number = index + 1
    connect(f"LED{number}", f"U1.{LED_PINS[index]}", f"RL{number}.1")
    connect(f"LED{number}A", f"RL{number}.2", f"L{number}.1")
BOARD["nets"] = NETS

# ---------------------------------------------------------------- 大きな電流の道（手で決めたもの）
AREAS = []
for area in power.BOARD["areas"]:
    if area[1] == "In2":
        continue      # 中の層はないので、下の裏の道に替える
    if area[0] == "VBAT" and area[2][0] == (3.2, 21.15):
        continue      # MOSFET の出口。立てる基板の GND のパッドの上をあけるため、下で形を変える
    if area[0] == "VBAT" and (area[2][0][0] < -2 or area[2][0][0] > 27):
        continue      # 電池のコンデンサの面も、下で引き直す
    AREAS.append(area)
# 電池の道：立てる基板のパッドの前を、幅 1.6mm で横切り、ドライバと 3.3V の電源へ分かれる
AREAS.append(("VBAT", "B", [(-2.8, 19.1), (-1.0, 19.1), (0.0, 20.0), (3.0, 20.0), (3.2, 19.3), (7.8, 19.3), (7.8, 12.0), (9.1, 12.0),
                            (9.1, 19.3), (17.7, 19.3), (17.7, 12.0), (19.0, 12.0), (19.0, 19.3), (24.0, 19.3), (25.7, 20.6),
                            (25.7, 25.4), (19.9, 25.4), (19.9, 24.3), (23.9, 24.3), (23.9, 20.9), (5.75, 20.9), (5.75, 23.0),
                            (8.0, 24.0), (8.0, 25.6), (5.4, 25.6), (3.2, 23.6), (3.2, 20.9), (-2.8, 20.9)]))
AREAS.append(("VBAT", "F", [(3.2, 21.15), (5.75, 21.15), (5.75, 23.0), (8.0, 23.8), (7.95, 25.85), (5.45, 25.85), (3.2, 24.0)]))
AREAS.append(("VBAT", "F", [(-2.8, 17.6), (-1.1, 17.6), (-1.1, 20.6), (-2.8, 20.6)]))
AREAS.append(("VBAT", "F", [(24.4, 19.95), (27.0, 19.95), (27.9, 19.0), (27.9, 17.8), (29.6, 17.8), (29.6, 20.45), (24.4, 20.45)]))
BOARD["areas"] = AREAS

# 電源とモーターの線のうち、2 層でも使うもの。GND と 3.3V の細い線は、道を探すプログラムに任せる
FIXED_TRACKS = []
for track in power.BOARD["tracks"]:
    if track[0] == "+3.3V":
        continue
    if track[0] == "GND" and track[3][0][0] in (5.75, 21.05):
        continue
    FIXED_TRACKS.append(track)
FIXED_VIAS = [("GND", 6.6, 21.7), ("GND", 7.4, 21.7), ("GND", 7.0, 22.6), ("VBAT", -2.4, 19.7), ("VBAT", -1.6, 19.7), ("VBAT", 24.8, 20.2)]
for via in power.BOARD["vias"]:
    net_name, via_x, via_y = via
    if net_name == "VBAT" and (via_x < -1 or via_x > 28):
        continue
    if net_name == "+3.3V" and via_x < 25:
        continue
    if net_name == "GND" and via_y < 21.2:
        continue
    if net_name == "GND" and 25.0 < via_x < 26.2 and via_y < 24:
        continue      # 裏の電池の道に当たる
    FIXED_VIAS.append(via)
# マイコンの裏のパッドの GND。間は、裏の信号の線が通れるようにあけておく
for via_x in (11.0, 13.4, 15.8):
    for via_y in (1.8, 6.6):
        FIXED_VIAS.append(("GND", via_x, via_y))

try:
    import main_board_2layer_tracks as found   # 道を探すプログラムが出した線
    BOARD["tracks"] = FIXED_TRACKS + found.TRACKS
    BOARD["vias"] = FIXED_VIAS + found.VIAS
except ImportError:
    BOARD["tracks"] = FIXED_TRACKS
    BOARD["vias"] = FIXED_VIAS
BOARD["zones"] = [("F", "GND"), ("B", "GND")]

if __name__ == "__main__":
    check_and_draw(BOARD, HERE / "main_board_2layer.png")
