"""大きな電流で、GND の電圧が場所ごとに何 mV ずれるかと、電池からモーターまでの銅の抵抗を計算する。

銅にも小さな抵抗がある。モーターの電流が GND を流れて電池へ帰ると、GND の中でも電圧に差ができる。
センサの GND と、マイコンが電圧を測る基準（VSSA）がずれると、そのぶん測った値もずれる。

計算のしかた：
  4 つの層の銅を 0.15mm の四角に分け、となりの四角どうしを抵抗でつなぐ。層のあいだはビアの抵抗でつなぐ。
  電流を入れる所と出る所を決めて、全部の四角の電圧を連立方程式で解く（直流の計算。速い切り替わりは supply_ring.py）。

使い方:  python3 export_copper.py のあとで  python ground_shift.py   （numpy・scipy・pillow が必要）
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

import copper_grid

CELL_MM = 0.15
LAYERS = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
COPPER_OHM_MM = 1.72e-5                   # 銅の抵抗率 [Ω・mm]
THICKNESS_MM = {"F.Cu": 0.035, "In1.Cu": 0.0152, "In2.Cu": 0.0152, "B.Cu": 0.035}   # 外 1oz・中 0.5oz
LAYER_GAPS_MM = [0.2, 0.4, 0.2]           # 層のあいだの距離
VIA_PLATING_MM = 0.018                    # ビアの穴の中の銅の厚さ


def solve_net(data, net, currents):
    """net の銅に currents（パッドの名前: 入れる電流 [A]）を流したときの、パッドごとの電圧 [V] を返す。

    currents の合計は 0 にする（入った電流は、必ずどこかから出る）。
    """
    left, top, _right, _bottom = copper_grid.board_range(data)
    numbers = []
    count = 0
    for layer in LAYERS:
        copper = copper_grid.net_grid(data, layer, CELL_MM, {net: 1}) == 1
        number = np.full(copper.shape, -1)
        number[copper] = np.arange(count, count + copper.sum())
        count = count + int(copper.sum())
        numbers.append(number)

    first = []
    second = []
    conductance = []
    for layer, number in zip(LAYERS, numbers):
        sheet = THICKNESS_MM[layer] / COPPER_OHM_MM   # となりの四角との通しやすさ [1/Ω]
        for a, b in ((number[:, :-1], number[:, 1:]), (number[:-1, :], number[1:, :])):
            both = (a >= 0) & (b >= 0)
            first.append(a[both])
            second.append(b[both])
            conductance.append(np.full(both.sum(), sheet))
    for via in data["vias"]:
        if via["net"] != net:
            continue
        cells = find_via_cells(numbers, via, left, top)
        area = np.pi * via["hole"] * VIA_PLATING_MM
        previous = -1
        distance = 0.0
        for index in range(4):
            if index > 0:
                distance = distance + LAYER_GAPS_MM[index - 1]
            if cells[index] < 0:
                continue
            if previous >= 0:
                first.append(np.array([previous]))
                second.append(np.array([cells[index]]))
                conductance.append(np.array([area / (COPPER_OHM_MM * distance)]))
            previous = cells[index]
            distance = 0.0
    first = np.concatenate(first)
    second = np.concatenate(second)
    conductance = np.concatenate(conductance)

    pads = {}
    for pad in data["pads"]:
        if pad["net"] == net:
            layer_index = LAYERS.index(pad["side"])
            row = int((pad["y"] - top) / CELL_MM)
            column = int((pad["x"] - left) / CELL_MM)
            cell = numbers[layer_index][row, column]
            if cell >= 0 and pad["name"] not in pads:
                pads[pad["name"]] = cell

    rows = np.concatenate([first, second, first, second])
    columns = np.concatenate([second, first, first, second])
    values = np.concatenate([-conductance, -conductance, conductance, conductance])
    # ほんの少しだけ 0V へつないで、はなれた銅のかけらがあっても解けるようにする
    diagonal = np.arange(count)
    rows = np.concatenate([rows, diagonal])
    columns = np.concatenate([columns, diagonal])
    values = np.concatenate([values, np.full(count, 1e-9)])
    matrix = coo_matrix((values, (rows, columns)), shape=(count, count)).tocsc()
    source = np.zeros(count)
    for name, current in currents.items():
        source[pads[name]] = source[pads[name]] + current
    voltage = spsolve(matrix, source)
    result = {}
    for name, cell in pads.items():
        result[name] = voltage[cell]
    return result


def find_via_cells(numbers, via, left, top):
    """ビアが 4 つの層で当たる四角の番号。その層につながっていなければ -1。"""
    column = int((via["x"] - left) / CELL_MM)
    row = int((via["y"] - top) / CELL_MM)
    cells = []
    for number in numbers:
        cells.append(number[row, column])
    return cells


def show_shift(title, voltage, base, names):
    """base を 0 としたときの、名前のパッドの電圧を mV で並べる。"""
    print(title)
    for name, meaning in names:
        print(f"  {name:8s} {(voltage[name] - voltage[base]) * 1000:+7.2f} mV  {meaning}")


SENSOR_GROUNDS = [("U2.4", "オペアンプ（横の壁センサ）"), ("R19.2", "横の受光の抵抗 左"), ("R20.2", "横の受光の抵抗 右"),
                  ("R17.2", "前の受光の抵抗 左"), ("R18.2", "前の受光の抵抗 右"), ("U7.3", "電流センサの基準 左"),
                  ("U8.3", "電流センサの基準 右"), ("R6.2", "電池の電圧の分圧"), ("U4.6", "IMU"),
                  ("J5.6", "左エンコーダ"), ("J8.1", "右エンコーダ")]


def main():
    data = copper_grid.load()
    adc = "U1.12"
    battery = "J1.2"
    show_shift("左右のモーターに 2A ずつ：", solve_net(data, "GND", {"U5.9": 2.0, "U6.9": 2.0, battery: -4.0}), adc, SENSOR_GROUNDS)
    show_shift("左のモーターだけに 2A：", solve_net(data, "GND", {"U5.9": 2.0, battery: -2.0}), adc, SENSOR_GROUNDS)
    show_shift("ファンに 2A：", solve_net(data, "GND", {"J2.6": 1.0, "J2.2": 1.0, battery: -2.0}), adc, SENSOR_GROUNDS)

    print("電池からの道の、銅の抵抗：")
    plus = solve_net(data, "/電源/BAT+", {"J10.1": 1.0, "Q1.2": -1.0})
    print(f"  電池の ＋ → 電源スイッチの MOSFET  {(plus['J10.1'] - plus['Q1.2']) * 1000:.2f} mΩ")
    for driver in ("U5.2", "U6.2", "J2.1", "U3.2"):
        vbat = solve_net(data, "VBAT", {"Q1.5": 1.0, driver: -1.0})
        print(f"  MOSFET → {driver}  {(vbat['Q1.5'] - vbat[driver]) * 1000:.2f} mΩ")
    for driver in ("U5.9", "U6.9", "J2.6"):
        ground = solve_net(data, "GND", {driver: 1.0, battery: -1.0})
        print(f"  {driver} → 電池の −  {(ground[driver] - ground[battery]) * 1000:.2f} mΩ")


if __name__ == "__main__":
    main()
