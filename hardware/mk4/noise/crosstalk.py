"""となりの線の電圧が急に変わったとき、センサの線が何 mV ゆれるか（クロストーク）を計算する。

線と線のあいだには、銅どうしが向かい合うだけで小さなコンデンサ（容量）ができる。片方の電圧が急に変わると、
この容量を通って、もう片方もゆれる。

計算のしかた：
  1. 基板の表側（表の層と、その下の GND の面のあいだ）と裏側を、細かい四角に分ける
  2. 調べるセンサの線だけを 1V、ほかの銅を 0V にして、まわりの空気と樹脂の電圧を解く（電磁気のラプラスの式）
  3. ほかの線に集まる電気の量から、その線との容量 [fF] がわかる
  4. ゆれの大きさ = 相手の電圧の変わり方 × 容量 ÷ センサの線の全部の容量
     （いちばん悪い場合。センサの線を駆動する抵抗が小さいと、これより小さく、すぐ消える）
  5. ゆれが消えるまでの速さ（時定数）= 抵抗 × 全部の容量

使い方:  python3 export_copper.py のあとで  python crosstalk.py [プリプレグの厚さ mm]   （書かなければ 0.2）
0.8mm の 4 層の、表の線と GND の間は 0.1mm か 0.2mm。遠い 0.2mm のほうが飛び移りが大きい（きびしい）。
"""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.sparse.linalg import LinearOperator, cg

import copper_grid

CELL_MM = 0.0635              # 横の細かさ（いちばん細い線 0.127mm の半分）
AIR_MM = [0.035, 0.05, 0.08, 0.12, 0.2, 0.3, 0.5]   # 線の上の空気の層の厚さ（遠いほど粗く）
PREPREG_CELLS = 3             # 線と GND のあいだを何段に分けるか
MARGIN_MM = 1.5               # センサの線のまわり、どこまで計算するか
EPS0_FF_MM = 8.854            # 真空の誘電率 [fF/mm]
EPS_BOARD = 4.3               # 樹脂の比誘電率
EPS_MASK_AIR = 1.0

# 調べる線： 名前: (駆動する側の抵抗 [Ω], 線の外の部品の容量 [pF], そのあとの倍率, 意味)
VICTIMS = {
    "/センサ/PD_L": (330e3, 30, 9.2, "左の横の受光"),
    "/センサ/PD_R": (330e3, 30, 9.2, "右の横の受光"),
    "Net-(U2A--)": (8.9e3, 5, 9.2, "オペアンプの − 左"),
    "Net-(U2B--)": (8.9e3, 5, 9.2, "オペアンプの − 右"),
    "WALL_FL": (1e3, 5, 1, "左前の壁センサ"),
    "WALL_FR": (1e3, 5, 1, "右前の壁センサ"),
    "WALL_L": (300, 5, 1, "左の壁センサ（増幅のあと）"),
    "WALL_R": (300, 5, 1, "右の壁センサ（増幅のあと）"),
    "/モーターと電流の測り/L_IOUT": (300, 5, 1, "左の電流センサの出力"),
    "/モーターと電流の測り/R_IOUT": (300, 5, 1, "右の電流センサの出力"),
    "MOT_L_I": (100, 1000, 1, "左の電流（1nF のあと）"),
    "MOT_R_I": (100, 1000, 1, "右の電流（1nF のあと）"),
}
QUIET = ["GND", "+3.3V", "3V3A", "3V3_LED", ""]   # 電圧がほとんど動かない銅


def swing_v(net):
    """その線の電圧が、1 回に何 V 変わるか。"""
    if "OUT" in net and "IOUT" not in net:
        return 12.6           # モーターへ行く線（電池の電圧で切り替わる。3S の満充電）
    if "MOTOR_B" in net:
        return 12.6
    if net in ("VBAT", "/電源/BAT+", "/電源/BAT_MID1", "/電源/BAT_MID2"):
        return 0.3            # 電池の電圧。モーターの切り替わりでゆれる分（supply_ring.py の「電池の面」）
    return 3.3


def solve_side(data, victim, layer, net_numbers, prepreg_mm):
    """1 つの層で、victim とほかのネットとの容量 [fF] を {番号: 容量} で返す。"""
    grid = copper_grid.net_grid(data, layer, CELL_MM, net_numbers)
    rows, columns = np.nonzero(grid == net_numbers[victim])
    if len(rows) == 0:
        return {}
    margin = int(MARGIN_MM / CELL_MM)
    top = max(rows.min() - margin, 0)
    left = max(columns.min() - margin, 0)
    grid = grid[top:rows.max() + margin, left:columns.max() + margin]
    height, width = grid.shape

    # 下から：GND の面（0V）、樹脂、線の層、空気。樹脂の中の点は PREPREG_CELLS − 1 段
    gaps = [prepreg_mm / PREPREG_CELLS] * PREPREG_CELLS + AIR_MM
    eps = [EPS_BOARD] * PREPREG_CELLS + [EPS_MASK_AIR] * len(AIR_MM)
    trace_level = PREPREG_CELLS - 1
    levels = len(gaps) - 1
    fixed = np.zeros((levels, height, width), dtype=bool)
    fixed[trace_level] = grid > 0
    start = np.zeros((levels, height, width))
    start[trace_level][grid == net_numbers[victim]] = 1.0

    up = np.zeros(levels)       # 上の段との通しやすさ
    down = np.zeros(levels)
    side = np.zeros(levels)     # 横のますとの通しやすさ
    for k in range(levels):
        down[k] = EPS0_FF_MM * eps[k] * CELL_MM * CELL_MM / gaps[k]
        up[k] = EPS0_FF_MM * eps[k + 1] * CELL_MM * CELL_MM / gaps[k + 1]
        side[k] = EPS0_FF_MM * (eps[k] * gaps[k] + eps[k + 1] * gaps[k + 1]) / 2
    up = up[:, None, None]
    down = down[:, None, None]
    side = side[:, None, None]

    def flow_out(voltage):
        """それぞれの点から流れ出る量（0 なら釣り合っている）。"""
        padded = np.zeros((levels + 2, height + 2, width + 2))
        padded[1:-1, 1:-1, 1:-1] = voltage
        result = (up + down + 4 * side) * voltage
        result = result - up * padded[2:, 1:-1, 1:-1] - down * padded[:-2, 1:-1, 1:-1]
        result = result - side * (padded[1:-1, 2:, 1:-1] + padded[1:-1, :-2, 1:-1])
        result = result - side * (padded[1:-1, 1:-1, 2:] + padded[1:-1, 1:-1, :-2])
        return result

    free = ~fixed
    diagonal = np.broadcast_to(up + down + 4 * side, fixed.shape)[free]

    def matrix(values):
        voltage = np.zeros(fixed.shape)
        voltage[free] = values
        return flow_out(voltage)[free]

    size = int(free.sum())
    right_side = -flow_out(start)[free]
    operator = LinearOperator((size, size), matvec=matrix)
    precondition = LinearOperator((size, size), matvec=lambda values: values / diagonal)
    answer, info = cg(operator, right_side, rtol=1e-4, maxiter=2000, M=precondition)
    if info != 0:
        print("計算が収束しなかった", victim, layer)
    voltage = start.copy()
    voltage[free] = answer
    charge = flow_out(voltage)[trace_level]
    result = {}
    for number in np.unique(grid):
        if number > 0:
            result[int(number)] = float(charge[grid == number].sum())
    return result


def study(job):
    data, victim, net_numbers, prepreg_mm = job
    total = {}
    for layer in ("F.Cu", "B.Cu"):
        for number, value in solve_side(data, victim, layer, net_numbers, prepreg_mm).items():
            total[number] = total.get(number, 0.0) + value
    return victim, total


def main():
    prepreg_mm = 0.2
    if len(sys.argv) > 1:
        prepreg_mm = float(sys.argv[1])
    data = copper_grid.load()
    names = sorted(set(shape["net"] for shape in data["shapes"]) - {""})
    net_numbers = {}
    for i, name in enumerate(names):
        net_numbers[name] = i + 1
    jobs = []
    for victim in VICTIMS:
        jobs.append((data, victim, net_numbers, prepreg_mm))
    print(f"線と GND の間 {prepreg_mm}mm。ゆれは、相手が 1 回切り替わった瞬間のいちばん悪い値。1 LSB = 0.8mV")
    with ProcessPoolExecutor(3) as pool:
        for victim, total in pool.map(study, jobs):
            ohm, extra_pf, gain, meaning = VICTIMS[victim]
            own_pf = total[net_numbers[victim]] / 1000
            all_pf = own_pf + extra_pf
            print(f"{meaning}（{victim}）：線の容量 {own_pf:.1f}pF、消える速さ {ohm * all_pf * 1e-6:.3f}µs")
            shakes = []
            for name in names:
                if name == victim or name in QUIET:
                    continue
                coupling_ff = -total.get(net_numbers[name], 0.0)
                shake_mv = swing_v(name) * coupling_ff / all_pf * gain
                shakes.append((shake_mv, name, coupling_ff))
            shakes.sort(reverse=True)
            for shake_mv, name, coupling_ff in shakes[:5]:
                if shake_mv > 0.2:
                    print(f"    {name:28s} 容量 {coupling_ff:6.1f}fF → ADC で {shake_mv:6.1f}mV")


if __name__ == "__main__":
    main()
