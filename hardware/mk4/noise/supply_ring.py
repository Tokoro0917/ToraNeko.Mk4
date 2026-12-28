"""電源のゆれを、回路シミュレータ ngspice で計算する。

3 つの場面を見る。
  1. モーター：PWM で電流が急に切り替わったとき、モーターの IC の電源の足が何 V ゆれるか（16V をこえると壊れる）
  2. 赤外 LED：155mA のパルスで、LED の電源と、センサの電源（3V3A）が何 mV ゆれるか
  3. 電池：電池をさした瞬間と、電源スイッチを入れた瞬間に、電圧が何 V まで上がるか

コンデンサは、電圧をかけると容量が減る（書いてある値の半分以下になることもある）ので、減ったあとの値を使う。
コンデンサの細い線の分（L）と抵抗の分（R）も入れる。値はどれも見積もり。大きくずれたときは、実機の波形で直す。

使い方:  apt install ngspice のあとで  python supply_ring.py
"""
import subprocess
import tempfile
from pathlib import Path


def capacitor(name, node, farad, esl_nh, esr_ohm):
    """実際のコンデンサ（容量 ＋ 小さな抵抗 ＋ 小さなコイル）を、node と GND の間に置く。"""
    return (f"L{name} {node} {name}a {esl_nh}n\n"
            f"R{name} {name}a {name}b {esr_ohm}\n"
            f"C{name} {name}b 0 {farad}\n")


def run(title, circuit, time_text, measures):
    """ngspice を走らせて、測った値を {名前: 値} で返す。"""
    lines = [title, circuit, f".tran {time_text}"]
    for name, text in measures.items():
        lines.append(f".meas tran {name} {text}")
    lines.append(".end")
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "circuit.cir"
        path.write_text("\n".join(lines) + "\n")
        output = subprocess.run(["ngspice", "-b", str(path)], capture_output=True, text=True, timeout=120).stdout
    result = {}
    for line in output.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[1] == "=" and parts[0] in measures:
            result[parts[0]] = float(parts[2])
    if len(result) != len(measures):
        raise RuntimeError(output)
    return result


# 電池の満充電の電圧、電池の中の抵抗、線（1 セルで約 5cm）のコイル。3S（きびしい方）で計算する。2S なら 8.4、0.08、120
BATTERY_V = 12.6
BATTERY_OHM = 0.12
BATTERY_WIRE_NH = 180
BATTERY = f"Vb bat0 0 {BATTERY_V}\nRb bat0 bat1 {BATTERY_OHM}\nLb bat1 bat {BATTERY_WIRE_NH}n\n"


def motor(current_a, edge_ns, loop_nh, small_uf, near_uf, bulk_uf):
    """モーターの IC が current_a を edge_ns で切り替えたときの、IC の電源の足の電圧。"""
    circuit = BATTERY
    circuit += "Rq bat vbat 0.018\n"                                     # 電源スイッチの MOSFET と銅
    circuit += capacitor("bulk", "vbat", f"{bulk_uf}u", 1.2, 0.004)      # C1（47µF、減って約 20µF）
    circuit += "Lw vbat near 3n\nRw vbat near 0.004\n"                   # C1 から IC のそばまでの面
    circuit += capacitor("near", "near", f"{near_uf}u", 0.6, 0.005)      # C8（10µF、減って約 4µF）
    circuit += capacitor("small", "near", f"{small_uf}u", 0.4, 0.02)     # C9（0.1µF、減って約 0.07µF）
    circuit += f"Lloop near pin {loop_nh}n\nRloop near pin 20\n"
    circuit += "Cpin pin 0 300p\n"                                       # IC の中のトランジスタの容量
    circuit += f"Im pin 0 PULSE(0 {current_a} 100u {edge_ns}n {edge_ns}n 5u 10u)\n"
    return run("motor", circuit, "1n 160u 100u 1n", {
        "top": "MAX v(pin) from=140u to=160u", "bottom": "MIN v(pin) from=140u to=160u",
        "bus_top": "MAX v(vbat) from=140u to=160u", "bus_bottom": "MIN v(vbat) from=140u to=160u"})


def infrared(bulk_uf, bead):
    """赤外 LED のパルス（155mA × 2 個）で、LED の電源と 3V3A がどれだけゆれるか。"""
    circuit = "Vr src 0 3.3\nRr src reg 0.01\nLr reg main 30n\n"         # 3.3V の電源 IC
    circuit += capacitor("out", "main", "24u", 0.4, 0.003)               # C4・C5
    if bead:
        for name, node in (("fa", "ana"), ("fl", "led")):
            circuit += f"R{name} main {name}x 0.3\nL{name} {name}x {node} 0.4u\nR{name}p {name}x {node} 220\n"
    else:
        circuit += "Rfa main ana 0.02\nRfl main led 0.02\n"
    circuit += capacitor("led", "led", f"{bulk_uf}u", 1.2, 0.004)
    circuit += capacitor("ana", "ana", "1.4u", 0.5, 0.01)
    circuit += "Ia ana 0 6m\nIl led 0 PULSE(0 0.31 1m 200n 200n 50u 100u)\n"
    return run("infrared", circuit, "50n 1.5m 1m 50n", {
        "led": "PP v(led) from=1m to=1.5m", "ana": "PP v(ana) from=1m to=1.5m",
        "ana_sample": "FIND v(ana) AT=1.045m", "ana_dark": "FIND v(ana) AT=1.095m"})


def battery_plug():
    """スイッチが切れているときに電池をさす。C2 だけが急に充電される。"""
    circuit = f"Vb bat0 0 PULSE(0 {BATTERY_V} 1u 10n 10n 1 2)\nRb bat0 bat1 {BATTERY_OHM}\nLb bat1 bat {BATTERY_WIRE_NH}n\nRk bat 0 1meg\n"
    circuit += capacitor("two", "bat", "20u", 1.2, 0.004)
    return run("plug", circuit, "10n 100u", {"top": "MAX v(bat)", "amp": "MAX i(Lb)"})


def switch_on():
    """電源スイッチを入れる。Q1 が開いて、奥のコンデンサ全部が充電される。"""
    circuit = BATTERY + capacitor("two", "bat", "20u", 1.2, 0.004)
    circuit += ".model pm PMOS(VTO=-1.8 KP=30 LEVEL=1)\n"
    circuit += "Mq drain gate bat bat pm L=1u W=1u\nVd drain vbat 0\n"
    circuit += "Cgs gate bat 2.5n\nCgd gate drain 0.3n\nR1 bat gate 10k\nR2 gate sw 1k\n"
    circuit += "Ssw sw 0 ctl 0 sm\nVc ctl 0 PULSE(0 1 20u 100n 100n 1 2)\n.model sm SW(VT=0.5 VH=0.1 RON=0.1 ROFF=100meg)\n"
    circuit += capacitor("rest", "vbat", "45u", 0.4, 0.002) + "Rl vbat 0 1k\n"
    return run("switch", circuit, "10n 200u", {"top": "MAX v(vbat)", "amp": "MAX i(Vd)", "low": "MIN v(bat)"})


def main():
    print(f"1. モーターの IC の電源の足（{BATTERY_V}V の電池、2.5A の切り替わり。こわれる電圧は 16V）")
    cases = [("今の基板（電池の面の輪 1.6nH、10ns）", 10, 1.6, 0.07, 4, 20), ("切り替わりがもっと速い（5ns）", 5, 1.6, 0.07, 4, 20),
             ("輪が 2 倍長かったら（3.2nH）", 10, 3.2, 0.07, 4, 20), ("IC のそばを 2 個（10µF × 2）にしたら", 10, 1.6, 0.07, 8, 20),
             ("0.1µF がなかったら", 10, 1.6, 0.001, 4, 20), ("奥の 47µF がもう 1 個あったら", 10, 1.6, 0.07, 4, 40)]
    for text, edge, loop, small, near, bulk in cases:
        r = motor(2.5, edge, loop, small, near, bulk)
        print(f"  {text:26s} IC の足 {r['bottom']:.2f}〜{r['top']:.2f}V、電池の面 {r['bus_bottom']:.2f}〜{r['bus_top']:.2f}V")
    print("2. 赤外 LED のパルス（155mA × 2 個。50µs 点灯）")
    for text, bulk, bead in (("今の基板（47µF × 2、フェライトあり）", 60, True), ("フェライトなし", 60, False), ("47µF を 1 個ずつ減らしたら", 30, True)):
        r = infrared(bulk, bead)
        print(f"  {text:22s} LED の電源 {r['led'] * 1000:.0f}mV、3V3A {r['ana'] * 1000:.1f}mV"
              f"（測る瞬間の点灯と消灯の差 {(r['ana_sample'] - r['ana_dark']) * 1000:+.2f}mV）")
    r = battery_plug()
    print(f"3. 電池をさした瞬間：最大 {r['top']:.1f}V（MOSFET の限界 30V、C2 の限界 25V）、電流 {r['amp']:.0f}A")
    r = switch_on()
    print(f"   スイッチを入れた瞬間：奥の電池の面は最大 {r['top']:.1f}V（モーターの IC の限界 16V）、MOSFET の電流 {r['amp']:.0f}A")


if __name__ == "__main__":
    main()
