"""メイン基板の回路図（KiCad）のつながりが、線を引いた試し図（board_sketch/main_board_4layer.py）と同じかを確かめる。

使い方（リポジトリの一番上で。KiCad と、cadquery・matplotlib・shapely が必要）:
  python3 hardware/kicad/check_schematic.py

すること:
  1. kicad-cli で、回路図からネットリスト（どの足とどの足がつながっているかの表）を書き出す
  2. 回路図の足の名前を、試し図の足の名前に直す。部品の「試し図」という欄に、試し図での名前が書いてある
  3. 1 本ずつ、つながっている足の組が同じかをくらべる
"""
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCHEMATIC = HERE / "TORANEKO.Mk4" / "TORANEKO.Mk4.kicad_sch"
sys.path.append(str(HERE.parent / "mk4" / "board_sketch"))
import main_board_4layer as sketch   # noqa: E402

# 回路図では 1 つの部品、試し図では 1 枚ずつのパッドになっているもの：回路図の足の番号 → 試し図の足
PADS = {
    "電池": {"1": "電池＋.1", "2": "電池中1.1", "3": "電池中2.1", "4": "電池−.1"},
    "左線": {"1": "左線A.1", "2": "左線B.1"},
    "右線": {"1": "右線A.1", "2": "右線B.1"},
    "立": {"1": "立:電池.1", "2": "立:GND右.1", "3": "立:EN.1", "4": "立:SCL.1", "5": "立:SDA.1",
           "6": "立:GND左.1", "7": "立:GND裏.1", "8": "立:NC右.1", "9": "立:NC左.1"},
    "無線": {"1": "無線:GND左.1", "2": "無線:3.3V.1", "3": "無線:RX.1", "4": "無線:TX.1", "5": "無線:RST.1",
             "6": "無線:GND右.1", "7": "無線:NC左.1", "8": "無線:NC右.1"},
    # 足の名前の付け方がちがうもの
    "Q1": {"1": "Q1.S1", "2": "Q1.S2", "3": "Q1.S3", "4": "Q1.G", "5": "Q1.D"},
    "D横左": {"1": "D横左.K", "2": "D横左.A"},
    "D横右": {"1": "D横右.K", "2": "D横右.A"},
    "P横左": {"1": "P横左.K", "2": "P横左.A"},
    "P横右": {"1": "P横右.K", "2": "P横右.A"},
    "U1": {"69": "U1.EP"},
    "U3": {"9": "U3.EP"},
}
# 表示 LED は、回路図では 1 がカソード（KiCad の決まり）、試し図では 1 がアノード
for number in range(1, 8):
    PADS["L" + str(number)] = {"1": "L" + str(number) + ".2", "2": "L" + str(number) + ".1"}


def sketch_pin(sketch_name, pin_number):
    """回路図の足を、試し図の足の名前に直す。"""
    if sketch_name in PADS:
        if pin_number in PADS[sketch_name]:
            return PADS[sketch_name][pin_number]
    return sketch_name + "." + pin_number


def read_schematic():
    """回路図を読む。返すもの：ネットの名前 → 足の集まり、試し図の名前が書いていない部品の一覧。"""
    with tempfile.TemporaryDirectory() as folder:
        netlist_path = Path(folder) / "netlist.xml"
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml",
                        str(SCHEMATIC), "-o", str(netlist_path)], check=True, capture_output=True)
        root = ET.parse(netlist_path).getroot()

    sketch_names = {}
    no_name = []
    for part in root.iter("comp"):
        name = None
        for field in part.iter("field"):
            if field.get("name") == "試し図":
                name = field.text
        if name is None:
            no_name.append(part.get("ref"))
        sketch_names[part.get("ref")] = name

    nets = {}
    for net in root.iter("net"):
        pins = set()
        for node in net.iter("node"):
            name = sketch_names[node.get("ref")]
            if name is not None:
                pins.add(sketch_pin(name, node.get("pin")))
        nets[net.get("name")] = pins
    return nets, no_name


def main():
    schematic_nets, no_name = read_schematic()
    mistakes = 0

    for ref in no_name:
        print("  「試し図」の欄がない部品：" + ref)
        mistakes = mistakes + 1

    # 試し図の足ごとに、回路図のどのネットにあるかを調べておく
    net_of_pin = {}
    for net_name, pins in schematic_nets.items():
        for pin in pins:
            net_of_pin[pin] = net_name

    # 試し図のネットを 1 本ずつくらべる
    used_pins = set()
    for net_name, members in sketch.NETS.items():
        wanted = set(members)
        used_pins.update(wanted)
        first_pin = members[0]
        if first_pin not in net_of_pin:
            print("  " + net_name + "：回路図に足がない " + first_pin)
            mistakes = mistakes + 1
            continue
        found = schematic_nets[net_of_pin[first_pin]]
        if found != wanted:
            print("  " + net_name + "：回路図に足りない足 " + str(sorted(wanted - found))
                  + "、回路図だけにある足 " + str(sorted(found - wanted)))
            mistakes = mistakes + 1

    # 試し図でつないでいない足が、回路図でほかの足とつながっていないか
    for net_name, pins in schematic_nets.items():
        if len(pins) >= 2 and not (pins & used_pins):
            print("  試し図にないつながり：" + net_name + " " + str(sorted(pins)))
            mistakes = mistakes + 1

    print("くらべたネット " + str(len(sketch.NETS)) + " 本、ちがい " + str(mistakes) + " 個")
    if mistakes > 0:
        sys.exit(1)


if __name__ == "__main__":
    main()
