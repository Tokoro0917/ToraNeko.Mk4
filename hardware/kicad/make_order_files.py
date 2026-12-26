"""JLCPCB に頼むときに画面へ上げるファイルを作る。注文はしない。

使い方:  python3 hardware/kicad/make_order_files.py   （KiCad 10 に付いている Python で走らせる）
先に make_panel.py を走らせて、小さい基板のシートを作っておく。

order/ の中に、メイン基板・厚さ 0.8mm のシート・厚さ 0.6mm のシートの、それぞれ 3 つを作る。

- 名前_gerber.zip … 基板を作るためのファイル（ガーバーと、穴の位置）
- 名前_bom.csv    … JLCPCB に載せてもらう部品の表（表の面だけ）
- 名前_cpl.csv    … その部品の位置と向き

自分ではんだ付けする部品は order/hand_solder.csv にまとめる。もとの基板は書きかえない。
"""
import csv
import shutil
import subprocess
import tempfile
import zipfile
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
ORDER = HERE / "order"

# (出すファイルの名前, もとの基板, 銅の層の数)
BOARDS = [
    ("main", HERE / "TORANEKO.Mk4" / "TORANEKO.Mk4.kicad_pcb", 4),
    ("panel_08mm", ORDER / "panel_08mm.kicad_pcb", 2),
    ("panel_06mm", ORDER / "panel_06mm.kicad_pcb", 2),
]

# 表の面にあるが、自分で買ってはんだ付けする部品（LCSC の番号: わけ）
# NCR321PASX は JLCPCB の在庫が 0。2026-12-26 に作者が決めた：「自分で買う」
BUY_BY_MYSELF = {"C3190647": "自分で買う（JLCPCB の在庫が 0）"}

# JLCPCB の部品の図と KiCad の足の形で、「0 度」の向きがちがう部品（LCSC の番号: KiCad の角度に足す角度）
# 2026-12-26 に、JLCPCB の部品データ（EasyEDA）の足の位置と重ねて、いちばん合う角度を求めた。ここにない部品は、足さなくてよい
ROTATION_OFFSET_DEG = {
    "C2867884": 270,   # TLV9062（オペアンプ）
    "C6051860": 270,   # INA241A3（電流センサ）
    "C784817": 180,    # LSM6DSR（IMU）
    "C2900304": 180,   # SFH 4045N（赤外 LED）
    "C5439043": 270,   # MP8859（ファンの電源）
    "C3178291": 90,    # VL53L4CD（ToF）
    "C962063": 270,    # AS5047P（エンコーダ）
}

COPPER_LAYERS = {2: "F.Cu,B.Cu", 4: "F.Cu,In1.Cu,In2.Cu,B.Cu"}
OTHER_LAYERS = "F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts"


def run(command):
    """KiCad の命令を走らせる。失敗したら、わけを出して止める。"""
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        print(result.stdout)
        print(result.stderr)
        raise SystemExit("失敗：" + " ".join(command))


def make_gerber(name, board_path, layer_count):
    """ガーバーと穴のファイルを作り、1 つの zip にまとめる。"""
    with tempfile.TemporaryDirectory() as folder_name:
        work = Path(folder_name)
        # KiCad が基板を保存し直すことがあるので、写しを使う
        copy = work / (name + ".kicad_pcb")
        shutil.copy(board_path, copy)
        shutil.copy(board_path.with_suffix(".kicad_pro"), work / (name + ".kicad_pro"))
        shutil.copy(board_path.with_suffix(".kicad_dru"), work / (name + ".kicad_dru"))
        out = work / "out"
        out.mkdir()
        layers = COPPER_LAYERS[layer_count] + "," + OTHER_LAYERS
        run(["kicad-cli", "pcb", "export", "gerbers", "--layers", layers,
             "--subtract-soldermask", "--output", str(out) + "/", str(copy)])
        run(["kicad-cli", "pcb", "export", "drill", "--format", "excellon", "--excellon-units", "mm",
             "--excellon-separate-th", "--output", str(out) + "/", str(copy)])
        zip_path = ORDER / (name + "_gerber.zip")
        with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as archive:
            for file in sorted(out.iterdir()):
                archive.write(file, file.name)


def field(footprint, name):
    """部品に書いてある項目（LCSC・型番など）。なければ空の文字。"""
    if footprint.HasField(name):
        return footprint.GetField(name).GetText()
    return ""


def why_by_hand(footprint):
    """自分ではんだ付けする部品なら、そのわけ。JLCPCB に載せてもらうなら空の文字。"""
    if footprint.IsFlipped():
        return "裏の面"
    if field(footprint, "LCSC") == "":
        return "JLCPCB にない"
    if field(footprint, "LCSC") in BUY_BY_MYSELF:
        return BUY_BY_MYSELF[field(footprint, "LCSC")]
    for pad in footprint.Pads():
        if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
            return "穴に足を通す部品"
    return ""


def jlc_rotation(footprint):
    """JLCPCB に渡す部品の角度（0 以上 360 未満）。向きの決まりがちがう部品は、その分を足す。"""
    angle_deg = footprint.GetOrientationDegrees()
    lcsc = field(footprint, "LCSC")
    if lcsc in ROTATION_OFFSET_DEG:
        angle_deg = angle_deg + ROTATION_OFFSET_DEG[lcsc]
    if angle_deg < 0:
        angle_deg = angle_deg + 360
    if angle_deg >= 360:
        angle_deg = angle_deg - 360
    return angle_deg


def make_parts_files(name, board_path):
    """部品の表と、部品の位置の表を作る。自分ではんだ付けする部品の一覧を返す。"""
    board = pcbnew.LoadBoard(str(board_path))
    lines = {}
    positions = []
    by_hand = []
    for footprint in sorted(board.GetFootprints(), key=lambda part: part.GetReference()):
        # 線やほかの基板をはんだ付けするだけのパッドには、買う部品がない
        if footprint.IsExcludedFromPosFiles() and field(footprint, "型番") == "":
            continue
        reference = footprint.GetReference()
        value = footprint.GetValue()
        lcsc = field(footprint, "LCSC")
        reason = why_by_hand(footprint)
        if reason != "":
            by_hand.append([name, reference, value, field(footprint, "型番"), lcsc, reason])
            continue

        # 同じ部品（同じ LCSC の番号）は 1 行にまとめる
        if lcsc not in lines:
            lines[lcsc] = {"value": value, "footprint": footprint.GetFPIDAsString().split(":")[-1], "references": []}
        lines[lcsc]["references"].append(reference)

        # 位置は、ガーバーと同じく上が ＋ の座標
        position = footprint.GetPosition()
        x_mm = pcbnew.ToMM(position.x)
        y_mm = -pcbnew.ToMM(position.y)
        positions.append([reference, f"{x_mm:.4f}mm", f"{y_mm:.4f}mm", "Top", f"{jlc_rotation(footprint):.0f}"])

    with open(ORDER / (name + "_bom.csv"), "w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for lcsc, line in lines.items():
            writer.writerow([line["value"], ",".join(line["references"]), line["footprint"], lcsc])
    with open(ORDER / (name + "_cpl.csv"), "w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        writer.writerows(positions)
    print(f"{name}：載せてもらう部品 {len(lines)} 種類 {len(positions)} 個、自分ではんだ付け {len(by_hand)} 個")
    return by_hand


def main():
    by_hand = []
    for name, board_path, layer_count in BOARDS:
        make_gerber(name, board_path, layer_count)
        by_hand += make_parts_files(name, board_path)
    with open(ORDER / "hand_solder.csv", "w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow(["基板", "部品", "値", "型番", "LCSC", "わけ"])
        writer.writerows(by_hand)


if __name__ == "__main__":
    main()
