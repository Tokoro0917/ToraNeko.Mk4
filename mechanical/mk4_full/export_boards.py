"""KiCad の基板 5 枚から、3D に使うデータを取り出す。

使い方:  python3 export_boards.py   （KiCad 10 に付いている Python で動かす。ふつうの Python では pcbnew がなくて動かない）
出力:    build/boards.json          … 部品 1 つずつの、位置・向き・表か裏か
         build/<基板の名前>.step     … 板の形（外形と穴）
         build/<基板の名前>_<層>.svg … 銅・レジストの窓・シルクの絵（ページの基板の模様に使う）

【座標】KiCad の (100, 100) を 0 とする。x は右、y は下（メイン基板では、機体の後ろ）。
"""
import json
import subprocess
from pathlib import Path

import pcbnew

OUT = Path(__file__).resolve().parent / "build"
KICAD = Path(__file__).resolve().parent.parent.parent / "hardware" / "kicad"
STOCK_LIBRARY = Path("/usr/share/kicad/footprints")   # KiCad に付いてくる足の形

BOARDS = ["TORANEKO.Mk4", "TORANEKO.Mk4_FanPower", "TORANEKO.Mk4_BLE", "TORANEKO.Mk4_ToF", "TORANEKO.Mk4_Encoder"]
ORIGIN_MM = 100.0
PAD_MATCH_MM = 0.02      # もとの足の形を動かした位置と、基板のパッドの位置が、これより離れたらまちがい


def to_mm(point):
    """KiCad の点を、(100, 100) を 0 とした mm にする。"""
    return pcbnew.ToMM(point.x) - ORIGIN_MM, pcbnew.ToMM(point.y) - ORIGIN_MM


def library_pads(board_name, footprint):
    """足の形のファイルを読んで、部品を置く前のパッド（番号・x・y・幅・高さ）を返す。ファイルがなければ空の一覧。"""
    library = str(footprint.GetFPID().GetLibNickname())
    name = str(footprint.GetFPID().GetLibItemName())
    folder = KICAD / board_name / (library + ".pretty")
    if not folder.exists():
        folder = STOCK_LIBRARY / (library + ".pretty")
    if not folder.exists():
        return []
    original = pcbnew.FootprintLoad(str(folder), name)
    if original is None:
        return []
    pads = []
    for pad in original.Pads():
        box = pad.GetBoundingBox()   # パッドを囲む四角（90° 回ったパッドでも、見たままの幅になる）
        pads.append((pad.GetNumber(), pcbnew.ToMM(pad.GetPosition().x), pcbnew.ToMM(pad.GetPosition().y),
                     pcbnew.ToMM(box.GetWidth()), pcbnew.ToMM(box.GetHeight())))
    return pads


def placed_position(x, y, footprint):
    """もとの足の形の点 (x, y) が、基板のどこに来るか。3D でも同じやり方で動かすので、ここで正しさを確かめておく。
    裏の部品は、横の軸のまわりに裏返す（y の符号が変わる）。そのあと、向きのぶんだけ左へ回す"""
    if footprint.IsFlipped():
        y = -y
    angle = pcbnew.EDA_ANGLE(footprint.GetOrientationDegrees(), pcbnew.DEGREES_T)
    center_x, center_y = to_mm(footprint.GetPosition())
    # KiCad は y が下向きなので、左へ回す式の符号が、数学の本と少しちがう
    moved_x = center_x + x * angle.Cos() + y * angle.Sin()
    moved_y = center_y - x * angle.Sin() + y * angle.Cos()
    return moved_x, moved_y


def check_footprint(board_name, footprint):
    """部品の全部のパッドが、もとの足の形を動かした位置と合うかを見る。合わない数を返す。"""
    actual = []
    for pad in footprint.Pads():
        x, y = to_mm(pad.GetPosition())
        actual.append((pad.GetNumber(), x, y))
    wrong = 0
    for number, x, y, _width, _height in library_pads(board_name, footprint):
        moved_x, moved_y = placed_position(x, y, footprint)
        found = False
        for other_number, other_x, other_y in actual:
            if other_number == number and abs(other_x - moved_x) < PAD_MATCH_MM and abs(other_y - moved_y) < PAD_MATCH_MM:
                found = True
        if not found:
            print(f"  合わない：{board_name} {footprint.GetReference()} の {number} 番")
            wrong = wrong + 1
    return wrong


def read_board(board_name):
    """基板 1 枚を読んで、部品の一覧と板の厚さを返す。"""
    board = pcbnew.LoadBoard(str(KICAD / board_name / (board_name + ".kicad_pcb")))
    parts = []
    wrong = 0
    for footprint in board.GetFootprints():
        x, y = to_mm(footprint.GetPosition())
        side = "表"
        if footprint.IsFlipped():
            side = "裏"
        parts.append({"ref": footprint.GetReference(), "value": footprint.GetValue(),
                      "footprint": str(footprint.GetFPID().GetLibItemName()),
                      "x": x, "y": y, "rot": footprint.GetOrientationDegrees(), "side": side,
                      "pads": library_pads(board_name, footprint)})
        wrong = wrong + check_footprint(board_name, footprint)
    thickness = pcbnew.ToMM(board.GetDesignSettings().GetBoardThickness())
    print(f"{board_name}：部品 {len(parts)} 個、位置の合わないパッド {wrong} 個、厚さ {thickness}mm")
    return {"parts": parts, "thickness": thickness}


def export_step(board_name):
    """板の形を STEP で書き出す（部品は入れない）。"""
    subprocess.run(["kicad-cli", "pcb", "export", "step", "--board-only", "--force", "--user-origin", "100x100mm",
                    "-o", str(OUT / (board_name + ".step")), str(KICAD / board_name / (board_name + ".kicad_pcb"))],
                   check=True, capture_output=True)


def export_layer(board_name, layer):
    """1 つの層を、白黒の絵（SVG）で書き出す。"""
    subprocess.run(["kicad-cli", "pcb", "export", "svg", "--mode-single", "--black-and-white", "--exclude-drawing-sheet",
                    "--page-size-mode", "2", "--drill-shape-opt", "0", "--layers", layer,
                    "-o", str(OUT / f"{board_name}_{layer}.svg"), str(KICAD / board_name / (board_name + ".kicad_pcb"))],
                   check=True, capture_output=True)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    boards = {}
    for board_name in BOARDS:
        boards[board_name] = read_board(board_name)
        export_step(board_name)
        for layer in ["F.Cu", "B.Cu", "F.Mask", "B.Mask", "F.SilkS", "B.SilkS"]:
            export_layer(board_name, layer)
    (OUT / "boards.json").write_text(json.dumps(boards, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"出力: {OUT}")
