"""KiCad の基板から、銅の形（層・ネット・多角形）とパッド・ビアの位置を copper.json に書き出す。

ノイズの計算（crosstalk.py・ground_shift.py）が読むファイルを作る、最初の手順。
使い方:  python3 export_copper.py [基板のファイル]   （KiCad 10 に付いている Python で走らせる）
書かなければ、メイン基板を読む。座標は基板の mm（KiCad の座標から 100 を引いた値）。
"""
import json
import sys
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
MAIN_BOARD = HERE.parents[1] / "kicad" / "TORANEKO.Mk4" / "TORANEKO.Mk4.kicad_pcb"
LAYERS = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
ROUND_ERROR = pcbnew.FromMM(0.005)   # 丸い角を直線で表すときの、ずれの上限


def to_mm(value):
    return round(pcbnew.ToMM(value) - 100, 4)


def polygons(poly_set):
    """KiCad の多角形の集まりを、点の列のリストにする。"""
    result = []
    for i in range(poly_set.OutlineCount()):
        outline = poly_set.Outline(i)
        points = []
        for j in range(outline.PointCount()):
            point = outline.CPoint(j)
            points.append([to_mm(point.x), to_mm(point.y)])
        result.append(points)
    return result


def main():
    board_path = MAIN_BOARD
    if len(sys.argv) > 1:
        board_path = Path(sys.argv[1])
    board = pcbnew.LoadBoard(str(board_path))

    shapes = []
    vias = []
    pads = []
    for layer_name in LAYERS:
        layer = board.GetLayerID(layer_name)
        for zone in board.Zones():
            if zone.IsOnLayer(layer):
                for points in polygons(zone.GetFilledPolysList(layer)):
                    shapes.append({"layer": layer_name, "net": zone.GetNetname(), "kind": "zone", "points": points})
        for item in board.GetTracks():
            if item.IsOnLayer(layer):
                poly_set = pcbnew.SHAPE_POLY_SET()
                item.TransformShapeToPolygon(poly_set, layer, 0, ROUND_ERROR, pcbnew.ERROR_INSIDE)
                for points in polygons(poly_set):
                    shapes.append({"layer": layer_name, "net": item.GetNetname(), "kind": "track", "points": points})
        for footprint in board.GetFootprints():
            for pad in footprint.Pads():
                if pad.IsOnLayer(layer):
                    poly_set = pcbnew.SHAPE_POLY_SET()
                    pad.TransformShapeToPolygon(poly_set, layer, 0, ROUND_ERROR, pcbnew.ERROR_INSIDE)
                    for points in polygons(poly_set):
                        shapes.append({"layer": layer_name, "net": pad.GetNetname(), "kind": "pad", "points": points})

    for item in board.GetTracks():
        if item.Type() == pcbnew.PCB_VIA_T:
            position = item.GetPosition()
            vias.append({"net": item.GetNetname(), "x": to_mm(position.x), "y": to_mm(position.y),
                         "hole": pcbnew.ToMM(item.GetDrillValue())})
    for footprint in board.GetFootprints():
        for pad in footprint.Pads():
            position = pad.GetPosition()
            x = to_mm(position.x)
            y = to_mm(position.y)
            side = "F.Cu"
            if not pad.IsOnLayer(pcbnew.F_Cu):
                side = "B.Cu"
            pads.append({"name": footprint.GetReference() + "." + pad.GetNumber(), "net": pad.GetNetname(),
                         "x": x, "y": y, "side": side})
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
                vias.append({"net": pad.GetNetname(), "x": x, "y": y, "hole": pcbnew.ToMM(pad.GetDrillSize().x)})

    with open(HERE / "copper.json", "w", encoding="utf-8") as file:
        json.dump({"shapes": shapes, "vias": vias, "pads": pads}, file)
    print(f"形 {len(shapes)} 個、ビア {len(vias)} 個、パッド {len(pads)} 個を copper.json に書いた")


main()
