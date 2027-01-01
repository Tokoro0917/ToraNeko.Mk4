"""小さい基板を、JLCPCB に頼むための 1 枚のシート（パネル）に並べる。

使い方:  python3 hardware/kicad/make_panel.py   （KiCad 10 に付いている Python で走らせる）

小さい基板は 6mm ほどしかなく、1 枚ずつでは頼めない。そこで、70 × 70mm の板の中に窓をあけて、
細い橋（タブ）でつないだまま作ってもらい、届いたら折って外す。1 シートが、機体 1 台ぶん。

- order/panel_08mm.kicad_pcb … 厚さ 0.8mm。ファンの電源 1 枚と BLE 1 枚
- order/panel_06mm.kicad_pcb … 厚さ 0.6mm。ToF 1 枚とエンコーダ 2 枚

もとの基板を直したら、これを走らせて作り直す（もとの基板は書きかえない）。
"""
import math
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
ORDER = HERE / "order"

# もとの基板は、KiCad の画面の (100, 100) を左上にして描いてある
SOURCE_ORIGIN_MM = 100.0

PANEL_MM = 70.0          # シートの縦と横。JLCPCB の実装（Standard）は 70mm 以上が要る
GAP_MM = 2.0             # 基板のまわりにあける溝の幅
TAB_MM = 3.0             # 橋の幅。穴 3 つのあいだと両わきに、合わせて 1.5mm の板が残る（2.0mm では 0.5mm しか残らず弱い）
BITE_HOLE_MM = 0.5       # 折りやすくするための穴（ミシン目）
BITE_PITCH_MM = 0.75
CORNER_STEP_DEG = 9      # 角の丸みを、短い線に分けるときの細かさ

# 並べる基板。
#   folder：もとの基板、mark：部品の名前の後ろに付ける文字、x・y：シートの中での左上の位置
#   width・height・top_radius・bottom_radius：外形、edge：縁から銅まで
#   tabs：橋の場所。("左", y) か ("右", y) か ("下", x)。上の縁は、はんだ付けのパッドがあるので橋を付けない
FAN = {"folder": "TORANEKO.Mk4_FanPower", "mark": "A", "x": 27.6, "y": 20.0,
       "width": 14.8, "height": 7.5, "top_radius": 0.2, "bottom_radius": 0.9, "edge": 0.3,
       "tabs": [("左", 4.5), ("右", 4.5)]}
BLE = {"folder": "TORANEKO.Mk4_BLE", "mark": "B", "x": 29.25, "y": 42.0,
       "width": 11.5, "height": 5.35, "top_radius": 0.2, "bottom_radius": 0.9, "edge": 0.2,
       "tabs": [("左", 2.9), ("右", 2.9)]}
TOF = {"folder": "TORANEKO.Mk4_ToF", "mark": "A", "x": 31.9, "y": 20.0,
       "width": 6.2, "height": 3.0, "top_radius": 0.2, "bottom_radius": 1.2, "edge": 0.2,
       "tabs": [("下", 3.1)]}
ENCODER_1 = {"folder": "TORANEKO.Mk4_Encoder", "mark": "B", "x": 22.0, "y": 40.0,
             "width": 6.0, "height": 7.29, "top_radius": 0.2, "bottom_radius": 0.8, "edge": 0.2,
             "tabs": [("左", 3.2), ("右", 3.2)]}
ENCODER_2 = dict(ENCODER_1)
ENCODER_2["mark"] = "C"
ENCODER_2["x"] = 42.0


def mm(value):
    return pcbnew.FromMM(float(value))


def point(x, y):
    """シートの中の位置 [mm] を、KiCad の位置に直す。"""
    return pcbnew.VECTOR2I(mm(x), mm(y))


def rectangle(x0, y0, x1, y1):
    """四角の図形。足したり引いたりできる形（SHAPE_POLY_SET）で返す。"""
    shape = pcbnew.SHAPE_POLY_SET()
    shape.NewOutline()
    shape.Append(point(x0, y0))
    shape.Append(point(x1, y0))
    shape.Append(point(x1, y1))
    shape.Append(point(x0, y1))
    return shape


def add_corner(shape, center_x, center_y, radius, start_deg):
    """角の丸みを、短い線の集まりにして足す。"""
    for angle_deg in range(start_deg, start_deg + 91, CORNER_STEP_DEG):
        angle = math.radians(angle_deg)
        shape.Append(point(center_x + radius * math.cos(angle), center_y + radius * math.sin(angle)))


def board_shape(item):
    """小さい基板 1 枚の外形。"""
    x0 = item["x"]
    y0 = item["y"]
    x1 = x0 + item["width"]
    y1 = y0 + item["height"]
    top = item["top_radius"]
    bottom = item["bottom_radius"]
    shape = pcbnew.SHAPE_POLY_SET()
    shape.NewOutline()
    add_corner(shape, x0 + top, y0 + top, top, 180)
    add_corner(shape, x1 - top, y0 + top, top, 270)
    add_corner(shape, x1 - bottom, y1 - bottom, bottom, 0)
    add_corner(shape, x0 + bottom, y1 - bottom, bottom, 90)
    return shape


def tab_shape(item, tab):
    """橋 1 つの形。基板の縁から、溝の向こうまで。"""
    side, position = tab
    x0 = item["x"]
    y0 = item["y"]
    x1 = x0 + item["width"]
    y1 = y0 + item["height"]
    half = TAB_MM / 2
    if side == "左":
        return rectangle(x0 - GAP_MM - 0.1, y0 + position - half, x0 + 0.05, y0 + position + half)
    if side == "右":
        return rectangle(x1 - 0.05, y0 + position - half, x1 + GAP_MM + 0.1, y0 + position + half)
    return rectangle(x0 + position - half, y1 - 0.05, x0 + position + half, y1 + GAP_MM + 0.1)


def add_hole(panel, x, y, diameter_mm, name):
    """銅のない穴を 1 つあける。"""
    footprint = pcbnew.FOOTPRINT(panel)
    footprint.SetReference(name)
    footprint.Reference().SetVisible(False)
    footprint.Value().SetVisible(False)
    footprint.SetAttributes(pcbnew.FP_EXCLUDE_FROM_BOM + pcbnew.FP_EXCLUDE_FROM_POS_FILES + pcbnew.FP_BOARD_ONLY)
    pad = pcbnew.PAD(footprint)
    pad.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
    pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    pad.SetSize(pcbnew.VECTOR2I(mm(diameter_mm), mm(diameter_mm)))
    pad.SetDrillSize(pcbnew.VECTOR2I(mm(diameter_mm), mm(diameter_mm)))
    pad.SetLayerSet(pad.UnplatedHoleMask())
    footprint.Add(pad)
    footprint.SetPosition(point(x, y))
    panel.Add(footprint)


def add_tab_holes(panel, item, tab, number):
    """橋の根元に、穴を 3 つ並べる。穴は基板のすぐ外に置き、折ったあとが基板の側に出ないようにする。"""
    side, position = tab
    outside = BITE_HOLE_MM / 2 + 0.05
    for i in (-1, 0, 1):
        along = position + i * BITE_PITCH_MM
        x = item["x"] + along
        y = item["y"] + item["height"] + outside
        if side == "左":
            x = item["x"] - outside
            y = item["y"] + along
        if side == "右":
            x = item["x"] + item["width"] + outside
            y = item["y"] + along
        add_hole(panel, x, y, BITE_HOLE_MM, f"MB{number}{i + 2}")


def add_fiducial(panel, x, y, name):
    """実装の機械が位置を合わせるための丸い印（銅 1mm、まわりのレジストなし 2mm）。"""
    footprint = pcbnew.FOOTPRINT(panel)
    footprint.SetReference(name)
    footprint.Reference().SetVisible(False)
    footprint.Value().SetVisible(False)
    footprint.SetAttributes(pcbnew.FP_EXCLUDE_FROM_BOM + pcbnew.FP_EXCLUDE_FROM_POS_FILES + pcbnew.FP_BOARD_ONLY)
    pad = pcbnew.PAD(footprint)
    pad.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    pad.SetSize(pcbnew.VECTOR2I(mm(1.0), mm(1.0)))
    layers = pcbnew.LSET()
    layers.AddLayer(pcbnew.F_Cu)
    layers.AddLayer(pcbnew.F_Mask)
    pad.SetLayerSet(layers)
    pad.SetLocalSolderMaskMargin(mm(0.5))
    pad.SetLocalClearance(mm(0.6))
    footprint.Add(pad)
    footprint.SetPosition(point(x, y))
    panel.Add(footprint)


def draw_outline(panel, shape):
    """図形の線（外側と、窓の内側）を、外形の層に描く。"""
    for i in range(shape.OutlineCount()):
        chains = [shape.Outline(i)]
        for hole in range(shape.HoleCount(i)):
            chains.append(shape.Hole(i, hole))
        for chain in chains:
            count = chain.PointCount()
            for number in range(count):
                following = number + 1
                if following >= count:
                    following = 0
                line = pcbnew.PCB_SHAPE(panel)
                line.SetShape(pcbnew.SHAPE_T_SEGMENT)
                line.SetLayer(pcbnew.Edge_Cuts)
                line.SetWidth(mm(0.05))
                line.SetStart(pcbnew.VECTOR2I(chain.CPoint(number)))
                line.SetEnd(pcbnew.VECTOR2I(chain.CPoint(following)))
                panel.Add(line)


def trim_zone(zone, item):
    """GND の面の形を、基板の縁より内側だけにする。こうしないと、橋の上まで銅がのびてしまう。"""
    edge = item["edge"]
    inside = rectangle(item["x"] + edge, item["y"] + edge,
                       item["x"] + item["width"] - edge, item["y"] + item["height"] - edge)
    outline = zone.Outline()
    outline.BooleanIntersection(inside)


def copy_board(panel, item):
    """もとの基板の部品・線・ビア・面を、シートへ写す。信号の名前には、基板ごとの文字を付けて分ける。"""
    folder = item["folder"]
    source = pcbnew.LoadBoard(str(HERE / folder / (folder + ".kicad_pcb")))
    move = pcbnew.VECTOR2I(mm(item["x"] - SOURCE_ORIGIN_MM), mm(item["y"] - SOURCE_ORIGIN_MM))
    nets = {}
    for name in source.GetNetsByName():
        text = str(name)
        if text != "":
            net = pcbnew.NETINFO_ITEM(panel, text + "_" + item["mark"])
            panel.Add(net)
            nets[text] = net

    for old in source.GetFootprints():
        new = pcbnew.FOOTPRINT(old)
        new.SetParent(panel)
        new.SetReference(old.GetReference() + "_" + item["mark"])
        for pad in new.Pads():
            name = pad.GetNetname()
            pad.SetNetCode(0)
            if name in nets:
                pad.SetNet(nets[name])
        new.Move(move)
        panel.Add(new)

    for old in source.GetTracks():
        name = old.GetNetname()
        new = old.Duplicate()
        new.SetParent(panel)
        new.SetNet(nets[name])
        new.Move(move)
        panel.Add(new)

    for old in source.Zones():
        name = old.GetNetname()
        new = pcbnew.ZONE(old)
        new.SetParent(panel)
        if name in nets:
            new.SetNet(nets[name])
        new.Move(move)
        if not new.GetIsRuleArea():
            trim_zone(new, item)
        panel.Add(new)


def make_panel(name, thickness_mm, items):
    """シート 1 枚を作って、order/ に書く。"""
    panel = pcbnew.BOARD()
    panel.SetCopperLayerCount(2)
    settings = panel.GetDesignSettings()
    settings.SetBoardThickness(mm(thickness_mm))

    # 外形：大きな四角から、基板のまわりの溝を引き、基板と橋を足す
    outline = rectangle(0, 0, PANEL_MM, PANEL_MM)
    for item in items:
        outline.BooleanSubtract(rectangle(item["x"] - GAP_MM, item["y"] - GAP_MM,
                                          item["x"] + item["width"] + GAP_MM,
                                          item["y"] + item["height"] + GAP_MM))
    for item in items:
        outline.BooleanAdd(board_shape(item))
        for tab in item["tabs"]:
            outline.BooleanAdd(tab_shape(item, tab))
    draw_outline(panel, outline)

    number = 1
    for item in items:
        copy_board(panel, item)
        for tab in item["tabs"]:
            add_tab_holes(panel, item, tab, number)
            number += 1

    # 実装の機械のための印 3 つと、位置決めの穴 4 つ
    add_fiducial(panel, 8.0, 3.5, "FID1")
    add_fiducial(panel, PANEL_MM - 8.0, 3.5, "FID2")
    add_fiducial(panel, 8.0, PANEL_MM - 3.5, "FID3")
    add_hole(panel, 3.5, 3.5, 1.152, "TH1")
    add_hole(panel, PANEL_MM - 3.5, 3.5, 1.152, "TH2")
    add_hole(panel, 3.5, PANEL_MM - 3.5, 1.152, "TH3")
    add_hole(panel, PANEL_MM - 3.5, PANEL_MM - 3.5, 1.152, "TH4")

    panel.BuildConnectivity()
    pcbnew.ZONE_FILLER(panel).Fill(panel.Zones())
    path = ORDER / (name + ".kicad_pcb")
    pcbnew.SaveBoard(str(path), panel)

    # ルール（.kicad_pro と .kicad_dru）は、並べた基板のうち、いちばんきびしくないものを写す
    folder = items[-1]["folder"]
    for suffix in (".kicad_pro", ".kicad_dru"):
        text = (HERE / folder / (folder + suffix)).read_text(encoding="utf-8")
        text = text.replace("memberOfFootprint('J1')", "memberOfFootprint('J1_*')")
        (ORDER / (name + suffix)).write_text(text, encoding="utf-8")
    print("書いた:", path)


def main():
    ORDER.mkdir(exist_ok=True)
    make_panel("panel_08mm", 0.8, [FAN, BLE])
    make_panel("panel_06mm", 0.6, [TOF, ENCODER_1, ENCODER_2])


if __name__ == "__main__":
    main()
