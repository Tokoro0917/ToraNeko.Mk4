"""基板に載る電気の部品の、3D の形。

ほかのスクリプト（full_model.py）から使う。このファイルだけを動かしても、何も出ない。

【1 つの部品の座標】KiCad の足の形と同じ向き。x は右、y は上（KiCad は y が下なので、符号を逆にする）。
                    z = 0 が基板の面で、部品は z の＋の側に出る。
【返すもの】(形, 色の名前) の一覧。色の名前は COLORS のどれか。
【寸法】データシートの値（いちばん大きいほう）。わからないものは「仮」と書いた。
"""
import cadquery as cq

COLORS = {
    "黒い樹脂": "#26282b",
    "金属": "#c9ccd1",
    "金": "#d9b45b",
    "抵抗": "#2b2f36",
    "コンデンサ": "#b99a72",
    "大きいコンデンサ": "#a98a63",
    "白い樹脂": "#eceae2",
    "印": "#f4f4f4",
    "青い LED": "#a9d3ff",
    "赤外 LED": "#5b6fa8",
    "受光": "#3b2f45",
    "ガラス": "#6d5a92",
    "銅色": "#b5793f",
    "コイル": "#4a4d52",
    "つまみ": "#f0f0ee",
    "シールド": "#b9bdc4",
    "基板の緑": "#1f6b45",
}

TERMINAL_T = 0.02     # 裏に電極のある IC で、電極が樹脂から出っぱる量
LEAD_T = 0.15         # 足の金属の厚さ


# ---- 形を作る道具 ---------------------------------------------------------------


def box(center_x, center_y, width, depth, z0, height):
    """中心の位置と大きさから、箱を作る。"""
    return cq.Workplane("XY").box(width, depth, height, centered=(True, True, False)).translate((center_x, center_y, z0))


def rounded_box(center_x, center_y, width, depth, z0, height, radius):
    """たての角を丸めた箱。"""
    return box(0, 0, width, depth, 0, height).edges("|Z").fillet(radius).translate((center_x, center_y, z0))


def cylinder_z(center_x, center_y, diameter, z0, height):
    """立った円柱。"""
    return cq.Workplane("XY", origin=(center_x, center_y, z0)).circle(diameter / 2).extrude(height)


def cylinder_y(center_x, center_z, diameter, y0, y1):
    """y の向きに寝た円柱（y0 から y1 まで）。"""
    # XZ の面から押し出すと −y へ伸びるので、長さを y0 − y1 にして ＋y へ伸ばす
    return cq.Workplane("XZ", origin=(center_x, y0, center_z)).circle(diameter / 2).extrude(y0 - y1)


def join(shapes):
    """いくつかの形を、1 つのまとまり（Compound）にする。くっつける計算をしないので速い。"""
    solids = []
    for shape in shapes:
        solids = solids + shape.solids().vals()
    return cq.Workplane(obj=cq.Compound.makeCompound(solids))


def find_pad(pads, number):
    """番号でパッドを探す。なければ None。"""
    for pad in pads:
        if pad[0] == number:
            return pad
    return None


def pin1_mark(pads, width, depth, top_z):
    """IC の上の面に付ける、1 番の足の丸印。1 番のパッドにいちばん近い角の内側に置く。"""
    pad = find_pad(pads, "1")
    x = width / 2 - 0.4
    y = depth / 2 - 0.4
    if pad[1] < 0:
        x = -x
    if -pad[2] < 0:
        y = -y
    return cylinder_z(x, y, 0.3, top_z, 0.01)


# ---- 抵抗・コンデンサ・LED -------------------------------------------------------


def chip(length, width, height, terminal, body_color):
    """両端に電極のある、四角い部品（抵抗・コンデンサ）。"""
    body = box(0, 0, length - 2 * terminal, width - 0.02, 0.01, height - 0.02)
    left = box(-length / 2 + terminal / 2, 0, terminal, width, 0, height)
    right = box(length / 2 - terminal / 2, 0, terminal, width, 0, height)
    return [(body, body_color), (join([left, right]), "金属")]


def led_0402(_pads):
    """表示の LED（青、0402）。"""
    base = box(0, 0, 0.98, 0.5, 0, 0.15)
    lens = box(0, 0, 0.6, 0.48, 0.15, 0.2)
    ends = join([box(-0.4, 0, 0.2, 0.5, 0.15, 0.02), box(0.4, 0, 0.2, 0.5, 0.15, 0.02)])
    return [(base, "白い樹脂"), (lens, "青い LED"), (ends, "金属")]


# ---- IC ------------------------------------------------------------------------


def flat_ic(pads, width, depth, height):
    """足が外へ出ない IC（QFN・DFN・LGA）。電極は、パッドのうち本体の下に入る所を、薄い板で作る。"""
    body = rounded_box(0, 0, width, depth, TERMINAL_T, height - TERMINAL_T, 0.05)
    terminals = []
    for _number, x, y_down, pad_w, pad_h in pads:
        x0 = max(x - pad_w / 2, -width / 2)
        x1 = min(x + pad_w / 2, width / 2)
        y0 = max(-y_down - pad_h / 2, -depth / 2)
        y1 = min(-y_down + pad_h / 2, depth / 2)
        if x1 - x0 < 0.05 or y1 - y0 < 0.05:
            continue
        terminals.append(box((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0, TERMINAL_T))
    return [(body, "黒い樹脂"), (join(terminals), "金属"), (pin1_mark(pads, width, depth, height), "印")]


def leaded_ic(pads, width, depth, height, leads_span):
    """左右に足が出る IC（SOT-23-8・TSSOP）。leads_span は、足の先から足の先まで。"""
    body = rounded_box(0, 0, width, depth, 0.05, height - 0.05, 0.05)
    leads = []
    for _number, x, y_down, _pad_w, pad_h in pads:
        lead_w = min(pad_h, 0.3)
        side = 1
        if x < 0:
            side = -1
        # 足は、本体の横の中ほど（肩）から出て、下りて（すね）、外へ折れて基板に付く（先）
        foot_len = (leads_span - width) / 2
        knee_x = width / 2 + foot_len * 0.4
        leads.append(box(side * (width / 2 + knee_x) / 2, -y_down, knee_x - width / 2 + LEAD_T, lead_w, height * 0.45, LEAD_T))
        leads.append(box(side * knee_x, -y_down, LEAD_T, lead_w, 0, height * 0.45 + LEAD_T))
        leads.append(box(side * (knee_x + leads_span / 2) / 2, -y_down, leads_span / 2 - knee_x + LEAD_T / 2, lead_w, 0, LEAD_T))
    return [(body, "黒い樹脂"), (join(leads), "金属"), (pin1_mark(pads, width, depth, height), "印")]


def sod323(_pads):
    """ダイオード BAT54WS（SOD-323）。カソードは左（KiCad の足の形と同じ）。"""
    body = box(0, 0, 1.7, 1.25, 0.05, 1.0)
    leads = join([box(-1.1, 0, 0.5, 0.3, 0, 0.15), box(1.1, 0, 0.5, 0.3, 0, 0.15)])
    band = box(-0.6, 0, 0.25, 1.25, 1.05, 0.01)
    return [(body, "黒い樹脂"), (leads, "金属"), (band, "印")]


def tps82130(pads):
    """3.3V の電源 TPS82130。IC の基板の上に、コイルが載った形。"""
    base = box(0, 0, 2.8, 3.0, 0, 0.35)
    coil = box(0, 0, 2.5, 2.7, 0.35, 1.15)
    return [(base, "黒い樹脂"), (coil, "コイル"), (pin1_mark(pads, 2.5, 2.7, 1.5), "印")]


def resonator(_pads):
    """発振子 CSTNE10M0G52（3.2 × 1.3mm）。"""
    body = box(0, 0, 3.2, 1.3, 0, 0.7)
    ends = join([box(-1.2, 0, 0.4, 1.32, 0, 0.72), box(0, 0, 0.4, 1.32, 0, 0.72), box(1.2, 0, 0.4, 1.32, 0, 0.72)])
    return [(body, "白い樹脂"), (ends, "金属")]


def power_inductor(_pads):
    """ファンの電源のコイル MWSA0503S（5.4 × 5.2 × 3.0mm）。"""
    body = box(0, 0, 5.4, 5.2, 0.05, 2.95).edges("|Z").chamfer(0.4)
    ends = join([box(-2.2, 0, 1.0, 2.0, 0, 0.1), box(2.2, 0, 1.0, 2.0, 0, 0.1)])
    return [(body, "コイル"), (ends, "金属")]


# ---- センサ ----------------------------------------------------------------------


def side_looker(width, depth, height, lens_width, lens_out, lens_z, body_front_y, body_color, lens_color, leads_span):
    """横向きの発光・受光。本体の箱の前（＋y）に、丸いレンズが出る。body_front_y は本体の前の面の位置。"""
    body = box(0, body_front_y - depth / 2, width, depth, 0.02, height - 0.02)
    lens_r = min(lens_width / 2, lens_z, height - lens_z)
    tip_y = body_front_y + lens_out
    dome = lens_width / 4                         # 先の丸い所の長さ
    # レンズの半分の輪郭を描いて、光の向きの軸のまわりに 1 回転させる
    lens = (cq.Workplane("XY").moveTo(0, body_front_y).lineTo(lens_r, body_front_y).lineTo(lens_r, tip_y - dome)
            .threePointArc((lens_r * 0.65, tip_y - dome * 0.28), (0, tip_y)).close()
            .revolve(360, (0, 0, 0), (0, 1, 0)).translate((0, 0, lens_z)))
    leads = join([box(-leads_span / 2 + 0.3, 0, 0.6, 0.8, 0, 0.15), box(leads_span / 2 - 0.3, 0, 0.6, 0.8, 0, 0.15)])
    leads = join([leads.cut(body)])
    return [(body, body_color), (lens, lens_color), (leads, "金属")]


def sfh4045n(_pads):
    """前の赤外 LED SFH 4045N（全体の奥行き 2.75、レンズの中心の高さ 0.6）。"""
    return side_looker(3.1, 1.2, 1.2, 1.3, 1.55, 0.6, 0.75, "白い樹脂", "赤外 LED", 3.4)


def hst9(_pads):
    """前の受光 HST9-B400（全体の奥行き 2.55、高さ 1.6）。"""
    return side_looker(3.2, 1.0, 1.6, 1.6, 1.55, 0.8, 0.8, "黒い樹脂", "受光", 3.4)


def vemd2023(_pads):
    """横の受光 VEMD2023SLX01（全体の奥行き 2.55、高さ 2.3）。"""
    return side_looker(2.3, 1.7, 2.3, 1.8, 0.85, 1.15, 0.85, "黒い樹脂", "受光", 3.8)


def opv322(_pads):
    """横のレーザー OPV322。金属の筒を、基板に直に寝かせる。左右の耳はアノード。"""
    axis_z = 1.57 / 2
    ear_y = 0.85                                  # 耳のうしろの面
    can = cylinder_y(0, axis_z, 1.57, ear_y - 2.26, ear_y)
    ears = box(0, ear_y + 0.125, 2.34, 0.25, axis_z - 0.305, 0.61)
    front_can = cylinder_y(0, axis_z, 1.40, ear_y + 0.25, ear_y + 0.25 + 0.60)
    lens = cylinder_y(0, axis_z, 1.14, ear_y + 0.85, ear_y + 1.19)
    lens = lens.faces(">Y").edges().fillet(0.3)
    return [(join([can, front_can]), "金"), (ears, "金"), (lens, "ガラス")]


def vl53l4cd(_pads):
    """ToF 距離センサ VL53L4CD（4.4 × 2.4 × 1.0mm）。光の窓が 2 つある。"""
    body = box(0, 0, 2.4, 4.4, 0, 0.98)
    windows = join([cylinder_z(0, 1.45, 0.7, 0.98, 0.02), cylinder_z(0, -1.45, 0.9, 0.98, 0.02)])
    return [(body, "黒い樹脂"), (windows, "ガラス")]


# ---- コネクタ・スイッチ・モジュール --------------------------------------------------


def zh_header(pads):
    """電池のコネクタ JST ZH B2B-ZR と、挿したプラグ ZHR-2。
    挿したときの高さ 5.9mm、幅 4.5 × 3.5mm。中の細かい形は省いた"""
    body = box(0, 0, 4.5, 3.5, 0, 3.6)
    body = body.cut(box(0, 0.05, 3.7, 2.6, 0.8, 5))
    plug = box(0, 0.05, 3.6, 2.5, 0.8, 5.1)
    pins = []
    for _number, x, y_down, _w, _h in pads:
        pins.append(box(x, -y_down, 0.5, 0.5, -1.6, 2.4))   # 裏に出る足は 0.8mm に切ったあと
    return [(body, "白い樹脂"), (plug, "つまみ"), (join(pins), "金属")]


def pin_header(pads):
    """書き込みのコネクタ（2 × 3、1.27mm）。型番が決まっていないので、高さは仮。"""
    xs = []
    ys = []
    pins = []
    for _number, x, y_down, _w, _h in pads:
        xs.append(x)
        ys.append(-y_down)
        pins.append(box(x, -y_down, 0.4, 0.4, -1.6, 5.6))   # 上へ 4.0mm、裏に 0.8mm
    center_x = (min(xs) + max(xs)) / 2
    center_y = (min(ys) + max(ys)) / 2
    base = box(center_x, center_y, 2.5, 3.81, 0, 1.0)
    for x, y in zip(xs, ys):
        base = base.cut(box(x, y, 0.4, 0.4, -1, 3))
    return [(base, "黒い樹脂"), (join(pins), "金")]


def push_button(_pads):
    """押しボタン SKRKAEE020（3.9 × 2.9mm、高さ 2.0mm）。"""
    body = box(0, 0, 3.9, 2.9, 0, 1.4).edges("|Z").chamfer(0.3)
    knob = cylinder_z(0, 0, 1.7, 1.4, 0.6)
    leads = join([box(-2.2, 0, 0.5, 1.2, 0, 0.15), box(2.2, 0, 0.5, 1.2, 0, 0.15)])
    return [(body, "金属"), (knob, "黒い樹脂"), (leads, "金属")]


def slide_switch(pads):
    """電源スイッチ SSSS810701（6.7 × 2.6mm、高さ 1.4mm は仮）。つまみは外へ 1.5mm。いまは切ってある位置。"""
    body = box(-0.75, -1.75, 6.7, 2.6, 0, 1.4)
    knob = box(0.0, -1.75 - 1.3 - 0.75, 1.3, 1.5, 0.35, 0.7)
    leads = []
    for number in ["1", "2", "3"]:
        pad = find_pad(pads, number)
        leads.append(box(pad[1], -0.05, 0.4, 0.8, 0, 0.15))
    pegs = join([cylinder_z(-2.25, -1.75, 0.75, -0.5, 0.5), cylinder_z(0.75, -1.75, 0.75, -0.5, 0.5)])
    return [(body, "金属"), (knob, "黒い樹脂"), (join(leads), "金属"), (pegs, "黒い樹脂")]


def hy0020(_pads):
    """BLE のモジュール HY0020（10 × 3.5 × 1.05mm）。左の端の近くがアンテナかどうかは、実物で見る。"""
    base = box(0, 0, 10.0, 3.5, 0, 0.3)
    cover = box(0, 0, 9.8, 3.3, 0.3, 0.75)
    dot = cylinder_z(-4.4, 1.1, 0.3, 1.05, 0.01)
    return [(base, "基板の緑"), (cover, "黒い樹脂"), (dot, "印")]


# ---- 足の形の名前 → 部品の形 -------------------------------------------------------


def part_shapes(footprint, value, pads):
    """KiCad の足の形の名前から、部品の形を選ぶ。形のないもの（パッドだけ・ねじの穴）は空の一覧を返す。"""
    if "R_0402" in footprint:
        return chip(1.0, 0.5, 0.35, 0.2, "抵抗")
    if "C_0402" in footprint:
        return chip(1.0, 0.5, 0.5, 0.2, "コンデンサ")
    if "FB_0402" in footprint:
        return chip(1.0, 0.5, 0.5, 0.2, "抵抗")
    if "R_0603" in footprint:
        return chip(1.6, 0.8, 0.5, 0.3, "抵抗")
    if "C_0603" in footprint:
        return chip(1.6, 0.8, 0.9, 0.3, "コンデンサ")
    if "C_0805" in footprint:
        return chip(2.0, 1.25, 1.45, 0.4, "大きいコンデンサ")
    if "C_1206" in footprint:
        return chip(3.2, 1.6, 1.8, 0.5, "大きいコンデンサ")
    if "LED_0402" in footprint:
        return led_0402(pads)
    if "D_SOD-323" in footprint:
        return sod323(pads)
    if "VFQFPN68" in footprint:
        return flat_ic(pads, 8.0, 8.0, 1.0)
    if "LGA-14" in footprint:
        return flat_ic(pads, 3.0, 2.5, 0.86)
    if "MP6551" in footprint:
        return flat_ic(pads, 2.5, 3.0, 1.0)
    if "NCR321PAS" in footprint:
        return flat_ic(pads, 2.0, 2.0, 0.65)
    if "AONR21357" in footprint:
        return flat_ic(pads, 3.0, 3.0, 0.8)
    if "MP8859" in footprint:
        return flat_ic(pads, 3.0, 3.0, 1.0)
    if "SOT-23-8" in footprint:
        return leaded_ic(pads, 1.6, 2.9, 1.1, 2.8)
    if "AS5047P" in footprint:
        return leaded_ic(pads, 4.4, 5.0, 1.2, 6.4)
    if "MicroSiP" in footprint:
        return tps82130(pads)
    if "CSTNE" in footprint:
        return resonator(pads)
    if "MWSA0503S" in footprint:
        return power_inductor(pads)
    if "SFH4045N" in footprint:
        return sfh4045n(pads)
    if "HST9" in footprint:
        return hst9(pads)
    if "VEMD2023" in footprint:
        return vemd2023(pads)
    if "OPV322" in footprint:
        return opv322(pads)
    if "VL53L4CD" in footprint:
        return vl53l4cd(pads)
    if "JST_ZH" in footprint:
        return zh_header(pads)
    if "STLINK" in footprint:
        return pin_header(pads)
    if footprint == "SKRK":
        return push_button(pads)
    if "SLIDE_SW" in footprint:
        return slide_switch(pads)
    if "HY0020" in footprint:
        return hy0020(pads)
    if "PAD" in footprint or "EDGE" in footprint or "ねじの穴" in footprint:
        return []
    print(f"  形を決めていない足の形：{footprint}（{value}）")
    return []
