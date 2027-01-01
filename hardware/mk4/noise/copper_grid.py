"""copper.json の銅の形を、細かい四角のます目に直す。crosstalk.py と ground_shift.py が使う。"""
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent


def load():
    with open(HERE / "copper.json", encoding="utf-8") as file:
        return json.load(file)


def board_range(data):
    """基板の銅のある範囲（左・上・右・下 [mm]）。まわりに 0.5mm の余白を付ける。"""
    all_x = []
    all_y = []
    for shape in data["shapes"]:
        for x, y in shape["points"]:
            all_x.append(x)
            all_y.append(y)
    return min(all_x) - 0.5, min(all_y) - 0.5, max(all_x) + 0.5, max(all_y) + 0.5


def net_grid(data, layer, cell_mm, net_numbers):
    """1 つの層を、ますごとにネットの番号を入れた表にする。銅がないますは 0。"""
    left, top, right, bottom = board_range(data)
    width = int(np.ceil((right - left) / cell_mm))
    height = int(np.ceil((bottom - top) / cell_mm))
    image = Image.new("I", (width, height), 0)
    draw = ImageDraw.Draw(image)
    # 広い面（ゾーン）を先に、線とパッドをあとに塗る
    for wanted_zone in (True, False):
        for shape in data["shapes"]:
            is_zone = shape["kind"] == "zone"
            if shape["layer"] != layer or is_zone != wanted_zone or shape["net"] not in net_numbers:
                continue
            points = []
            for x, y in shape["points"]:
                points.append(((x - left) / cell_mm - 0.5, (y - top) / cell_mm - 0.5))
            if len(points) >= 3:
                draw.polygon(points, fill=net_numbers[shape["net"]])
    return np.array(image)
