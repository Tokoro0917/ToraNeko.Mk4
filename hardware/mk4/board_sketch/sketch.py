"""基板のスケッチを確かめて、色分けした図にする道具。

基板のデータ（部品の位置・つながり・線・ビア）は、別のファイル（たとえば test_board_v1.py）に書き、
そこから check_and_draw() を呼ぶ。することは次の 3 つ。
  1. つながりの確かめ：同じ線の名前（ネット）のパッドが、銅（線・ビア・GND のベタ）で本当につながっているか
  2. すき間の確かめ：ちがうネットの銅どうしが、CLEARANCE_MM より近くないか
  3. 図：表（F）と裏（B）を、ネットごとに色を分けて描く。つながっていない所は点線で結ぶ

基板のデータには、次のものも書ける（なくてもよい）。
  "inner_layers"：中の層の名前（4 層基板なら ["In1", "In2"]）。ビアは中の層ともつながる
  "areas"：大きな電流のための銅の面。(ネット, 面, [角の点, ...])。ほかのネットの線・ビア・パッドのまわりは、自動で抜く
  "holes"：ねじなどの、銅のない穴。(x, y, 直径)
  "slots"：銅のない四角い穴。(左の x, 上の y, 右の x, 下の y)
  "keepouts"：全部の層で銅を置かない四角（アンテナのまわりなど）。(左の x, 上の y, 右の x, 下の y)。
              GND のベタは自動で抜き、線・ビア・パッドが入ったら縁の確かめで知らせる
  "panels"：図に描く層。[(層, 見出し), ...]。書かなければ表と裏
  "view"：図に描く範囲（左, 上, 右, 下）。書かなければ基板全体
  "figsize"：図の大きさ（横, 縦）
  "clearance"・"zone_clearance"：すき間を、下の決まりの値から変えるとき
  "edge_clearance"：縁から銅までのすき間を、下の決まりの値から変えるとき
  "edge_pads"：わざと縁ぎりぎりまで出すパッドの名前（「部品.パッド」）。縁の確かめから外す
  "check_bodies"：True なら、部品の本体どうしの重なりも見る

図の裏の面は、表から透かして見た向き（左右を返さない）で描く。表の図と位置をくらべやすくするため。
"""
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MplPolygon
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

plt.rcParams["font.family"] = "IPAGothic"

CLEARANCE_MM = 0.2        # ちがうネットの銅どうしの、いちばん近いすき間（JLCPCB は 0.127 まで作れるが、余裕をとる）
EDGE_CLEARANCE_MM = 0.3   # 基板の縁から銅までのすき間
HOLE_CLEARANCE_MM = 0.3   # ねじなどの穴の縁から銅までのすき間
ZONE_CLEARANCE_MM = 0.3   # GND のベタと、ほかのネットの銅のすき間

# ネットの色（決めていないネットは、下の SPARE_COLORS から順に使う）
NET_COLORS = {
    "GND": "#3b5368",
    "+3.3V": "#19d3a2",
    "3V3_LED": "#5fd7ff",
    "VOPV": "#ff7b5c",
    "EN_LED": "#c07cff",
    "EN_OPV": "#ff6fb5",
    "OUT_PT": "#ffc93c",
    "OUT_PD": "#b6e35a",
    "電池": "#ff9ec7",
    "ファン＋": "#f2a65a",
    "SW1": "#5b8def",
    "SW2": "#e05555",
    "BST1": "#b0c8ff",
    "BST2": "#ffb3b3",
    "VCC": "#19d3a2",
    "VBAT": "#ff9ec7",
    "BAT+": "#ff5fa2",
    "BAT中": "#c9a0ff",
    "左OUT1": "#f2a65a",
    "右OUT2": "#f2a65a",
    "左OUT2": "#ffd98a",
    "右OUT1": "#ffd98a",
    "左モーター": "#e07b39",
    "右モーター": "#e07b39",
    "SW_G": "#8fd16b",
    "GATE": "#8fd16b",
    "OC": "#c9a0ff",
    "SDA": "#ffe066",
    "SCL": "#8fd16b",
    "FAN_EN": "#e6edf3",
}
SPARE_COLORS = ["#f2a65a", "#7fb3ff", "#e86f6f", "#9be0c9", "#d9a3ff", "#ffd98a", "#8fd16b", "#ff9ec7"]
NO_NET_COLOR = "#6b7480"


# ---------------------------------------------------------------- 形を作る

def place_point(part, local_x, local_y):
    """部品の中の座標（local）を、基板の座標にする。裏の部品は左右を返してから回す。"""
    if part["side"] == "B":
        local_x = -local_x
    angle = math.radians(part["rot"])
    # 図の上で反時計回りに回す（y が下向きなので、ふつうの式と符号がちがう）
    x = local_x * math.cos(angle) + local_y * math.sin(angle)
    y = -local_x * math.sin(angle) + local_y * math.cos(angle)
    return part["x"] + x, part["y"] + y


def local_rect(part, center_x, center_y, width, height):
    """部品の中の四角を、基板の上の四角（shapely の多角形）にする。"""
    corners = [
        (center_x - width / 2, center_y - height / 2),
        (center_x + width / 2, center_y - height / 2),
        (center_x + width / 2, center_y + height / 2),
        (center_x - width / 2, center_y + height / 2),
    ]
    points = []
    for corner_x, corner_y in corners:
        points.append(place_point(part, corner_x, corner_y))
    return Polygon(points)


def pad_shape(part, pad):
    """パッド 1 つの形。"""
    name, x, y, width, height, kind = pad
    if kind == "tht" and height > width:
        # 縦長のパッド（電池のコネクタ）。1 番は四角、ほかは角を丸くした形
        if name == "1":
            return local_rect(part, x, y, width, height)
        half = (height - width) / 2
        line = LineString([place_point(part, x, y - half), place_point(part, x, y + half)])
        return line.buffer(width / 2)
    if kind == "tht":
        center_x, center_y = place_point(part, x, y)
        if name == "1":
            return box(center_x - width / 2, center_y - width / 2, center_x + width / 2, center_y + width / 2)
        return Point(center_x, center_y).buffer(width / 2)
    return local_rect(part, x, y, width, height)


def pad_layers(part, pad, via_layers):
    """パッドがある面。穴あきは、ビアと同じで全部の層（中の層も）。"""
    if pad[5] == "tht":
        return via_layers
    return [part["side"]]


def build_pad_net_table(nets):
    """「部品.パッド」→ ネットの名前 の表を作る。"""
    table = {}
    for net_name, members in nets.items():
        for member in members:
            if member in table:
                print(f"まちがい：{member} が 2 つのネット（{table[member]}・{net_name}）に入っている")
            table[member] = net_name
    return table


def collect_copper(board):
    """銅の形を全部集める。1 つ 1 つ：{"net", "layers", "shape", "kind", "label"}"""
    via_layers = ["F", "B"] + board.get("inner_layers", [])
    pad_net = build_pad_net_table(board["nets"])
    items = []
    for ref, part in board["parts"].items():
        for pad in part["fp"]["pads"]:
            member = f"{ref}.{pad[0]}"
            net = pad_net.get(member, f"(なし){member}")
            items.append({"net": net, "layers": pad_layers(part, pad, via_layers), "shape": pad_shape(part, pad),
                          "kind": "pad", "label": member})
    for track in board["tracks"]:
        net, layer, width, points = track
        line = LineString(points)
        items.append({"net": net, "layers": [layer], "shape": line.buffer(width / 2),
                      "kind": "track", "label": f"線 {net}", "width": width, "points": points})
    for via in board["vias"]:
        net, x, y = via
        items.append({"net": net, "layers": via_layers, "shape": Point(x, y).buffer(board["via_d"] / 2),
                      "kind": "via", "label": f"ビア {net}", "x": x, "y": y})
    return items


def hole_shapes(board):
    """ねじなどの穴のまわりの、銅を置かない丸。"""
    shapes = []
    for x, y, diameter in board.get("holes", []):
        shapes.append(Point(x, y).buffer(diameter / 2 + HOLE_CLEARANCE_MM))
    for x0, y0, x1, y1 in board.get("slots", []):
        shapes.append(box(x0, y0, x1, y1).buffer(HOLE_CLEARANCE_MM))
    return shapes


def build_area(board, items, net, layer, points):
    """大きな電流のための銅の面。ほかのネットの銅のまわりを、すき間のぶんだけ抜く。"""
    inside = Polygon(board["outline"]).buffer(-EDGE_CLEARANCE_MM)
    holes = hole_shapes(board)
    for item in items:
        if layer in item["layers"] and item["net"] != net:
            holes.append(item["shape"].buffer(CLEARANCE_MM + 0.005))
    shape = Polygon(points).intersection(inside).difference(unary_union(holes))
    # 0.2mm より細い所は作れないので消す
    shape = shape.buffer(-0.1).buffer(0.1)
    pieces = [shape]
    if shape.geom_type == "MultiPolygon":
        pieces = list(shape.geoms)
    result = []
    for piece in pieces:
        if piece.area > 0.05:
            result.append({"net": net, "layers": [layer], "shape": piece, "kind": "area", "label": f"面 {net}"})
    return result


def build_zone(board, items, layer, net):
    """ベタ（銅を面で広げた所）の形。基板から、ほかのネットの銅のまわりを抜いた形。"""
    outline = Polygon(board["outline"]).buffer(-EDGE_CLEARANCE_MM)
    holes = hole_shapes(board)
    for item in items:
        if layer in item["layers"] and item["net"] != net:
            holes.append(item["shape"].buffer(board.get("zone_clearance", ZONE_CLEARANCE_MM)))
    for keepout in board.get("zone_keepouts", []):
        holes.append(Polygon(keepout))
    for x0, y0, x1, y1 in board.get("keepouts", []):
        holes.append(box(x0, y0, x1, y1))
    zone = outline.difference(unary_union(holes))
    # 細すぎる所（0.3mm より細い所）は、ベタにならないので消す
    zone = zone.buffer(-0.15).buffer(0.15)
    pieces = []
    if zone.geom_type == "Polygon":
        pieces = [zone]
    elif zone.geom_type == "MultiPolygon":
        pieces = list(zone.geoms)
    result = []
    for piece in pieces:
        if piece.area > 1.0:
            result.append({"net": net, "layers": [layer], "shape": piece, "kind": "zone", "label": f"ベタ {net}"})
    return result


# ---------------------------------------------------------------- 確かめ

def check_clearance(items, clearance):
    """ちがうネットの銅が近すぎる所を探す。"""
    problems = []
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            a = items[i]
            b = items[j]
            if a["net"] == b["net"]:
                continue
            if a["kind"] == "zone" or b["kind"] == "zone":
                continue
            same_layer = False
            for layer in a["layers"]:
                if layer in b["layers"]:
                    same_layer = True
            if not same_layer:
                continue
            gap = a["shape"].distance(b["shape"])
            if gap < clearance - 0.001:
                where = a["shape"].intersection(b["shape"].buffer(clearance)).centroid
                problems.append((gap, a["label"], b["label"], where.x, where.y))
    return problems


def check_edge(board, items):
    """基板の縁に近すぎる銅を探す。"""
    # 計算の丸めの誤差で「近い」と出ないように、0.001mm だけゆるくする
    inside = Polygon(board["outline"]).buffer(-board.get("edge_clearance", EDGE_CLEARANCE_MM) + 0.001)
    problems = []
    for item in items:
        for x0, y0, x1, y1 in board.get("keepouts", []):
            # 縁をぴったりそろえた線は通すように、0.001mm だけ小さくして見る
            if item["shape"].intersects(box(x0 + 0.001, y0 + 0.001, x1 - 0.001, y1 - 0.001)):
                problems.append(item["label"] + "（銅を置かない所）")
        if item["kind"] == "zone":
            continue
        if item["label"] in board.get("edge_pads", []):
            continue
        if not inside.contains(item["shape"]):
            problems.append(item["label"])
            continue
        for hole in hole_shapes(board):
            if hole.buffer(-0.001).intersects(item["shape"]):
                problems.append(item["label"] + "（穴）")
    return problems


def check_bodies(board):
    """同じ面の、部品の本体どうしの重なりを探す。"""
    problems = []
    refs = list(board["parts"])
    for i in range(len(refs)):
        for j in range(i + 1, len(refs)):
            a = board["parts"][refs[i]]
            b = board["parts"][refs[j]]
            if a["side"] != b["side"]:
                continue
            body_a = local_rect(a, a["fp"].get("body_dx", 0.0), a["fp"].get("body_dy", 0.0), *a["fp"]["body"])
            body_b = local_rect(b, b["fp"].get("body_dx", 0.0), b["fp"].get("body_dy", 0.0), *b["fp"]["body"])
            if body_a.distance(body_b) < 0.1:
                problems.append(f"{refs[i]} と {refs[j]}")
    return problems


def touching(a, b):
    """2 つの銅が、同じ面でふれているか。"""
    for layer in a["layers"]:
        if layer in b["layers"]:
            if a["shape"].intersects(b["shape"]):
                return True
    return False


def find_groups(items, net):
    """1 つのネットの銅を、ふれているものどうしでまとめる。パッドのまとまりのリストを返す。"""
    members = []
    for item in items:
        if item["net"] == net:
            members.append(item)
    group_of = list(range(len(members)))

    def root(index):
        while group_of[index] != index:
            index = group_of[index]
        return index

    for i in range(len(members)):
        for j in range(i + 1, len(members)):
            if touching(members[i], members[j]):
                group_of[root(i)] = root(j)
    groups = {}
    for i in range(len(members)):
        if members[i]["kind"] == "pad":
            groups.setdefault(root(i), []).append(members[i])
    return list(groups.values())


def check_connection(board, items):
    """ネットごとに、パッドが全部つながっているかを見る。つながっていない所（点線で結ぶ所）を返す。"""
    missing = []
    for net in board["nets"]:
        groups = find_groups(items, net)
        if len(groups) <= 1:
            continue
        names = []
        for group in groups:
            labels = []
            for pad in group:
                labels.append(pad["label"])
            names.append("・".join(labels))
        print(f"  つながっていない：{net}：" + " ／ ".join(names))
        for k in range(1, len(groups)):
            a = groups[0][0]["shape"].centroid
            b = groups[k][0]["shape"].centroid
            missing.append((net, a.x, a.y, b.x, b.y))
    return missing


# ---------------------------------------------------------------- 図

def net_color(net, colors):
    """ネットの色。決めていないネットには、空いている色を順に割り当てる。"""
    if net.startswith("(なし)"):
        return NO_NET_COLOR
    if net not in colors:
        colors[net] = SPARE_COLORS[len(colors) % len(SPARE_COLORS)]
    return colors[net]


def fill(ax, shape, color, alpha, edge=None, z=1):
    """shapely の形を、塗りつぶして描く。"""
    polygons = [shape]
    if shape.geom_type == "MultiPolygon":
        polygons = list(shape.geoms)
    for polygon in polygons:
        ax.add_patch(MplPolygon(list(polygon.exterior.coords), closed=True, facecolor=color, alpha=alpha,
                                edgecolor=edge or "none", linewidth=0.6, zorder=z))
        for hole in polygon.interiors:
            ax.add_patch(MplPolygon(list(hole.coords), closed=True, facecolor="#16202b", edgecolor="none", zorder=z))


def draw_side(ax, board, items, layer, colors, missing, title):
    """片方の面を描く。"""
    outline = Polygon(board["outline"])
    fill(ax, outline, "#16202b", 1.0, edge="#2c3e50", z=0)
    for item in items:
        if item["kind"] == "zone" and layer in item["layers"]:
            fill(ax, item["shape"], net_color(item["net"], colors), 0.45, z=1)
    for item in items:
        if item["kind"] == "area" and layer in item["layers"]:
            fill(ax, item["shape"], net_color(item["net"], colors), 0.75, z=2)
        if item["kind"] == "track" and layer in item["layers"]:
            fill(ax, item["shape"], net_color(item["net"], colors), 0.95, z=3)
    # 部品の本体とレンズ（この面の部品だけ）
    for ref, part in board["parts"].items():
        if part["side"] != layer:
            continue
        fp = part["fp"]
        body_w, body_h = fp["body"]
        body = local_rect(part, fp.get("body_dx", 0.0), fp.get("body_dy", 0.0), body_w, body_h)
        fill(ax, body, "#d0d8e0", 0.10, edge="#8796a5", z=2)
        if "lens" in fp:
            lens_w, lens_l = fp["lens"]
            front_y = fp.get("body_dy", 0.0) - body_h / 2
            lens = local_rect(part, 0.0, front_y - lens_l / 2, lens_w, lens_l)
            fill(ax, lens, "#ffffff", 0.25, edge="#ffffff", z=6)
        label_x, label_y = place_point(part, fp.get("body_dx", 0.0), fp.get("body_dy", 0.0))
        ax.text(label_x, label_y, ref, color="white", fontsize=8, ha="center", va="center", zorder=9)
    for item in items:
        if item["kind"] == "pad" and layer in item["layers"]:
            fill(ax, item["shape"], net_color(item["net"], colors), 1.0, edge="#e8eef3", z=4)
        if item["kind"] == "via":
            fill(ax, item["shape"], net_color(item["net"], colors), 1.0, edge="#e8eef3", z=5)
            ax.add_patch(plt.Circle((item["x"], item["y"]), board["via_drill"] / 2, color="#0b1118", zorder=6))
    for net, x1, y1, x2, y2 in missing:
        ax.plot([x1, x2], [y1, y2], linestyle=":", color=net_color(net, colors), linewidth=1.4, zorder=8)
    for x, y, diameter in board.get("holes", []):
        ax.add_patch(plt.Circle((x, y), diameter / 2, color="#0b1118", zorder=7))
    for x0, y0, x1, y1 in board.get("slots", []):
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, color="#0b1118", zorder=7))
    min_x, min_y, max_x, max_y = board.get("view", outline.bounds)
    ax.set_xlim(min_x - 0.8, max_x + 0.8)
    ax.set_ylim(max_y + 0.8, min_y - 0.8)
    ax.set_aspect("equal")
    ax.set_title(title, color="#c8d3dd", fontsize=12)
    ax.axis("off")


def draw_legend(ax, board, colors):
    """ネットの色の見本。"""
    names = []
    for net in board["nets"]:
        names.append(net)
    for index in range(len(names)):
        net = names[index]
        ax.add_patch(plt.Rectangle((0, -index), 0.8, 0.7, color=net_color(net, colors)))
        ax.text(1.1, -index + 0.35, net, color="#c8d3dd", fontsize=8, va="center")
    ax.set_xlim(0, 8)
    ax.set_ylim(-len(names), 1)
    ax.axis("off")


# ---------------------------------------------------------------- まとめ

def check_and_draw(board, png_path):
    """確かめて結果を出し、図を png_path に書く。まちがいの数を返す。"""
    items = collect_copper(board)
    copper = items
    for area in board.get("areas", []):
        net, layer, points = area
        items = items + build_area(board, copper, net, layer, points)
    for zone in board.get("zones", []):
        layer, net = zone
        items = items + build_zone(board, items, layer, net)

    clearance = board.get("clearance", CLEARANCE_MM)
    print("すき間の確かめ（ちがうネットの銅が {:.2f}mm より近い所）".format(clearance))
    gaps = check_clearance(items, clearance)
    for gap, label_a, label_b, x, y in gaps:
        print(f"  近すぎる：{label_a} と {label_b}（すき間 {gap:.2f}mm、x {x:.1f} y {y:.1f} のあたり）")
    if len(gaps) == 0:
        print("  なし")

    print("縁の確かめ（基板の縁から {:.1f}mm より近い銅）".format(board.get("edge_clearance", EDGE_CLEARANCE_MM)))
    edges = check_edge(board, items)
    for label in edges:
        print(f"  縁に近い：{label}")
    if len(edges) == 0:
        print("  なし")

    bodies = []
    if board.get("check_bodies", False):
        print("部品の本体どうしの重なりの確かめ")
        bodies = check_bodies(board)
        for text in bodies:
            print(f"  近すぎる：{text}")
        if len(bodies) == 0:
            print("  なし")

    print("つながりの確かめ")
    missing = check_connection(board, items)
    if len(missing) == 0:
        print("  全部つながっている")

    colors = dict(NET_COLORS)
    fig = plt.figure(figsize=board.get("figsize", (16, 5.4)), facecolor="#0b1118")
    panels = board.get("panels", [("F", "表（F）"), ("B", "裏（B。表から透かして見た向き）")])
    panel_width = 0.885 / len(panels)
    for index in range(len(panels)):
        layer, title = panels[index]
        ax = fig.add_axes([0.005 + panel_width * index, 0.0, panel_width - 0.005, 0.93])
        draw_side(ax, board, items, layer, colors, missing, board["name"] + "　" + title)
    ax_legend = fig.add_axes([0.895, 0.05, 0.1, 0.88])
    draw_legend(ax_legend, board, colors)
    fig.savefig(png_path, dpi=150, facecolor=fig.get_facecolor())
    print(f"図：{png_path}")
    return len(gaps) + len(edges) + len(bodies) + len(missing)
