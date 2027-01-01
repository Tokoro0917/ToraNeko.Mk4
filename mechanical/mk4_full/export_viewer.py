"""機体の 3D を、ブラウザで回して見られる 1 つのページにする。

使い方:  python3 export_viewer.py   （先に export_boards.py と full_model.py を動かしておく。ふつうの Python でよい）
出力:    mk4_full.html … これ 1 つで開ける（ネットにつながっていなくても見られる）

【しくみ】viewer/page.html の決まった場所に、次の 3 つを入れる。
  - 3D を描く道具（viewer/three_bundle.js。three.js 0.160 を 1 つのファイルにまとめたもの）
  - 部品の形（build/mesh.json）
  - 基板の模様（build/ の SVG）。ページの中で、銅・レジスト・印刷を重ねて絵にする
  形と模様は、gzip で小さくしてから、文字（base64）にして入れる。
"""
import base64
import gzip
import json
from array import array
from pathlib import Path

HERE = Path(__file__).resolve().parent
BUILD = HERE / "build"
UNIT_MM = 0.002           # 座標を整数にするときの 1 目もり。2 バイトの整数で ±65mm まで入る
LAYERS = ["F.Cu", "B.Cu", "F.Mask", "B.Mask", "F.SilkS", "B.SilkS"]


def to_base64(kind, numbers):
    """数の並びを base64 の文字にする。kind は "h"（符号のある 2 バイト）か "I"（4 バイト）。"""
    return base64.b64encode(array(kind, numbers).tobytes()).decode("ascii")


def pack_part(item):
    """部品 1 つを、ページに入れる形にする。"""
    pieces = []
    for piece in item["pieces"]:
        positions = []
        for value in piece["positions"]:
            positions.append(round(value * 0.001 / UNIT_MM))
        pieces.append({"color": piece["color"], "pos": to_base64("h", positions), "idx": to_base64("I", piece["triangles"])})
    record = {"name": item["name"], "group": item["group"], "pieces": pieces}
    if "board" in item:
        record["board"] = item["board"]
    return record


def read_layers(parts):
    """使っている基板の、層の絵を読む。同じ基板（エンコーダの左右）は 1 回だけ。"""
    result = {}
    for item in parts:
        if "board" not in item:
            continue
        name = item["board"]["name"]
        result[name] = {}
        for layer in LAYERS:
            result[name][layer] = (BUILD / f"{name}_{layer}.svg").read_text(encoding="utf-8")
    return result


if __name__ == "__main__":
    mesh = json.loads((BUILD / "mesh.json").read_text(encoding="utf-8"))
    parts = []
    for item in mesh["parts"]:
        parts.append(pack_part(item))
    data = {"unit_mm": UNIT_MM, "colors": mesh["colors"], "parts": parts, "layers": read_layers(mesh["parts"])}
    packed = base64.b64encode(gzip.compress(json.dumps(data, ensure_ascii=False).encode("utf-8"), mtime=0)).decode("ascii")

    page = (HERE / "viewer" / "page.html").read_text(encoding="utf-8")
    bundle = (HERE / "viewer" / "three_bundle.js").read_text(encoding="utf-8")
    page = page.replace("/*THREE_BUNDLE*/", bundle.replace("</script>", "<\\/script>"))
    page = page.replace("/*MODEL_DATA*/", packed)
    (HERE / "mk4_full.html").write_text(page, encoding="utf-8")
    print(f"mk4_full.html {len(page) / 1000000:.1f}MB（部品 {len(parts)} 個）")
