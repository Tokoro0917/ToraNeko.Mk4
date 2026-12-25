"""
エンコーダの磁石の強さの見積もり（Mk4）

AS5047P は、チップの面の、半径 1.1mm の円の上で、磁石の強さ（面に垂直な向き）が 35〜70mT のときに
いちばん正しく測れる（AS5047P のデータシート v2-00 の Figure 7）。
磁石の直径・厚さ・距離から、その強さを計算して、どの厚さの磁石を買えばよいかを決める。

計算のしかた：
  径方向（直径の向き）に着磁した円板は、横の丸い面に「N の印」と「S の印」が並んだものと同じ磁場を作る。
  横の面を細かい四角に分けて、1 つ 1 つが作る磁場を足し合わせる。
  まわりの鉄（軸受）は計算に入れていない。軸受は磁石の磁場を横へ逃がすので、実物はこれより弱くなる見込み。

動かし方：python magnet_field.py
"""
import math

# ---- 調整用パラメータ ----
MAGNET_D_MM = 4.0                      # 磁石の直径
MAGNET_THICKNESSES_MM = [1.0, 1.5, 2.0]  # くらべる厚さ
MAGNET_STRENGTHS_T = {"N35": 1.20, "N42": 1.30, "N52": 1.45}  # 材料の強さ（残留磁束密度）の目安 [T]
MAGNET_TO_IC_MM = [0.6, 0.7]           # 磁石から IC の表面まで（IC の厚さが 1.2mm のときと、1.1mm のとき。drive.py）
IC_TO_CHIP_MM = 0.306                  # IC の表面から、中のチップの面まで（データシートの Figure 44。±0.1）
SENSOR_RADIUS_MM = 1.1                 # チップの上の、測る円の半径
FIELD_MIN_MT = 35
FIELD_MAX_MT = 70


def magnet_field_mt(diameter, thickness, distance, strength_t):
    """磁石の面から distance [mm] はなれた、半径 1.1mm の所の、面に垂直な磁場 [mT] を返す"""
    magnet_radius = diameter / 2
    angle_count = 360
    layer_count = 50
    small_area = (2 * math.pi * magnet_radius / angle_count) * (thickness / layer_count)
    total = 0.0
    for i in range(angle_count):
        angle = (i + 0.5) * 2 * math.pi / angle_count
        for layer in range(layer_count):
            depth = (layer + 0.5) * thickness / layer_count
            dx = SENSOR_RADIUS_MM - magnet_radius * math.cos(angle)
            dy = magnet_radius * math.sin(angle)
            dz = distance + depth
            length = math.sqrt(dx * dx + dy * dy + dz * dz)
            total = total + strength_t * math.cos(angle) * small_area * dz / length ** 3
    return total / (4 * math.pi) * 1000


def main():
    print(f"ちょうどよい強さ：{FIELD_MIN_MT}〜{FIELD_MAX_MT}mT")
    for thickness in MAGNET_THICKNESSES_MM:
        for name, strength_t in MAGNET_STRENGTHS_T.items():
            near = magnet_field_mt(MAGNET_D_MM, thickness, MAGNET_TO_IC_MM[0] + IC_TO_CHIP_MM, strength_t)
            far = magnet_field_mt(MAGNET_D_MM, thickness, MAGNET_TO_IC_MM[1] + IC_TO_CHIP_MM, strength_t)
            result = "よい"
            if near > FIELD_MAX_MT:
                result = "強すぎる"
            if near < FIELD_MIN_MT:
                result = "弱すぎる"
            print(f"φ{MAGNET_D_MM} × {thickness}mm {name}：{far:.0f}〜{near:.0f}mT  {result}")


main()
