"""Mk4 の羽根の形を、流体の計算（OpenFOAM の simpleFoam）でくらべるための、計算の用意をする。

使い方:  python3 make_case.py <計算のフォルダ> [名前=値 ...]      （cadquery が必要）
         そのあと  bash run_case.sh <計算のフォルダ>  で解き、  python3 post.py <計算のフォルダ>  で読む
やり方は KOGUMA Mk4 の docs/calc/fan_cfd/ と同じ（羽根のまわりだけを、回る座標で解く。MRF という）。

【座標】ファンの中心が原点。z は床からの高さ [mm]。STL は m の単位で書き出す。
【計算する所】
  - スカートの中は、下フレームの穴の下の「部屋」で表す。部屋の底に小さな穴をあけ、外の空気とつなぐ。
    穴の広さ ＝ スカートのまわりの長さ 153mm × 床とのすき間（leak）。これが、スカートの漏れの代わりになる
  - 上はメイン基板の下の面（床から 11.44）でふさがっている。横（中心から 16mm）は外の空気
  - モーターを差すハブとモーターは、太さ φ8 の動かない円柱にする。腕・耳は入れていない
"""
import math
import os
import sys

import cadquery as cq
from shapely.geometry import LineString

OUT = sys.argv[1]

# 形の指定。書かなかったものは、この値（2026-12-28 の時点の羽根）になる
SHAPE = {
    "tip": 7.0,        # 羽の先の半径
    "blades": 9,       # 羽の数
    "height": 2.0,     # 羽の高さ
    "sweep": 0.0,      # 羽の曲がり [度]。内の端から先までに、回る向きと逆へ回る角度。0 はまっすぐ
    "inner": 1.3,      # 羽の内の端の半径（1.3 はハブの中＝真ん中から生えている）
    "blade_t": 0.6,    # 羽の厚さ
    "rim": 1,          # 1：羽の先に、一緒に回る外の壁がある　0：ない
    "gap": 0.5,        # 羽根の下の端と、下フレームのすき間
    "ring": 10.1,      # 止まった輪の内の半径。0 なら輪なし
    "hole": 4.5,       # 下フレームの吸い込みの穴の半径
    "leak": 0.10,      # スカートと床のすき間（漏れの大きさ）
    "rpm": 120000,     # 回転数
    "cell": 0.6,       # いちばん大きいマスの大きさ。羽根のまわりは、この 1/4
}
for arg in sys.argv[2:]:
    name, value = arg.split("=")
    if name not in SHAPE:
        raise SystemExit(f"{name} という指定はない（{list(SHAPE)} のどれか）")
    SHAPE[name] = float(value)

BLADES = int(SHAPE["blades"])
TIP_R = SHAPE["tip"]
HAS_RIM = SHAPE["rim"] == 1
HAS_RING = SHAPE["ring"] > 0
OMEGA_RAD_S = SHAPE["rpm"] * 2 * math.pi / 60

SKIRT_LENGTH = 153.4       # 一次スカートのまわりの長さ（19.3 と 57.4 の長方形）[mm]
FRAME_TOP_Z = 2.0          # 下フレームの上の面
BLADE_BOTTOM_Z = FRAME_TOP_Z + SHAPE["gap"]
BLADE_TOP_Z = BLADE_BOTTOM_Z + SHAPE["height"]
PLATE_TOP_Z = BLADE_TOP_Z + 0.6
RIM_T = 0.6
HUB_R = 1.6
SOCKET_R = 4.0             # モーターを差すハブの外の半径
SOCKET_BOTTOM_Z = PLATE_TOP_Z + 0.5
RING_TOP_Z = PLATE_TOP_Z + 0.44
BOARD_Z = 11.44            # メイン基板の下の面
HALF = 16.2                # 計算する所の、中心から横の端まで
ROOM_BOTTOM_Z = -3.0       # 部屋の底（漏れの穴のある板の上の面）
BOTTOM_Z = -4.6            # 計算する所のいちばん下（外の空気）
LEAK_R = math.sqrt(SKIRT_LENGTH * SHAPE["leak"] / math.pi)

OUTER_R = TIP_R            # 羽根の外の半径
if HAS_RIM:
    OUTER_R = TIP_R + RIM_T
# 回る座標で解く範囲（羽根より少し大きい円柱）
ZONE_R = OUTER_R + 0.3
ZONE_BOTTOM_Z = FRAME_TOP_Z + SHAPE["gap"] / 2
ZONE_TOP_Z = PLATE_TOP_Z + 0.25


def cylinder(radius, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).circle(radius).extrude(z1 - z0)


def blade(number):
    """number 番目の羽。中心の線を点で並べ、厚さを付けて、上へ伸ばす。"""
    points = []
    steps = 24
    start_r = SHAPE["inner"]
    end_r = TIP_R + 0.3
    for i in range(steps + 1):
        r = start_r + (end_r - start_r) * i / steps
        angle = math.radians(360.0 / BLADES * number)
        angle = angle - math.radians(SHAPE["sweep"]) * math.log(r / start_r) / math.log(TIP_R / start_r)
        points.append((r * math.cos(angle), r * math.sin(angle)))
    outline = LineString(points).buffer(SHAPE["blade_t"] / 2, cap_style=2)
    corners = list(outline.exterior.coords)[:-1]
    shape = cq.Workplane("XY").workplane(offset=BLADE_BOTTOM_Z).polyline(corners).close()
    return shape.extrude(BLADE_TOP_Z + 0.1 - BLADE_BOTTOM_Z)


def impeller():
    body = cylinder(OUTER_R, BLADE_TOP_Z, PLATE_TOP_Z)
    body = body.union(cylinder(HUB_R, BLADE_BOTTOM_Z, BLADE_TOP_Z + 0.1))
    for number in range(BLADES):
        body = body.union(blade(number))
    if HAS_RIM:
        rim = cylinder(OUTER_R, BLADE_BOTTOM_Z, PLATE_TOP_Z).cut(cylinder(TIP_R, BLADE_BOTTOM_Z - 1, PLATE_TOP_Z + 1))
        body = body.union(rim)
    return body.intersect(cylinder(OUTER_R, BLADE_BOTTOM_Z - 1, PLATE_TOP_Z + 1))


def frame():
    """下フレームから下の、詰まった塊。部屋・漏れの穴・外の空気の所をくり抜く。"""
    size = 2 * HALF + 2
    body = cq.Workplane("XY").workplane(offset=BOTTOM_Z - 1).rect(size, size).extrude(FRAME_TOP_Z - BOTTOM_Z + 1)
    body = body.cut(cylinder(SHAPE["hole"], ROOM_BOTTOM_Z, FRAME_TOP_Z + 1))
    if LEAK_R > 0:
        body = body.cut(cylinder(LEAK_R, ROOM_BOTTOM_Z - 0.6, ROOM_BOTTOM_Z + 0.1))
        body = body.cut(cylinder(SHAPE["hole"], BOTTOM_Z - 2, ROOM_BOTTOM_Z - 0.5))
    return body


def write_stl(part, name):
    folder = os.path.join(OUT, "constant/triSurface")
    os.makedirs(folder, exist_ok=True)
    small = cq.Workplane().add(part.val().scale(0.001))      # mm → m
    cq.exporters.export(small, os.path.join(folder, name + ".stl"), tolerance=2e-6, angularTolerance=0.1)


def write(path, kind, text):
    """OpenFOAM の設定のファイルを 1 つ書く。"""
    full = os.path.join(OUT, path)
    os.makedirs(os.path.dirname(full), exist_ok=True)
    name = os.path.basename(path)
    with open(full, "w") as f:
        f.write("FoamFile { version 2.0; format ascii; class " + kind + "; object " + name + "; }\n" + text)


def m(value_mm):
    return f"{value_mm / 1000:.6g}"


def write_mesh_settings(walls):
    n_side = round(2 * HALF / SHAPE["cell"])
    n_up = round((BOARD_Z - BOTTOM_Z) / SHAPE["cell"])
    corners = ""
    for z in [BOTTOM_Z, BOARD_Z]:
        corners += f"(-{HALF} -{HALF} {z}) ({HALF} -{HALF} {z}) ({HALF} {HALF} {z}) (-{HALF} {HALF} {z}) "
    write("system/blockMeshDict", "dictionary", f"""
convertToMeters 0.001; vertices ( {corners} );
blocks ( hex (0 1 2 3 4 5 6 7) ({n_side} {n_side} {n_up}) simpleGrading (1 1 1) );
boundary (
  inlet {{ type patch; faces ((0 3 2 1)); }}
  board {{ type wall; faces ((4 5 6 7)); }}
  outlet {{ type patch; faces ((0 1 5 4) (1 2 6 5) (2 3 7 6) (3 0 4 7)); }}
);
""")
    levels = {"impeller": 2, "ring": 2, "frame": 1, "socket": 1}   # 1 つ上がるごとに、マスが半分の大きさになる
    geometry = ""
    surfaces = ""
    features = ""
    extract = ""
    for wall in walls:
        geometry += f"{wall}.stl {{ type triSurfaceMesh; name {wall}; }}\n"
        surfaces += f"{wall} {{ level ({levels[wall]} {levels[wall]}); patchInfo {{ type wall; }} }}\n"
        features += f'{{ file "{wall}.eMesh"; level {levels[wall]}; }}\n'
        extract += f"{wall}.stl {{ extractionMethod extractFromSurface; extractFromSurfaceCoeffs {{ includedAngle 150; }} writeObj no; }}\n"
    write("system/surfaceFeatureExtractDict", "dictionary", extract)
    write("system/snappyHexMeshDict", "dictionary", f"""
castellatedMesh true; snap true; addLayers false;
geometry {{ {geometry}
  fine {{ type searchableCylinder; point1 (0 0 {m(FRAME_TOP_Z - 0.3)}); point2 (0 0 {m(PLATE_TOP_Z + 0.4)}); radius {m(OUTER_R + 0.8)}; }} }}
castellatedMeshControls {{ maxLocalCells 6000000; maxGlobalCells 6000000; minRefinementCells 5; maxLoadUnbalance 0.1; nCellsBetweenLevels 2;
  features ( {features} ); refinementSurfaces {{ {surfaces} }} resolveFeatureAngle 30;
  refinementRegions {{ fine {{ mode inside; levels ((1e15 2)); }} }}
  locationInMesh ({m(HALF - 1.37)} 0.00013 {m(8.123)}); allowFreeStandingZoneFaces true; }}
snapControls {{ nSmoothPatch 3; tolerance 2.0; nSolveIter 30; nRelaxIter 5; nFeatureSnapIter 10; implicitFeatureSnap false; explicitFeatureSnap true; multiRegionFeatureSnap false; }}
addLayersControls {{ relativeSizes true; layers {{ }} expansionRatio 1.0; finalLayerThickness 0.3; minThickness 0.1; nGrow 0; featureAngle 60;
  nRelaxIter 3; nSmoothSurfaceNormals 1; nSmoothNormals 3; nSmoothThickness 10; maxFaceThicknessRatio 0.5; maxThicknessToMedialRatio 0.3;
  minMedianAxisAngle 90; nBufferCellsNoExtrude 0; nLayerIter 50; }}
meshQualityControls {{ maxNonOrtho 65; maxBoundarySkewness 20; maxInternalSkewness 4; maxConcave 80; minVol 1e-22; minTetQuality 1e-15;
  minArea -1; minTwist 0.02; minDeterminant 0.001; minFaceWeight 0.05; minVolRatio 0.01; minTriangleTwist -1; nSmoothScale 4; errorReduction 0.75;
  relaxed {{ maxNonOrtho 75; }} }}
mergeTolerance 1e-6;
""")
    write("system/topoSetDict", "dictionary", f"""
actions (
  {{ name rotorCells; type cellSet; action new; source cylinderToCell; sourceInfo {{ p1 (0 0 {m(ZONE_BOTTOM_Z)}); p2 (0 0 {m(ZONE_TOP_Z)}); radius {m(ZONE_R)}; }} }}
  {{ name rotor; type cellZoneSet; action new; source setToCellZone; sourceInfo {{ set rotorCells; }} }}
);
""")


def write_solver_settings():
    write("system/controlDict", "dictionary", """
application simpleFoam; startFrom latestTime; startTime 0; stopAt endTime; endTime 800; deltaT 1;
writeControl timeStep; writeInterval 100; purgeWrite 3; writeFormat ascii; writePrecision 8; timeFormat general; runTimeModifiable true;
""")
    write("system/fvSchemes", "dictionary", """
ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; grad(U) cellLimited Gauss linear 1; }
divSchemes { default none; div(phi,U) bounded Gauss linearUpwind grad(U); div(phi,k) bounded Gauss upwind; div(phi,omega) bounded Gauss upwind;
  div((nuEff*dev2(T(grad(U))))) Gauss linear; }
laplacianSchemes { default Gauss linear limited corrected 0.5; }
interpolationSchemes { default linear; }
snGradSchemes { default limited corrected 0.5; }
wallDist { method meshWave; }
""")
    write("system/fvSolution", "dictionary", """
solvers {
  p { solver GAMG; smoother GaussSeidel; tolerance 1e-7; relTol 0.05; }
  "(U|k|omega)" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0.1; }
}
SIMPLE { nNonOrthogonalCorrectors 0; consistent no; }
relaxationFactors { fields { p 0.25; } equations { U 0.6; k 0.5; omega 0.5; } }
""")
    write("constant/transportProperties", "dictionary", "transportModel Newtonian; nu 1.5e-05;\n")
    write("constant/turbulenceProperties", "dictionary", "simulationType RAS; RAS { RASModel kOmegaSST; turbulence on; printCoeffs on; }\n")
    write("constant/MRFProperties", "dictionary",
          f"MRF1 {{ cellZone rotor; active yes; nonRotatingPatches (); origin (0 0 0); axis (0 0 1); omega {OMEGA_RAD_S:.4f}; }}\n")


def write_start_values():
    """はじめの値と、壁・外の空気との境目の決まり。外の空気は圧力 0。"""
    open_air = '"(inlet|outlet)"'
    write("0.orig/U", "volVectorField", f"""dimensions [0 1 -1 0 0 0 0]; internalField uniform (0 0 0);
boundaryField {{ ".*" {{ type noSlip; }} impeller {{ type fixedValue; value uniform (0 0 0); }}
  {open_air} {{ type pressureInletOutletVelocity; value uniform (0 0 0); }} }}
""")
    write("0.orig/p", "volScalarField", f"""dimensions [0 2 -2 0 0 0 0]; internalField uniform 0;
boundaryField {{ ".*" {{ type zeroGradient; }} {open_air} {{ type totalPressure; p0 uniform 0; value uniform 0; }} }}
""")
    write("0.orig/k", "volScalarField", f"""dimensions [0 2 -2 0 0 0 0]; internalField uniform 5;
boundaryField {{ ".*" {{ type kqRWallFunction; value uniform 5; }} {open_air} {{ type inletOutlet; inletValue uniform 5; value uniform 5; }} }}
""")
    write("0.orig/omega", "volScalarField", f"""dimensions [0 0 -1 0 0 0 0]; internalField uniform 10000;
boundaryField {{ ".*" {{ type omegaWallFunction; value uniform 10000; }} {open_air} {{ type inletOutlet; inletValue uniform 10000; value uniform 10000; }} }}
""")
    write("0.orig/nut", "volScalarField", f"""dimensions [0 2 -1 0 0 0 0]; internalField uniform 0;
boundaryField {{ ".*" {{ type nutkWallFunction; value uniform 0; }} {open_air} {{ type calculated; value uniform 0; }} }}
""")


if __name__ == "__main__":
    walls = ["impeller", "frame", "socket"]
    write_stl(impeller(), "impeller")
    write_stl(frame(), "frame")
    write_stl(cylinder(SOCKET_R, SOCKET_BOTTOM_Z, BOARD_Z + 1), "socket")
    if HAS_RING:
        ring = cylinder(SHAPE["ring"] + 0.8, FRAME_TOP_Z - 0.1, RING_TOP_Z).cut(cylinder(SHAPE["ring"], FRAME_TOP_Z - 1, RING_TOP_Z + 1))
        write_stl(ring, "ring")
        walls.append("ring")
    write_mesh_settings(walls)
    write_solver_settings()
    write_start_values()
    with open(os.path.join(OUT, "shape.txt"), "w") as f:       # post.py が回転数などを読む
        for name in SHAPE:
            f.write(f"{name}={SHAPE[name]}\n")
    print(f"用意した：{OUT}")
