#!/bin/bash
# make_case.py で作ったフォルダで、マスを切って解く（1 つの計算に CPU 1 個）。
# 使い方: bash run_case.sh <計算のフォルダ> [くり返しの回数]
set -e
cd "$1"
export WM_PROJECT_DIR=/usr/share/openfoam      # Ubuntu の openfoam パッケージの設定の場所
if [ -n "$2" ]; then
  sed -i "s/endTime 800;/endTime $2;/" system/controlDict
fi
blockMesh > log.blockMesh 2>&1
surfaceFeatureExtract > log.surfaceFeatureExtract 2>&1
snappyHexMesh -overwrite > log.snappyHexMesh 2>&1
topoSet > log.topoSet 2>&1
checkMesh > log.checkMesh 2>&1 || true
rm -rf 0
cp -r 0.orig 0
simpleFoam > log.simpleFoam 2>&1
