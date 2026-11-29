#!/usr/bin/env bash
# 构建本地只读诊断/半径同步插件 DiagBeamMapping。
# 不修改共享 SOFA 安装；只在自己的目录生成 libDiagBeamMapping.so。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$HERE"
while [[ ! -f "$ROOT/activate.sh" && "$ROOT" != "/" ]]; do
  ROOT="$(dirname "$ROOT")"
done
if [[ ! -f "$ROOT/activate.sh" ]]; then
  echo "cannot locate endovascular root (activate.sh) from $HERE" >&2
  exit 1
fi
source "$ROOT/activate.sh" >/dev/null

INCS="-I$SOFA_ROOT/include/Sofa.Config -I$SOFA_ROOT/include/Sofa.Helper \
-I$SOFA_ROOT/include/Sofa.Core -I$SOFA_ROOT/include/Sofa.Simulation.Core \
-I$SOFA_ROOT/include/Sofa.DefaultType"
for d in "$SOFA_ROOT"/include/*; do
  case "$d" in
    *Sofa.Simulation) ;;  # 跳过 compat 重复头文件（必须用 Sofa.Simulation.Core）
    *) INCS="$INCS -I$d" ;;
  esac
done
INCS="$INCS -I$SOFA_ROOT/include \
-I$SOFA_ROOT/plugins/BeamAdapter/include \
-I$SOFA_ROOT/plugins/SofaImplicitField/include"

LIBS="-L$SOFA_ROOT/lib -L$SOFA_ROOT/plugins/BeamAdapter/lib \
-lBeamAdapter -lSofa.Core -lSofa.Helper -lSofa.Simulation.Core \
-lSofa.DefaultType -lSofa.Component.Collision.Geometry"

g++ -std=c++17 -O2 -fPIC -shared $INCS "$HERE/DiagMultiAdaptiveBeamMapping.cpp" $LIBS \
  -o "$HERE/libDiagBeamMapping.so"

echo "built $HERE/libDiagBeamMapping.so"
echo "add to plugin path: export SOFA_PLUGIN_PATH=$HERE:\$SOFA_PLUGIN_PATH"
