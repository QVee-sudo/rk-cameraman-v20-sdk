#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
: "${RKNN_INCLUDE:?指定含 rknn_api.h 的目录}"
: "${RKNN_LIB:?指定含 librknnrt.so 的目录}"
compiler=${CC:-cc}
"$compiler" -O3 -ffp-contract=off -shared -fPIC project.c -lm -o project.so
"$compiler" -O2 -shared -fPIC -I"$RKNN_INCLUDE" rknn_bridge.c -L"$RKNN_LIB" -lrknnrt -o rknn_bridge.so
"${CXX:-c++}" -std=c++17 -O3 -ffp-contract=off -shared -fPIC floor.cpp -o floor.so
