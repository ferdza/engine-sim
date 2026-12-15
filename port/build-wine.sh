#!/usr/bin/env bash
# Cross-build engine-sim for Windows (clang + mingw-w64) to run under wine/Proton.
# Usage: port/build-wine.sh <deps-dir>   (deps-dir holds sdl2/, sdl2_image/ (mingw devel) and boost-install/)
# Needs: clang, lld, mingw-w64, cmake, ninja. Submodules must be checked out first.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEPS=$(realpath "${1:?deps dir required}")
SHIM="$ROOT/build-win/shim"

# 1. apply the submodule patches once
for p in delta-studio piranha simple-2d-constraint-solver; do
  git -C "$ROOT/dependencies/submodules/$p" apply --check "$ROOT/port/patches/$p.patch" 2>/dev/null \
    && git -C "$ROOT/dependencies/submodules/$p" apply "$ROOT/port/patches/$p.patch" || true
done

# 2. include shims (case-insensitive Windows header names)
mkdir -p "$SHIM"; cp -r "$ROOT/port/shim/." "$SHIM/"
L="$ROOT/dependencies/submodules/delta-studio/dependencies/libraries/D3DX/include"
for f in "$L"/*; do b=$(basename "$f"); l=${b,,}; [ "$b" != "$l" ] && ln -sf "$f" "$SHIM/$l"; done
mkdir -p "$SHIM/lib"; ln -sf /usr/x86_64-w64-mingw32/lib/libopengl32.a "$SHIM/lib/libOpenGL32.a"

V="$ROOT/dependencies/submodules/delta-studio/dependencies/libraries/vulkan/lib/x64/vulkan-1.lib"
cmake -S "$ROOT" -B "$ROOT/build-win" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_SYSTEM_NAME=Windows -DCMAKE_C_COMPILER=clang -DCMAKE_CXX_COMPILER=clang++ \
  -DCMAKE_C_COMPILER_TARGET=x86_64-w64-mingw32 -DCMAKE_CXX_COMPILER_TARGET=x86_64-w64-mingw32 \
  -DCMAKE_CXX_FLAGS="-fms-extensions -fpermissive -w -msse4.1 -DMINGW_HAS_SECURE_API=1 -include $SHIM/compat.h -I$SHIM" \
  -DCMAKE_C_FLAGS="-w -DMINGW_HAS_SECURE_API=1" \
  -DCMAKE_EXE_LINKER_FLAGS="-fuse-ld=lld -Wl,--allow-multiple-definition -L$SHIM/lib $V" \
  -DDISCORD_ENABLED=OFF -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -Wno-dev \
  -DCMAKE_PREFIX_PATH="$DEPS/sdl2/x86_64-w64-mingw32;$DEPS/sdl2_image/x86_64-w64-mingw32;$DEPS/boost-install" \
  -DBoost_NO_SYSTEM_PATHS=ON
cmake --build "$ROOT/build-win" --target engine-sim-app engine-sim-headless

# 3. runtime DLLs next to the exe (run it from build-win with: wine ./engine-sim-app.exe)
cp "$DEPS"/sdl2/x86_64-w64-mingw32/bin/SDL2.dll "$DEPS"/sdl2_image/x86_64-w64-mingw32/bin/SDL2_image.dll "$ROOT/build-win/"
cp /usr/lib/gcc/x86_64-w64-mingw32/*-win32/{libstdc++-6,libgcc_s_seh-1}.dll "$ROOT/build-win/"
