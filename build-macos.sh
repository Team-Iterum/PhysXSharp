#!/usr/bin/env bash
# Build PhysX 3.4 (the version the StarWind / X-BTF server runs on Linux) and libPhysXSharpNative.dylib natively on
# macOS (Apple silicon arm64 by default, ARCH=x86_64 for Intel), then run the smoke test.
#
#   ./build-macos.sh            # fetch PhysX if needed, build release, build the wrapper, run macos/SmokeTest
#   CONFIG=checked ./build-macos.sh   # PhysX "checked" libs: API misuse reaches the error callback ([PhysX Error])
#   SKIP_TEST=1 ./build-macos.sh
#
# Needs: Xcode command line tools (clang), cmake, ninja (brew install cmake ninja), git, dotnet (for the test).
# Output: build-macos/PhysXSharpNative/libPhysXSharpNative.dylib. Put it next to GameServer.dll (or any app that
# loads Iterum.PhysX): AdvancedDLSupport resolves "PhysXSharpNative" to it.
set -euo pipefail

root="$(cd "$(dirname "$0")" && pwd)"
arch="${ARCH:-$(uname -m)}"
config="${CONFIG:-release}"
# PhysX commit of the 3.4 branch the Linux server's libs were built from (submodule pointer of tag-era commit 7517ebf).
physx_commit="${PHYSX_COMMIT:-acbd071531ca4f3e2a82525b92f60824178c39fa}"
physx="${PHYSX34_DIR:-$root/.deps/PhysX-3.4}"

say() { printf '\033[36m== %s\033[0m\n' "$*"; }

# 1. PhysX 3.4 sources: a partial, sparse clone of just the SDK sources (~30 MB instead of the 800 MB repository).
if [ ! -d "$physx/PhysX_3.4/Source" ]; then
    say "Fetching PhysX 3.4 sources ($physx_commit) into $physx"
    mkdir -p "$physx"
    git -C "$physx" init -q
    git -C "$physx" remote add origin https://github.com/NVIDIAGameWorks/PhysX.git 2>/dev/null || true
    git -C "$physx" config extensions.partialClone origin
    git -C "$physx" sparse-checkout init --no-cone
    cat > "$physx/.git/info/sparse-checkout" <<'EOF'
/PxShared/include/
/PxShared/src/
/PhysX_3.4/Include/
/PhysX_3.4/Source/
!/PhysX_3.4/Source/compiler/vc*
!/PhysX_3.4/Source/compiler/resource*
!/PhysX_3.4/Source/GpuRigidBodies
!/PxShared/src/compiler/vc*
EOF
    git -C "$physx" fetch --depth 1 --filter=blob:none origin "$physx_commit"
    git -C "$physx" checkout -q FETCH_HEAD
fi

# 2. Patches for current clang on arm64 (see macos/README.md).
if git -C "$physx" apply --check "$root/macos/physx34-arm64.patch" 2>/dev/null; then
    say "Applying macos/physx34-arm64.patch"
    git -C "$physx" apply "$root/macos/physx34-arm64.patch"
fi

# 3. PhysX static libraries: the SDK's own osx64 makefiles, retargeted (arch, no SSE, no -Werror, the CLT SDK path).
make_dir="$physx/PhysX_3.4/Source/compiler/make_osx_$arch"
if [ ! -f "$make_dir/Makefile" ]; then
    say "Preparing $make_dir"
    rm -rf "$make_dir"
    cp -R "$physx/PhysX_3.4/Source/compiler/make_osx64" "$make_dir"
    for f in "$make_dir"/Makefile*.mk; do
        sed -i '' -e "s/-arch x86_64/-arch $arch/g" -e 's/-mmacosx-version-min=10.9/-mmacosx-version-min=11.0 -Wno-everything/g' \
            -e 's/ -Werror//g' "$f"
        [ "$arch" = arm64 ] && sed -i '' -e 's/ -msse2//g' "$f"
    done
    sed -i '' "s|^APPLE_OSX_SDK_CURRENT_VERSION :=.*|APPLE_OSX_SDK_CURRENT_VERSION := $(xcrun --show-sdk-path)|" "$make_dir/Makefile"
fi
say "Building PhysX 3.4 ($config, $arch)"
make -C "$make_dir" -j"$(sysctl -n hw.ncpu)" "$config" > "$make_dir/build-$config.log" 2>&1 \
    || { tail -40 "$make_dir/build-$config.log"; exit 1; }

suffix=""
case "$config" in checked) suffix=CHECKED ;; profile) suffix=PROFILE ;; debug) suffix=DEBUG ;; esac
libs="$root/build-macos/physx-libs"
rm -rf "$libs" && mkdir -p "$libs"
# The wrapper links the release names (libPhysX3.a ...): copy the chosen configuration under those names.
for f in "$physx"/PhysX_3.4/Lib/osx64/*"$suffix".a "$physx"/PxShared/lib/osx64/*"$suffix".a; do
    base="$(basename "$f")"
    [ -n "$suffix" ] || case "$base" in *CHECKED.a|*PROFILE.a|*DEBUG.a) continue ;; esac
    cp "$f" "$libs/${base%$suffix.a}.a"
done
lipo -info "$libs/libPhysX3.a"

# 4. The wrapper.
say "Building libPhysXSharpNative.dylib"
cmake -S "$root/PhysXSharpNative" -B "$root/build-macos" -G Ninja -Wno-dev -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_OSX_ARCHITECTURES="$arch" -DPHYSX_SDK="$physx" -DPHYSX_MACOS_LIBS="$libs" > /dev/null
cmake --build "$root/build-macos"
dylib="$root/build-macos/PhysXSharpNative/libPhysXSharpNative.dylib"
file "$dylib"

# 5. Smoke test through the server's Iterum.PhysX package.
if [ -z "${SKIP_TEST:-}" ]; then
    say "Smoke test"
    dotnet="${DOTNET:-$(command -v dotnet || echo "$HOME/.dotnet/dotnet")}"
    export DOTNET_ROOT="${DOTNET_ROOT:-$(dirname "$dotnet")}" DOTNET_ROLL_FORWARD=Major
    "$dotnet" build "$root/macos/SmokeTest/SmokeTest.csproj" -c Release -o "$root/build-macos/smoke" -v quiet -nologo
    (cd "$root/build-macos/smoke" && "$dotnet" SmokeTest.dll)
fi
say "Done: $dylib"
