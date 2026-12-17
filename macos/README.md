# PhysXSharp on macOS (Apple silicon)

`../build-macos.sh` builds the native wrapper `libPhysXSharpNative.dylib` against **PhysX 3.4.3**, the SDK the
StarWind / X-BTF server's Linux libraries were built from (wrapper "v1.9.9.1.8 version check 2", PhysXSharp
`7517ebf`, PhysX submodule `acbd071`). The repository's own submodule now points at PhysX 4.1 (`a2c0428`); the
server does not run that one.

```sh
brew install cmake ninja          # plus the Xcode command line tools and dotnet (~/.dotnet is fine)
./build-macos.sh                  # ~15 s after the first fetch; ends with the smoke test
CONFIG=checked ./build-macos.sh   # PhysX "checked" libs: API misuse reaches the error callback
ARCH=x86_64 ./build-macos.sh      # Intel Macs
```

What it does:

1. A partial, sparse clone of NVIDIAGameWorks/PhysX at `acbd071` into `.deps/PhysX-3.4` (sources only, ~30 MB).
2. `physx34-arm64.patch`: three NEON lane splats in `PsUnixNeonInlineAoS.h` that current clang rejects
   (`vdupq_lane_*(…, index)` with `index` up to 3 in branches that only run for 0–1).
3. The SDK's `make_osx64` makefiles copied to `make_osx_<arch>`: `-arch`, no `-msse2` on arm64, no `-Werror`,
   macOS 11 minimum, the command line tools' SDK path. Static libraries land in `build-macos/physx-libs`.
4. The wrapper (`PhysXSharpNative/CMakeLists.txt` takes `PHYSX_SDK` and `PHYSX_MACOS_LIBS`; with PhysX 3.4
   headers it uses the 3.4 include layout).
5. `SmokeTest`: the server's `Iterum.PhysX` NuGet package on top of the dylib: a station triangle mesh and a ship
   convex hull from `x-btf-server/X-BTF-Descriptions/ThingData/Mesh`, a raycast, and a dynamic hull teleported into
   the station step by step with its contacts printed. `DAMPING=100` shows the body's leftover solver velocity
   dying out. `SHIPSHIP="Teladi M6_Mesh"` then flies the hull through a still dynamic hull (an idle NPC; `SETTLE=200`
   lets it fall asleep first) and prints those contacts too.

   ```sh
   cd build-macos/smoke && SHIPSHIP="Teladi M6_Mesh" DAMPING=100 SETTLE=200 \
     dotnet SmokeTest.dll ~/LocalProjects/x-btf-server/X-BTF-Descriptions/ThingData/Mesh "Argon Chip Plant_Mesh" "Boron M5_Mesh"
   ```

Using it: put `libPhysXSharpNative.dylib` next to `GameServer.dll` (or any app on `Iterum.PhysX`) and run with
`DOTNET_ROLL_FORWARD=Major` on .NET 10. The full GameServer starts PhysX this way on macOS.

Known wrapper bugs seen while building (not fixed here): `delete shapesBuffer` should be `delete[]`
(`PhysXSharpNative.cpp:764`), `getGeometryByType` can fall off its end without a return, and
`computePenetration` takes its second geometry ref as `uint16_t`, truncating a 64-bit handle.
