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

## Wrapper v1.9.9.3.0

The native API (every export `Iterum.PhysX` 10.199.1.5 binds) is unchanged; what changed behind it:

- **Scenes step on the calling thread.** `initPhysics` used to give every scene one shared pool of
  `numThreads` workers (the managed side passes `Environment.ProcessorCount`): each map's `simulate()` handed its
  tasks to the pool and `fetchResults()` slept until they ran, behind the tasks of every other map. Now the
  dispatcher has no workers and PhysX runs the step inside `stepPhysics`. `PHYSXSHARP_WORKER_THREADS=N` brings a
  shared pool of N workers back.
- **Thread-safe registries.** Geometry, meshes, materials, query buffers and scenes were `std::map`s that map
  threads read while another map thread inserted (a mine's sphere, an AI's query buffers, a station's meshes): the
  `churn` bench below crashes the old library (SIGSEGV, 3 of 3 runs on 12 threads). They are now lock-free for
  readers, with a mutex for writers. Bodies live in their scene (`unordered_map`, one lookup per call).
- **Actor refs** come from one counter for all scenes: statics, terrains and characters are looked up by ref alone
  and used to collide between scenes.
- **Fixes**: contact reports read only the points extracted (up to 32; the count passed is that number, not the
  pair's total); trigger pairs no longer copy contact points nobody reads; `computePenetration` takes its second ref
  as 64-bit and returns zeros when nothing overlaps (it returned uninitialised stack); `getBounds` no longer reads
  an inflation the binding never passes; `setRigidDynamicWord` sets every shape, not the first; `new[]`/`delete`
  mismatch gone; `cleanupScene` releases its characters and bodies; unknown refs log an error instead of
  dereferencing a null inserted by `operator[]`; `setRigidStaticPosition`/`Rotation` keep the other half of the
  pose; `setTerrainPosition` moves the terrain (it looked in the statics); heightfield samples are freed.
- **Convex hulls get a gauss map** (`gaussMapLimit` 32, PhysX's default, instead of 256): faster support mapping
  for hulls of more than 32 vertices; the same hull, the same contacts.

## Bench

`Bench` builds server-like sectors through the same `Iterum.PhysX` package: kinematic triangle-mesh stations
(turning, pose pushed as a kinematic target) and asteroids, dynamic convex hulls (gravity off, damping 100, pose
pushed every other step), CCD missiles, kinematic "trigger" bodies (word0 = 1, a hull circling in each).

```sh
dotnet build macos/Bench/Bench.csproj -c Release -o build-macos/bench
cp build-macos/PhysXSharpNative/libPhysXSharpNative.dylib build-macos/bench/
cd build-macos/bench && SCENARIO=battle STEPS=3000 dotnet Bench.dll
#  SCENARIO=quiet|sector7|battle|churn  THREADS=N (sectors stepped at once)  CCD=0  TRIGGERS=0
```

It prints the step time (mean, p50, p99), the pose-push time, contacts and trigger reports per step, and a
digest of the contact data to compare two builds (equal digests: the same contacts).
