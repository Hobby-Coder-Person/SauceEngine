# Sauce Engine

**Sauce** is a modernized fork of the Source engine. It is based on
[nillerusr/source-engine](https://github.com/nillerusr/source-engine), which
builds on the TF2 2018 source leak. Sauce adds modern physics, navmesh-based
NPC navigation, server monitoring and a set of performance fixes.

> **Not for commercial use.** The engine code comes from Valve's leaked source.
> You may not sell it, or anything built from it.

> **Status: early, tested on a dedicated server.** Everything below builds on
> Windows (VS2022). A dedicated server loads HL2DM maps and HL2 single-player
> maps (d1_trainstation_02, d1_canals_01) on both physics backends, builds and
> saves Recast navmeshes, routes NPCs over them, and serves `/metrics`. Jolt
> passes the same physics test harness as IVP (`vphysics_jolt/tests`). The
> client runs HL2 maps with shaders compiled from this tree (see Running). Not
> yet tried: a full play-through, vehicles and ragdolls in play, and Linux.

---

## What Sauce adds

### Jolt Physics backend (`--physics=jolt`)
- `vphysics_jolt/` is a new physics module that implements Source's
  `vphysics` interfaces on top of [Jolt Physics](https://github.com/jrouwe/JoltPhysics).
  It covers rigid bodies, collision models (`.phy`), traces, constraints,
  ragdolls, motion and shadow controllers, fluids, the player controller and
  vehicles.
- It builds to the same `vphysics.dll` / `vphysics.so`, so the launcher and
  dedicated server load it with no code changes.
- Jolt runs simulation on a multi-threaded job system sized to your CPU.
- The original IVP physics stays the default (`--physics=ivp`).

### Recast/Detour navmesh for NPCs
- `recastnav/` is a static library built from
  [Recast Navigation](https://github.com/recastnavigation/recastnavigation)
  (Recast, Detour, DetourCrowd, DetourTileCache).
- `game/server/recast/` builds a tiled navmesh from world brushes,
  displacements and static props. It saves the mesh to `maps/<map>.rcnav` and
  loads it again when the level loads.
- By default NPCs use the navmesh only on maps that have no node graph, so
  maps that ship one keep stock behaviour. `ai_use_recast` controls this:
  - `0`: off
  - `1`: only on maps without a node graph (default)
  - `2`: also when a node route fails
  - `3`: prefer the navmesh
- Commands and settings: `recast_build`, `recast_save`, `recast_load`,
  `recast_clear`, `recast_testpath`, `recast_debug 0/1/2`, `recast_autobuild`.
- Testing on a dedicated server (cheats on): `recast_npc_test [maxdist]` sends
  every ground NPC to a random reachable navmesh point, `recast_npc_report [all]`
  shows how many arrived, and `ai_route_stats [reset]` counts local, node-graph
  and Recast routes.

### Server metrics for Apache HertzBeat / Prometheus
- The server can serve a `GET /metrics` endpoint in Prometheus text format,
  on both dedicated and listen servers. It reports:
  - fps and frame time
  - CPU
  - players and connections
  - network in/out
  - memory
  - edicts
  - uptime
  - map and hostname
- It is **off by default** and bound to localhost. Settings: `sv_metrics_enable`,
  `sv_metrics_port` (27020), `sv_metrics_ip`, `sv_metrics_allow` (IP/CIDR
  allowlist) and `sv_metrics_token` (bearer token).
- `hertzbeat/app-source_engine.yml` is a ready-made
  [HertzBeat](https://hertzbeat.apache.org) monitor template. See
  [hertzbeat/README.md](hertzbeat/README.md).

### Splash fluid (`sauce_fluid_*`)
A port of [Splash](https://github.com/matsuoka-601/Splash)'s MLS-MPM fluid
solver, running inside the HL2 client (`game/client/sauce_fluid/`). Splash runs
on WebGPU compute shaders; this engine has Direct3D 9, so the solver runs on the
CPU with Splash's kernels and constants: P2G momentum, P2G stress (Tait
pressure, viscosity), grid update and G2P.
- The scatter passes are slab-coloured: particles are sorted into 4-cell
  x-slabs, and even and odd slabs run in parallel without atomics. The gathers
  run on the engine thread pool.
- When the fluid is spawned, every grid cell is tested against the map. Water
  pools on floors and stops at walls.
- Your body is a moving solid that pushes the water, replacing Splash's mouse.
- Drawn like Splash's particle mode: lit spheres, tinted by the map's lighting,
  turning to foam with speed.

Console commands:

| Command | What it does |
|---|---|
| `sauce_fluid_spawn [particles] [width] [height]` | Drops a dam-break block in front of you. Defaults: 20000 particles, 40×32 cells. |
| `sauce_fluid_clear` | Removes the fluid. |
| `sauce_fluid_stats` | Prints the particle count and step/draw times. |

Tuning cvars: `sauce_fluid_cellsize` (world units per cell, default 4),
`sauce_fluid_radius`, `sauce_fluid_color`, `sauce_fluid_push`, and Splash's
`sauce_fluid_stiffness`, `sauce_fluid_restdensity`, `sauce_fluid_viscosity`,
`sauce_fluid_gravity` and `sauce_fluid_dt`.

Measured in a 4-core VM: 14,326 particles take 4.7 ms per step and 0.4 ms to
draw. The fluid is client-side only: each player sees their own.

### Performance and toolchain fixes
- **CPU detection fix.** The old CPUID code reported 1 core on most modern
  CPUs, which silently turned off multithreaded D3D and queued rendering. Core
  counts now come from the OS.
- **Job threads.** The pools scale with your physical cores (up to 8). Before,
  they were hard-capped at 3–4.
- **Frame pacing.** A 1 ms Windows timer and a high-resolution waitable timer
  make `fps_max` limiting accurate.
- **x64 SIMD math.** The SSE paths for sqrt, rsqrt, VectorNormalize and SIMD
  int conversion are now enabled in 64-bit builds. Before, these fell back to
  plain C.
- **Release builds.** MSVC release builds now use `/OPT:REF /OPT:ICF /Gw`,
  turn off incremental linking, use a correct x64 subsystem version, and LTO
  now actually works for static libraries.

---

## Building

Sauce uses the [waf](https://waf.io/book) build system and needs Python 3.

```sh
git clone --recursive https://github.com/Hobby-Coder-Person/SauceEngine.git
cd SauceEngine
python waf configure -T release --build-games=hl2 --prefix=out
python waf build
python waf install
```

On Windows, install Visual Studio 2022 (or its Build Tools) with the C++
workload. waf finds it on its own.

### Configure options

| Option | Values | What it does |
|---|---|---|
| `-T`, `--build-type` | `release`, `debug`, `fast`, `fastnative`, ... | Build type (required) |
| `--build-games` | `hl2`, `episodic`, `hl2mp`, `portal`, `hl1`, `cstrike`, `dod` | Which game DLLs to build |
| `--physics` | `ivp` (default), `jolt` | Physics backend |
| `--enable-lto` | | Link-time optimization (MSVC LTCG / `-flto`) |
| `--simd` | `default`, `sse2`, `avx`, `avx2` | Raise the CPU baseline (applies to all targets) |
| `--simd-quaternion` | | SIMD quaternion bone math (changes FP results; opt-in) |
| `--pgo` | `off`, `instrument`, `optimize` | MSVC profile-guided optimization (needs `--enable-lto`) |
| `-d`, `--dedicated` | | Build the dedicated server |
| `-4`, `--32bits` | | 32-bit build |
| `--tests` | | Build the unit tests |

`--simd` and `--simd-quaternion` change floating-point results. Client and
server must be built with the same values.

### Running
You need the game content of a game you own (for example Half-Life 2).

1. Make a game folder: copy `out/hl2_launcher.exe` and `out/bin/` into it, and
   copy (or hard-link) the `hl2/` and `platform/` folders from your Steam
   install. Put `out/hl2/bin/client.dll` and `server.dll` in its `hl2/bin/`,
   and copy `dxsupport*.cfg` from Steam's `Half-Life 2/bin/` into its `bin/`.
2. **Build the shaders.** Retail HL2 shader files don't match this engine and
   brush surfaces draw flat white or black with them. Download
   [ShaderCompile](https://github.com/SCell555/ShaderCompile/releases) and run
   ```powershell
   materialsystem\stdshaders\build_sauce_shaders.ps1 -ShaderCompile <path>\ShaderCompile.exe -Out <game>\hl2\custom\sauce_shaders
   ```
   (about 30 minutes).
3. Start it:
   ```powershell
   hl2_launcher.exe -game hl2 -windowed -w 1600 -h 900 -novid -dxlevel 95 -console
   ```
   `-dxlevel 95` is needed; without it the engine may pick a DirectX 8 path and
   stop with "unknown shader". Start the campaign from **New Game**: it makes
   the chapter autosave. After you die, HL2 reloads your last save, so a game
   started with `map ...` has nothing to reload until you save.
   The DirectX 9 renderer needs `d3dx9_43.dll`. If the game closes straight
   away on a fresh Windows, install the DirectX End-User Runtime (June 2010).
   Don't put HL2 Deathmatch content in `hl2/custom`: its weapon scripts and
   models replace HL2's, and weapons stop working.
4. Physics: a `--physics=jolt` build's `vphysics.dll` replaces the IVP one in
   `bin/`. Keep both and copy the one you want over `bin\vphysics.dll` while
   the game is closed.

---

## Inherited from source-engine
These come from upstream source-engine:
- Windows, Linux (glibc/musl), Android, macOS, FreeBSD
- ARM and 64-bit
- modern toolchains
- touch input
- VTF 7.5
- PBR
- BSP v19–v21
- MDL v46–49
- achievements without Steam
- a server browser without Steam

## Credits and licenses
- Upstream: [nillerusr/source-engine](https://github.com/nillerusr/source-engine)
  and its contributors.
- [Jolt Physics](https://github.com/jrouwe/JoltPhysics): MIT. See `jolt/LICENSE`.
- [Recast Navigation](https://github.com/recastnavigation/recastnavigation):
  zlib. See `recastnav/License.txt`.
- [Splash](https://github.com/matsuoka-601/Splash): MIT, © 2025 matsuoka-601.
  See `game/client/sauce_fluid/LICENSE.splash`.
- [Apache HertzBeat](https://github.com/apache/hertzbeat): Apache-2.0. Only a
  monitor template is shipped here; HertzBeat itself is not part of the engine.
- Source engine code © Valve Corporation. See `LICENSE` and
  `thirdpartylegalnotices.txt`.
