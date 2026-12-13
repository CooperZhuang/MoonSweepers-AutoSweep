# Moon Auto Sweep

[简体中文](README.md) | English

Client-side automation mod for **Moon Sweepers** (Unity 6 / IL2CPP, game version 1.0.7).

It sweeps hexes automatically, packs and delivers dust, and can drive the sweeper vehicle back to the garage to unload and return. Everything runs on your own client: the co-op host does not need the mod installed.

> Not affiliated with DragDrop Games. No game files are included in this repository.

## Features

| Key | Action |
|---|---|
| **F8** | Start / stop. On foot, the spot where you press F8 becomes the anchor and the planner sweeps outward in a spiral; while mounted it plans vehicle lanes from the vehicle position. A second F8 resumes the saved checkpoint. |
| **Shift + F8** | Ignore the checkpoint and start a fresh area from the current position. |
| **F6** | On-foot hex cleanup pass (walk only; dismount first if mounted): walks the hex grid cell by cell and re-sweeps leftovers. |
| **F7** | Jump to the densest open dust region (115 m search radius for vehicles). On foot, if the inventory is full it delivers first. |
| **F9** | Mounted: drive to the garage unload point, unload, drive back and resume. On foot: walk to the nearest dust station, dump dust and capsules, walk back. |
| **F12** | Write diagnostics to `BepInEx/LogOutput.log`. |
| **M** | While auto-running on foot, forwarded to the game's map view toggle. |

Other behaviour:

- Hex-first: finishes the current hex before moving on, planning rings/lanes inside it.
- Belt avoidance: hexes crossed by conveyor belts are skipped when picking the next target; the F8 anchor hex is always kept.
- Full inventory: pack to hands, place on a nearby belt with room if possible, otherwise throw or carry to the nearest station.
- HUD shows the current hex, pass, load and delivery/return distance.

## Requirements

- Moon Sweepers **1.0.7**, Windows x64 (Steam build)
- [BepInEx 6.0.0-be.791](https://builds.bepinex.dev/projects/bepinex_be/791) — `Unity.IL2CPP-win-x64`
- MoonSweepers ModEngine 1.0.2 preloader patcher (the game ships IL2CPP metadata v108, which stock Cpp2IL cannot read)
- .NET 6 SDK (to build)

## Install

Copy `MoonAutoSweep.dll` to:

```
<GameDir>\BepInEx\plugins\MoonAutoSweep\MoonAutoSweep.dll
```

Then launch the game. `BepInEx/LogOutput.log` should contain:

```
Loading [Moon Auto Sweep 0.26.3]
Chainloader startup complete
```

The `Unsupported metadata version found! We support 23-106, got 108` line before it is expected; ModEngine takes over right after.

## Build

1. Install the game, BepInEx and the MoonSweepers ModEngine patcher.
2. Launch the game once so `BepInEx/interop` is generated, then quit.
3. Build against that install:

```powershell
dotnet build -c Release -p:GameDir="D:\Games\Moon Sweepers"
```

The project references `BepInEx/core` and `BepInEx/interop` inside the game directory; nothing is bundled.

## How it works

The mod drives the local character through the game's own test hooks and public APIs:

- `MoonWalker.TestMove` / `TestJump` / `TestLook`, with `TestControlsActive` enabled by writing byte `0xA9` of the native object (the property's backing field cannot be reached by reflection).
- `MoonBrush.TestSweep` and the `use` input binding for sweeping.
- `MoonDustCanisterInteraction.TryPackToHands`, `TryPackOnBelt`, `TryPlaceCarried`, `TryThrowCarried`, `TryDrop` for capsule handling.
- `MoonDustStation.Deposit` / `DeliverCapsule` for dumping at the base.
- `MoonWorld.Regions`, `WorldHexCell`, `RegionProgress` for hex planning, and `MoonMachineBelt` / `MoonDepositIntake` / `MoonGarage` for routing.

Because it only touches the local client, it also works in a co-op lobby you joined as a guest. The world itself stays host-authoritative, so cleaning credit and world state are whatever the host simulates.

## Known limitations

- Tied to game build 1.0.7. A game update changes the IL2CPP interop and may move the `0xA9` field; the mod then needs a rebuild and a layout re-check.
- Vehicle turning is car-like; lane spacing and approach speed are tuned for the wide sweepers, but tight base layouts can still cause a reverse.
- Not tested with other mods that also drive the player or the vehicle.

## Repository layout

```
src/Plugin.cs                entry point, hotkeys, HUD, F9 trips
src/SweepController.cs       on-foot sweeping: spiral, lanes, cleanup, checkpoints
src/HexPlanner.cs            hex region planning and lane generation
src/DeliveryController.cs    packing, belt/machine/station delivery
src/VehicleController.cs     vehicle lanes, turning, garage unload
src/VehicleNav.cs            vehicle nav grid (belts and buildings as obstacles)
```

## License

MIT

## Credits

- [BepInEx](https://github.com/BepInEx/BepInEx) and [Il2CppInterop](https://github.com/BepInEx/Il2CppInterop)
- MoonSweepers ModEngine by boverson777
- MoonFramework by tylerun
- The Moon Sweepers modding community
