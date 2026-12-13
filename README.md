# Moon Auto Sweep

Client-side automation mod for **Moon Sweepers** (Unity 6 / IL2CPP, game version 1.0.7).

It sweeps hexes automatically, packs and delivers dust, and can drive the sweeper vehicle back to the garage to unload and return. Everything runs on your own client: the co-op host does not need the mod installed.

> Not affiliated with DragDrop Games. No game files are included in this repository.

## Features

- **F8** — start / stop. The spot where you press F8 (or the vehicle's position) becomes the anchor; the planner expands hex by hex around it. When mounted, a second F8 resumes the saved spiral checkpoint.
- **Shift + F8** — ignore the checkpoint and start a fresh area from the current position.
- **Hex-first sweeping** — finishes the current hex before moving on, planning rings and lanes inside it.
- **Belt avoidance** — hexes crossed by conveyor belts are skipped when picking the next target; the hex you anchored on with F8 is always kept.
- **F9** — on foot: walk to the nearest dust station, dump carried dust and capsules, walk back to the saved spot.
  In a vehicle: drive to the nearest garage unload point via the vehicle nav mesh, unload, drive back, then resume the lane plan.
- **F7** — abandon the current area and re-anchor to a more open spot; while mounted it scans a 115 m radius for the densest open dust region.
- **F12** — write diagnostics (hex, region progress, tool metrics, belts, stations) to `BepInEx/LogOutput.log`.
- **HUD** — current hex, pass, load and delivery distance in the top-left corner.

## Requirements

- Moon Sweepers **1.0.7**, Windows x64 (Steam build)
- [BepInEx 6.0.0-be.791](https://builds.bepinex.dev/projects/bepinex_be/791) — `Unity.IL2CPP-win-x64`
- MoonSweepers ModEngine 1.0.2 preloader patcher (the game ships IL2CPP metadata v108, which stock Cpp2IL cannot read)
- .NET 6 SDK (to build)

## Build

1. Install the game, BepInEx and the MoonSweepers ModEngine patcher.
2. Launch the game once so `BepInEx/interop` is generated, then quit.
3. Build against that install:

```powershell
dotnet build -c Release -p:GameDir="D:\Games\Moon Sweepers"
```

The project references `BepInEx/core` and `BepInEx/interop` inside the game directory; nothing is bundled.

## Install

Copy `MoonAutoSweep.dll` to:

```
<GameDir>\BepInEx\plugins\MoonAutoSweep\MoonAutoSweep.dll
```

Then launch the game. `BepInEx/LogOutput.log` should contain `Chainloader startup complete` and `Loading [Moon Auto Sweep 0.24.1]`.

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

## Credits

- [BepInEx](https://github.com/BepInEx/BepInEx) and [Il2CppInterop](https://github.com/BepInEx/Il2CppInterop)
- MoonSweepers ModEngine by boverson777
- MoonFramework by tylerun
- The Moon Sweepers modding community

## License

MIT
