# Moon Auto Sweep

[English](README.en.md) | 简体中文

Moon Sweepers（Unity 6 / IL2CPP，游戏 1.0.7）的客户端自动清扫 mod。

自动逐格清扫、打包运送月尘；开车时能自己回车库卸货再开回来继续。全部逻辑跑在你自己客户端：联机当客人也能用，主机不需要装。

> 与 DragDrop Games 无关，仓库不包含任何游戏文件。

## 功能

| 按键 | 行为 |
|---|---|
| **F8** | 开始 / 停止。步行时以你按下 F8 的位置为锚点向外螺旋清扫；开车时以车的位置规划车道。再次按 F8 从上次保存的检查点续扫。 |
| **Shift + F8** | 忽略检查点，以当前位置重新开一片。 |
| **F6** | 步行逐格查漏模式（只在步行可用，开车会提示先下车）：沿六边形网格逐格检查残留灰尘并补扫。 |
| **F7** | 跳到灰尘最集中的开阔大区（车辆 115 米半径内搜索）；步行时如果背包满，会先把手上的货送掉再跳。 |
| **F9** | 开车时：自动开回车库卸货，再开回按 F9 时的位置继续扫。步行时：走到最近的灰尘站卸掉灰尘和手上胶囊，再走回原位。 |
| **F12** | 把当前状态和诊断信息写进 `BepInEx/LogOutput.log`。 |
| **M** | 自动运行且步行时按 M，会把按键透传给游戏的地图视图切换。 |

其他行为：

- 逐格清扫：先清完当前六边形，再换下一个；格内按螺旋/车道规划，避免反复横跳。
- 避开传送带：规划下一个目标时跳过被传送带穿过的格子；你按 F8 所在的格子永远保留。
- 满包自动处理：先打包装进手里，能放到附近有空位的传送带就放，放不了就投掷或送往最近的灰尘站。
- 左上角 HUD 显示当前六边形、第几圈、载重、卸货/返程距离。

## 运行要求

- Moon Sweepers **1.0.7**，Windows x64（Steam 版）
- [BepInEx 6.0.0-be.791](https://builds.bepinex.dev/projects/bepinex_be/791)，`Unity.IL2CPP-win-x64`
- MoonSweepers ModEngine 1.0.2 预加载补丁（游戏是 IL2CPP metadata v108，原版 Cpp2IL 只支持到 106）
- 编译需要 .NET 6 SDK

## 安装

把 `MoonAutoSweep.dll` 放到：

```
<游戏目录>\BepInEx\plugins\MoonAutoSweep\MoonAutoSweep.dll
```

启动游戏后，`BepInEx\LogOutput.log` 里应出现：

```
Loading [Moon Auto Sweep 0.26.3]
Chainloader startup complete
```

日志前面出现 `Unsupported metadata version found! We support 23-106, got 108` 是正常的，ModEngine 会紧接着接管。

## 编译

1. 装好游戏、BepInEx 和 MoonSweepers ModEngine 补丁。
2. 启动游戏一次，让 `BepInEx/interop` 生成出来，然后退出。
3. 用游戏目录作为引用路径编译：

```powershell
dotnet build -c Release -p:GameDir="D:\Games\Moon Sweepers"
```

工程只引用游戏目录里的 `BepInEx/core` 和 `BepInEx/interop`，不打包任何游戏文件或第三方二进制。

## 实现方式

mod 不碰游戏本体文件，全部通过游戏自带的测试钩子和公开 API 驱动本地角色：

- `MoonWalker.TestMove` / `TestJump` / `TestLook`；`TestControlsActive` 通过向原生对象偏移 `0xA9` 写入字节打开（属性 backing field 反射改不到）。
- `MoonBrush.TestSweep` 与 `use` 输入绑定执行清扫。
- `MoonDustCanisterInteraction.TryPackToHands` / `TryPackOnBelt` / `TryPlaceCarried` / `TryThrowCarried` / `TryDrop` 处理胶囊。
- `MoonDustStation.Deposit` / `DeliverCapsule` 在基地卸货。
- `MoonWorld.Regions` / `WorldHexCell` / `RegionProgress` 做六边形规划；`MoonMachineBelt` / `MoonDepositIntake` / `MoonGarage` 做路径与卸货点。

因为只操作本地客户端，联机以客人身份加入别人房间也能用；世界本身仍是主机权威，清扫统计以主机模拟为准。

## 已知限制

- 绑定游戏 1.0.7。游戏更新会改变 IL2CPP interop，`0xA9` 偏移也可能移动，需要重新编译并核对布局。
- 车辆是汽车式转向，行距和转弯速度按宽体清扫车调过，但基地里很窄的布局仍可能触发倒车。
- 没有和其他会接管角色/车辆的 mod 一起测过。

## 目录结构

```
src/Plugin.cs                入口、热键、HUD、F9 往返流程
src/SweepController.cs       步行清扫：螺旋、车道、逐格查漏、检查点
src/HexPlanner.cs            六边形区域规划与车道生成
src/DeliveryController.cs    打包、传送带/机器/灰尘站投放
src/VehicleController.cs     车辆车道清扫、转弯、车库卸货
src/VehicleNav.cs            车辆导航栅格（传送带/建筑障碍）
```

## 许可

MIT

## 致谢

- [BepInEx](https://github.com/BepInEx/BepInEx)、[Il2CppInterop](https://github.com/BepInEx/Il2CppInterop)
- MoonSweepers ModEngine（boverson777）
- MoonFramework（tylerun）
- Moon Sweepers mod 社区
