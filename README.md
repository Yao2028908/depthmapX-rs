# depthmapX-rs

![icon](assets/icon.png)

**English** | [中文](#中文)

A pure Rust rewrite of [depthmapX](https://github.com/SpaceGroupUCL/depthmapX), the space syntax
analysis platform: the `genlib` geometry, the `mgraph440`/`salalib` network model and every analysis
module, plus a command line tool and a desktop UI that need no Qt and no C++.

* `dmx` - command line tool, the `depthmapXcli` replacement.
* `dmx-gui` - desktop UI built on egui/eframe, entirely in Rust.

## Agreement with the C++ original

The numbers are checked against the original C++ code: salalib is compiled into a reference
program, both implementations are fed the same data, and every output column is compared.

| Analysis | Data | Columns compared | Result |
| --- | --- | --- | --- |
| Axial | 1100 Barnsbury lines | Connectivity, Choice, Integration [HH] / [P-value] / [Tekl], Mean Depth, Node Count, Entropy, RA, RRA, Total Depth, RA [Penn], Control, Controllability and more (19 columns) | identical to float precision; Choice differs by exactly 0 |
| Segment map + angular analysis | the same lines, 5459 segments | Segment Length, Angular Mean Depth, Angular Node Count, Angular Total Depth | identical (Mean Depth within 6.7e-4, the Total Depth gap comes from the C++ accumulating in float) |
| Native `.graph` + axial | `barnsbury_axial.graph`, 61 lines | all 19 columns | identical |

Details and how to reproduce: [docs/VALIDATION.md](docs/VALIDATION.md).

## Layout

```
crates/dmx-core/   engine: geom (genlib), attr, shape, pointmap, mesh3d (triangles + BVH), analysis/{axial,segment,vga,isovist,vga3d,planlines,agent,math}
crates/dmx-io/     formats: csv, dxf, shp, geojson, graphfile (read and write)
crates/dmx-cli/    the dmx command line tool
crates/dmx-gui/    the egui/eframe desktop UI
testdata/          reference data used by the regression tests
scripts/           packaging for Windows, Linux and macOS
docs/              BUILD.md (three platforms) and VALIDATION.md (numeric comparison)
```

## Build

Rust 1.95 or newer (the MSRV of egui/eframe 0.38). No system development libraries are needed:
GL, X11 and libxkbcommon are loaded at run time.

```bash
cargo build --release    # target/release/dmx and target/release/dmx-gui
cargo test               # 117 tests
```

| Platform | Notes | Output |
| --- | --- | --- |
| Windows | MSVC (Visual Studio Build Tools) or GNU/MinGW (WinLibs) | `dmx.exe`, `dmx-gui.exe` |
| Linux | native `cargo build`; the CLI also builds as a single static musl binary | `dmx`, `dmx-gui` |
| macOS | native `cargo build`; `lipo` merges Intel and Apple Silicon into one universal binary | `dmx`, `dmx-gui` |

Packaging (writes to `dist/`):

```powershell
.\scripts\package.ps1 -Label windows-x86_64
```

```bash
./scripts/package.sh linux-x86_64
./scripts/package.sh macos-universal
```

A static Linux CLI can even be cross built from Windows:

```powershell
rustup target add x86_64-unknown-linux-musl
$lld = "$env:USERPROFILE\.rustup\toolchains\stable-x86_64-pc-windows-gnu\lib\rustlib\x86_64-pc-windows-gnu\bin\rust-lld.exe"
$env:RUSTFLAGS = "-Clinker=$lld -Clink-self-contained=yes"
.\scripts\package.ps1 -Label linux-x86_64-musl -Target x86_64-unknown-linux-musl -CliOnly -Format targz
```

Everything else about the three platforms is in [docs/BUILD.md](docs/BUILD.md).

## Usage

```text
dmx info <input>
dmx axial <input> [--radii 3,5,n] [--choice] [--full] [--simple] [--local] [--weighted COL] [-o out.csv]
dmx segment <input> [--angular|--topological|--metric] [--radii n] [--degrees] [--choice] [-o out.csv]
dmx vga <input> [--grid 0.5] [--mode visual|local|metric] [--radius 40] [--region X0,Y0,X1,Y1] [-o out.csv]
dmx isovist <input> --point X,Y [-o polygon.csv]
dmx vga3d <mesh.obj> --points views.csv [--rays 512] [--bands 0,5,10,15] [--radii n] [--mode all|isovist|graph] [-o out.csv]
dmx agent2d <plan.dxf> --seeds 'x,y;...' [--grid 1] [--timesteps 600] [--release-rate 1] [--rule los|standard|occ|occ-memory] [--explore-weight 1] [--explore-memory shared|individual|both] [--avoid-radius 1.6] [--gates 'x1,y1,x2,y2;...'] [--trails FILE] [--summary FILE] [-o cells.csv]
dmx agent3d <mesh.obj> --points views.csv --seeds 'x,y,z;...' [same crowd options, --view-rays N] [-o cells.csv]
dmx planlines <input.dxf> [--grid 1] [--prune 4] [--simplify 0.75] [-o lines.csv]
dmx axial   <input.dxf> --skeleton [--grid 1] [--prune 4] --choice -o axial.csv
dmx segment <input.dxf> --skeleton [--grid 1] [--prune 4] --choice -o segment.csv
dmx convert <input.dxf> --to axial|segment|graph [-o out]
```

**3D visibility and corridor-skeleton analyses.**
`dmx vga3d` evaluates a triangle mesh (Wavefront OBJ) for a CSV of eye-level
viewpoints (`x,y,z`): 3D isovist volume and radial statistics by Fibonacci
sphere ray casting (`--bands z0,z1,...` adds storey-band visible volumes and
`Visible_Floor_Count`), plus the 3D visibility graph (two viewpoints are
linked when they see each other) with connectivity, mean depth and
Integration [HH] / [P-value] / [Tekl] / entropy. `dmx planlines` extracts the
corridor centreline (Zhang–Suen skeleton) from the walkable space of a wall
drawing; `dmx axial --skeleton` and `dmx segment --skeleton` feed it straight
into the existing axial and segment analyses. Formulas, option details and
the Xidan Joy City three-storey validation (1,518-triangle mesh, 14,634
viewpoints, mean relative volume difference 8.5e-7 against the Python
reference) are in [docs/VGA3D.md](docs/VGA3D.md).

**Crowd movement and autonomous spatial exploration (2D and 3D).**
`dmx agent2d <plan.dxf> --seeds 'x,y;...'` and
`dmx agent3d <mesh.obj> --points views.csv --seeds 'x,y,z;...'` release
continuous-space pedestrian agents at gates (Poisson `--release-rate`) that walk
one step per timestep (`--step`) inside the walkable 2D cells or 3D storeys.
Every agent sees its local 32-bin isovist (2D rays to the wall lines; 3D the
full-sphere isovist volume per sector, integrated over horizon-densified
elevation layers with `--view-rays`, default 384, and read as the equivalent
radius `(mean d³)^(1/3)`), decides its heading with a depthmapX-style visual
rule (`--rule los` line-of-sight length by default, `standard`, `occ`,
`occ-memory` per-bin occlusion memory with `--fov`, `--look-interval`), and
turns in 45 degree steps when a wall blocks the leg. A shared visitation
memory adds a novelty bonus to unexplored directions (`--explore-weight`,
`--explore-horizon`; `--explore-memory shared|individual|both` selects the
memory), and neighbours repel each other with a minimum separation
(`--avoid-radius`, `--avoid-weight`). Counting gates (`--gates`) report proper
line crossings per gate, and in 3D `--portals` links storeys through explicit
stair/escalator/lift portals (`x,y,radius,from_floor,to_floor[,x2,y2]`, with
independent landings on the two storeys). Outputs: per-cell
`Visits / FirstVisitStep` CSV, optional individual trails CSV (`--trails`),
summary JSON with the coverage curve, gate and portal counts (`--summary`), and
`VisibleNodes` (`--visible-degree`, 2D visible degree). Options, the model and
the Xidan Joy City 2D/3D pilot validation are in [docs/AGENT.md](docs/AGENT.md).

### Units are metric

Lengths are given and printed in metres; the finest grid is 0.1 m.

```bash
dmx vga plan.dxf --grid 0.5             # half a metre
dmx vga plan.dxf --grid 500mm           # the same, written out
dmx vga plan.dxf --grid 1u              # one drawing unit
dmx vga plan.dxf --unit mm --grid 0.5   # a millimetre drawing, still a 0.5 m grid
```

* `--unit` (default `m`) declares the drawing unit: `mm`, `cm`, `m`, `km`, `in`, `ft`.
  The GUI detects it from the file (DXF `$INSUNITS`, the shapefile `.prj`) and falls back to
  the geometry only when the file says nothing.
* Length options are metres by default and accept a suffix: `500mm`, `2km`, `1.5ft`; the suffix
  `u` means drawing units.
* Positions (`--point`, `--seed`, `--region`) address coordinates that already exist, so a bare
  number is a drawing unit and only a suffix switches to metres.
* Isovist area, perimeter and radials are printed as m2 and m.

Input formats are chosen by extension: `.graph` (native), `.dxf`, `.shp` (geometry only),
`.geojson`/`.json`, `.csv`/`.tsv`/`.txt`. Shapes are split into wall segments, ready for VGA
or the segment analysis.

### Desktop UI

```bash
cargo run -p dmx-gui --release
```

* **Maps** on the left: the open layers, each with a visibility toggle.
* **2D canvas** in the middle: wheel to zoom, middle drag (or shift drag) to pan, click to select;
  a metric scale bar in the corner, in the drawing unit you picked.
* **Analysis** on the right: drawing unit, radii, Choice, VGA grid (metres, 0.1 m minimum), VGA mode,
  segment weight, the colour ramp (Heat, Viridis, Magma, Turbo, Greyscale, Blue-Red).
* **Pick space** fills only the connected region around the point you click, then analyses it.
* **Draw** tool: click to place wall lines with snapping to endpoints, to the nearest point on a line
  and to the grid; hold shift for orthogonal. `Ctrl+Z` / `Ctrl+Y` undo and redo.
* **Ctrl+C** copies the view to the clipboard at 300 dpi; `View > Export view as PNG` writes a file
  whose PNG carries a real 300 dpi tag.
* Long analyses run on a worker thread with a progress bar and an estimated time, so the window
  stays usable.
* **Crowd agents** (right sidebar): 2D crowd parameters (timesteps, release rate, lifetime, visual
  rule, FOV, explore weight, avoid radius, seed, optional seeds). **Run crowd** adds a `Crowd <grid>`
  layer coloured by `Crowd Visits`; `Play / Pause`, `Reset`, speed, a time-step slider and a status
  block drive the trail animation (last 24 trail points per agent on the 2D canvas; positions are
  interpolated between trail points). `Pick 2D door` / `Pick 3D door` add the clicked plan point to
  the release seeds; `Stair` / `Escalator` / `Lift` + `Draw transport` place a vertical link with
  two clicks (one landing per storey) and draw it as a model in the 3D view. Open a Wavefront OBJ
  (`--mesh model.obj` or `File > Open`) and its eye-level viewpoints CSV (`--points views.csv`) to
  run the same `agent3d` crowd model in the GUI (`Run 3D crowd`): storeys, storey portals,
  omnidirectional 3D isovist and agents on their storey. The **3D view** checkbox shows the shaded
  mesh, crowd visits, eye-height agent pins and the drawn stairs/escalators/lifts in an orbit
  camera: drag to orbit, wheel to zoom, `Fit 3D` resets the frame.

## Performance notes

* Line connections use a uniform grid, not the naive all-pairs loop: 40,000 lines dropped from
  11.3 s to 0.08 s.
* The per-root shortest path searches of the segment analysis run one per core; the output is
  byte identical to the single threaded version.
* VGA grids above roughly 8,000 points are coarsened automatically rather than refused.

## Known limits

* The UI is an egui rewrite, not a control-by-control copy of the Qt one: analysis, layers,
  attributes, the canvas, drawing and snapping, the 2D crowd and the 3D crowd on a mesh (with
  door picking and drawn stairs / escalators / lifts) with trail playback and a 3D view are there;
  gates, `--explore-memory` variants and CSV / trail export of a crowd run are CLI-only.
* `.graph` reading covers drawing layers and shape graphs; point maps and MapInfo data are not
  supported, and the writer produces version 440.
* DXF LWPOLYLINE bulge arcs are not expanded.
* Segment Choice is validated analytically (tree counting on hand-computable graphs) but has not
  been compared column by column against the C++ yet; NAIN and NACH follow the space syntax
  literature and are additions, depthmapX does not print them.

## Licence

GPL-3.0-or-later, the same as the original project.

---

## 中文

[English](#depthmapx-rs) | **中文**

这是 [depthmapX](https://github.com/SpaceGroupUCL/depthmapX)（空间句法分析平台）的纯 Rust 重写：
涵盖原工程的 `genlib` 几何库、`mgraph440`/`salalib` 网络模型与全部分析模块，并提供命令行工具与
桌面界面，不依赖 Qt、不依赖 C++。

* `dmx`：命令行工具，`depthmapXcli` 的替代。
* `dmx-gui`：基于 egui/eframe 的桌面界面，纯 Rust。

### 与 C++ 版本的一致性

把 salalib 编译成对照程序，两边喂同一份数据，逐列比对数值：

| 分析 | 数据 | 比对列 | 结果 |
| --- | --- | --- | --- |
| 轴向 | Barnsbury 1100 条轴线 | Connectivity、Choice、Integration [HH]/[P-value]/[Tekl]、Mean Depth、Node Count、Entropy、RA、RRA、Total Depth、RA [Penn]、Control、Controllability 等 19 列 | 全部吻合到 float 精度，Choice 差值恰为 0 |
| 线段地图 + 角度分析 | 同一批线切成 5459 段 | Segment Length、Angular Mean Depth、Angular Node Count、Angular Total Depth | 完全吻合（Mean Depth 最大差 6.7e-4，Total Depth 的差来自 C++ 用 float 累加） |
| 原生 `.graph` + 轴向 | `barnsbury_axial.graph`，61 条 | 全部 19 列 | 完全吻合 |

细节与复现方式见 [docs/VALIDATION.md](docs/VALIDATION.md)。

### 目录结构

```
crates/dmx-core/   引擎：geom（genlib）、attr、shape、pointmap、mesh3d（三角网 + BVH）、analysis/{axial,segment,vga,isovist,vga3d,planlines,agent,math}
crates/dmx-io/     格式：csv、dxf、shp、geojson、graphfile（读写）
crates/dmx-cli/    dmx 命令行
crates/dmx-gui/    egui/eframe 桌面界面
testdata/          回归测试用的参考数据
scripts/           Windows / Linux / macOS 打包脚本
docs/              BUILD.md（三端构建）、VALIDATION.md（数值比对）
```

### 构建

需要 Rust ≥ 1.95（egui/eframe 0.38 的 MSRV）。编译期不需要任何系统开发库：GL、X11、libxkbcommon
都在运行期加载。

```bash
cargo build --release    # target/release/dmx 与 target/release/dmx-gui
cargo test               # 117 个测试
```

| 平台 | 说明 | 产物 |
| --- | --- | --- |
| Windows | MSVC（需 VS Build Tools）或 GNU/MinGW（需 WinLibs） | `dmx.exe`、`dmx-gui.exe` |
| Linux | 原生 `cargo build`；命令行另有 musl 单文件静态版 | `dmx`、`dmx-gui` |
| macOS | 原生 `cargo build`；`lipo` 可合成 Intel + Apple Silicon 通用包 | `dmx`、`dmx-gui` |

打包（输出到 `dist/`）：

```powershell
.\scripts\package.ps1 -Label windows-x86_64
```

```bash
./scripts/package.sh linux-x86_64
./scripts/package.sh macos-universal
```

在 Windows 上还能交叉编译出 Linux 静态命令行：

```powershell
rustup target add x86_64-unknown-linux-musl
$lld = "$env:USERPROFILE\.rustup\toolchains\stable-x86_64-pc-windows-gnu\lib\rustlib\x86_64-pc-windows-gnu\bin\rust-lld.exe"
$env:RUSTFLAGS = "-Clinker=$lld -Clink-self-contained=yes"
.\scripts\package.ps1 -Label linux-x86_64-musl -Target x86_64-unknown-linux-musl -CliOnly -Format targz
```

三端细节见 [docs/BUILD.md](docs/BUILD.md)。

### 用法

```text
dmx info <input>
dmx axial <input> [--radii 3,5,n] [--choice] [--full] [--simple] [--local] [--weighted COL] [-o out.csv]
dmx segment <input> [--angular|--topological|--metric] [--radii n] [--degrees] [--choice] [-o out.csv]
dmx vga <input> [--grid 0.5] [--mode visual|local|metric] [--radius 40] [--region X0,Y0,X1,Y1] [-o out.csv]
dmx isovist <input> --point X,Y [-o polygon.csv]
dmx vga3d <mesh.obj> --points views.csv [--rays 512] [--bands 0,5,10,15] [--radii n] [--mode all|isovist|graph] [-o out.csv]
dmx agent2d <plan.dxf> --seeds 'x,y;...' [--grid 1] [--timesteps 600] [--release-rate 1] [--rule los|standard|occ|occ-memory] [--explore-weight 1] [--explore-memory shared|individual|both] [--avoid-radius 1.6] [--gates 'x1,y1,x2,y2;...'] [--trails FILE] [--summary FILE] [-o cells.csv]
dmx agent3d <mesh.obj> --points views.csv --seeds 'x,y,z;...' [same crowd options, --view-rays N] [-o cells.csv]
dmx planlines <input.dxf> [--grid 1] [--prune 4] [--simplify 0.75] [-o lines.csv]
dmx axial   <input.dxf> --skeleton [--grid 1] [--prune 4] --choice -o axial.csv
dmx segment <input.dxf> --skeleton [--grid 1] [--prune 4] --choice -o segment.csv
dmx convert <input.dxf> --to axial|segment|graph [-o out]
```

**三维视域与廊道骨架分析。**
`dmx vga3d` 对三角网（OBJ）与眼高视点 CSV（`x,y,z`）计算三维 Isovist 体积/径向统计（Fibonacci 球面射线；`--bands 0,5,10,15` 追加分层可见体积与 `Visible_Floor_Count`），并构建三维可见图（两点互相可见即连边），输出连接度、平均深度、Integration [HH]/[P-value]/[Tekl]、熵等指标。`dmx planlines` 从墙体图纸的可步行空间提取廊道中心线骨架（Zhang–Suen 细化）；`dmx axial --skeleton`、`dmx segment --skeleton` 可直接把骨架线送入既有轴线/线段分析。公式、参数与西单大悦城三层模型校验结果见 [docs/VGA3D.md](docs/VGA3D.md)。

**二维 / 三维空间中的视觉驱动人群移动与自主探索。**
`dmx agent2d <plan.dxf> --seeds 'x,y;...'` 与
`dmx agent3d <mesh.obj> --points views.csv --seeds 'x,y,z;...'` 在入口按
Poisson(`--release-rate`) 持续释放连续坐标的行人代理人，每步在 2D 可行走网格
或 3D 楼面上走 `--step` 米。每个代理人用当前点的 32 扇区视域（2D 向墙线投射；
3D 用全向 Isovist 体积：每个方位扇区按地平线加密的仰角分层积分可见体积，
取等效半径 `(mean d³)^(1/3)`，`--view-rays` 默认 384 条射线）感知，按原版 depthmapX 风格的视觉规则选朝向
（`--rule los` 视线长度加权为默认，另有 `standard`、`occ`、`occ-memory`
逐扇区遮挡记忆；`--fov`、`--look-interval`），撞墙时按 45° 逐级转向；
探索记忆给未探索方向加新奇度权重（`--explore-weight`、`--explore-horizon`，
`--explore-memory shared|individual|both` 选共享 / 个体 / 两者），
邻近个体互相排斥并保持最小间距（`--avoid-radius`、`--avoid-weight`）。
计数门（`--gates`）统计跨过每道门线的次数；3D 可用 `--portals`
（`x,y,radius,from_floor,to_floor[,x2,y2]`，上下层落点可不同）把楼梯 / 扶梯 / 直梯设为跨层门户。
输出：逐单元 `Visits / FirstVisitStep` CSV、可选的个体轨迹 CSV（`--trails`）、
含覆盖曲线、门计数与门户换层次数的汇总 JSON（`--summary`），以及
`--visible-degree` 追加的 2D 可见度 `VisibleNodes`。参数、模型与西单大悦城
2D/3D 试点验证见 [docs/AGENT.md](docs/AGENT.md)。

#### 单位一律公制

长度参数与输出都以米为单位，网格最细 0.1 m：

```bash
dmx vga plan.dxf --grid 0.5             # 半米
dmx vga plan.dxf --grid 500mm           # 同上，显式单位
dmx vga plan.dxf --grid 1u              # 1 个绘图单位
dmx vga plan.dxf --unit mm --grid 0.5   # 图纸是毫米，仍按 0.5 米切网格
```

* `--unit`（默认 `m`）声明图纸单位：`mm`、`cm`、`m`、`km`、`in`、`ft`。GUI 会从文件里读
  （DXF 的 `$INSUNITS`、shapefile 的 `.prj`），读不到才按几何推断。
* 长度参数默认按米，可带后缀：`500mm`、`2km`、`1.5ft`；后缀 `u` 表示绘图单位。
* 位置参数（`--point`、`--seed`、`--region`）指向图纸已有坐标，裸数字按绘图单位，带后缀才按米。
* isovist 的面积、周长、径向打印为 m² 与 m。

输入格式按扩展名识别：`.graph`、`.dxf`、`.shp`（只取几何）、`.geojson`/`.json`、`.csv`/`.tsv`/`.txt`，
线串与面环都会拆成墙段，可直接用于 VGA 或线段分析。

### 桌面界面

```bash
cargo run -p dmx-gui --release
```

* 左侧 **Maps**：图层列表，可切换可见性与当前图层。
* 中间 **2D 画布**：滚轮缩放、中键（或 Shift+左键）平移、左键选中；左下角是按你选的图纸单位绘制的
  公制比例尺。
* 右侧 **Analysis**：图纸单位、半径、Choice、VGA 网格（米，最小 0.1 m）、VGA 模式、线段权重、
  以及 6 套配色（Heat / Viridis / Magma / Turbo / Greyscale / Blue-Red）。
* **Pick space**：点一下某个空间，只填该点所在的连通区域再分析。
* **Draw** 工具：点击画墙线，自动捕捉端点、线上垂足、网格交点，按住 Shift 正交；`Ctrl+Z` / `Ctrl+Y` 撤销重做。
* **Ctrl+C** 以 300 dpi 把当前视图复制到剪贴板；`View > Export view as PNG` 写出带 300 dpi 标记的 PNG。
* 耗时分析在后台线程运行，带进度条与预计剩余时间，窗口全程可用。
* **Crowd agents**（右侧栏）：2D 人群参数（时间步、释放率、寿命、视觉规则、视野、探索权重、避让半径、随机种子、可选 Seeds）。**Run crowd** 把所有可见图形图层（外墙、商铺、扶梯等）当作墙体和障碍，在扣除障碍后的开放空间上运行，并新增按 `Crowd Visits` 着色的 `Crowd <grid>` 点图层；`Play / Pause`、`Reset`、播放速度、时间步滑块与状态块驱动轨迹动画（2D 画布显示每个代理人最近 24 个轨迹点，位置在轨迹点间平滑插值）。`Pick 2D door` / `Pick 3D door` 把点击处加入释放门；选 `Stair` / `Escalator` / `Lift` 后用 `Draw transport` 在两层各点一次落位（上下层落点可不同），并在 3D 视图中绘出楼梯 / 扶梯 / 直梯模型。可打开 Wavefront OBJ（`dmx-gui plan.dxf --mesh model.obj --points views.csv` 或 File > Open）及其眼高视点 CSV，在界面中运行 `agent3d`（`Run 3D crowd`：楼层、跨层门户、全向 3D Isovist 与按层站立的代理人）。**3D view** 在轨道相机中绘制带明暗的网格、访问热力、眼高代理人与所画垂直交通模型：拖拽环绕、滚轮缩放、`Fit 3D` 复位。

### 性能

* 线的连接计算用空间网格而非两两比较：4 万条线从 11.3 s 降到 0.08 s。
* 线段分析的逐根最短路按核并行，输出与单线程逐字节一致。
* VGA 超过约 8000 点时自动放粗网格，而不是拒绝运行。

### 已知限制

* 界面是 egui 重写而非 Qt 逐控件复刻：分析、图层、属性、画布、绘制与捕捉、2D 人群、以及 3D 网格上
  的人群模拟（含点选释放门、绘制楼梯 / 扶梯 / 直梯、轨迹回放与三维视图）都已具备；计数门、
  `--explore-memory` 变体与人群结果的 CSV / 轨迹导出仍只在命令行提供。
* `.graph` 读取支持绘图层与 shape graph，不支持点图与 MapInfo 数据；写出为 v440。
* DXF 的 LWPOLYLINE bulge 圆弧未展开。
* 线段 Choice 目前用可手算的图做了分析与结构验证，尚未与 C++ 逐列比对；NAIN / NACH 依空间句法
  文献定义实现，原版 depthmapX 不输出这两列。

### 许可

GPL-3.0-or-later，与原工程一致。
