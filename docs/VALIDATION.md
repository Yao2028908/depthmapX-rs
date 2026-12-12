# 与 C++ depthmapX 的数值回归

## 方法

为了做真正的数值比对，我把原工程的 `salalib` 用 MinGW 编译成一个对照程序
`refcheck`（位于 `depthmapX-master/refcheck`，不属于 Rust 交付物），它和
`dmx` 读取同一份输入、跑同一套算法，输出逐行可比对的 CSV。

对照程序使用的就是原工程的源码，因此这里的差值反映的是**实现差异**，而不是口径假设。

为通过 GCC 编译，原工程只做了一处可移植性修复：
`salalib/layermanager.h` 增加 `#include <cstdint>`（原本依赖 MSVC 的传递包含）。

## 1. 轴向分析（Barnsbury，1100 条轴线）

命令：

```
refcheck axial testdata/barnsbury_extended1_axial.csv ref.csv
dmx axial  testdata/barnsbury_extended1_axial.csv --radii n --choice --full --local -o rs.csv
```

逐列最大绝对差（1100 行）：

| 列 | 最大差 |
| --- | --- |
| Connectivity | 0 |
| Choice | 0 |
| Choice [Norm] | 5e-7 |
| Integration [HH] | 5e-6 |
| Integration [P-value] | 0 |
| Integration [Tekl] | 0 |
| Mean Depth | 3.1e-5 |
| Node Count | 0 |
| Total Depth | 0 |
| Entropy | 5e-6 |
| Relativised Entropy | 5e-6 |
| Intensity | 0 |
| Harmonic Mean Depth | 5e-5 |
| RA | 5e-7 |
| RRA | 5e-6 |
| RA [Penn] | 0 |
| Control | 5e-6 |
| Controllability | 3e-7 |
| Line Length | 4e-3（仅为 CSV 打印精度：C++ 默认 6 位有效数字） |

Choice 之所以能完全一致，是因为重写了 depthmapX 的随机最短路树：
它使用固定种子的线性同余发生器（`pafmath.cpp`：`state = 0x71A7FA85 * state + 0xF5E958B9`，
取高 32 位并与 `0x0FFFFFFF` 相与），并从边界集合中随机取点。Rust 版逐位复现了这一序列。

## 2. 线段地图 + 角度分析（同一批 1100 条线）

```
refcheck segment testdata/barnsbury_extended1_axial.csv ref_seg.csv
dmx segment testdata/barnsbury_extended1_axial.csv --angular --radii n -o rs_seg.csv
```

* 两个实现都切出 **5459 段**，每段的 Axial Line Ref 与 Segment Length 一致
  （Segment Length 最大差 5e-4，来自输出精度）。
* Angular Node Count 逐段完全一致；Angular Mean Depth 最大差 **6.7e-4**；
  Angular Total Depth 的差（最大 3.7）来自 C++ 用 `float` 累加角度，而 Rust 用 `f64`。

关键点：线段图是**有向**的——从一段的一端进入，只能从另一端离开。这个规则不写对，
角度深度会系统性偏小（实测最大偏差可达 1.3）。

## 3. 原生 .graph 读取

```
dmx axial testdata/barnsbury_axial.graph --radii n --choice --full --local -o rs.csv
refcheck axial <从该 graph 导出的 61 条线> ref.csv
```

全部 19 列吻合到 float 精度（Connectivity、Choice、Integration 均无差异）。

`.graph` v440 的布局按 `salalib/shapemap.cpp`、`spacepixfile.cpp`、`mgraph.cpp` 实现，
其中几个容易踩的点：

* `SalaShape` 的线段几何存在 `m_region`（一个 `Line`，40 字节）里，`m_points` 为空；
* 每个 ShapeMap 结尾固定有一个 `'x'`/`'m'` 标记字节（MapInfo）；
* `FileProperties` 是 7 个字符串（person、organisation、date、program、title、location、description）。

## 4. 连接度：1083/1100 精确一致

用 CSV 里的坐标重算 Connectivity，与 depthmapX 存图时的连接度对比：
1083 行完全一致，17 行不同（都是长度接近 0 的碎片线）。

用一份独立的 Python 精确算术实现复核，得到的也是这同样的 17 处差异，说明差异来自
原图导出时做过端点吸附（存下来的连接关系比当前坐标“多”或“少”一条），
而不是 Rust 的判定错误。

## 5. Isovist

单元测试覆盖：

* 4×4 闭合房间中心：面积 16、周长 16、紧凑度 π/4、最小径向 2、最大径向 2√2；
* L 形房间（面积 3）从 (1.5,1.5)：可见面积 2.5、周长 7.4142、遮蔽边 √2；
* 半隔断房间：可见面积 2.5、遮蔽周长 √2。

## 6. VGA

可见性图 + 三类指标已实现并有单元级校验，但**没有**逐点对齐 C++：

C++ 用 `pixelateLineTouching` 把墙线栅格化到像素网格再做洪水填充，本实现用的是
supercover DDA，两者在边界格上的取舍不同，导致填充点集不同。因此 VGA 指标可作
独立分析使用，但不能与 depthmapX 的逐点输出直接相减。
