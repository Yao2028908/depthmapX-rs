# 三端构建（Windows / macOS / Linux）

本工程可在 Windows、Linux、macOS 上原生构建，也可从 Windows 交叉编译出 Linux 的静态 CLI。
GUI 使用 egui/eframe（纯 Rust，OpenGL），不依赖 Qt 或任何 C++ 代码。

## 产物矩阵

| 平台 | 目标三元组 | 产物 | 构建位置 |
| --- | --- | --- | --- |
| Windows x64 | `x86_64-pc-windows-msvc` / `x86_64-pc-windows-gnu` | `dmx.exe`、`dmx-gui.exe` | 本机 / CI |
| Linux x64（glibc） | `x86_64-unknown-linux-gnu` | `dmx`、`dmx-gui` | CI（Ubuntu） |
| Linux x64（静态 musl） | `x86_64-unknown-linux-musl` | `dmx` | 本机交叉 / CI |
| macOS（Intel + Apple Silicon） | `x86_64-apple-darwin` + `aarch64-apple-darwin` → `lipo` | `dmx`、`dmx-gui` | CI（macOS） |

## 工具链要求

* **Rust ≥ 1.95**：GUI 依赖 egui/eframe 0.38，其 MSRV 为 1.95。
  `dmx-core`、`dmx-io`、`dmx-cli` 没有任何第三方依赖（edition 2021），
  用更旧的工具链也能编译。
* **Windows**：MSVC 工具链需要 Visual Studio Build Tools；GNU 工具链需要 MinGW-w64
  （WinLibs 即可）。
* **编译期不需要任何系统开发库**。GL / X11 / libxkbcommon 都由 glutin、`x11-dl`、
  `xkbcommon-dl` 在运行期 `dlopen`，所以 Linux 上不必安装 `libx11-dev`、`libgl1-mesa-dev`。
* **运行期**（Linux）需要桌面提供的 `libGL.so.1`、`libX11.so.6`、`libxkbcommon.so.0`
  （或 Wayland 对应的库）。只跑 `dmx` 命令行则完全无依赖，musl 版本是单文件静态二进制。

## Windows

MSVC 工具链（推荐，CI 使用）：

```powershell
cargo build --release
# target\release\dmx.exe、target\release\dmx-gui.exe
```

GNU 工具链（无需 Visual Studio）：

```powershell
rustup toolchain install stable-x86_64-pc-windows-gnu
rustup target add x86_64-pc-windows-gnu
$env:PATH = "<WinLibs>\mingw64\bin;$env:PATH"
cargo build --release --target x86_64-pc-windows-gnu
# target\x86_64-pc-windows-gnu\release\dmx.exe
```

打包：

```powershell
.\scripts\package.ps1 -Label windows-x86_64
# dist\dmx-0.1.0-windows-x86_64.zip
```

## Linux

原生构建（glibc）：

```bash
cargo build --release
# target/release/dmx、target/release/dmx-gui
./scripts/package.sh linux-x86_64
```

静态 CLI（musl，单文件，可在任何发行版运行）：

```bash
rustup target add x86_64-unknown-linux-musl
DMX_CLI_ONLY=1 ./scripts/package.sh linux-x86_64-musl x86_64-unknown-linux-musl
# dist/dmx-0.1.0-linux-x86_64-musl.tar.gz
```

musl 目标自带自包含 CRT，rustc 默认用 `rust-lld` 链接，**不需要** `musl-tools`。

### 从 Windows 交叉编译 Linux CLI

Windows 上没有 glibc 开发环境，因此只能出 musl 静态版（已验证）：

```powershell
rustup target add x86_64-unknown-linux-musl
$lld = "$env:USERPROFILE\.rustup\toolchains\stable-x86_64-pc-windows-gnu\lib\rustlib\x86_64-pc-windows-gnu\bin\rust-lld.exe"
$env:RUSTFLAGS = "-Clinker=$lld -Clink-self-contained=yes"
.\scripts\package.ps1 -Label linux-x86_64-musl -Target x86_64-unknown-linux-musl -CliOnly -Format targz
```

产物为 `ELF 64-bit LSB pie executable, x86-64`，且**没有 `PT_INTERP` 段**，即完全静态。

## macOS

原生构建：

```bash
cargo build --release
./scripts/package.sh macos-universal
```

通用二进制（Intel + Apple Silicon）：

```bash
rustup target add aarch64-apple-darwin x86_64-apple-darwin
for t in aarch64-apple-darwin x86_64-apple-darwin; do
  cargo build --release -p dmx-cli -p dmx-gui --target "$t"
done
mkdir -p target/universal
for b in dmx dmx-gui; do
  lipo -create -output "target/universal/$b" \
    "target/aarch64-apple-darwin/release/$b" \
    "target/x86_64-apple-darwin/release/$b"
done
DMX_BIN_DIR=target/universal ./scripts/package.sh macos-universal
```

包未签名，首次运行需要去掉隔离属性或右键「打开」：

```bash
xattr -dr com.apple.quarantine dmx dmx-gui
```

## 交叉编译可行性

在 Windows 主机上实际验证（`cargo check --release --workspace`，含 GUI 的全部依赖）：

| 目标 | 结果 |
| --- | --- |
| `x86_64-pc-windows-gnu` | 构建通过，可直接运行 |
| `x86_64-unknown-linux-musl` | 构建 + 链接通过，静态 ELF |
| `x86_64-unknown-linux-gnu` | 编译检查通过（链接需要 glibc sysroot，本机不做） |
| `x86_64-apple-darwin` | 编译检查通过（链接需要 Apple SDK） |
| `aarch64-apple-darwin` | 编译检查通过（链接需要 Apple SDK） |

所以 Linux 的 glibc 版和 macOS 版由 CI 的原生 runner 产出。

## CI

`.github/workflows/build.yml`：

* `test`：`ubuntu-latest` / `windows-latest` / `macos-latest` 三平台跑 `cargo test --workspace`
  与 `cargo build`。GUI 的业务逻辑不含 egui 依赖，测试无需窗口系统。
* `dist`：四份产物（windows-x86_64、linux-x86_64、linux-x86_64-musl、macos-universal），
  各自用 `scripts/package.*` 打包后上传为 artifact。
* `release`：推 `v*` 标签时，把四份包附加到 GitHub Release。

触发条件：push 到 `main` / `master`、PR、`workflow_dispatch`、`v*` 标签。

回归测试用的参考数据已随仓库携带（`testdata/`，约 300 KB：Barnsbury 1100 轴线 CSV、
`barnsbury_axial.graph`、`gallery.dxf`），所以 CI 上会真正执行比对，而不是因为找不到
数据而跳过。

> 仓库里的 `.cargo/config.toml` 不含任何源替换，CI 直接走 crates.io。
> 国内开发时把 rsproxy 之类的镜像写在自己的 `~/.cargo/config.toml` 里即可。

## 打包脚本

`scripts/package.ps1`（Windows / PowerShell 5.1+）：

| 参数 | 说明 |
| --- | --- |
| `-Label` | 包名里的平台标签，默认 `windows-x86_64` |
| `-Target` | 目标三元组，留空表示宿主默认 |
| `-BinDir` | 用已有二进制，跳过 `cargo build` |
| `-CliOnly` | 只打包 `dmx` |
| `-Format` | `zip`（默认）或 `targz`（交叉编译 Linux/macOS 时用） |

`scripts/package.sh`（Linux / macOS）：

```text
scripts/package.sh [label] [target]
  DMX_CLI_ONLY=1   只打包 dmx
  DMX_BIN_DIR=DIR  用已有二进制，跳过 cargo build
```

两个脚本都会把 `README.md` 与 `docs/VALIDATION.md` 一起放进包里，
输出到 `dist/dmx-<version>-<label>.(zip|tar.gz)`。

## macOS：GitHub 托管 runner 不可用时

如果 `macos-latest` 的作业一直停在 queued、`runner_name` 为空、约 15 分钟后被取消，
而同一工作流里的 `ubuntu-latest` / `windows-latest` 秒级分配到机器，那代码没有问题，
是账号拿不到 macOS 运行器。三条出路，按优先级：

1. **修好 GitHub 额度**（首选，零改动）：到 https://github.com/settings/billing
   补付款方式并完成验证，然后在 Actions 页面 Re-run 被取消的 `dist (macos-universal)`。
2. **换一个免费的 macOS CI**（本仓库已备好配置，只需授权一次）：
   * Cirrus CI：安装 Cirrus CI 的 GitHub App，推一次提交即执行 `.cirrus.yml`；
   * AppVeyor：在 ci.appveyor.com 添加本仓库，推一次提交即执行 `appveyor.yml`。
   两者都会在 `dist/` 产出 `dmx-0.1.0-macos-universal.tar.gz`。
3. **有 Mac 就本地构建**：`cargo build --release`，然后
   `bash ./scripts/package.sh macos-universal`。

Windows 上无法交叉编译出 macOS 二进制：链接阶段需要 Apple SDK 里的 `libSystem`
与各 `*.framework` 存根，缺了它们 `rust-lld` 也生成不出 Mach-O。
