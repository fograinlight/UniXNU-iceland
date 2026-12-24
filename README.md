# UniXNU-iceland · 12 GB + 256 GB

> **仅供离线开发，不能刷入。** 这台 OPD2513 的 Android 数据分区占用了另一份适配方案给 macOS 使用的全部 84 GiB。当前没有 macOS 根分区。下方原作者的安装步骤、槽位、内存及实测结论只适用于其 16+512 基线。
>
> **Offline development only. Do not flash.** This profile disables UFS and the Android userdata image target. The 16+512 results below, the historical evidence and porting record do not demonstrate a boot on a 12+256 unit.

## 当前分支的适配范围

本分支以 OPD2513 / OP6547L1 的 Android 16.0.8.301(CN01) 只读采集结果为依据。仅保留硬件参数和固件摘要，不提交原始采集文件、设备标识、密钥、镜像或厂商二进制文件。

- 当前系统报告 A 槽。Android 与 Fastboot 报告的锁状态不一致。修改过的引导链无法提供独立证明。保留两槽，不能把 B 槽当作可启动备份。
- 设备树中两段相邻的高位内存在 0x980000000 处衔接，物理上界为 0xb00000000（不含）。Android 的高位 RAM 内部从 0xae8e78000 起出现保留段。暂取 0x8c0000000 到 0xae0000000（不含）的 8.5 GiB 作为候选范围，给加载器设置 6 GiB 的管理窗口和 0x8d0000000 的下限。暂不接管其他内存。该范围仍取决于真实 UEFI 内存表。50 个非空固定保留区均已对照，动态分配的区域没有猜测地址。
- 三星 KLUEG4RHKF-F0H1，主逻辑单元为 61,853,696 个 4096 字节块。Android 的 sda15 仍是 userdata。64 GiB 仅是离线稀疏 Data 种子的逻辑大小，没有为它分配设备空间。
- 当前板级配置取消了生成 userdata 镜像的目标，关闭持久化 Data、Extra 卷和 boot_b 切换。原项目的 UFS DMA 缓冲区和 Guardian 通信页落在本次设备树标记的 QDSS 区间。在确认启动时归属之前，XNU 板级补丁阻止这组映射、日志落盘和 UFS 数据写入。**因此本分支无法从内置 UFS 启动 macOS。** 这些限制不会约束独立 UEFI 驱动、其他项目或手动刷写工具。
- Adreno840v2 的四个 gen80200 固件按本机摘要整组校验。没有导入固件，也没有验证驱动兼容性。暂不打包图形加速用户态组件。屏幕模式来自 Android，尚无 macOS 外设测试结果。

## 外接 USB 只读根卷实验

为避免重分 Android 内置盘，新增外接介质读取路径。默认构建没有外接根卷索引，不能启用这个驱动。没有可刷写的启动镜像。下面的命令在开发机上运行，不访问平板。原作者的安装与分区说明不适用于这个分支。

1. 使用 26C5035r 配套的 UniXNU 核心和本地已准备好的 OS、SystemOS、App 三个原始磁盘文件。打包程序按 OS 配置逐卷校验。只接受普通输入文件和全新的 .shngroot 文件，不进行下载、解密、格式化或写盘。
2. 在构建机上运行以下命令。运行测试只需 Python 3.11+、C++17 编译器和 OpenSSL 开发头文件，不需要三个原始磁盘文件。

```sh
python3 tests/test_usb_root.py -v
python3 package/iceland_usb_root.py --core ../UniXNU pack OS.raw SystemOS.raw App.raw external.shngroot
python3 package/iceland_usb_root.py --core ../UniXNU check external.shngroot
```

3. 仅在实验构建中将环境变量 `ICELAND_USB_ROOT` 指向上一步普通文件的绝对路径。先清理旧的存储归档缓存。构建脚本从当前配置重新核验全部内容，为每个 1 MiB 块生成 SHA-256 索引，供内核编译使用。最大容器为 64 GiB。索引、磁盘文件和固件禁止提交。
4. 驱动还需启动参数 `iceland-usb-root=1` 才会尝试匹配。要求已发布的 USB 整盘 IOMedia、512 或 4096 字节扇区、偏移 0 处为精确匹配的 SHNGROOT。普通 U 盘文件系统中复制一个文件不符合该布局。本仓库不提供向实体介质写入的命令。读取缓存最多保留一个已验证的 1 MiB 块。任一校验失败时拒绝相应读取，不会回退到内置存储。系统卷只读，Data 仍是临时内存盘。

已用合成数据测试打包、读回、错位与截断、篡改、跨块和断连，并单独交叉编译了 arm64e 读取核心。尚未验证完整 IOKit 编译链接、NativeUfs 匹配、DWC3 主机模式、USB 枚举、真实三卷或系统启动。下一步要在开发构建中先验证外置 IOMedia 可达及启动时的 UEFI 内存占用。没有实机外设支持结论。

## 离线复查

使用 Python 3.11 或更新版本。第一条检查板级配置，第二条使用本地保存的 v2 报告。最后一条需要 dtc、UniXNU 源码及 SM8850 SoC 源码。命令不会连接平板。将私有报告放在仓库外。

```sh
python3 scripts/check-iceland-stock.py
python3 scripts/check-iceland-stock.py --inventory /private/path/iceland-v2-report.txt
python3 scripts/check-iceland-stock.py --core ../UniXNU --soc ../UniXNU-sm8850-common
```

复查用的版本为 [UniXNU 核心](https://github.com/UniXNU/UniXNU/tree/6a8a3639b16b2bae452034e3701b03d8d9a4b111)、[SM8850 平台](https://github.com/KMUIPRO/UniXNU-sm8850-common/tree/6eb6d2e5fa6d14778b44339929d28471a51eef1b)、[12+256 参考项目](https://github.com/KMUIPRO/UniXNU-iceland/tree/541e892903f6f54b3ddadb331697264b7bbb3964) 和 [UEFI 内存表参考](https://github.com/KMUIPRO/uefi-iceland/tree/8af5865329ce3cb811192975bac5ffb09ed0efcc)。使用预先准备好依赖的 UEFI 工作区。不要照搬参考项目的分区表或关闭断言的补丁。

已离线生成 DTB 和测试 ADT。dtc 1.4.4 对 SoC 引用中的 /soc@0 给出 unit_address_vs_reg 警告。仅对锁定版本 XNU 的 pexpert/arm/pe_kprintf.c 核对了相关补丁，并在宿主机测试了提取出的保护函数。未完成整个内核或 UEFI 构建。还需匹配厂商固件、验证真实启动内存表、验证外接只读根卷路径，核实 Bootloader 和备份恢复条件。检查程序不读取 GPT 原始扇区，不验证分区表 CRC，也不判断数据能否安全迁移。

---

## 上游 16 GB + 512 GB 资料存档 / Upstream reference only

# UniXNU-iceland

<p align="center">
  <a href="#简体中文"><b>简体中文</b></a> &nbsp;|&nbsp; <a href="#english"><b>English</b></a>
</p>

---

## 简体中文

**一加平板 3 Pro（OnePlus Pad 3 Pro，`OPD2513` / `OP6547L1`）** 的纯源码 UniXNU Format 2 设备仓库，硬件平台为高通 **SM8850P（第五代骁龙 8 至尊版 / Snapdragon 8 Elite Gen 5）**、16 GB 内存（macOS 可用 `13.50 GiB`）、13.2 英寸 3392×2400 **120 / 144 Hz** 双 DSI 屏幕、UFS 4.1 与 Adreno 840 GPU，目标系统为 **macOS 27.3（`26C5035r`，`arm64e`）**。

> **严格零二进制规范**：本仓库**仅包含源码、设备树、内核补丁、ABI 元数据 JSON、构建脚本与纯文本启动日志**。任何闭源固件（`.bin`/`.fw`/`.mbn`/`.tlv`/`.img`）、IPSW/DMG/AEA 镜像、kernelcache、Mach-O/ELF 二进制或编译产物均**不会**进入 Git 工作区或提交历史。

### 硬件基线（`OPD2513` / `OP6547L1`）

- **处理器与安全特性**：高通 `SM8850P`（Snapdragon 8 Elite Gen 5），8 核 Oryon V3（6×M `0x512f0021` + 2×P `0x513f0021`），**仅支持 4 KiB 页粒度**（实机 `TTBR1` 探测确认硬件未实现 16 KiB 粒度）、EL0/EL1 `APA3=5`（QARMA3 + `FEAT_FPAC`）与 `GPA3=1`
- **内存**：16 GB LPDDR5X（低段 `0x81960000..0xff7fffff` + 高段 `0x880000000..0xbffffffff`，当前 macOS 启用 `13.50 GiB`）
- **存储**：UFS 4.1（`ufshc@1d84000` / `ufsphy_mem@1d80000`，SMMU SID `0x60`），4096 B 扇区，独立 300.000 GiB `sda20`（`unixnu`，LBA `45801216..124444415`）双系统分区
- **显卡（GPU）**：Adreno 840（`chip_id 0x44050a31`，`gen8_2_1`，18 MiB GMEM，6 CCU，3 Slice，`kgsl-3d0@3d00000`，`kgsl-smmu@3da0000`）
- **显示、外接 DP 与背光**：DPU 13.0（`9800000.qcom,mdss_mdp`），`XN251_P_D_A0024_vid` 3392×2400 @ **120 / 144 Hz**（`cont_splash_region 0xfc800000`，UBWC 6.0 直扫），USB-C DisplayPort 外接输出，双路 `KTZ8869` I2C 背光芯片（`QUP3 SE1/SE2`，`0x11`）
- **触控与 USB-C**：联咏 `NT36536` 级联 SPI 触控（`1a80000.spi`，IRQ 856）+ SM8850P DWC3 USB-C 控制器（`dwc3@a600000`）
- **音频与麦克风**：SM8850P ADSP / GLINK / AudioReach（`PRIMARY_TDM_RX_0`，12.288 MHz 8×32b）+ 6 颗 NXP `TFA9866` I2C 扬声器功放（`QUP1 SE0` 与 `QUP4 SE3`，地址 `0x34`/`0x36`/`0x37`）+ 原生麦克风输入（`IcelandMicHw.cpp`）
- **摄像头与视频硬解**：原生摄像头驱动框架（`package/camera/`）+ SM8850P Iris VPU 4.0 硬件视频解码（`package/video/`）
- **无线网络与蓝牙**：高通 `WCN7860` / Peach PCIe0 Wi-Fi 7（`17cb:110e`，`pcie@1c00000`）+ QUP3 SE5 HS-UART 蓝牙（`1994000`，`/dev/cu.BLTH`）
- **电源与快充**：PSCI 1.0、ARM SCMI PDP0/PDP1 调频、平台休眠/唤醒、SOCCP PMIC GLINK BATTMGR/UCSI（`AppleSmartBattery` + USB-PD）、SPMI 物理按键（`pmk8850`/`pmh0101`）、双南芯 `SC8547D` + `WCD939x` SuperVOOC 67W 快充链路

### 目前已实现与近期更新功能

- **核心启动、系统兼容与双系统存储**
  - 完成 300.000 GiB 独立 `sda20`（`unixnu`，已合回原 `sda21` WinData）双系统分区配置，支持动态 `unixnu` GPT 定位（`iceland-dynamic-unixnu-gpt.patch`）与 Slot B 切换回 Android（`IcelandBootBSwitch.c` + `iceland-bootb-switch.patch`）。
  - 原生 SM8850P UFS 4.1 驱动（`IcelandUfs` + `IcelandSourceStorage`）：遵循 Gunyah EL2 安全约束（不直写 `apps-smmu@15000000` 全局寄存器），实现 HIBERN8/SSU 唤醒、`OS/SystemOS/App` 只读卷与持久化 APFS `Data` 卷挂载、UFS 心跳日志刷新串行锁及分区固件读取补丁。
  - 完整 `xnu-12377` 补丁序列（`series` 含 14 个激活补丁）：涵盖 4K 39-bit VA、EL1 5 组 PAC、`arm64e` PTMF WorkLoop、Block Descriptor PAC、Darwin 26 lockdown sysctl、平台休眠、低电量模式、关机 watchdog 修复、`sysctl EAGAIN` 上限、早期 Panic 诊断与 `rawdump` 持久日志回采。
  - 新增 **`MinimalAppleACM`**（`package/acm/`，`acm=3`，opt-in 软件最小实现，fail-closed，修复系统设置 / `coreauthd` 管理员密码授权弹窗）与只读 **`SysCfg`** 服务（`IcelandSysCfg.cpp`，消除沙盒 WebContent/Safari 的 5 秒等待）。
  - 系统硬件信息品牌字符串更新为 `Qualcomm Snapdragon 8 Elite Gen 5`。
- **GPU（Adreno 840 + 纯 `NativeMetal`）**
  - Adreno 840 实机内核驱动（`chip_id 0x44050a31`）与 `AGXAccelerator` 发布，配合纯 `UniXNU/NativeMetal`（零 Vulkan / 零 Turnip / 零 LLVM）驱动 macOS 27.3 `WindowServer` 实时渲染。
  - 支持 `gpuIrq` 电平中断风暴防护、Adreno 840 DCVS 动态调频、TSENS 温控联动与 `icelandCoherenceProbe` 缓存一致性探针；开机加速后自动回落低频空闲省电。
- **显示、UBWC 6.0、144 Hz DFPS、外接 DP 与背光**
  - 3392×2400 `NativeLegacyDisplay` + `dyld` 8-bit BGRA 文本修正（`text_fixups`）。
  - **DPU 13.0 UBWC 6.0 零拷贝直扫**（`IcelandDpuDirect.cpp`，`dpu-ubwc-ws=1`）与 per-surface E1 fence 查询，**120 / 144 Hz 双 DSI 实时动态刷新率切换（DFPS）**（`dpu-dfps=144`，自动重算 `PROG_FETCH_START`）。
  - 新增 **USB-C DisplayPort 外接显示输出**（`package/dp/`）与双路 `KTZ8869` I2C 背光驱动（`IcelandBacklight.cpp`），接入 `AppleARMBacklight`。
- **触控、触控板与 USB-C**
  - `NT36536` 级联 SPI 触控（PIO/FIFO、`TLMM EGPIO_ENABLE BIT(12)`、100% 硬件 CRC 固件校验），新增噪声过滤（`IcelandTouchNoise.h`）、`120 Hz` MOVE 去重/节流及拖动断触阈值优化。
  - 新增 `MTCompactV7` 多指触控板协议支持（`package/touch/IcelandMtpDevice.cpp`）及 SM8850P `DWC3` USB-C 直连驱动（`AppleUSBXDCI` + `AppleUSBXHCI`）。
- **六扬声器音频与麦克风**
  - SM8850P ADSP / SMEM / GLINK + AudioReach（`PRIMARY_TDM_RX_0`，12.288 MHz 8×32b）与 `ShengAudioService` CoreAudio HAL。
  - 6 颗 NXP `TFA9866` 功放出厂参数初始化、4 步 DAPM 上下电、两级扬声器保护与低音 EQ 增强，并新增原生麦克风驱动（`IcelandMicHw.cpp`）。
- **摄像头与视频硬解**
  - 新增原生摄像头子系统（`package/camera/`：`IcelandCamera.cpp` / `IcelandCameraHw.c` / `IcelandCameraStream.h` / `IcelandCameraSvc.h`）。
  - 新增 SM8850P Iris VPU 4.0 硬件视频解码（`package/video/`：`IcelandVideoProbe.cpp` / `KaanapaliIrisVpu.c` / `KaanapaliIrisBuffers.c` / `KaanapaliVideoCc.c`）。
- **Wi-Fi 7 与蓝牙**
  - 模块化 `WCN7860` / Peach PCIe0 驱动（`IcelandWifiRuntime.cpp` + `IcelandWifiNet.cpp` + `Pcie/Power/Dma.inc`）：修复 `WPA2-PSK` PMK 派生、开机开关锁死与 `WPA3-SAE` passphrase 透传；补全 5 GHz UNII-2A/2C DFS 信道与 40/80 MHz 带宽信息；新增 RX stall watchdog 并加速 Normal-NC DMA 同步。
  - 蓝牙 QUP3 SE5 HS-UART（`/dev/cu.BLTH`）：调优 BLE 连接间隔与 UART RX 延迟以改善 HID 鼠标流畅度。
- **CPU 调频、休眠唤醒、电池与 SuperVOOC 67W**
  - ARM SCMI `0x13` 调频（`IcelandCpuFreqProbe.cpp`）：PDP0/PDP1 fast-channel 调频、收紧热滞后曲线与启动 boost 抑制瞬时发热、休眠时自动驻车 CPU 时钟并移除盲目唤醒升频。
  - 新增平台休眠/唤醒（`IcelandSleep.cpp` + `iceland-platform-sleep.patch`）与 macOS 热压力/低电量模式联动（`IcelandThermalLevel.cpp` + `iceland-pm-lowpowermode.patch`）。
  - 原生 SOCCP PMIC GLINK BATTMGR（`IcelandBatteryProbe.cpp`）与双南芯 `SC8547D` + `WCD939x` SuperVOOC 67W 链路（`IcelandSuperVooc.cpp`）：支持息屏 67W 待机并将非 VOOC 探测上限收敛为 2 次；SPMI 物理按键与 PSCI 关机/重启（避免 OnePlus XBL 900E）。

### 子系统支持状态

详细硬件参数与实机验证记录见 [porting.toml](porting.toml)（由 CI 自动校验）。

| 子系统 | 状态 | 核心进展 |
| --- | --- | --- |
| 存储 | `device-verified` | SM8850P UFS 4.1，300 GiB `sda20 unixnu` 动态 GPT、持久 APFS 数据卷、Slot B 回切 |
| 显卡（GPU） | `device-verified` | Adreno 840 内核驱动 + 纯 `UniXNU/NativeMetal`（`AGXAccelerator`）、`gpuIrq` 防护、DCVS 与一致性探针 |
| 显示与外接 | `device-verified` | 3392×2400 DPU 13.0 **UBWC 6.0 直扫** + E1 fence + **120/144 Hz DFPS** + 双 `KTZ8869` 背光 + USB-C DP 输出 |
| 输入与 USB | `device-verified` | `NT36536` 120 Hz 触控（噪声过滤 / MOVE 节流）+ `MTCompactV7` + DWC3 `AppleUSBXDCI`/`AppleUSBXHCI` |
| 音频与麦克风 | `device-verified` | ADSP/GLINK + 6× `TFA9866` 低音 EQ + 原生麦克风（`IcelandMicHw.cpp`） |
| 摄像头与视频 | `implemented` | 原生摄像头子系统（`package/camera/`）+ Iris VPU 4.0 视频硬解（`package/video/`） |
| 网络与蓝牙 | `device-verified` | `WCN7860` PCIe0 Wi-Fi 7（WPA2/WPA3、5 GHz DFS、40/80 MHz、RX watchdog）+ BLE 低延迟 HID |
| 电源、休眠与快充 | `device-verified` / `implemented` | PSCI 开关机、休眠唤醒与时钟驻车、SCMI 热滞后调频、`MinimalAppleACM`、ReadOnly `SysCfg`、SOCCP 电池与 SuperVOOC 67W |

### 仓库目录结构

| 路径 | 说明 |
| --- | --- |
| `board.toml` | Format 2 板级配置、组件清单、`userdata` 分区 LBA、ADT 覆写与启动负载配置 |
| `porting.toml` | 结构化 UniXNU 移植记录（由 `.github/workflows/porting-record.yml` 自动校验） |
| `feeds.toml` | SoC 源定义（`sm8850` 指向本地 `../UniXNU-sm8850-common`） |
| `configs/iceland_macos_defconfig` | 面向 `macos-27.3-26C5035r` 的内核默认配置（defconfig） |
| `dts/iceland.dts` | OPD2513 16 GB 内存分段、保留内存与外设设备树 |
| `patches/xnu-12377/` | 板级 XNU 12377 补丁（`series` 激活 14 个，含休眠、关机修复、sysctl 上限、动态 GPT、Slot B 切换等） |
| `scripts/` | 便携式 UniXNU 归档构建封装脚本（`build-iceland-*.py`） |
| `package/` | 板级内核驱动（`acm/`、`adreno840/`、`audio/`、`bluetooth/`、`camera/`、`common/`、`dp/`、`power/`、`touch/`、`usb/`、`video/`、`wifi/`）、显示/存储驱动及 `26C5035r` PAC ABI 元数据 JSON |
| `proprietary-files.txt` | 需从本机原厂分区自行提取的闭源固件路径清单（永不入库） |
| `evidence/` | 纯文本实机验证日志 |
| `unixnu.lock` | 锁定的上游参考源码提交哈希 |

### 构建前提与本地输入

1. **同级关联仓库**（放在同一上级目录下，如 `checkouts/`）：
   - `UniXNU`（上游构建系统、系统配置与核心组件）
   - `UniXNU-sm8850-common`（SM8850P Format 2 SoC 定义与补丁）
   - `UniXNU-sheng`（共享高通 GENI / GLINK / AudioReach / DWC3 / Ath12kWifi / QcaBluetooth 源码）
   - `NativeMetal`（含 Adreno 840 A8XX 支持的用户态 `NativeAdrenoMetal.bundle`）
   - `uefi-iceland`（OPD2513 Mu-Silicium UEFI 固件）
2. **本地闭源固件**（请按 [proprietary-files.txt](proprietary-files.txt) 从你自己的设备提取，严禁放入 Git 仓库）：
   - `ICELAND_GPU_FW_DIR`（默认 `<workspace>/inputs/gpu-fw`）：`gen80200_{gmu.bin,sqe.fw,aqe.fw,zap.mbn}`
   - `<workspace>/inputs/touch-fw/FW_NT36536_HUAXING.img`
   - 可选环境变量覆盖：`ICELAND_MACOS_SDK`、`ICELAND_ATH12K_OBJS_DIR`、`UNIXNU_OUT`
3. **配置与校验**：
   ```sh
   cd ../UniXNU
   ./unixnu defconfig iceland_macos_defconfig -D ../UniXNU-iceland
   ./unixnu fetch
   ./unixnu status --json
   ./unixnu tree
   python3 scripts/porting-record.py check --device ../UniXNU-iceland
   ```
4. **编译内核**：
   ```sh
   ./unixnu build kernel --out <out-dir>
   ```

---

## English

Source-only UniXNU Format 2 device repository for **OnePlus Pad 3 Pro** (`OPD2513` / `OP6547L1`, Qualcomm **SM8850P / Snapdragon 8 Elite Gen 5**, 16 GB RAM with `13.50 GiB` usable in macOS, 3392×2400 **120 / 144 Hz** dual-DSI panel, UFS 4.1, Adreno 840), targeting **macOS 27.3 (`26C5035r`, `arm64e`)**.

> **Zero-Binaries Policy**: This repository contains **source code, device trees, kernel patches, ABI metadata JSON, build scripts, and plain-text logs only**. No proprietary firmware blobs (`.bin`/`.fw`/`.mbn`/`.tlv`/`.img`), IPSW/DMG/AEA files, kernelcaches, Mach-O/ELF binaries, or compiled archives are stored in Git or Git history.

### Hardware Baseline (`OPD2513` / `OP6547L1`)

- **SoC**: Qualcomm `SM8850P` (Snapdragon 8 Elite Gen 5), 8 Oryon V3 cores (`6×M 0x512f0021` + `2×P 0x513f0021`), **4 KiB page granule only** (confirmed via bare-metal `TTBR1` probe that 16 KiB translation granules are not implemented in hardware), EL0/EL1 `APA3=5` (QARMA3 + `FEAT_FPAC`), `GPA3=1`
- **Memory**: 16 GB LPDDR5X (`0x81960000..0xff7fffff` + `0x880000000..0xbffffffff`, `13.50 GiB` exposed to macOS)
- **Storage**: UFS 4.1 (`ufshc@1d84000`, `ufsphy_mem@1d80000`, SMMU SID `0x60`), 4096 B sectors, dedicated 300.000 GiB `sda20` (`unixnu`, LBA `45801216..124444415`) dual-boot partition
- **GPU**: Adreno 840 (`chip_id 0x44050a31`, `gen8_2_1`, 18 MiB GMEM, 6 CCUs, 3 slices, `kgsl-3d0@3d00000`, `kgsl-smmu@3da0000`)
- **Display, External DP & Backlight**: DPU 13.0 (`9800000.qcom,mdss_mdp`), `XN251_P_D_A0024_vid` 3392×2400 @ **120 / 144 Hz** (`cont_splash_region 0xfc800000`, UBWC 6.0 direct scanout), USB-C DisplayPort output, dual `KTZ8869` I2C backlights (`QUP3 SE1/SE2`, `0x11`)
- **Touch & USB-C**: Novatek `NT36536` cascade SPI (`1a80000.spi`, IRQ 856) + SM8850P DWC3 USB-C (`dwc3@a600000`)
- **Audio & Mic**: SM8850P ADSP/GLINK/AudioReach (`PRIMARY_TDM_RX_0`, 12.288 MHz 8×32b) + 6× NXP `TFA9866` I2C speaker amps (`0x34`/`0x36`/`0x37` on `QUP1 SE0` & `QUP4 SE3`) + native microphone (`IcelandMicHw.cpp`)
- **Camera & Video Decode**: Native camera subsystem (`package/camera/`) + SM8850P Iris VPU 4.0 hardware video decode (`package/video/`)
- **Wireless**: Qualcomm `WCN7860` / Peach PCIe0 Wi-Fi 7 (`17cb:110e`, `pcie@1c00000`) + Bluetooth QUP3 SE5 HS-UART (`1994000`, `/dev/cu.BLTH`)
- **Power**: PSCI 1.0, ARM SCMI PDP0/PDP1 cpufreq, platform sleep/wake, SOCCP PMIC GLINK BATTMGR/UCSI (`AppleSmartBattery` + USB-PD), SPMI buttons (`pmk8850`/`pmh0101`), dual `SC8547D` + `WCD939x` SuperVOOC 67W path

### Implemented & Recent Feature Updates

- **Core Boot, Compatibility & Dual-Boot Storage**
  - Dedicated 300.000 GiB `sda20` (`unixnu`, merged back with former `sda21` WinData), dynamic `unixnu` GPT lookup (`iceland-dynamic-unixnu-gpt.patch`), and Slot B reboot switcher back to Android (`IcelandBootBSwitch.c` + `iceland-bootb-switch.patch`).
  - Native SM8850P UFS 4.1 driver (`IcelandUfs` + `IcelandSourceStorage`): Gunyah EL2 safe (zero `apps-smmu@15000000` global writes), HIBERN8/SSU wake, APFS `OS/SystemOS/App` + persistent `Data` mount, serialized heartbeat flush lock, and partition-backed firmware reads.
  - Full `xnu-12377` patch series (14 active patches in `series`): 4K 39-bit VA, EL1 5-key PAC, `arm64e` PTMF workloop, block descriptor PAC, Darwin 26 lockdown sysctl, platform sleep, low-power mode, shutdown watchdog fixes, `sysctl EAGAIN` cap, early panic diagnostics, and `rawdump` persistent logs.
  - Added opt-in **`MinimalAppleACM`** (`package/acm/`, `acm=3`, fail-closed minimal software context service enabling `coreauthd` / System Settings admin authorization sheets) and read-only **`SysCfg`** (`IcelandSysCfg.cpp`, eliminating MobileGestalt's 5 s wait in sandboxed Safari/WebContent).
  - Updated platform brand string to `Qualcomm Snapdragon 8 Elite Gen 5`.
- **GPU (Adreno 840 + Pure `NativeMetal`)**
  - Adreno 840 real-silicon KMD (`chip_id 0x44050a31`) publishing `AGXAccelerator`, paired with pure `UniXNU/NativeMetal` (zero Vulkan / zero Turnip / zero LLVM) for live macOS 27.3 `WindowServer` rendering.
  - Level `gpuIrq` storm guard, Adreno 840 DCVS with TSENS thermal awareness, `icelandCoherenceProbe`, and idle power-save downclocking.
- **Display, UBWC 6.0, 144 Hz DFPS, External DP & Backlight**
  - 3392×2400 `NativeLegacyDisplay` with `dyld` 8-bit BGRA `text_fixups`.
  - **DPU 13.0 UBWC 6.0 zero-copy direct scanout** (`IcelandDpuDirect.cpp`, `dpu-ubwc-ws=1`) with per-surface E1 fence queries, and **live 120 / 144 Hz dual-DSI DFPS** (`dpu-dfps=144`, recalculating `PROG_FETCH_START`).
  - Added **USB-C DisplayPort output** (`package/dp/`) and dual `KTZ8869` I2C backlight control (`IcelandBacklight.cpp`, `AppleARMBacklight`).
- **Touch, Trackpad & USB-C**
  - `NT36536` cascade SPI touch (PIO/FIFO, `TLMM EGPIO_ENABLE BIT(12)`, 100% HW CRC) with noise filtering (`IcelandTouchNoise.h`), `120 Hz` MOVE dedup/pacing, and improved drag cutout threshold.
  - Added `MTCompactV7` multi-finger trackpad support (`package/touch/IcelandMtpDevice.cpp`) and SM8850P `DWC3` USB-C (`AppleUSBXDCI` + `AppleUSBXHCI`).
- **6-Speaker Audio & Microphone**
  - SM8850P ADSP/SMEM/GLINK + AudioReach (`PRIMARY_TDM_RX_0`, 12.288 MHz 8×32b) + `ShengAudioService` CoreAudio HAL.
  - 6× NXP `TFA9866` factory init, 4-step DAPM sequence, 2-stage speaker protection + boosted bass EQ, and native microphone (`IcelandMicHw.cpp`).
- **Camera & Hardware Video Decode**
  - Native camera subsystem (`package/camera/`: `IcelandCamera.cpp` / `IcelandCameraHw.c` / `IcelandCameraStream.h` / `IcelandCameraSvc.h`).
  - SM8850P Iris VPU 4.0 hardware video decode (`package/video/`: `IcelandVideoProbe.cpp` / `KaanapaliIrisVpu.c` / `KaanapaliIrisBuffers.c` / `KaanapaliVideoCc.c`).
- **Wi-Fi 7 & Bluetooth**
  - Modular `WCN7860` / Peach PCIe0 driver (`IcelandWifiRuntime.cpp` + `IcelandWifiNet.cpp` + `Pcie/Power/Dma.inc`): restored `WPA2-PSK` PMK derivation and boot toggle lockout fix, `WPA3-SAE` passphrase passthrough, full 5 GHz UNII-2A/2C DFS channels with 40/80 MHz info, RX stall watchdog, and faster Normal-NC DMA sync.
  - Bluetooth QUP3 SE5 HS-UART (`/dev/cu.BLTH`): tuned BLE connection interval and UART RX latency for smoother HID mouse input.
- **CPU Frequency, Sleep/Wake, Battery & SuperVOOC 67W**
  - ARM SCMI `0x13` cpufreq (`IcelandCpuFreqProbe.cpp`): PDP0/PDP1 fast-channel scaling, tighter thermal hysteresis, boot boost cap, CPU clock parking on sleep, and blind wake boost removed.
  - Added platform sleep/wake (`IcelandSleep.cpp` + `iceland-platform-sleep.patch`) and macOS thermal pressure / Low Power Mode (`IcelandThermalLevel.cpp` + `iceland-pm-lowpowermode.patch`).
  - SOCCP PMIC GLINK BATTMGR (`IcelandBatteryProbe.cpp`) + dual `SC8547D` & `WCD939x` SuperVOOC 67W (`IcelandSuperVooc.cpp`): screen-off 67W standby and non-VOOC probes capped at 2 tries; SPMI buttons and PSCI shutdown/reset (avoiding OnePlus XBL 900E).

### Subsystem Status

See [porting.toml](porting.toml) for structured hardware inputs, findings, and CI-validated evidence.

| Area | Status | Highlights |
| --- | --- | --- |
| Storage | `device-verified` | SM8850P UFS 4.1, 300 GiB `sda20 unixnu` dynamic GPT, persistent APFS Data, Slot B switcher |
| GPU | `device-verified` | Adreno 840 KMD + pure `UniXNU/NativeMetal` (`AGXAccelerator`), `gpuIrq` guard, DCVS, coherence probe |
| Display & DP | `device-verified` | 3392×2400 DPU 13.0 **UBWC 6.0 direct scanout** + E1 fence + **120/144 Hz DFPS** + dual `KTZ8869` + USB-C DP |
| Input & USB | `device-verified` | `NT36536` 120 Hz touch (noise filter / MOVE pacing) + `MTCompactV7` + DWC3 `AppleUSBXDCI`/`AppleUSBXHCI` |
| Audio & Mic | `device-verified` | ADSP/GLINK + 6× `TFA9866` bass EQ + native mic (`IcelandMicHw.cpp`) |
| Camera & Video | `implemented` | Native camera (`package/camera/`) + Iris VPU 4.0 hardware video decode (`package/video/`) |
| Network & BT | `device-verified` | `WCN7860` PCIe0 Wi-Fi 7 (WPA2/WPA3, 5 GHz DFS, 40/80 MHz, RX watchdog) + low-latency BLE HID |
| Power & Sleep | `device-verified` / `implemented` | PSCI shutdown/reset, sleep/wake clock parking, SCMI thermal hysteresis, `MinimalAppleACM`, read-only `SysCfg`, SOCCP battery & SuperVOOC 67W |

### Repository Structure

| Path | Contents |
| --- | --- |
| `board.toml` | Format 2 board definition, component list, userdata LBAs, ADT overrides, and payload settings |
| `porting.toml` | Structured UniXNU porting record (validated by `.github/workflows/porting-record.yml`) |
| `feeds.toml` | SoC feed pin (`sm8850` -> local `../UniXNU-sm8850-common`) |
| `configs/iceland_macos_defconfig` | Kernel defconfig targeting `macos-27.3-26C5035r` |
| `dts/iceland.dts` | OPD2513 16 GB RAM, reserved-memory, and peripheral device tree |
| `patches/xnu-12377/` | Board-level XNU 12377 patches (14 active in `series`: sleep, shutdown fixes, sysctl cap, dynamic GPT, Slot B switch, etc.) |
| `scripts/` | Portable UniXNU archive wrapper scripts (`build-iceland-*.py`) |
| `package/` | Board kernel drivers (`acm/`, `adreno840/`, `audio/`, `bluetooth/`, `camera/`, `common/`, `dp/`, `power/`, `touch/`, `usb/`, `video/`, `wifi/`), display/storage drivers, and `26C5035r` PAC ABI metadata JSON |
| `proprietary-files.txt` | Local-only stock OPD2513 firmware file checklist (never committed) |
| `evidence/` | Plain-text hardware verification logs |
| `unixnu.lock` | Pinned upstream reference commits |

### Build Prerequisites & Local Inputs

1. **Companion checkouts** (side-by-side under the same parent directory, e.g. `checkouts/`):
   - `UniXNU` (upstream build system, profiles, and core kits/drivers)
   - `UniXNU-sm8850-common` (SM8850P Format 2 SoC definitions and patches)
   - `UniXNU-sheng` (shared Qualcomm GENI/GLINK/AudioReach/DWC3/Ath12kWifi/QcaBluetooth sources)
   - `NativeMetal` (userland `NativeAdrenoMetal.bundle` with Adreno 840 A8XX support)
   - `uefi-iceland` (Mu-Silicium UEFI firmware for `OPD2513`)
2. **Local proprietary firmware** (extracted from your own device per [proprietary-files.txt](proprietary-files.txt), kept strictly outside Git):
   - `ICELAND_GPU_FW_DIR` (defaults to `<workspace>/inputs/gpu-fw`): `gen80200_{gmu.bin,sqe.fw,aqe.fw,zap.mbn}`
   - `<workspace>/inputs/touch-fw/FW_NT36536_HUAXING.img`
   - Optional environment overrides: `ICELAND_MACOS_SDK`, `ICELAND_ATH12K_OBJS_DIR`, `UNIXNU_OUT`
3. **Configure & validate**:
   ```sh
   cd ../UniXNU
   ./unixnu defconfig iceland_macos_defconfig -D ../UniXNU-iceland
   ./unixnu fetch
   ./unixnu status --json
   ./unixnu tree
   python3 scripts/porting-record.py check --device ../UniXNU-iceland
   ```
4. **Build kernel**:
   ```sh
   ./unixnu build kernel --out <out-dir>
   ```
