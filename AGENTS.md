# AGENTS.md — UniXNU-iceland

## port/12gb-256gb

此分支的目标是 12+256。下文 16 GB 与槽位 B 均为历史基线，不能用于推断目标机状态。实采 Android 当前报告槽位 A。保留两槽及全部数据，沿用下文的备份、明确授权和源码约束。存储布局、内存与离线验证见 README。原始设备报告不得入库。

The 16 GB RAM and active slot B below describe upstream hardware only. For the 12+256 branch, protect both slots and all data. Keep the backup, permission and source-only requirements below. Never commit private inventories.

## 简体中文
- **目标硬件**：一加平板 3 Pro（`OPD2513` / `OP6547L1`，高通 `SM8850P`，16 GB RAM）。
- **目标系统**：上游 `macos-27.3-26C5035r`（`arm64e`）。
- **硬件真值来源**：以本机实采 `../../evidence/phase0/HARDWARE_BASELINE.md` 与 `live.dts` 为唯一基准，禁止直接套用其他机型未经验证的寄存器地址或内存大小。
- **严禁提交二进制**：所有闭源固件、IPSW、DMG、AEA、kernelcache、编译产物与备份均必须保留在 Git 之外。
- **双槽位保护**：原厂 Android 活跃槽位为 `_b`（`slot-a` 为 `unbootable: yes`），未经明确许可与备份校验，禁止切换至 `a` 槽或覆盖原厂分区。

## English
- Target hardware: OnePlus Pad 3 Pro (`OPD2513` / `OP6547L1`, SM8850P, 16 GB RAM).
- OS profile: upstream `macos-27.3-26C5035r` (`arm64e`).
- Hardware ground truth lives in `../../evidence/phase0/HARDWARE_BASELINE.md` and `live.dts`. Never import unverified addresses or sizes from other boards.
- Keep all proprietary blobs, IPSWs, kernelcaches, and backups outside Git.
- Active stock Android slot is `_b` (`slot-a` is marked `unbootable: yes`); never switch to slot `a` or overwrite stock partitions without explicit approval and verified backups.
