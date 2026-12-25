# Linux 7.3.8 for Gree G0345D (Snapdragon 820 / MSM8996)

Complete kernel source tree matching the solidified **L123-torch** (`7.3.8-g0345d-key1`) release image for Gree G0345D.

Related bring-up & rootfs/release repo:
https://github.com/Yuanchu000I/UniXUN-g0345d/tree/codex/g0345d-mainline-linux

## Build

```bash
export ARCH=arm64
export CROSS_COMPILE=aarch64-linux-gnu-
make g0345d_defconfig
make -j$(nproc) Image
```

## Included G0345D Commits (on top of base Linux 7.3.8)
1. `base:` Linux 7.3.8 with persistent Gree G0345D board support (`msm8996-gree-g0345d.dts`, `g0345d-bl.c`, `g0345d-tsens-ro.c`, `g0345d-power.c`, `g0345d.c`)
2. `arm64/qcom:` clock/PCIe bring-up instrumentation and handoff `ALWAYS_ON` GDSCs (`L075`)
3. `ASoC: qcom:` `QUAT_MI2S_RX` BCLK and `WCD9335` efuse guard (`L102-audio`)
4. `arm64/qcom:` power meter, wake hooks, and persist/UFS RO patches (`L081/L086/L093`)
5. `drm/g0345d:` backlight disable/enable sequencing in DPMS `hide()`/`show()` (`L107-dpms`)
6. `cpuidle: psci:` disable deeper idle states during bring-up
7. `spmi/g0345d-power:` SMBCHG logging, PC 500mA replug fix, PMI8994 flash/haptics (`L108-L123`), and `serial.c` 500mA `MaxPower`
8. `arm64: config:` `g0345d_defconfig` (`L123-torch` exact `.config`) + `README.G0345D.md`
