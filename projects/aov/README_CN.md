# BK7259 AOV 低功耗摄像头示例工程

- [English](./README.md)

> **开发状态：开发中（WIP）。**
> 本工程用于验证 BK7259 CP/AP 协同、周期唤醒和低功耗运动检测，当前接口和测试覆盖仍在持续完善，暂不建议直接用于量产。

## 1. 工程简介

`aov` 是基于 BK7259 AP/CP 双核架构的 AOV（Always-On Video）低功耗摄像头示例工程。CP 常驻并维护产品状态、AON RTC 定时器和 AP 电源投票；需要采集图像时由 CP 启动 AP，AP 完成摄像头采集和运动检测后释放多媒体资源，再由 CP 关闭 AP。

当前默认检测周期为 1 秒（因 AP 上电约 1.1s，实际有效唤醒周期为 2 秒，见 DESIGN_CN.md §8.1）。检测任务使用 MIPI CSI 摄像头的 ISP SP 通道直接采集 `320×180 NV12` 图像，取 Y 平面作为 `320×180` 灰度图（不再经过 GPU），再调用 SDK `motion_detect_compare_gray()` 完成帧间运动检测；帧均值跳变过大时按"光照变化"过滤，不上报运动。

本文只介绍当前工程中已经接入、可以通过硬件动作、串口日志或调试命令观察和验证的功能。

## 2. 主要功能

- **CP/AP 状态机**：CP 管理产品状态和 AP job，AP 执行二维码扫描、Wi-Fi 连接或运动检测任务；
- **周期唤醒**：CP 使用 AON RTC 定时触发运动检测，默认周期为 1 秒（`AOV_CP_DETECT_INTERVAL_MS=1000`，有效唤醒周期 2 秒）；
- **AP 快速启动**：已开启 `CONFIG_PM_AP_FAST_BOOT_ENABLE`，AP 掉电后从保存的执行点恢复，`main()` 只执行一次，每次唤醒由 PM `app_resume` 重新从共享区读取 `pending_job` 并分发（见 DESIGN_CN.md §10）；
- **AP 电源控制**：CP 按任务启动 AP，并在 AP 释放资源后关闭 AP；
- **SP-only 采集**：运动检测任务只打开 MIPI ISP SP 通道，输出即为 `320×180 NV12`；
- **灰度转换**：直接 memcpy SP 帧的 Y 平面（57600 字节），无 GPU、无缩放；
- **运动检测**：使用 `motion_detect_compare_gray()` 比较当前帧和上一帧；帧均值跳变 ≥16 级视为光照变化，不上报运动；
- **灰度帧保留**：CP 保存最后一帧灰度图，供下一次 AP 启动后继续比较；
- **AE 参数保留与播种**：AP 关闭摄像头前保存曝光参数，下次启动在通道打开前通过 `SET_INITIAL_EXPOSURE` 播种给 ISP AE，首帧后恢复自动曝光；
- **安全下电握手**：AP 上报 `LAST_GRAY_READY` 和 `POWERDOWN_READY` 后，CP 才关闭 AP；
- **二维码扫描**：使用 ZBar 扫描 `640×360 NV12` 图像，可通过串口观察识别结果；
- **Wi-Fi 调试配置**：CP 使用 EasyFlash 保存测试凭据，通过跨核 IPC 下发给 AP；
- **AT 子系统**：默认端口为 5，启用 Wi-Fi/MISC AT 命令。

## 3. 工作流程

### 3.1 CP/AP 周期检测流程

```text
CP AON RTC 周期到期
        │
        ▼
CP 设置 MOTION_CHECK job 并启动 AP
        │
        ▼
AP 打开 MIPI ISP SP 通道
        │
        ▼
320×180 NV12（Y 平面即灰度）
        │
        ▼
memcpy Y 平面（57600 字节）
        │
        ▼
320×180 灰度图
        │
        ▼
motion_detect_compare_gray()
        │
        ├── 未检测到运动 / 判定为光照变化：保存当前灰度帧和 AE 参数
        │
        └── 检测到运动：持续检测，连续 30 帧无运动后结束
        │
        ▼
AP 停止 Camera，回报 LAST_GRAY_READY、POWERDOWN_READY
        │
        ▼
CP 关闭 AP，并等待下一次 RTC 周期
```

RTC 保持固定周期运行。如果定时器到期时 AP 仍在工作，CP 会跳过本次重复唤醒，不会同时启动第二个检测任务。

### 3.2 灰度帧与运动检测

- ISP SP 输入：`320×180 NV12`；
- 检测图像：`320×180` 灰度（Y 平面直接使用）；
- CP 灰度缓冲区：57600 字节；
- 默认差异阈值：32 灰度级；
- 默认运动计数阈值：64 像素；
- 光照判据一：两帧平均灰度差 ≥16 级 → 按光照变化处理，不上报运动；
- 光照判据二：9 个宏块中 ≥7 块各变化 ≥500 像素 → 整幅变化，按光照处理；
- 亮度突变（相对比例 ≥30%）时丢弃该帧并重采 1~2 帧，避免过曝/欠曝帧参与判定；
- 检测到运动后，连续 30 帧无运动才结束本次任务。

第一次运行（CP 尚无历史灰度帧，例如刚上电或复位后）时，AP 只把本次采集的帧作为基线，**不做比较**，直接上报无运动；从下一周期开始才使用 CP 保存的上一帧做第一次比较。

### 3.3 二维码扫描

未配置 Wi-Fi 信息时，CP 启动 AP 执行二维码扫描任务。二维码输入来自 ISP SP 通道的 `640×360 NV12` 图像，ZBar 使用其灰度数据进行扫描。

识别到二维码后，串口日志会输出二维码数量、角点、长度和内容，可用于验证摄像头与二维码解码链路。

### 3.4 Wi-Fi 调试连接

测试 Wi-Fi 配置保存在 CP EasyFlash 的 `aov_device_info` 记录中。重启后，CP 启动 AP 并通过跨核 IPC 下发凭据，AP 发起 STA 连接，并在获取 IPv4 地址或连接失败后向 CP 上报结果。

当前调试记录中的密码以明文保存，请勿写入正式产品凭据。

## 4. 调试能力

### 4.1 状态机检查

```text
aov_sm status
aov_sm gray_info
aov_sm inject <event_id> [result]
```

- `status`：显示 CP 状态、AP 电源投票、当前 job 和序列号；
- `gray_info`：显示已保存灰度帧的尺寸、帧号和 CRC；
- `inject`：向 CP 状态机注入测试事件，仅用于状态机 smoke 测试。

### 4.2 Wi-Fi 配置

```text
aov_wifi set <ssid> <password|->
aov_wifi show
aov_wifi clear
```

- `set`：写入测试 SSID 和密码，使用 `-` 表示开放网络；
- `show`：显示 SSID、密码长度和有效状态，不输出密码；
- `clear`：清除测试 Wi-Fi 配置；
- 配置修改后需要重启设备才能应用。

## 5. 硬件配置

### 5.1 摄像头

摄像头板级配置位于 `ap/ap_main.c`：

- MIPI I2C SCL：GPIO_69，I2C bus id 1；
- MIPI I2C SDA：GPIO_70；
- Sensor Reset：GPIO_71；
- Sensor XCLK：GPIO_59；
- Sensor 最大尺寸：2304×1296@20fps；
- ISP MP：2304×1296 NV12，Flexa 开启；
- AOV ISP SP（运动检测）：运行时配置为 320×180 NV12。
- AOV ISP SP（二维码）：运行时配置为 640×360 NV12。

defconfig 只编译 `CONFIG_CSI_SC3336` Sensor 驱动（`CONFIG_CSI_GC2053` 已关闭，避免开机时先探测 GC2053 浪费约 40ms）；`ap_main.c` 当前板级尺寸按 SC3336 2304×1296@20fps 配置。

### 5.2 GPU 与显示

本工程不启用 LCD、MIPI DSI 和 DPU 显示链路。`CONFIG_VG_LITE_GPU`/`CONFIG_APP_GPU` 当前仅为兼容保留——运动检测已改为 CPU 直接拷贝 SP 帧的 Y 平面，不再调用 GPU。

### 5.3 可选外设

- 串口：用于观察 AP/CP 日志和执行调试命令；
- LCD：不需要。

## 6. 快速开始

取码、编译环境和通用烧录见
[BK7259 IPC 方案快速入门](https://docs.bekencorp.com/arminodoc/bk_ipc/bk7259/zh_CN/v4.0.1/get-started/index.html)。

本工程编译：

```bash
cd ~/armino/bk_solution_ipc/projects/aov
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=aov
```

本工程产物：

```text
build/bk7259/aov/package/all-app.bin
```

将该文件按方案快速入门中的 BKFIL 步骤烧录。

## 7. 使用与验证

### 7.1 使用前准备

1. 连接 BK7259 开发板和 MIPI CSI 摄像头；
2. 连接用于观察 AP/CP 日志和执行调试命令的串口；
3. 编译并烧录 `all-app.bin`；
4. 无需连接 LCD。

### 7.2 Wi-Fi 与运动检测验证

写入测试 Wi-Fi：

```text
aov_wifi set <ssid> <password|->
aov_wifi show
```

重启设备后可依次观察：

1. CP 从 EasyFlash 恢复 Wi-Fi 配置；
2. CP 启动 AP 并下发 Wi-Fi 凭据；
3. AP 发起 STA 连接并获取 IPv4 地址；
4. AP 进入灰度运动检测；
5. AP 保存灰度帧和 AE 参数并停止 Camera；
6. CP 收到就绪报告后关闭 AP；
7. RTC 周期到期后再次启动 AP 检测。

清除测试配置：

```text
aov_wifi clear
```

### 7.3 二维码扫描验证

清除 Wi-Fi 调试配置并重启后，AP 进入二维码扫描状态。将二维码置于摄像头视野内，可通过 `aov_ap_qr` 日志观察扫描耗时、二维码角点和识别内容。

### 7.4 状态与灰度帧检查

```text
aov_sm status
aov_sm gray_info
```

`status` 用于确认 CP 状态、AP 电源投票和当前 job；`gray_info` 用于确认最后一帧灰度图是否有效，并查看尺寸、帧号和 CRC。

## 8. 工程目录

```text
projects/aov
├── common/
│   ├── aov_state_protocol.h      # CP/AP 状态、job、报告和共享数据
│   └── aov_debug.h
├── ap/
│   ├── ap_main.c                 # AP 初始化和 backend 注册
│   ├── state_machine/
│   │   ├── aov_ap_state_machine.c
│   │   ├── aov_ap_motion.c       # SP 采集、Y 平面灰度、运动检测
│   │   ├── aov_ap_qr_provision.c # ZBar 二维码扫描
│   │   └── aov_ap_wifi.c         # Wi-Fi 连接和结果上报
│   └── config/bk7259_ap/defconfig
├── cp/
│   ├── cp_main.c
│   ├── state_machine/
│   │   ├── aov_cp_state_machine.c
│   │   ├── aov_cp_device.c       # 设备配置及 CLI
│   │   └── aov_cp_device_store.c # EasyFlash 持久化
│   ├── db_ipc_msg/               # CP/AP 消息通道
│   ├── powerctrl/                # AP 上下电控制
│   └── config/bk7259/defconfig
├── partitions/bk7259/
├── CMakeLists.txt
├── Makefile
└── dbuild.sh / dbuild.ps1
```

公共组件位于 `../../components/`。

## 9. 常见问题

**Q：为什么没有 LCD，却编译了 GPU 组件？**

A：LCD、DSI 和 DPU 显示链路默认关闭；GPU 组件目前只是保留（运动检测已改为 CPU 直接使用 SP 帧的 Y 平面，分辨率 320×180，与灰度图尺寸一致），后续如有缩放/格式转换需求可以再启用。

**Q：为什么运动检测不用 640×360？**

A：ISP SP 通道直接输出 320×180 就能满足侦测精度，且 `cam_reader` 每帧拷贝量从 345600B 降到 86400B，帧间隔和启动等帧时间都明显缩短。

**Q：为什么 AP 下电前需要两种报告？**

A：`LAST_GRAY_READY` 表示最后一帧灰度图已经写入 CP 共享缓冲区；`POWERDOWN_READY` 表示 AP 已停止 Camera 等资源。CP 同时满足条件后才关闭 AP，避免灰度数据尚未保存或硬件仍在使用时直接掉电。

**Q：如何查看上一帧是否保存成功？**

A：执行 `aov_sm gray_info`，检查 `valid`、尺寸、帧号和 CRC。
