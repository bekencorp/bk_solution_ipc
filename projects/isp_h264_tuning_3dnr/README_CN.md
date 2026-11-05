# BK7259 ISP/H264E 3DNR 联调示例工程

- [English](./README.md)

## 1. 工程简介

`isp_h264_tuning_3dnr` 是面向 BK7259 图像质量和 H.264 编码联调的示例工程。设备通过 Wi-Fi 向 PC 提供统一预览服务，支持 ISP 图像帧抓取和 H.264 ES 码流输出，并在 H264E 路径中加入基于前后帧融合的软件时域 3DNR。

与 `isp_h264_tuning` 的 Flexa 直连编码链路不同，本工程先从 ISP MP Flexa ring 组装完整 NV12 帧，执行时域降噪，再交给帧模式 H.264 编码器。该链路可通过串口日志、3DNR 参数命令和 PC 端预览结果观察。

本工程不包含门铃、云台、设备云或产品配网业务，BLE 和 USB 默认关闭。

## 2. 主要功能

- **统一预览服务**：上电自动启动 CTRL、VIDEO 和 SDP 服务；
- **ISP 抓帧**：通过 PC 获取 NV12 等 ISP 图像帧，用于图像质量分析；
- **H264E 码流**：通过 PC 获取 H.264 ES 码流，用于码率、QP 和 GOP 联调；
- **软件时域 3DNR**：在完整帧编码前融合当前帧与历史帧；
- **自动 alpha**：根据 ISP ISO 和 H.264 `intra_cu8_num` 自动选择融合权重；
- **手动 alpha**：支持固定设置 0～255 的当前帧权重；
- **决策参数调整**：支持查看和修改自动模式的决策树叶子参数；
- **模块互斥**：同一时刻只运行 H264E 或 ISP 模块；
- **JSON-RPC 控制**：通过 TCP 控制通道启停模块并设置编码/抓帧参数；
- **Wi-Fi STA**：通过串口命令连接指定无线路由器；
- **多 Sensor 驱动**：编译 GC2053、GC20C3、CV2005、SC3336 和 SC3336P 驱动，运行时探测实际 Sensor。

## 3. 工作流程

### 3.1 启动与网络连接

```text
上电
  │
  ▼
bk_init → media_service_init → devices_mgmt_init
  │
  ▼
注册 H264E / ISP / media_preview / Wi-Fi 命令
  │
  ▼
自动启动 media_preview_server
默认 1920×1080@20fps
  │
  ▼
串口连接 Wi-Fi并获取设备 IP
  │
  ▼
PC 连接 CTRL 7100 和 VIDEO 7150
  │
  ▼
media.start 选择 h264 或 isp
```

工程不会自动连接 Wi-Fi。需要执行：

```text
wifi_sta connect <ssid> <password>
```

### 3.2 H264E 3DNR 编码链路

```text
MIPI CSI
  │
  ▼
ISP MP Flexa NV12 ring
  │
  ▼
16-line 中断与 worker 组装完整 NV12 帧
  │
  ▼
当前帧与历史帧执行时域 3DNR blend
  │
  ▼
帧模式 H.264 编码
  │
  ▼
TCP 7150 输出 H.264 ES
```

3DNR 只作用于 H264E 链路。ISP 抓帧模式使用非 Flexa MP channel read，不执行时域融合。

自动模式默认开启，初始 alpha 为 100。alpha 表示当前帧权重：值越小，历史帧占比越高，降噪更强，但运动拖影也可能更明显。

### 3.3 ISP 抓帧链路

```text
MIPI CSI
  │
  ▼
ISP MP 非 Flexa 模式
  │
  ▼
app_isp_camera_channel_read()
  │
  ▼
TCP 7150 输出 ISP 图像帧
```

ISP 模式用于观察 NV12 或会话配置指定的图像数据，不经过 H.264 编码和 3DNR。

### 3.4 模块切换

PC 必须先调用 `media.start` 并在 `params.server` 中指定模块：

```json
{"jsonrpc":"2.0","method":"media.start","params":{"server":"h264"},"id":1}
```

```json
{"jsonrpc":"2.0","method":"media.start","params":{"server":"isp"},"id":2}
```

停止当前模块：

```json
{"jsonrpc":"2.0","method":"media.stop","params":{"server":"h264"},"id":3}
```

未先启动 server 就发送模块业务方法时，控制通道返回 JSON-RPC error `-32003`。

## 4. PC 控制与调参

### 4.1 网络通道

- CTRL：TCP 7100，JSON-RPC 2.0 控制和参数通道；
- VIDEO：TCP 7150，输出 H.264 ES 或 ISP 图像帧；
- SDP：UDP 52110，用于发现名为 `beken-media-tools` 的服务。

SDP 中可能包含音频端口信息，但本工程不提供音频业务。

### 4.2 H264E 常用方法

查询码率控制：

```json
{"jsonrpc":"2.0","method":"h264EScream.getRateControl","params":{},"id":1}
```

设置码率和 QP：

```json
{"jsonrpc":"2.0","method":"h264EScream.setRateControl","params":{"rateCtrl":{"bitrate":1200000,"qpMinI":18,"qpMaxI":40,"qpMinP":22,"qpMaxP":44}},"id":2}
```

常用方法还包括：

- `h264EScream.turnOn` / `h264EScream.turnOff`；
- `h264EScream.getConfig` / `h264EScream.set_config`；
- `force_idr`；
- `start_encode` / `stop_encode`；
- `h264e.*` 和 `encode_preview.*` 别名。

### 4.3 ISP 常用方法

- `ispFrame.start` / `ispFrame.stop`；
- `ispFrame.getConfig` / `ispFrame.setConfig`；
- `ispFrame.preview`；
- `ispFrame.captureFrame` / `ispFrame.captureFrames`；
- `isp.*` 和 `isp_capture.*` 别名。

### 4.4 3DNR 参数

```text
isp_frame alpha get
isp_frame alpha set <0-255>
isp_frame alpha mode auto|manual
isp_frame alpha tbl get
isp_frame alpha tbl set <a-o> <0-255> [<a-o> <0-255> ...]
```

- `alpha get`：查看当前 alpha 和模式；
- `alpha set`：设置固定 alpha，并切换到手动模式；
- `alpha mode auto`：根据 ISO 和运动量自动选择 alpha；
- `alpha tbl get`：显示自动决策树参数；
- `alpha tbl set`：修改一个或多个决策树叶子参数。

运行 H264E 码流时，可通过 `dnr_alpha`、`iso` 和 `intra` 日志观察自动决策结果。

## 5. 硬件与默认参数

### 5.1 摄像头

- MIPI I2C SCL：GPIO_64，I2C bus id 1；
- MIPI I2C SDA：GPIO_65；
- Sensor Reset：GPIO_60；
- Sensor XCLK：GPIO_59；
- 默认分辨率：1920×1080；
- 默认帧率：20 fps；
- H264E 输入：MP NV12，Flexa 开启；
- ISP 抓帧输入：MP channel read，Flexa 关闭。

### 5.2 编码参数

- 默认目标码率：1200 kbps；
- H.264 时钟：240 MHz；
- 默认预览分辨率：1920×1080@20fps；
- CLI 可选择：`720p` 或 `1080p`；
- 工程代码支持的分辨率集合还包括 2304×1296，但 CLI 不接受 `2304x1296` 字符串。

### 5.3 显示与外设

defconfig 保留 Display、DSI、LCD 和 GPU 驱动配置，但本工程没有初始化本地显示预览链路。BLE、USB 和 JPEG 解码默认关闭。

## 6. 编译工程

先安装 Armino SMP 编译环境，并准备与方案代码版本一致的 `bk_avdk_smp` SDK。

本地编译：

```bash
cd ~/armino/bk_solution_ipc/projects/isp_h264_tuning_3dnr
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=isp_h264_tuning_3dnr
```

重新完整编译：

```bash
make clean SDK_DIR=~/armino/bk_avdk_smp PROJECT=isp_h264_tuning_3dnr
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=isp_h264_tuning_3dnr
```

Docker 编译：

```bash
cd ~/armino/bk_solution_ipc/projects/isp_h264_tuning_3dnr
export SDK_DIR=~/armino/bk_avdk_smp
./dbuild.sh make bk7259 PROJECT=isp_h264_tuning_3dnr
```

编译成功后的烧录文件为：

```text
build/bk7259/isp_h264_tuning_3dnr/package/all-app.bin
```

烧录方法及编译环境安装请参考仓库根目录的[中文说明](../../README_CN.md)。

## 7. 使用与验证

### 7.1 使用前准备

1. 连接 BK7259 开发板和 MIPI CSI 摄像头；
2. 编译并烧录 `all-app.bin`；
3. 打开串口日志；
4. 执行 `wifi_sta connect <ssid> <password>`；
5. 从网络日志或路由器获取设备 IP；
6. 确保 PC 与设备处于同一网络。

启动成功后可以观察：

```text
media preview example ready.
Unified server : default 1920x1080 @ 20fps
```

### 7.2 统一预览服务

```text
media_preview start [720p|1080p] [fps]
media_preview stop
```

服务上电时已经按 1920×1080@20fps 自动启动。需要修改分辨率或帧率时，应先停止再重新启动。

### 7.3 独立模块验证

```text
h264e_stream server start [720p|1080p] [fps]
h264e_stream encode start
h264e_stream encode stop
h264e_stream server stop

isp_frame server start [720p|1080p] [fps]
isp_frame server stop
```

统一预览服务和独立模块使用相同网络端口，不应同时启动。

### 7.4 3DNR 验证

1. PC 通过 `media.start` 选择 `h264`；
2. 启动 H.264 编码和 VIDEO 码流；
3. 执行 `isp_frame alpha mode auto`；
4. 观察 `dnr_alpha / iso / intra` 日志和运动画面；
5. 使用 `isp_frame alpha set <0-255>` 对比不同融合强度。

## 8. 工程目录

```text
projects/isp_h264_tuning_3dnr
├── ap/
│   ├── ap_main.c
│   ├── media_preview_server.c    # 统一网络服务与 RPC 分发
│   ├── h264e_stream_project.c    # H264E 帧模式编码
│   ├── isp_frame_project.c       # ISP 抓帧和 3DNR 参数命令
│   ├── isp_flexa_frame.c         # Flexa 组帧与时域 3DNR
│   ├── dma.c                     # 组帧链路 DMA 支持
│   └── config/bk7259_ap/
├── cp/
│   ├── cp_main.c
│   └── config/bk7259/
├── partitions/bk7259/
├── CMakeLists.txt
├── Makefile
└── dbuild.sh / dbuild.ps1
```

公共组件位于 `../../components/`。

## 9. 常见问题

**Q：为什么上电后没有 IP 地址？**

A：本工程不会自动连接 Wi-Fi，需要先执行 `wifi_sta connect <ssid> <password>`。

**Q：CTRL 7100 已连接，但 VIDEO 7150 没有数据？**

A：先通过 `media.start` 选择 `h264` 或 `isp`，再调用对应模块的启动方法。

**Q：为什么设置 3DNR alpha 后 ISP 抓帧画面没有变化？**

A：3DNR 只位于 H264E 组帧编码链路，ISP 抓帧模式不执行时域融合。

**Q：如何切换预览分辨率？**

A：停止服务后执行 `media_preview start 720p [fps]` 或 `media_preview start 1080p [fps]`。当前 CLI 不支持直接输入 `2304x1296`。

**Q：本工程与 `isp_h264_tuning` 的主要区别是什么？**

A：本工程默认使用 1920×1080@20fps 和 GPIO_64/65/60/59，并在 H264E 前增加 Flexa 组帧、软件时域 3DNR 和帧模式编码；`isp_h264_tuning` 使用 Flexa bond 直接编码。
