# BK7259 ISP/H264E 3DNR Joint Tuning Example Project

- [中文](./README_CN.md)

## 1. Project Overview

`isp_h264_tuning_3dnr` is an example project for joint BK7259 image quality and H.264 encoding tuning. The device provides a unified preview service to a PC over Wi-Fi, supporting ISP image frame capture and H.264 ES stream output. It also adds software temporal 3DNR based on current and previous frame blending to the H264E path.

Unlike the direct Flexa encoding path in `isp_h264_tuning`, this project first assembles complete NV12 frames from the ISP MP Flexa ring, performs temporal noise reduction, and then passes them to the frame-mode H.264 encoder. This path can be observed through serial logs, 3DNR parameter commands, and PC-side preview results.

This project does not include doorbell, pan-tilt, device cloud, or product network provisioning functionality. BLE and USB are disabled by default.

## 2. Main Features

- **Unified preview service**: Automatically starts the CTRL, VIDEO, and SDP services at power-on;
- **ISP frame capture**: Retrieves ISP image frames such as NV12 from a PC for image quality analysis;
- **H264E stream**: Retrieves an H.264 ES stream from a PC for bitrate, QP, and GOP tuning;
- **Software temporal 3DNR**: Blends the current and historical frames before full-frame encoding;
- **Automatic alpha**: Automatically selects the blending weight based on ISP ISO and H.264 `intra_cu8_num`;
- **Manual alpha**: Supports a fixed current-frame weight from 0 to 255;
- **Decision parameter adjustment**: Supports viewing and modifying the leaf parameters of the automatic-mode decision tree;
- **Mutually exclusive modules**: Runs either the H264E or ISP module at any given time;
- **JSON-RPC control**: Starts and stops modules and configures encoding/frame capture parameters through a TCP control channel;
- **Wi-Fi STA**: Connects to a specified wireless router through a serial command;
- **Multiple sensor drivers**: Builds the GC2053, GC20C3, CV2005, SC3336, and SC3336P drivers and detects the actual sensor at runtime.

## 3. Workflow

### 3.1 Startup and Network Connection

```text
Power-on
  │
  ▼
bk_init → media_service_init → devices_mgmt_init
  │
  ▼
Register H264E / ISP / media_preview / Wi-Fi commands
  │
  ▼
Automatically start media_preview_server
Default: 1920×1080@20fps
  │
  ▼
Connect to Wi-Fi through the serial port and obtain the device IP
  │
  ▼
PC connects to CTRL 7100 and VIDEO 7150
  │
  ▼
media.start selects h264 or isp
```

The project does not connect to Wi-Fi automatically. Run:

```text
wifi_sta connect <ssid> <password>
```

### 3.2 H264E 3DNR Encoding Path

```text
MIPI CSI
  │
  ▼
ISP MP Flexa NV12 ring
  │
  ▼
16-line interrupts and worker assemble a complete NV12 frame
  │
  ▼
Perform temporal 3DNR blending on the current and historical frames
  │
  ▼
Frame-mode H.264 encoding
  │
  ▼
Output H.264 ES over TCP 7150
```

3DNR applies only to the H264E path. ISP frame capture mode uses non-Flexa MP channel reads and does not perform temporal blending.

Automatic mode is enabled by default, with an initial alpha of 100. Alpha represents the current-frame weight: a lower value increases the contribution of the historical frame and strengthens noise reduction, but may also make motion ghosting more noticeable.

### 3.3 ISP Frame Capture Path

```text
MIPI CSI
  │
  ▼
ISP MP non-Flexa mode
  │
  ▼
app_isp_camera_channel_read()
  │
  ▼
Output ISP image frames over TCP 7150
```

ISP mode is used to inspect NV12 or image data specified by the session configuration. It does not pass through H.264 encoding or 3DNR.

### 3.4 Module Switching

The PC must first call `media.start` and specify the module in `params.server`:

```json
{"jsonrpc":"2.0","method":"media.start","params":{"server":"h264"},"id":1}
```

```json
{"jsonrpc":"2.0","method":"media.start","params":{"server":"isp"},"id":2}
```

Stop the current module:

```json
{"jsonrpc":"2.0","method":"media.stop","params":{"server":"h264"},"id":3}
```

If a module method is sent before starting a server, the control channel returns JSON-RPC error `-32003`.

## 4. PC Control and Tuning

### 4.1 Network Channels

- CTRL: TCP 7100, the JSON-RPC 2.0 control and parameter channel;
- VIDEO: TCP 7150, outputs an H.264 ES stream or ISP image frames;
- SDP: UDP 52110, used to discover the service named `beken-media-tools`.

SDP may contain audio port information, but this project does not provide audio functionality.

### 4.2 Common H264E Methods

Query rate control:

```json
{"jsonrpc":"2.0","method":"h264EScream.getRateControl","params":{},"id":1}
```

Set the bitrate and QP:

```json
{"jsonrpc":"2.0","method":"h264EScream.setRateControl","params":{"rateCtrl":{"bitrate":1200000,"qpMinI":18,"qpMaxI":40,"qpMinP":22,"qpMaxP":44}},"id":2}
```

Other commonly used methods include:

- `h264EScream.turnOn` / `h264EScream.turnOff`;
- `h264EScream.getConfig` / `h264EScream.set_config`;
- `force_idr`;
- `start_encode` / `stop_encode`;
- `h264e.*` and `encode_preview.*` aliases.

### 4.3 Common ISP Methods

- `ispFrame.start` / `ispFrame.stop`;
- `ispFrame.getConfig` / `ispFrame.setConfig`;
- `ispFrame.preview`;
- `ispFrame.captureFrame` / `ispFrame.captureFrames`;
- `isp.*` and `isp_capture.*` aliases.

### 4.4 3DNR Parameters

```text
isp_frame alpha get
isp_frame alpha set <0-255>
isp_frame alpha mode auto|manual
isp_frame alpha tbl get
isp_frame alpha tbl set <a-o> <0-255> [<a-o> <0-255> ...]
```

- `alpha get`: Displays the current alpha and mode;
- `alpha set`: Sets a fixed alpha and switches to manual mode;
- `alpha mode auto`: Automatically selects alpha based on ISO and motion level;
- `alpha tbl get`: Displays the automatic decision-tree parameters;
- `alpha tbl set`: Modifies one or more decision-tree leaf parameters.

While an H264E stream is running, the automatic decision result can be observed through the `dnr_alpha`, `iso`, and `intra` logs.

## 5. Hardware and Default Parameters

### 5.1 Camera

- MIPI I2C SCL: GPIO_64, I2C bus id 1;
- MIPI I2C SDA: GPIO_65;
- Sensor Reset: GPIO_60;
- Sensor XCLK: GPIO_59;
- Default resolution: 1920×1080;
- Default frame rate: 20 fps;
- H264E input: MP NV12, Flexa enabled;
- ISP frame capture input: MP channel read, Flexa disabled.

### 5.2 Encoding Parameters

- Default target bitrate: 1200 kbps;
- H.264 clock: 240 MHz;
- Default preview resolution: 1920×1080@20fps;
- CLI options: `720p` or `1080p`;
- The set of resolutions supported by the project code also includes 2304×1296, but the CLI does not accept the `2304x1296` string.

### 5.3 Display and Peripherals

The defconfig retains the Display, DSI, LCD, and GPU driver configurations, but this project does not initialize a local display preview path. BLE, USB, and JPEG decoding are disabled by default.

## 6. Building the Project

First install the Armino SMP build environment and prepare the `bk_avdk_smp` SDK version that matches the solution code.

Local build:

```bash
cd ~/armino/bk_solution_ipc/projects/isp_h264_tuning_3dnr
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=isp_h264_tuning_3dnr
```

Perform a full clean rebuild:

```bash
make clean SDK_DIR=~/armino/bk_avdk_smp PROJECT=isp_h264_tuning_3dnr
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=isp_h264_tuning_3dnr
```

Docker build:

```bash
cd ~/armino/bk_solution_ipc/projects/isp_h264_tuning_3dnr
export SDK_DIR=~/armino/bk_avdk_smp
./dbuild.sh make bk7259 PROJECT=isp_h264_tuning_3dnr
```

After a successful build, the flashing image is:

```text
build/bk7259/isp_h264_tuning_3dnr/package/all-app.bin
```

For flashing instructions and build environment installation, refer to the [Chinese instructions](../../README_CN.md) in the repository root.

## 7. Usage and Verification

### 7.1 Preparation

1. Connect the BK7259 development board and MIPI CSI camera;
2. Build and flash `all-app.bin`;
3. Open the serial log;
4. Run `wifi_sta connect <ssid> <password>`;
5. Obtain the device IP from the network log or router;
6. Ensure that the PC and device are on the same network.

After a successful startup, the following output can be observed:

```text
media preview example ready.
Unified server : default 1920x1080 @ 20fps
```

### 7.2 Unified Preview Service

```text
media_preview start [720p|1080p] [fps]
media_preview stop
```

The service starts automatically at power-on with 1920×1080@20fps. To change the resolution or frame rate, stop the service before restarting it.

### 7.3 Standalone Module Verification

```text
h264e_stream server start [720p|1080p] [fps]
h264e_stream encode start
h264e_stream encode stop
h264e_stream server stop

isp_frame server start [720p|1080p] [fps]
isp_frame server stop
```

The unified preview service and standalone modules use the same network ports and should not be started at the same time.

### 7.4 3DNR Verification

1. On the PC, select `h264` through `media.start`;
2. Start H.264 encoding and the VIDEO stream;
3. Run `isp_frame alpha mode auto`;
4. Observe the `dnr_alpha / iso / intra` logs and moving images;
5. Use `isp_frame alpha set <0-255>` to compare different blending strengths.

## 8. Project Directory

```text
projects/isp_h264_tuning_3dnr
├── ap/
│   ├── ap_main.c
│   ├── media_preview_server.c    # Unified network service and RPC dispatch
│   ├── h264e_stream_project.c    # H264E frame-mode encoding
│   ├── isp_frame_project.c       # ISP frame capture and 3DNR parameter commands
│   ├── isp_flexa_frame.c         # Flexa frame assembly and temporal 3DNR
│   ├── dma.c                     # DMA support for the frame assembly path
│   └── config/bk7259_ap/
├── cp/
│   ├── cp_main.c
│   └── config/bk7259/
├── partitions/bk7259/
├── CMakeLists.txt
├── Makefile
└── dbuild.sh / dbuild.ps1
```

Shared components are located in `../../components/`.

## 9. FAQ

**Q: Why is there no IP address after power-on?**

A: This project does not connect to Wi-Fi automatically. First run `wifi_sta connect <ssid> <password>`.

**Q: CTRL 7100 is connected, but why is there no data on VIDEO 7150?**

A: First select `h264` or `isp` through `media.start`, and then call the corresponding module's start method.

**Q: Why does the ISP frame capture image remain unchanged after setting the 3DNR alpha?**

A: 3DNR is located only in the H264E frame assembly and encoding path. ISP frame capture mode does not perform temporal blending.

**Q: How do I change the preview resolution?**

A: Stop the service, and then run `media_preview start 720p [fps]` or `media_preview start 1080p [fps]`. The current CLI does not support directly entering `2304x1296`.

**Q: What is the main difference between this project and `isp_h264_tuning`?**

A: This project uses 1920×1080@20fps and GPIO_64/65/60/59 by default, and adds Flexa frame assembly, software temporal 3DNR, and frame-mode encoding before H264E. `isp_h264_tuning` uses direct encoding through Flexa bond.
