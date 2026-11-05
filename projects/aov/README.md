# BK7259 AOV Low-Power Camera Example

- [中文](./README_CN.md)

> **Development status: Work in progress (WIP).**
> This project is intended to validate BK7259 CP/AP coordination, periodic wake-up, and low-power motion detection. Its interfaces and test coverage are still being improved, and it is not currently recommended for direct use in mass production.

## 1. Project Overview

`aov` is an AOV (Always-On Video) low-power camera example project based on the BK7259 AP/CP dual-core architecture. The CP remains resident and maintains the product state, AON RTC timer, and AP power vote. When an image needs to be captured, the CP starts the AP. After the AP completes camera capture and motion detection, it releases the multimedia resources, and the CP then powers down the AP.

The default detection interval is currently 1 second. The detection task captures a `640×360 NV12` image from the MIPI CSI camera's ISP SP channel, converts it to a `320×180 L8` grayscale image using the VG Lite GPU, and then calls the SDK's `motion_detect_compare_gray()` function to perform inter-frame motion detection.

This document describes only features that are currently integrated and can be observed and verified through hardware actions, serial logs, or debug commands.

## 2. Main Features

- **CP/AP state machine**: The CP manages product states and AP jobs, while the AP performs QR-code scanning, Wi-Fi connection, or motion-detection tasks;
- **Periodic wake-up**: The CP uses an AON RTC timer to trigger motion detection, with a default interval of 1 second;
- **AP power control**: The CP starts the AP as required by the task and powers it down after the AP releases its resources;
- **SP-only capture**: The motion-detection task opens only the MIPI ISP SP channel;
- **GPU grayscale conversion**: VG Lite converts and scales `640×360 NV12` to `320×180 L8`;
- **Motion detection**: `motion_detect_compare_gray()` compares the current frame with the previous frame;
- **Grayscale frame retention**: The CP retains the last grayscale frame for comparison after the next AP startup;
- **AE parameter retention**: Before shutting down the camera, the AP saves the exposure parameters for Sensor exposure warm-up on the next startup;
- **Safe power-down handshake**: The CP powers down the AP only after the AP reports `LAST_GRAY_READY` and `POWERDOWN_READY`;
- **QR-code scanning**: ZBar scans `640×360 NV12` images, and recognition results can be observed through the serial port;
- **Wi-Fi debug configuration**: The CP stores test credentials in EasyFlash and sends them to the AP through inter-core IPC;
- **AT subsystem**: The default port is 5, with Wi-Fi/MISC AT commands enabled.

## 3. Workflow

### 3.1 CP/AP Periodic Detection Flow

```text
CP AON RTC interval expires
        │
        ▼
CP sets the MOTION_CHECK job and starts the AP
        │
        ▼
AP opens the MIPI ISP SP channel
        │
        ▼
640×360 NV12
        │
        ▼
VG Lite conversion/scaling
        │
        ▼
320×180 L8 grayscale image
        │
        ▼
motion_detect_compare_gray()
        │
        ├── No motion detected: save the current grayscale frame and AE parameters
        │
        └── Motion detected: continue detection and finish after 30 consecutive frames without motion
        │
        ▼
AP stops Camera/GPU and reports LAST_GRAY_READY and POWERDOWN_READY
        │
        ▼
CP powers down the AP and waits for the next RTC interval
```

The RTC continues to run at a fixed interval. If the AP is still operating when the timer expires, the CP skips that duplicate wake-up and does not start a second detection task concurrently.

### 3.2 Grayscale Frames and Motion Detection

- ISP SP input: `640×360 NV12`;
- Detection image: `320×180 L8`;
- CP grayscale buffer: 57600 bytes;
- Default difference threshold: 64;
- Default motion-count threshold: 128;
- Interval between two samples when no historical frame is available: 1000 ms;
- After motion is detected, the current task ends only after 30 consecutive frames without motion.

When no historical grayscale frame is available on the first run, the AP captures two frames during the current startup cycle to establish a baseline. On subsequent runs, the previous frame retained by the CP is used directly for the first comparison.

### 3.3 QR-Code Scanning

When Wi-Fi information has not been configured, the CP starts the AP to perform a QR-code scanning task. The QR-code input is a `640×360 NV12` image from the ISP SP channel, and ZBar scans its grayscale data.

After a QR code is recognized, the serial log prints the number of QR codes, corner coordinates, length, and content. This can be used to verify the camera and QR-code decoding path.

### 3.4 Wi-Fi Debug Connection

The test Wi-Fi configuration is stored in the CP EasyFlash `aov_device_info` record. After a restart, the CP starts the AP and sends the credentials through inter-core IPC. The AP initiates a STA connection and reports the result to the CP after obtaining an IPv4 address or failing to connect.

The password in the current debug record is stored in plaintext. Do not use production credentials.

## 4. Debugging Capabilities

### 4.1 State-Machine Inspection

```text
aov_sm status
aov_sm gray_info
aov_sm inject <event_id> [result]
```

- `status`: Displays the CP state, AP power vote, current job, and sequence number;
- `gray_info`: Displays the dimensions, frame number, and CRC of the retained grayscale frame;
- `inject`: Injects a test event into the CP state machine and is intended only for state-machine smoke testing.

### 4.2 Wi-Fi Configuration

```text
aov_wifi set <ssid> <password|->
aov_wifi show
aov_wifi clear
```

- `set`: Writes the test SSID and password; use `-` for an open network;
- `show`: Displays the SSID, password length, and validity status without printing the password;
- `clear`: Clears the test Wi-Fi configuration;
- The device must be restarted before configuration changes take effect.

## 5. Hardware Configuration

### 5.1 Camera

The camera board-level configuration is located in `ap/ap_main.c`:

- MIPI I2C SCL: GPIO_69, I2C bus id 1;
- MIPI I2C SDA: GPIO_70;
- Sensor Reset: GPIO_71;
- Sensor XCLK: GPIO_59;
- Maximum Sensor dimensions: 2304×1296@20fps;
- ISP MP: 2304×1296 NV12, with Flexa enabled;
- AOV ISP SP: Configured at runtime as 640×360 NV12.

The defconfig builds both the `CONFIG_CSI_SC3336` and `CONFIG_CSI_GC2053` Sensor drivers. The current board-level dimensions in `ap_main.c` are configured for SC3336 at 2304×1296@20fps.

### 5.2 GPU and Display

This project does not enable the LCD, MIPI DSI, or DPU display path, but it does enable `CONFIG_VG_LITE_GPU` and `CONFIG_APP_GPU`. The GPU is used to convert and scale AOV grayscale images, not for display.

### 5.3 Optional Peripherals

- Serial port: Used to observe AP/CP logs and execute debug commands;
- LCD: Not required.

## 6. Building the Project

First install the Armino SMP build environment and prepare a `bk_avdk_smp` SDK version that matches the solution code.

Local build:

```bash
cd ~/armino/bk_solution_ipc/projects/aov
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=aov
```

Full rebuild:

```bash
make clean SDK_DIR=~/armino/bk_avdk_smp PROJECT=aov
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=aov
```

Docker build:

```bash
cd ~/armino/bk_solution_ipc/projects/aov
export SDK_DIR=~/armino/bk_avdk_smp
./dbuild.sh make bk7259 PROJECT=aov
```

After a successful build, the flashing image is:

```text
build/bk7259/aov/package/all-app.bin
```

For flashing instructions and build-environment installation, refer to the [Chinese instructions](../../README_CN.md) in the repository root.

## 7. Usage and Verification

### 7.1 Preparation

1. Connect the BK7259 development board and MIPI CSI camera;
2. Connect the serial port used to observe AP/CP logs and execute debug commands;
3. Build and flash `all-app.bin`;
4. No LCD connection is required.

### 7.2 Wi-Fi and Motion-Detection Verification

Write the test Wi-Fi configuration:

```text
aov_wifi set <ssid> <password|->
aov_wifi show
```

After restarting the device, observe the following sequence:

1. The CP restores the Wi-Fi configuration from EasyFlash;
2. The CP starts the AP and sends the Wi-Fi credentials;
3. The AP initiates a STA connection and obtains an IPv4 address;
4. The AP begins grayscale motion detection;
5. The AP saves the grayscale frame and AE parameters, then stops Camera/GPU;
6. The CP powers down the AP after receiving the readiness reports;
7. The AP is started again for detection when the RTC interval expires.

Clear the test configuration:

```text
aov_wifi clear
```

### 7.3 QR-Code Scanning Verification

After clearing the Wi-Fi debug configuration and restarting, the AP enters the QR-code scanning state. Place a QR code within the camera's field of view and use the `aov_ap_qr` log to observe the scan time, QR-code corner coordinates, and recognized content.

### 7.4 State and Grayscale-Frame Inspection

```text
aov_sm status
aov_sm gray_info
```

Use `status` to confirm the CP state, AP power vote, and current job. Use `gray_info` to confirm whether the last grayscale frame is valid and to view its dimensions, frame number, and CRC.

## 8. Project Directory

```text
projects/aov
├── common/
│   ├── aov_state_protocol.h      # CP/AP states, jobs, reports, and shared data
│   └── aov_debug.h
├── ap/
│   ├── ap_main.c                 # AP initialization and backend registration
│   ├── state_machine/
│   │   ├── aov_ap_state_machine.c
│   │   ├── aov_ap_motion.c       # SP capture, GPU grayscale conversion, and motion detection
│   │   ├── aov_ap_qr_provision.c # ZBar QR-code scanning
│   │   └── aov_ap_wifi.c         # Wi-Fi connection and result reporting
│   └── config/bk7259_ap/defconfig
├── cp/
│   ├── cp_main.c
│   ├── state_machine/
│   │   ├── aov_cp_state_machine.c
│   │   ├── aov_cp_device.c       # Device configuration and CLI
│   │   └── aov_cp_device_store.c # EasyFlash persistence
│   ├── db_ipc_msg/               # CP/AP messaging channel
│   ├── powerctrl/                # AP power control
│   └── config/bk7259/defconfig
├── partitions/bk7259/
├── CMakeLists.txt
├── Makefile
└── dbuild.sh / dbuild.ps1
```

Shared components are located in `../../components/`.

## 9. FAQ

**Q: Why is the GPU enabled when there is no LCD?**

A: The LCD, DSI, and DPU display paths are disabled by default. The GPU converts and scales the 640×360 NV12 image to a 320×180 L8 grayscale image for motion detection.

**Q: Why are two reports required before powering down the AP?**

A: `LAST_GRAY_READY` indicates that the last grayscale frame has been written to the CP shared buffer. `POWERDOWN_READY` indicates that the AP has stopped resources such as Camera/GPU. The CP powers down the AP only after both conditions are met, preventing power loss before the grayscale data has been saved or while hardware is still in use.

**Q: How can I check whether the previous frame was saved successfully?**

A: Run `aov_sm gray_info` and check `valid`, the dimensions, frame number, and CRC.
