# BK7259 AOV Low-Power Camera Example

- [中文](./README_CN.md)

> **Development status: Work in progress (WIP).**
> This project is intended to validate BK7259 CP/AP coordination, periodic wake-up, and low-power motion detection. Its interfaces and test coverage are still being improved, and it is not currently recommended for direct use in mass production.

## 1. Project Overview

`aov` is an AOV (Always-On Video) low-power camera example project based on the BK7259 AP/CP dual-core architecture. The CP remains resident and maintains the product state, AON RTC timer, and AP power vote. When an image needs to be captured, the CP starts the AP. After the AP completes camera capture and motion detection, it releases the multimedia resources, and the CP then powers down the AP.

The default detection interval is currently 1 second (the effective wake period is 2 seconds because AP power-on takes about 1.1 s; see DESIGN_CN.md §8.1). The detection task captures a `320×180 NV12` image directly from the MIPI CSI camera's ISP SP channel, uses its Y plane as the `320×180` grayscale image (no GPU involved), and then calls the SDK's `motion_detect_compare_gray()` function to perform inter-frame motion detection. A large jump in frame-average brightness is treated as a lighting change and not reported as motion.

This document describes only features that are currently integrated and can be observed and verified through hardware actions, serial logs, or debug commands.

## 2. Main Features

- **CP/AP state machine**: The CP manages product states and AP jobs, while the AP performs QR-code scanning, Wi-Fi connection, or motion-detection tasks;
- **Periodic wake-up**: The CP uses an AON RTC timer to trigger motion detection, with a default interval of 1 second (`AOV_CP_DETECT_INTERVAL_MS=1000`; the effective wake period is 2 seconds);
- **AP fast boot**: `CONFIG_PM_AP_FAST_BOOT_ENABLE` is enabled, so the AP resumes from the saved execution point instead of re-running `main()`. Each wake is dispatched from the PM `app_resume` callback, which re-reads `pending_job` from the shared environment (see DESIGN_CN.md §10);
- **AP power control**: The CP starts the AP as required by the task and powers it down after the AP releases its resources;
- **SP-only capture**: The motion-detection task opens only the MIPI ISP SP channel, whose output is already `320×180 NV12`;
- **Grayscale conversion**: memcpy of the SP frame's Y plane (57600 bytes), no GPU and no scaling;
- **Motion detection**: `motion_detect_compare_gray()` compares the current frame with the previous frame; an average-brightness jump ≥16 levels is treated as a lighting change;
- **Grayscale frame retention**: The CP retains the last grayscale frame for comparison after the next AP startup;
- **AE parameter retention and seeding**: Before shutting down the camera, the AP saves the exposure parameters; on the next startup it seeds the ISP AE with `SET_INITIAL_EXPOSURE` before the channel opens and resumes auto exposure after the first frame;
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
320×180 NV12 (Y plane is the grayscale image)
        │
        ▼
memcpy of the Y plane (57600 bytes)
        │
        ▼
320×180 grayscale image
        │
        ▼
motion_detect_compare_gray()
        │
        ├── No motion detected / judged as a lighting change: save the current grayscale frame and AE parameters
        │
        └── Motion detected: continue detection and finish after 30 consecutive frames without motion
        │
        ▼
AP stops Camera and reports LAST_GRAY_READY and POWERDOWN_READY
        │
        ▼
CP powers down the AP and waits for the next RTC interval
```

The RTC continues to run at a fixed interval. If the AP is still operating when the timer expires, the CP skips that duplicate wake-up and does not start a second detection task concurrently.

### 3.2 Grayscale Frames and Motion Detection

- ISP SP input: `320×180 NV12`;
- Detection image: `320×180` grayscale (Y plane used directly);
- CP grayscale buffer: 57600 bytes;
- Default difference threshold: 32 gray levels;
- Default motion-count threshold: 64 pixels;
- Lighting check 1: an average-brightness difference ≥16 levels is treated as a lighting change and not reported as motion;
- Lighting check 2: if ≥7 of the 9 macro blocks each change ≥500 pixels, the change is scene-wide and treated as lighting;
- On a brightness jump (relative ratio ≥30%) the frame is dropped and 1~2 frames are re-captured so over/under-exposed frames are not judged;
- After motion is detected, the current task ends only after 30 consecutive frames without motion.

When no historical grayscale frame is available (first run after power-on or a reset), the AP only stores the captured frame as the baseline, performs no comparison, and reports no motion; from the next cycle on, the frame retained by the CP is used for the first comparison.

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
- AOV ISP SP (motion detection): Configured at runtime as 320×180 NV12.
- AOV ISP SP (QR code): Configured at runtime as 640×360 NV12.

The defconfig builds only the `CONFIG_CSI_SC3336` Sensor driver (`CONFIG_CSI_GC2053` is disabled so the boot probe does not waste ~40 ms on a GC2053 that is not fitted). The current board-level dimensions in `ap_main.c` are configured for SC3336 at 2304×1296@20fps.

### 5.2 GPU and Display

This project does not enable the LCD, MIPI DSI, or DPU display path. `CONFIG_VG_LITE_GPU`/`CONFIG_APP_GPU` are kept only for compatibility — motion detection now copies the SP frame's Y plane on the CPU and no longer calls the GPU.

### 5.3 Optional Peripherals

- Serial port: Used to observe AP/CP logs and execute debug commands;
- LCD: Not required.

## 6. Quick Start

For source download, the build environment, and general flashing, see
[BK7259 IPC Solution Quick Start](https://docs.bekencorp.com/arminodoc/bk_ipc/bk7259/en/v4.0.1/get-started/index.html).

Build this project:

```bash
cd ~/armino/bk_solution_ipc/projects/aov
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=aov
```

This project's output:

```text
build/bk7259/aov/package/all-app.bin
```

Flash that file with the BKFIL steps on the solution Quick Start page.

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
5. The AP saves the grayscale frame and AE parameters, then stops Camera;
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
│   │   ├── aov_ap_motion.c       # SP capture, Y-plane grayscale, and motion detection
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

**Q: Why is the GPU component built when there is no LCD?**

A: The LCD, DSI, and DPU display paths are disabled by default. The GPU component is only retained for compatibility — motion detection now uses the SP frame's Y plane directly on the CPU (320×180, matching the grayscale size) and can be re-enabled later if scaling/format conversion is needed.

**Q: Why is motion detection not run at 640×360?**

A: The ISP SP channel at 320×180 already provides enough detection resolution, and the `cam_reader` copy per frame drops from 345600 B to 86400 B, which shortens both the frame interval and the startup wait.

**Q: Why are two reports required before powering down the AP?**

A: `LAST_GRAY_READY` indicates that the last grayscale frame has been written to the CP shared buffer. `POWERDOWN_READY` indicates that the AP has stopped resources such as Camera. The CP powers down the AP only after both conditions are met, preventing power loss before the grayscale data has been saved or while hardware is still in use.

**Q: How can I check whether the previous frame was saved successfully?**

A: Run `aov_sm gray_info` and check `valid`, the dimensions, frame number, and CRC.
