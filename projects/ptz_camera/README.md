# BK7259 PTZ Camera Example

- [中文](./README_CN.md)

## 1. Overview

`ptz_camera` is an example project for a BK7259 pan-tilt network camera. It integrates a MIPI camera, dual-axis stepper motors, BLE/QR-code provisioning, device-cloud connectivity, motion detection, person detection and tracking, automatic day/night switching, IR/white-light control, remote device control, and an optional runtime-selectable 3DNR (temporal noise reduction) video path.

The project uses the BK7259 AP/CP dual-core architecture. The AP runs the camera, AI, PTZ, and network services, while the CP provides basic control services. The default configuration uses Always-on mode and does not enter the AP-powerdown keepalive flow.

This document covers only features that are currently integrated and observable through hardware behavior, serial logs, or client commands.

## 2. Features

- **Startup state machine**: supports `BOOTING`, `UNPROVISIONED`, `WORKING`, and `ERROR`;
- **Motor self-test**: tests the pan and tilt motors at startup, then returns them to the default center position;
- **BLE provisioning**: receives JSON-RPC provisioning data through the `BK_IPC_XXXXXX` advertisement;
- **QR-code provisioning**: scans provisioning QR codes using `640×360 NV12` frames from the ISP SP channel and ZBar;
- **Device-cloud connection**: parses Wi-Fi and device-registration data and completes network connection, binding, and cloud login;
- **Working camera profile**: uses `1920×1080 NV12 Flexa` on ISP MP and `320×180 NV12` on ISP SP;
- **3DNR (optional)**: line-interrupt temporal denoising on the MP video path, selected per camera session through the client App or the UART CLI (default off);
- **Motion detection**: compares SP grayscale frames, encodes a `320×180 JPEG` when motion is detected, and uploads it to the device cloud;
- **Person detection**: runs TFLite Micro person detection on `320×180` grayscale input;
- **Automatic tracking**: drives the pan/tilt motors according to the detected person bounding box;
- **OSD bounding boxes**: maps person-detection boxes to 1920×1080 video coordinates;
- **Manual PTZ control**: supports up, down, left, right, stop, and home;
- **Automatic day/night switching**: switches between daytime color and nighttime IR modes according to ISP luminance;
- **Smart illumination**: switches to white light when motion is detected at night and returns to IR mode after motion clears;
- **Alarm sound**: can play an alarm tone after a motion snapshot is uploaded successfully;
- **Configuration reset**: clears the saved device-cloud profile and reboots when the reset key is held for five seconds;
- **Network connectivity**: supports Wi-Fi and Ethernet DHCP.

## 3. Operation

### 3.1 First Boot and Provisioning

When the device starts for the first time or has no valid registration profile, it follows this flow:

```text
Power on
  │
  ▼
Run PTZ motor self-test and return home
  │
  ▼
Enter UNPROVISIONED
  │
  ├── BLE: advertise BK_IPC_XXXXXX and receive ipc.provision.start
  │
  └── QR code: open ISP SP at 640×360 NV12 and scan with ZBar
  │
  ▼
Parse Wi-Fi credentials, provisioning URL, and provisioning code
  │
  ▼
Connect to Wi-Fi and complete device registration, binding, and cloud login
  │
  ▼
Enter WORKING
```

BLE and QR-code provisioning are available as two provisioning entry points while the device is unregistered. After valid provisioning data is received, both use the same Wi-Fi connection, registration, binding, and cloud-login flow.

#### 3.1.1 BLE Provisioning

The device advertises with a name in the form `BK_IPC_XXXXXX`. `XXXXXX` is the hexadecimal representation of the last three bytes of the device Bluetooth MAC address.

After connecting, the client calls `ipc.provision.start` through JSON-RPC and places the provisioning fields in `params`:

```json
{
  "jsonrpc": "2.0",
  "id": "request-1",
  "method": "ipc.provision.start",
  "params": {
    "v": 1,
    "s": "wifi_ssid",
    "p": "wifi_password",
    "id": "provision_code",
    "url": "https://provision.example.com"
  }
}
```

After accepting the configuration, the device returns:

```json
{
  "jsonrpc": "2.0",
  "id": "request-1",
  "result": {
    "accepted": true
  }
}
```

The device then stops the BLE provisioning connection, connects with the received Wi-Fi credentials, and continues the device-cloud registration flow. The serial log reports `BLE provisioning config accepted` and `BLE provisioning accepted sent`.

#### 3.1.2 QR-Code Provisioning

The QR-code payload must be a JSON object containing:

- `s`: Wi-Fi SSID;
- `p`: Wi-Fi password, which may be an empty string;
- `id`: device provisioning code;
- `url`: device provisioning service URL;
- `v`: optional protocol version.

Example:

```json
{
  "v": 1,
  "s": "wifi_ssid",
  "p": "wifi_password",
  "id": "provision_code",
  "url": "https://provision.example.com"
}
```

After recognizing a valid QR code, the serial log reports `QR provision config parsed`, followed by Wi-Fi and device-cloud events.

### 3.2 Normal Working Mode

After entering `WORKING`, the camera enables both channels:

- MP: 1920×1080 NV12 with Flexa enabled;
- SP: 320×180 NV12 for motion and person detection.

When person detection is disabled, the monitor task performs grayscale frame-difference motion detection:

1. Read the Y plane from an SP frame.
2. Call `motion_detect_compare_gray()`.
3. Encode one 320×180 JPEG when motion is first detected.
4. Upload immediately while the device cloud is online, or retain one pending image while offline.
5. Clear the alarm state after no further motion is detected for eight seconds.
6. Play the alarm tone after a successful upload when alarm sound is enabled.

When person detection is enabled, the monitor task runs person detection and automatic tracking instead, and pauses ordinary frame-difference motion alarms.

### 3.3 Person Detection and Automatic Tracking

Person-detection results contain bounding boxes, confidence scores, and frame IDs. Automatic tracking uses the center of the first detected box to control the PTZ:

- Targets with confidence below 0.60 are not tracked;
- The motors stop when the target enters the center stop area;
- Horizontal, vertical, or diagonal motion is selected when the target moves away from the center;
- Position smoothing and jump confirmation reduce motor jitter;
- The minimum interval between control commands is 200 ms.

Manual PTZ commands pause automatic tracking. If person detection remains enabled, automatic tracking resumes ten seconds after manual control ends.

### 3.4 Day/Night Mode and Illumination

The automatic light service reads ISP luminance once per second and supports:

- `day`: daytime color mode with the IR and white LEDs off;
- `night-ir`: nighttime monochrome mode with the IR LED on and IR-CUT switched;
- `smart-white`: white-light mode triggered by motion at night.

The default day-to-night threshold is 1000 and the night-to-day threshold is 2000. A condition must be met for six consecutive samples before switching modes, preventing repeated transitions near a threshold.

### 3.5 3DNR Temporal Denoising

The MP video path has an optional 3DNR (temporal noise reduction) pipeline. It is controlled at three layers:

| Layer | Switch | Effect |
| --- | --- | --- |
| Compile time | `CONFIG_PTZ_CAMERA_3DNR_SUPPORT` (default `y`) | Links the 3DNR framework in `ap/src/3dnr/` |
| Session level | RAM mode flag, set from the client (`doorbell.image.set3dnr`) or the CLI (`pt_dnr mode on/off`) | Selects the pipeline for the whole camera session; read once at camera turn-on |
| Intra-pipeline | `pt_dnr auto\|on\|off` | Enables or disables blending inside the running 3DNR pipeline |

The mode flag defaults to **off** (stock path), is RAM-only, and resets on reboot. Set it before the camera session starts; changing it while video is running takes effect at the next session.

Both paths run the ISP in flexa (line) mode and only diverge after the ring buffer:

```text
mode off (default)
  ISP MP flexa ring (SRAM)
    └─ bk_flexa_isp_h264e_bond_start: hardware bond, encoder consumes slices, no denoise

mode on (3DNR)
  ISP MP flexa ring (SRAM)
    └─ ISR_TYPE_16LINE_DONE (68 per frame)
         ├─ HPDMA: 16 lines of history, PSRAM -> HSRAM staging
         └─ MVE blend (.itcm): ring + history -> assembly double buffer (write-through PSRAM)
    └─ ISR_TYPE_FRAME_COMPLETE: publish the frame, flip the double buffer
         └─ worker thread -> frame-mode H264 encoder
              └─ encoded_data_manager -> doorbell transfer (same as stock)
```

In AUTO mode the blend weight comes from a 15-leaf decision tree indexed by ISO (noise) and the previous encoded frame's intra 8x8 CU count (motion): higher ISO denoises harder, and higher motion denoises less so moving areas do not smear.

Additional behavior of the 3DNR pipeline:

- The ISP MI interrupt priority is raised from 6 to 5 while 3DNR runs and restored on stop;
- The I-frame guard abandons the frame being assembled while an I-frame encodes, avoiding tearing; it is always active;
- When 3DNR is on, NPU person-detection memory is allocated from PSRAM1 instead of PSRAM0, avoiding bus contention with the line pipeline.

UART CLI for verification:

```text
pt_dnr mode                  # query the session-level pipeline selection
pt_dnr mode on | off         # set it; effective at the next camera session
pt_dnr status                # blend mode, last AUTO eval, published/dropped counters
pt_dnr auto | on | off       # blend control inside the 3DNR pipeline
pt_dnr alpha <1..255>        # manual current-frame weight; switches to manual-on
pt_dnr tbl get               # dump the AUTO alpha decision tree (leaves a..o)
pt_dnr tbl set <a-o> <1..255> [...]  # tune tree leaves at runtime
pt_dnr trace on | off        # per-frame log of the AUTO alpha decision
```

The three drop counters in `pt_dnr status` have different meanings: `drop_busy` means the encoder or the network cannot keep up, `drop_iframe` is the I-frame guard doing its job, and `drop_isp_err` means the ISP reported a bad frame.

## 4. Client Control

The project receives client commands through the `smart_ipc` device-control interface and supports:

- Querying and enabling/disabling person detection;
- Querying and enabling/disabling smart illumination;
- Querying and enabling/disabling alarm sound;
- Querying and enabling/disabling 3DNR (see Section 3.5);
- Moving the PTZ up, down, left, or right;
- Stopping the PTZ;
- Returning the PTZ to the default center position.

The motor speed is currently fixed by the firmware. The `speed` field in a client command is logged but does not change the actual stepping speed. Directional movement stops when it reaches a software limit or the requested duration expires.

3DNR is queried and set through the JSON-RPC methods `doorbell.image.get3dnr` / `doorbell.image.set3dnr`. The setting is RAM-only (resets on reboot) and takes effect at the next camera session.

## 5. Hardware Configuration

### 5.1 Camera

The camera board configuration is defined in `ap/ap_main.c`:

- MIPI I2C SCL: GPIO_64, I2C bus ID 1;
- MIPI I2C SDA: GPIO_65;
- Sensor reset: GPIO_60;
- Sensor XCLK: GPIO_59;
- Maximum capture size: 1920×1080@20fps;
- Horizontal mirror: enabled;
- Vertical flip: disabled.

The defconfig builds the GC20C3, SC3336, and SC3336P MIPI sensor drivers.

### 5.2 PTZ Motors

The PTZ uses two four-phase stepper motors:

- Pan: GPIO_32, GPIO_33, GPIO_34, GPIO_35;
- Tilt: GPIO_36, GPIO_37, GPIO_38, GPIO_39;
- Pan software range: 0–4050 steps, default position 2025;
- Tilt software range: 0–1100 steps, default position 550.

The software step counts are used for position control and do not represent fixed mechanical angles. The actual range depends on the motor, reduction mechanism, and installation.

### 5.3 Lights and Reset Key

- IR-CUT night control: GPIO_47;
- IR-CUT day control: GPIO_48;
- IR LED: GPIO_49;
- White LED: GPIO_50;
- Profile-reset key: GPIO_29, active low, hold for five seconds.

### 5.4 Ethernet

The project enables Ethernet DHCP with a JLSEMI PHY:

- PHY hardware reset: GPIO_30;
- PHY reference clock: DCO output;
- See `ap/config/bk7259_ap/usr_gpio_cfg.h` for the remaining ENET pin mappings.

## 6 Quick Start

For source download, the build environment, and general flashing, see
[BK7259 IPC Solution Quick Start](https://docs.bekencorp.com/arminodoc/bk_ipc/bk7259/en/v4.0.1/get-started/index.html).

Build this project:

```bash
cd ~/armino/bk_solution_ipc/projects/ptz_camera
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=ptz_camera
```

This project's output:

```text
build/bk7259/ptz_camera/package/all-app.bin
```

Flash that file with the BKFIL steps on the solution Quick Start page.

## 7. Usage and Verification

### 7.1 Preparation

1. Connect the MIPI camera, pan/tilt motors, IR-CUT, IR LED, white LED, and reset key.
2. Connect the microphone, speaker, Wi-Fi antenna, or Ethernet as required.
3. Build and flash `all-app.bin`.
4. Open the serial log.
5. On first boot, prepare a client that supports this project's BLE provisioning protocol or a QR code in the format described in Section 3.1.

After power-on, the following behavior can be observed:

- PTZ motor self-test and return to center;
- State transition from `BOOTING` to `UNPROVISIONED` or `WORKING`;
- BLE advertising and QR-code scanning on an unregistered device;
- Network and device-cloud restoration on a registered device;
- Camera, Light, and Monitor service startup in `WORKING`.

### 7.2 Unregistering the Device

Either command clears the saved device-cloud registration profile:

```text
pt_cloud unregister
pt_cloud reset_registration
```

Reboot the device after the command succeeds to return to the unregistered provisioning flow.

Alternatively, hold the GPIO_29 reset key for five seconds to clear the registration profile and reboot automatically.

### 7.3 Log Tags

Useful log tags include:

- `pt_state`: state transitions and device-cloud events;
- `pt_hw`: motor self-test, camera, and reset key;
- `device_cloud`, `db-bd`: BLE provisioning data and device-cloud flow;
- `pt_qr`: QR-code scanning and configuration parsing;
- `pt_monitor`: motion detection, JPEG upload, and person detection;
- `pt_motor`: motor initialization and speed mode;
- `pt_light`: luminance, day/night mode, IR-CUT, and illumination state;
- `pt_ctrl`: client device-control commands;
- `pt_dnr_line`: 3DNR line assembly, alpha evaluation, and frame publishing;
- `ptz-frame`: 3DNR encoder bring-up and the session mode flag.

## 8. Project Layout

```text
projects/ptz_camera
├── ap/
│   ├── ap_main.c
│   ├── include/
│   │   ├── pt_state_types.h
│   │   ├── pt_motor.h
│   │   ├── pt_person_detect.h
│   │   └── ...
│   ├── src/
│   │   ├── 3dnr/
│   │   │   ├── pt_3dnr_bringup.c
│   │   │   ├── pt_frame_dnr_line.c
│   │   │   └── pt_dma_copy.c
│   │   ├── services/
│   │   │   ├── pt_state_machine.c
│   │   │   ├── pt_hardware_service.c
│   │   │   ├── pt_qr_provision_service.c
│   │   │   ├── pt_monitor_service.c
│   │   │   ├── pt_light_service.c
│   │   │   └── pt_device_control.c
│   │   └── modules/
│   │       ├── pt_motor.c
│   │       ├── pt_person_detect.cc
│   │       └── pt_person_follow.c
│   └── config/bk7259_ap/
├── cp/
│   ├── cp_main.c
│   ├── db_ipc_msg/
│   ├── keepalive/
│   ├── powerctrl/
│   └── config/bk7259/
├── partitions/bk7259/
├── CMakeLists.txt
├── Makefile
└── dbuild.sh / dbuild.ps1
```

Shared components are located in `../../components/`.

## 9. FAQ

**Q: Why does the device stop uploading ordinary motion-detection images after person detection is enabled?**

A: The monitor task switches between two modes. When person detection is enabled, it runs person detection and automatic tracking. When disabled, it runs frame-difference motion detection, JPEG alarm upload, and alarm sound.

**Q: Why does automatic tracking not resume immediately after manual PTZ control?**

A: A ten-second cooldown prevents manual commands and automatic tracking from competing for the motors.

**Q: Does the project currently enter AP-powerdown low-power mode?**

A: No. The default configuration uses `CONFIG_DOORBELL_KEEPALIVE_ALWAYS_ON=y`, so the AP remains powered.

**Q: How do I return the device to provisioning mode?**

A: Run `pt_cloud unregister` and reboot, or hold the GPIO_29 reset key for five seconds. After the registration profile is cleared, the device resumes both BLE advertising and QR-code scanning.

**Q: Why does `pt_dnr mode on` not change the running video immediately?**

A: The mode flag is read once at camera turn-on and latched for the whole session. Restart the video after setting it.

**Q: What is the difference between `pt_dnr mode on/off` and `pt_dnr on/off`?**

A: `pt_dnr mode on/off` selects the pipeline (stock or 3DNR) for the next camera session. `pt_dnr on/off` only controls blending inside the already-running 3DNR pipeline.
