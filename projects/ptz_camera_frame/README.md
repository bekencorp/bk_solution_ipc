# ptz_camera_frame (BK7259 SMP solution)

* [中文](./README_CN.md)

## 1 What this project is

`ptz_camera_frame` = **`ptz_camera` + line-interrupt 3DNR (temporal denoise)**.

Everything outside the video encode path is identical to `ptz_camera`, and it is
not a copy: `ap/CMakeLists.txt` and `cp/CMakeLists.txt` compile the sources
straight out of `../ptz_camera`, so cloud registration, the state machine, PTZ
motor control, person detection and follow, the light / ISP day-night strategy,
QR provisioning, ASR, BLE provisioning and AP powerdown keepalive cannot drift
between the two projects.

Only five source files are local to this project:

| File | Purpose |
| --- | --- |
| `ap/ap_main.c` | `ptz_camera`'s file plus one `pt_dnr` CLI registration; the board/ISP configuration is deliberately byte-identical |
| `ap/src/pt_frame_dnr_line.c` | Line-interrupt assembler: ring segment fetch, MVE blend, double buffer, frame-end publish, per-frame auto-alpha eval |
| `ap/src/pt_dma_copy.c` | Bare HPDMA ch0 copy, used to prefetch history inside the line ISR |
| `ap/src/ptz_frame_bringup.c` | Frame-mode H264 encoder lifecycle, the `pt_dnr` CLI, and the OSD hand-over |
| `cp/vnd_cal.h` | Forwarding header (see §4) |

## 2 How the video path differs

Both projects run the ISP in **flexa (line) mode** and share the exact same
camera board configuration in `ap_main.c` (GC20C3, 1920x1080@20fps, NV12, MP
channel). They only diverge after the ring buffer:

```text
ptz_camera (CONFIG_PT_MP_H264_FRAME_MODE undefined)
  ISP MP flexa ring (SRAM)
    └─ bk_flexa_isp_h264e_bond_start: hardware bond, encoder consumes slices, no denoise

ptz_camera_frame (CONFIG_PT_MP_H264_FRAME_MODE=y)
  ISP MP flexa ring (SRAM)
    └─ ISR_TYPE_16LINE_DONE (68 per frame)
         ├─ HPDMA: 16 lines of history, PSRAM -> HSRAM staging
         └─ MVE blend (.itcm): ring + history -> assembly double buffer (write-through PSRAM)
    └─ ISR_TYPE_FRAME_COMPLETE: publish the frame, flip the double buffer
         └─ worker thread -> frame-mode H264 encoder
              └─ encoded_data_manager -> doorbell transfer (same as ptz_camera)
```

Everything downstream of the encoder (encoded-data manager, doorbell transfer,
backpressure drop policy, timestamp OSD) is unchanged. Rate control keeps
`ptz_camera`'s `CONFIG_H264_QP_PRESET_BALANCED` (1.5Mbps) and the GOP keeps the
**40** that the flexa encoder uses in `app_codec.c`, so the two projects produce
directly comparable bitstreams.

The branch point is `components/smart_ipc/src/doorbell_devices.c`: it dispatches
on `CONFIG_PT_MP_H264_FRAME_MODE` to either `pt_camera_frame_codec_bond_start()`
or the stock `app_h264e_turn_on()` + flexa bond. `ptz_camera` does not define
the symbol, so this project has zero effect on it.

> The names `pt_camera_frame_codec_bond_start/stop` are hard-coded in that
> component. Do **not** rename them to match this project.

## 3 Configuration

`ap/Kconfig.projbuild`:

| Option | Default | Meaning |
| --- | --- | --- |
| `CONFIG_PT_MP_H264_FRAME_MODE` | y | Turn it off and this project is functionally `ptz_camera` |
| `CONFIG_PT_DNR_LINE_BOOST_ISP_IRQ` | y | Raise `INT_SRC_ISP_MI` from the default 6 to 5 |
| `CONFIG_PT_DNR_LINE_ISP_IRQ_PRIO` | 5 | Smaller is more urgent |
| `CONFIG_PT_DNR_LINE_DROP_ON_IFRAME` | y | Abandon the frame being assembled while an I-frame encodes, avoiding tearing |

`ap/config/bk7259_ap/defconfig` adds exactly two lines on top of `ptz_camera`:
`CONFIG_PT_MP_H264_FRAME_MODE=y` and
`CONFIG_BK_ENCODER_H264_FRAME_TASK_PRIORITY=1`.

## 4 About `cp/vnd_cal.h`

The CP side is reused from `../ptz_camera/cp` in full, but the SDK's
`cp/components/bk_init/bk_init.c` reaches it through `#include "vnd_cal.h"`,
which resolves via the build system's implicit `-I<project>/cp` - and that path
only ever points here. So this is a forwarding header to
`../ptz_camera/cp/vnd_cal.h` rather than a second copy of the calibration
tables.

## 5 CLI

On top of `ptz_camera`'s `pt_state` / `pt_cloud` / `pt_isp_luma`:

```text
pt_dnr status              # mode, last AUTO eval plus published/dropped counters
pt_dnr auto | on | off     # AUTO = always blend with tree alpha; on/off force it
pt_dnr alpha <1..255>      # manual current-frame weight; switches to manual-on
pt_dnr tbl get             # dump the AUTO alpha decision tree (leaves a..o)
pt_dnr tbl set <a-o> <1..255> [...]  # tune tree leaves at runtime
pt_dnr trace on | off      # per-frame log of the AUTO alpha decision
```

In AUTO the blend runs on every frame, like `isp_h264_tuning_3dnr`; its weight
comes from a 15-leaf decision tree indexed by ISO (noise) and the previous
encoded frame's intra 8x8 CU count (motion): higher ISO denoises harder,
higher motion denoises less so moving areas do not smear. `pt_dnr alpha`
bypasses the tree by switching to manual-on; `pt_dnr off` copies frames
through unblended.

The three drop counters in `pt_dnr status` mean different things and should not
be read interchangeably: `drop_busy` means the encoder or the network cannot
keep up, `drop_iframe` is the I-frame guard doing its job, and `drop_isp_err`
means the ISP reported a bad frame.

## 6 Quick Start

For source download, the build environment, and general flashing, see
[BK7259 IPC Solution Quick Start](https://docs.bekencorp.com/arminodoc/bk_ipc/bk7259/en/v4.0.1/get-started/index.html).

Build this project:

```bash
cd ~/armino/bk_solution_ipc/projects/ptz_camera_frame
make bk7259 SDK_DIR=~/armino/bk_avdk_smp PROJECT=ptz_camera_frame
```

This project's output:

```text
build/bk7259/ptz_camera_frame/package/all-app.bin
```

Flash that file with the BKFIL steps on the solution Quick Start page.

> AP FLASH sits at about 99.4% of the 4148K partition, roughly 9KB more than
> `ptz_camera`. Check the headroom in `partitions/bk7259/auto_partitions.csv`
> before adding anything else to the AP side.
