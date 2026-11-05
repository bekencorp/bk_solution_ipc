BK7259 IPC Solution Introduction
===========================================

:link_to_translation:`zh_CN:[中文]`

Overview
---------------------------------

The BK7259 IPC Solution is a reference design from Beken built on the BK7259 SoC and the Armino SMP (BK AVDK SMP) v4.0.x architecture. It provides example projects for headless IPC, AOV low power, and ISP/H264E image-quality tuning:

- MIPI CSI capture and H.264 hardware encoding;
- Real-time Wi-Fi streaming and BLE provisioning;
- Two-way audio with AEC and keyword spotting (KWS/ASR);
- AP power-down low-power keepalive.

The solution runs on the BK7259 development board with a MIPI CSI camera and speaker / mic. Development-board hardware materials are in :doc:`../hw-reference/index`.

Default sensor and resolution of each project are defined in that project's documentation and ``defconfig``. Do not treat one sensor or one resolution as the only configuration of the whole solution.

.. note::

   For environment setup, source download, build, and flash, see :doc:`../get-started/index`.
   For companion software download and usage, see :doc:`../software/index`.
   For features and usage of each reference project, see :doc:`../projects/index`.

Design Philosophy
---------------------------------

The BK7259 IPC Solution delivers IP-camera applications on top of Armino SMP:

- **BK7259 SoC**: capture, encode, streaming, two-way audio, BLE provisioning, and IPC logic;
- **Armino SMP**: SoC support, RTOS, drivers, and network stacks;
- **This repository**: solution and business code (``components/``, ``projects/``), mounted at the repo root.

Core Features
---------------------------------

1. Capture and encode
,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,

- MIPI CSI capture;
- H.264 hardware encoding;
- The ISP/H264E tuning project can preview raw frames and encoded streams over Wi-Fi.

2. Streaming and provisioning
,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,

- Real-time Wi-Fi streaming;
- BLE provisioning;
- Two-way audio and voice wake-up.

3. Low power
,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,

- AP power-down keepalive;
- The AOV project provides a CP/AP state machine and event wake (work in progress).

System Architecture
---------------------------------

.. rubric:: Relationship between the BK7259 IPC Solution and BK AVDK SMP

The IPC solution and the underlying BK AVDK SMP (Armino SMP SDK v4.0.x) split the work as follows:

#. **Scope**: this repo is a scenario-specific solution focused on headless IPC capture, streaming, provisioning, and low power; SoC, RTOS, drivers, and network stacks live in BK AVDK SMP.
#. **Code boundary**: this repo (``bk_solution_ipc``) provides solution and business code; HW drivers, RTOS, memory management, and Wi-Fi / BLE stacks live in SMP.

On BK7259, Armino SMP follows an AP (application processor) + CP (communication processor) split:

- **AP**: capture, encode, streaming, and IPC logic;
- **CP**: Wi-Fi, BLE, networking stacks, and low-power management.

Software stack (illustrative)::

    Application (IPC / provisioning / tuning)
            ↓
    Multimedia (capture / encode / audio)
            ↓
    OS (RTOS)
            ↓
    Hardware (BK7259 AP+CP)
