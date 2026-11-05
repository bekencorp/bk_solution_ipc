BekenIot 使用说明
=======================================

:link_to_translation:`en:[English]`

下载 BekenIoT App：`BekenIoT App下载 <https://docs.bekencorp.com/arminodoc/bk_app/app/zh_CN/v2.0.1/app_download/index.html>`_

无屏 IPC、AOV 及云台类工程的注册、登录与 BLE 配网相同，配网后走 H.264 图传，音频由 App 控制，无 LCD。图传分辨率、是否保活以及云台差异见各参考工程文档。

``isp_h264_tuning`` / ``isp_h264_tuning_3dnr`` 是 PC 端 Wi-Fi JSON-RPC 联调，不使用 BekenIoT App。

1. 安装 App，注册并登录
2. 添加设备，选择 ``可视门铃``
3. 选择 2.4G Wi-Fi，通过 BLE 配网
4. 配网完成后自动开启 H.264 图传；通过 App 控制音频开关
