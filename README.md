# ESP32-S31 USB camera over Wi-Fi

Stream MJPEG from a USB Video Class camera to a desktop over a private 2.4 GHz LAN. The ESP32-S31 acts as the high-speed USB host and forwards JPEG frames over TCP. The camera compresses the images. The desktop decodes them. No server or cloud service is required.

USB 摄像头接 ESP32-S31 的 USB Host，电脑通过局域网预览。摄像头输出 MJPEG，S31 校验、缓存并发送每帧 JPEG，电脑负责解码。调试线只用于本地配网和命令。按 **1** 选 640 × 360，按 **2** 选 1280 × 720，按 **Q** 退出。需要摄像头支持对应的 MJPEG 模式。

## Measurements

Two separate one-minute runs on the development build, with a powered USB hub, a UVC camera and a second USB device responding to periodic standard configuration queries. The desktop was wired to the access point. FPS is measured at the application paint stage. The counts include both endpoints of the sampling window.

| MJPEG mode | Displayed / captured | Display fps | JPEG payload | Frame complete on S31 to desktop paint, median / p95 |
|---|---:|---:|---:|---:|
| 640 × 360 | 901 / 901 | 15.00 | 3.94 Mbps | 16.5 / 31.9 ms |
| 1280 × 720 | 900 / 901 | 14.99 | 12.29 Mbps | 47.0 / 71.8 ms |

A longer 15-minute 360p run averaged **14.73 displayed fps**. The desktop displayed 13,261 of 13,501 captured frames. Frame-ready to paint was 17.1 ms median and 35.9 ms p95, with 16 paint intervals longer than 200 ms and a worst interval of **2.65 seconds**. All 180 USB control queries succeeded. Short-run FPS does not guarantee uninterrupted video. There is no verified ESP-NOW or flight test here.

A separate 360p screen-to-camera test measured **197 ms median** and **237 ms p95** across 146 recognized markers. This includes camera capture and buffering, and ends at application paint. The marker period was about 40 ms. It does not include the final panel scanout. JPEG sizes and network conditions vary.

This public extraction keeps the UVC and Wi-Fi paths and replaces internal diagnostics with a small viewer. Measurements above come from the instrumented build. The public source was compiled with ESP-IDF 6.1.1 and its Python framing tests were run. It has not been separately benchmarked on hardware.

## Hardware and setup

- ESP32-S31 with USB Serial/JTAG for provisioning and a separate USB host port. The defaults target 16 MB flash and octal PSRAM. Check your board's flash and PSRAM settings before flashing.
- A high-speed UVC camera offering MJPEG, ideally 640 × 360 and 1280 × 720 at 15 fps. A powered data hub can supply the camera.
- A private WPA2-compatible 2.4 GHz network with client-to-client connectivity, a desktop running Python 3.10+ and a GUI, and [ESP-IDF 6.1.1](https://github.com/espressif/esp-idf/releases/tag/v6.1.1) with the preview S31 toolchain.

In an activated ESP-IDF terminal, from the repository root, replace PORT with your board's USB Serial/JTAG device. The first build downloads the pinned USB drivers from the Espressif Component Registry. Flashing replaces the application, bootloader and partition table, so preserve any existing firmware first.

```sh
idf.py --preview set-target esp32s31
idf.py --preview build
idf.py --preview -p PORT flash
```

Close the serial monitor before running the viewer. In a separate desktop Python environment, run

```sh
python -m pip install -r requirements.txt
python -m unittest -v
python viewer.py --port PORT
```

Enter the SSID and password at the local prompts. Keep the USB debug cable attached for control. The board joins the LAN and starts the USB host after accepting a viewer. If the camera stays powered across a reset but fails to enumerate, disconnect only the camera from the hub for five seconds, then reconnect it.

**Trusted LAN only.** The viewer generates a per-run token and provisions it alongside the Wi-Fi credentials over USB. Wi-Fi settings use RAM storage. The token and JPEG data travel in plaintext over TCP. Do not expose the service to the Internet. The program does not record images or save login details to files. Closing the viewer requests Wi-Fi shutdown. The camera may stay powered until unplugged.

## Design

- The UVC driver uses PSRAM for frame storage. The firmware checks JPEG markers and dimensions. Some cameras omit UVC EOH, so that header check is off in the defaults. Payload error checks remain enabled.
- Three frame slots, a one-frame waiting queue and a 512 KiB JPEG limit keep memory bounded. A newer waiting frame replaces an older one. TCP backpressure can still delay a frame already in flight.
- The sender writes up to 16 KiB per call without a fixed frame delay. The Wi-Fi TX buffer count and TX block-ack window are 64. Smaller RX pools leave memory for USB. See [Espressif's Wi-Fi performance guide](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32s31/api-guides/wifi-driver/wifi-performance-and-power-save.html).
- One client connects to TCP port 46171 and sends `VIEW` followed by a 32-character hex token. A 32-byte little-endian header (`<4sIIIqq`) precedes each JPEG. Fields are `UVC1`, sequence, byte length, cumulative sender skips, capture-complete time and send-start time. Board timestamps use microseconds since boot. They are not synchronized with the desktop clock.
- The viewer shows a rolling rate at the OpenCV display call. It does not repeat the instrumented optical measurement.

USB dependencies are [espressif/usb 1.7.0](https://components.espressif.com/components/espressif/usb/versions/1.7.0) and [espressif/usb_host_uvc 2.6.1](https://components.espressif.com/components/espressif/usb_host_uvc/versions/2.6.1). Their respective upstream licenses apply.
