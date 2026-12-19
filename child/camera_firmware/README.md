# Camera board firmware (XIAO ESP32-S3 Sense)

Camera-only firmware. It sends JPEG frames from the onboard camera to the GCS
over UDP, at the sensor's frame rate and the best JPEG quality the Wi-Fi link
can carry. A ROS 2 bridge on the GCS
([ros_workspace/src/camera_bridge](../../ros_workspace/src/camera_bridge)) publishes
the frames as `sensor_msgs/Image`, so the ArUco and calibration nodes work unchanged.

```
OV2640/OV3660 ──hardware JPEG──► 3 PSRAM buffers ──UDP──► camera_bridge ──► /drone_1/camera/image_raw
                                 (newest frame wins)                         /drone_1/camera/image_raw/compressed
                                                                             /drone_1/camera/camera_info
```

A GC0308 module has no JPEG encoder: it sends raw YUV (Y8 for grayscale) into PSRAM, and an
encoder task on core 1 (`esp_new_jpeg`) makes the JPEGs, again always from the newest frame.

## Setup

```bash
# from the repo root, using the same Docker image as child/firmware
docker compose -f child/firmware/docker-compose.yml run --rm -w /workspace/child/camera_firmware child idf.py menuconfig
```

Under **Camera stream**, set:

- Wi-Fi SSID and password
- the GCS IP (the laptop running the bridge, usually the micro-ROS agent machine)
- the drone ID

These are saved to `sdkconfig`, which is gitignored.

```bash
docker compose -f child/firmware/docker-compose.yml run --rm -w /workspace/child/camera_firmware child idf.py build
cd child/camera_firmware/build
python3 -m esptool --chip esp32s3 --port /dev/cu.usbmodem101 --baud 460800 write-flash @flash_args
```

On the GCS:

```bash
colcon build --packages-select camera_bridge && source install/setup.bash
ros2 run camera_bridge camera_bridge                       # publishes /drone_<ID>/camera/...
ros2 run camera_bridge camera_bridge --ros-args -p calibration_file:=/path/to/calibration.json
```

To check the stream without ROS, run
`python3 ros_workspace/src/camera_bridge/camera_bridge/stream_receiver.py`. It
opens a window per drone and prints fps, bitrate, JPEG quality, RSSI, loss and latency.

Allow UDP port 5600 through the GCS firewall. Several drones can stream to the
same port; the bridge separates them by drone ID.

## What it does for a moving drone

| Problem | What the firmware does |
| --- | --- |
| Motion blur vs. noise | **Fixed** exposure mode: exposure is a whole number of light-flicker cycles (by default as many as fit in a frame, ~33 ms), with brightness from auto gain up to a ceiling. Night mode is off. *Flicker cycles per exposure* trades noise for less blur (1 = 8.3 ms). |
| Rolling dark bands under room lights | At boot the firmware times one sensor line: it lengthens the frame by 200 lines and measures the difference. Exposure is then exactly N flicker cycles, and the sensor's own flicker filter is set to match, so Auto mode is band-free too. |
| Stale frames, growing lag | `GRAB_LATEST` with 3 buffers: the sender always takes the newest frame. UDP never retransmits; a lost chunk costs one frame. |
| Changing link quality | Once a second, the firmware checks for dropped frames and for waits on a full Wi-Fi queue. It lowers JPEG quality quickly when the link can't keep up and raises it slowly when there is room. |
| Wi-Fi latency and dropouts | Power save off, max TX power, 20 MHz channel, packets marked as video (DSCP). Reconnects forever. |
| Timestamps | Each packet carries the drone's capture and send times. The bridge maps them to GCS time, so stamps mark capture (±~2 ms), not arrival. |

The serial log prints one line a second:

```
I (12345) stream: 24.9/25.0 fps |  5.80 Mbit/s |  28 KB/frame | q 11 | rssi -54 | stall  0% | aborted 0 | cam fail 0
```

The first number is frames sent; the second is the sensor's rate (with a GC0308, the encoder's).

## Tuning

- **Outdoors / sunlight:** set *Exposure mode* to *Auto* and *Light flicker* to
  *None*. The default (Fixed, 60 Hz) holds exposure at ~33 ms, which washes out in
  sun even at the lowest gain. With *None* the firmware also turns the sensor's
  flicker filter off, so auto exposure can drop well under 1 ms, with no blur.
  Switch back to a mains frequency for flying under room lights.
- **Light flicker:** indoors, set *Light flicker* to your mains frequency: 60 Hz in
  the Americas, 50 Hz in Europe and most of Asia. Choose *None* only for daylight
  flying; that unlocks a shorter fixed *Exposure time*.
- **Less motion blur:** lower *Flicker cycles per exposure* (2 = 16.7 ms, 1 = 8.3 ms).
  The image gets noisier, and any leftover banding is easier to see.
- **Higher frame rate:** QVGA or CIF runs the OV2640 at ~50 fps. HVGA, VGA and SVGA top out at ~25 fps.
  A GC0308 has no JPEG encoder, so the ESP32 encodes each frame and that sets the rate:
  70-80 ms per VGA colour frame, 10-12 fps (the boot log prints it). Grayscale or a smaller size is faster.
  A 24 MHz XCLK gives ~20% more on any size, but may add artifacts.
- **More quality per bit:** enable *Grayscale JPEG*. ArUco only needs luma.
- **Image upside down or mirrored:** toggle *Flip vertically* / *Mirror horizontally*.
- **Calibration:** intrinsics depend on resolution. Recalibrate at the streaming
  resolution. The bridge refuses a `calibration.json` whose `image_size` doesn't match.

## Files

- `main/main.c`: streaming loop, quality control, stats
- `main/camera.c`: sensor setup (resolution, orientation, exposure, gain)
- `main/wifi_link.c`: Wi-Fi station tuned for uplink
- `main/stream_proto.h`: UDP packet header, mirrored in `stream_receiver.py`
- `sdkconfig.defaults`: CPU, PSRAM, Wi-Fi and lwIP performance settings
