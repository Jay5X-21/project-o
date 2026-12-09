# Child companion: Raspberry Pi Zero 2 W + Pi Camera v2

The Pi replaces both ESP32 boards on the child: the XIAO ESP32-S3 Sense camera and the
XIAO ESP32-C6 micro-ROS link to PX4. The GCS sees the same topics as before, so the
coordinator, `child_teleop`, `child_ball_test`, the vision nodes and the RViz panel are
unchanged.

```text
              child drone (Pi Zero 2 W)                          GCS laptop
Pi Camera v2 -CSI-> opossum_camera.py  --UDP 5600, JPEG------> camera_bridge -> /drone_1/camera/...
PX4 TELEM1  <-UART-> opossum_mavlink.py <--UDP 14550, MAVLink--> child_link   <-> /gcs/drone_1/..., /drone_1/...
```

| | ESP32 setup | Pi setup |
|---|---|---|
| Camera | S3 firmware: OV2640 JPEG over UDP | `opossum_camera.py`: IMX219, same UDP format |
| Topics ↔ PX4 | C6 firmware via the micro-ROS agent | `child_link` node on the GCS (the C6's topics, QoS and state machine) + `opossum_mavlink.py` on the Pi |
| GCS link lost | C6 lands after ~2 s | the Pi repeats the last setpoint (stopped, if it was a velocity), then lands after 2 s |
| TIMESYNC for SLAM poses | — | answered on the Pi (PX4 ignores replies slower than 10 ms) |

Nothing ROS runs on the Pi. Its two services need only Raspberry Pi OS packages.

## Wiring

| Pi Zero 2 W | | PX4 TELEM1 (its Onboard MAVLink port) |
|---|---|---|
| pin 8, GPIO14 (TX) | → | RX |
| pin 10, GPIO15 (RX) | ← | TX |
| pin 6, GND | — | GND |

- TX goes to RX: the wire on Pi pin 8 must reach PX4's **RX** pin. Cable labels often name
  the pin at the other end, so if the relay gets nothing from PX4, swap pins 8 and 10 first.
- The levels are 3.3 V on both sides.
- Power the Pi with 5 V that can supply 1 A (pin 2 or 4 and GND, or the PWR micro-USB). A
  TELEM port's 5 V pin may not be able to; a brownout reboots the Pi in flight.
- The Zero has the narrow 22-pin camera connector. The Pi Camera v2 needs a Zero camera
  cable (22-pin to 15-pin); the cable that comes with the camera does not fit.

## Setting up the Pi

1. In Raspberry Pi Imager, choose **Raspberry Pi OS Lite (64-bit)**. Under OS customisation, set:
   - a hostname, e.g. `opossum-child`
   - a user
   - the hotspot's Wi-Fi name and password
   - SSH on
2. Boot it, `ssh <user>@opossum-child.local`, then:

   ```bash
   sudo apt install -y git
   git clone https://github.com/Jay5X-21/eecsc106a-final-project.git ~/opossum
   cd ~/opossum/child/pi
   sudo ./install.sh
   sudo nano /etc/opossum-child.env     # GCS_IP: the laptop's address on the hotspot
   sudo reboot
   ```

   `install.sh` does the following:
   - installs `python3-picamera2`, `python3-simplejpeg` and `python3-serial`
   - moves the full UART to GPIO14/15 (Bluetooth off) and removes the login console from it
   - turns Wi-Fi power save off
   - installs and enables the two services

   The services run the scripts from this folder. After a `git pull`, run
   `sudo systemctl restart opossum-camera opossum-mavlink`.

3. Check:

   ```bash
   journalctl -fu opossum-camera      # every 5 s: fps sent/sensor, Mbit/s, KB/frame, JPEG quality, RSSI
   journalctl -fu opossum-mavlink     # every 5 s: PX4 armed/mode and msg/s, GCS msg/s, TIMESYNC replies
   ```

   If the camera service can't find the camera, stop it and run
   `rpicam-hello --list-cameras`. `imx219` should be listed. If not, reseat the ribbon cable at both ends and check which way
   round it goes.

## PX4

On our child, PX4's Onboard MAVLink port is TELEM1 (MAVLink instance 0):

| Parameter | Value |
|---|---|
| `MAV_0_CONFIG` | TELEM 1 |
| `MAV_0_MODE` | Onboard |
| `SER_TEL1_BAUD` | Same as `BAUD` in `/etc/opossum-child.env`: 921600 |

`SER_TEL1_BAUD` only appears once `MAV_0_CONFIG` is set and PX4 has rebooted; reboot again
after changing it. To use TELEM2 instead, set `MAV_1_CONFIG` (TELEM 2), `MAV_1_MODE` and
`SER_TEL2_BAUD` the same way.

Use 921600 on both ends if you feed SLAM to PX4. At 115200 the TELEM link is full, and a
TIMESYNC request can wait behind telemetry for more than 10 ms; PX4 then ignores the reply.
The relay's log shows `timesync N` when it answers.

## On the GCS

```bash
python3 -m pip install --user pymavlink onnxruntime "numpy<2"   # once; numpy<2 keeps ROS's OpenCV and cv_bridge working
cd ros_workspace && colcon build --symlink-install && source install/setup.bash
ros2 run child_link child_link             # instead of the micro-ROS agent; prints the link status every 5 s
ros2 launch opossum_gcs vision.launch.py   # camera_bridge + child_vision + child_slam, as before
```

- Allow incoming UDP 5600 (camera) and 14550 (MAVLink) through the GCS firewall.
- `child_link`'s parameters include `drone_id` (1), `port` (14550), `link_timeout` (2.0 s)
  and the take-off timing of `child_link/flight.py`.
- Watch the camera without ROS: `python3 ros_workspace/src/camera_bridge/camera_bridge/stream_receiver.py`.

## Link loss

`opossum_mavlink.py` has two stages:

1. If the GCS goes quiet for 0.2 s while it was streaming setpoints, the relay repeats the
   last one at 20 Hz. PX4 stays in offboard through a short Wi-Fi dropout. A velocity
   setpoint (child_teleop's sticks) is repeated with zero velocity and zero yaw rate, so
   the drone brakes instead of flying on.
2. After 2 s (`--link-timeout`), the relay sends `MAV_CMD_NAV_LAND` every second until PX4
   is landing. It does not do this when:
   - PX4 is disarmed
   - a pilot has it in a manual mode (Manual, Stabilized, Altitude, Position, Acro)
   - PX4 is already landing or returning

On the GCS, `child_link` drops to `landing` when the drone's telemetry stops for 2 s, as the
C6 did, so the coordinator and teleop see it.

`--no-failsafe` in `MAVLINK_ARGS` turns stage 2 off (bench tests only).

## Camera

The defaults:

| Setting | Default |
|---|---|
| Image | 640x480 at 30 fps, colour |
| Field of view | the whole sensor (IMX219 1640x1232 binned mode) |
| JPEG quality | adapts to the link between 40 and 90 |
| Exposure | auto, in libcamera's short-exposure mode |

To change them, set `CAMERA_ARGS` in `/etc/opossum-child.env`:

| Need | Option |
|---|---|
| Indoors under mains lights (rolling bands) | `--flicker 60` (50 in Europe/Asia) |
| Camera mounted upside down | `--rotate 180`. For 90° turns, set `camera_yaw_deg` on the GCS. |
| Smaller frames, ArUco/SLAM only | `--grayscale` |
| Less motion blur | `--exposure-us 2000 --gain 4` (fixed) |
| Higher frame rate | `--fps 40`. `--sensor-size 640x480 --fps 60` also works, but it crops to the centre, about 40% of the width. |

After changing the camera, redo these on the GCS:

- **Calibration.** `ros_workspace/src/opossum_gcs/config/childcalib.json` now holds Pi Camera v2
  *datasheet* values (fx = fy = 530 at 640x480), not a calibration. Calibrate the real camera at
  the streaming size, with the same `--rotate` and `--sensor-size` (CALIB_README.md, image topic
  `/drone_1/camera/image_raw`), and replace that file.
- **Mount.** Measure the new mount: `camera_yaw_deg` and `camera_offset` in `gcs.yaml`
  (`child_vision` and `child_slam`).
- **Ball model.** The YOLO ball models (`ros_workspace/tools/ball_yolo`) were trained for the
  XIAO camera (fx 376 px). The Pi camera's is about 530, so the ball looks 1.4x bigger at the
  same height: still inside the training range at search height, but not below about 1.1 m.
  After recalibrating, regenerate the dataset (it reads `childcalib.json`) and retrain.
- **Colour.** The Pi streams colour by default, unlike the ESP32 setup (greyscale). The YOLO and
  shape detectors use the grey image anyway; `ball_detection: colour` is now possible too.

## Troubleshooting

| Log line | Check |
|---|---|
| relay: `no PX4 yet`, `nothing from PX4 on /dev/serial0` | TX/RX swapped (swap Pi pins 8 and 10), cable not in TELEM1, `BAUD` ≠ `SER_TEL1_BAUD`. `ls -l /dev/serial0` should point at `ttyAMA0` after the reboot. The check below shows whether anything arrives. |
| relay: `no GCS yet` / child_link: `no MAVLink from the drone yet` | `GCS_IP`, the GCS firewall (UDP 14550), both on the same hotspot |
| camera: low fps, `send` near 100 % | weak Wi-Fi (RSSI below about -70 dBm); try `--grayscale` or `--fps 20` |
| child_link: `PX4 refused MAV_CMD_COMPONENT_ARM_DISARM` | the `PX4:` line before it gives the reason (e.g. a preflight check) |

Is anything arriving from PX4? Stop the relay and listen for 2 s at each speed:

```bash
sudo systemctl stop opossum-mavlink
python3 - <<'EOF'
import serial, time
for baud in (921600, 115200, 57600, 460800, 230400):
    s = serial.Serial('/dev/serial0', baud, timeout=0.2)
    s.reset_input_buffer()
    data, t = b'', time.time()
    while time.time() - t < 2:
        data += s.read(4096)
    s.close()
    print(f'{baud:>7}: {len(data):6d} bytes, MAVLink2 starts: {data.count(0xFD):4d}')
EOF
sudo systemctl start opossum-mavlink
```

- 0 bytes at every speed: nothing reaches Pi pin 10. Swap pins 8 and 10, check the cable is
  in TELEM1, and check `MAV_0_CONFIG`.
- Many MAVLink2 starts at one speed only: PX4 is sending at that speed. Make `BAUD` and
  `SER_TEL1_BAUD` equal.

## Tests

These run on any computer:

```bash
cd child/pi && python3 -m pytest tests                       # pip install pytest pymavlink pyserial
cd ros_workspace/src/child_link && python3 -m pytest test    # flight logic, no ROS needed
```

The relay tests include an end-to-end run:
- a simulated PX4 on a pseudo-terminal
- the relay's threads
- pymavlink as the GCS

They cover forwarding, TIMESYNC, the setpoint hold and the land command. The camera tests send
frames through `camera_bridge`'s own receiver.
