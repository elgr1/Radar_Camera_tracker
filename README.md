# Radar Camera Tracker

A handheld device that tracks up to three people with two 24 GHz radar sensors and marks them live on a camera feed, with their distance and estimated height.

<img src="docs/photo_angled.jpg" width="420" alt="The device">

The camera sits at the top, the horizontal radar across the T and the vertical radar in its stem.

| Front | Side | Inside |
| :---: | :---: | :---: |
| <img src="docs/photo_front.jpg" width="240" alt="Front"> | <img src="docs/photo_side.jpg" width="240" alt="Side"> | <img src="docs/photo_inside.jpg" width="240" alt="Inside, cover removed"> |

## How it works

- **Two radars.** The device uses two HLK-LD2450 radar modules (24 GHz FMCW). One lies horizontally and gives each person's position on the floor: left/right and distance. The other is turned 90°, so it measures in the vertical plane, which is used to estimate each person's height.
- **Radar board.** An ESP32-S3 reads both radars over UART, decodes their binary frames and sends the targets over Wi-Fi as UDP packets.
- **Camera board.** A second ESP32-S3 with a camera streams video and creates the Wi-Fi network the radar board and the computer connect to.
- **Computer.** A Python program receives the video and the radar data in parallel. It pairs the targets from the two radars by comparing their distances, then draws each person on the video using a calibrated camera model. A small top view in the corner shows where everyone is.

## Folders

| Folder | Contents |
| --- | --- |
| `firmware/radar_node` | Arduino sketch for the radar ESP32 |
| `firmware/camera_node` | Arduino sketch for the camera ESP32 |
| `app` | Python program for the computer, plus a camera calibration script |
| `enclosure` | The pistol-grip enclosure: STL for printing, STEP for CAD |

## Running it

1. In both sketch folders, copy `secrets.example.h` to `secrets.h` and choose a network name and password.
2. Flash `camera_node` and `radar_node` to the two boards with the Arduino IDE (ESP32 board package). The camera board needs PSRAM enabled.
3. Connect the computer to the camera's Wi-Fi network.
4. Start the program:

       pip install -r app/requirements.txt
       python app/app.py

   Press `q` to quit.

For a better overlay near the image edges, calibrate the camera once with a printed chessboard:

    python app/calibrate_camera.py --cols 9 --rows 6 --square 25

The result is saved next to `app.py` and loaded automatically.

## Hardware

- 2× HLK-LD2450 24 GHz radar module
- ESP32-S3 board (radar)
- ESP32-S3 camera board (Freenove)
- Electrokit EKM035 charger and 5 V module, LiPo battery and a power switch
- 3D-printed enclosure, see `enclosure/`

## Credits

The camera web server in `firmware/camera_node` is based on the CameraWebServer example from Espressif's Arduino core for ESP32 (Apache 2.0 license), through Freenove's tutorial code.
