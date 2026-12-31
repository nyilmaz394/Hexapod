# Autonomous Hexapod

A Raspberry Pi 4 controls 18 servos to walk on six legs, steer around obstacles, and follow a person or cat. A gamepad provides manual control. The onboard web dashboard shows the camera feed and LiDAR scan side by side.

<p align="center">
  <img src="docs/hexapod.png" width="520" alt="Assembled hexapod with a front-facing camera and a LiDAR scanner mounted on top">
</p>

| Mode | Run on the Pi | What happens at startup |
| --- | --- | --- |
| Manual control | `python controller_walk.py` | Stands up and waits for gamepad input. |
| Obstacle avoidance | `python avoid_obstacles.py --headless` | Stands up and waits for **W**. |
| Person following | `python follow_person.py --headless` | Starts with following enabled. |
| Cat following | `python follow_cat.py --headless` | Uses the same tracker with the cat label. Following is enabled immediately. |

**All four modes can move the legs at startup.** For a first run, [check the sensors](#check-the-sensors) with servo power off, then verify the [channel assignments](#servo-wiring) before powering the legs. Run only one mode at a time.

## Autonomous navigation

[The obstacle avoidance controller](avoid_obstacles.py) uses the camera and LiDAR to answer two different questions: is something in the way, and how much room is there to pass it?

[![Navigation state diagram showing Cruise, Save Current Bearing, Veer Away, Follow Side, Restore Heading, and Error/Halt](docs/navigation-fsm.png)](docs/navigation-fsm.png)

*Figure 3. Autonomous navigation finite state machine.* [Open the full-size diagram](docs/navigation-fsm.png)

[**Read the full technical report: Sensor Processing and Navigation for an Autonomous Hexapod**](docs/Yang_Technical_Document.pdf) (PDF, 10 pages). The report explains how the robot estimates distance from camera images, tracks obstacles with LiDAR, and recovers its heading after a detour.

1. **Cruise.** The robot walks forward. A LiDAR return within 0.80 m in the forward sector (35° to either side) can trigger a detour. So can a camera detection that overlaps the middle 45% of the image and appears to be within 0.85 m. The camera estimates range from the width of the detection, assuming a 0.45 m wide object. That estimate is less reliable for objects of other sizes.
2. **Veer away.** The controller saves the current heading and selects a side to pass on. It steers away until there is room to move forward.
3. **Follow side.** The robot walks alongside the obstacle, aiming for a 0.38 m gap. If the filtered LiDAR reading falls below 0.34 m, it steers away. Above 0.42 m, it steers closer. Between those limits, small changes in the reading do not cause a distance correction.
4. **Restore heading.** Once past the obstacle, the robot turns back toward its saved heading. It resumes cruising after three consecutive checks within 1.5° of that heading. This restores the direction of travel, not necessarily the original line across the floor.

The motion controller alternates two groups of legs: **1, 3, 5** and **2, 4, 6**. While one group swings forward, the other supports and propels the body. An MPU6050 measures body motion so the controller can adjust leg positions to reduce roll and pitch.

## Raspberry Pi setup

On Raspberry Pi OS, enable I²C under **Interface Options** in `sudo raspi-config`. Connect the IMX500 AI Camera to the camera port and the RPLIDAR C1 through its USB adapter.

```bash
sudo apt update
sudo apt install git python3-venv python3-picamera2 imx500-all python3-opencv python3-munkres python3-gpiozero i2c-tools
git clone https://github.com/nyilmaz394/Hexapod.git
cd Hexapod
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install adafruit-circuitpython-servokit adafruit-circuitpython-mpu6050 rplidarc1==0.1.3 pyserial
```

The virtual environment uses the Pi's system packages so Python can import Picamera2 and OpenCV. In a new terminal, return to the repository and run `source .venv/bin/activate` again. No reinstall is needed.

### Check the sensors

Keep the servo supply off. With the controller boards' logic powered, run `i2cdetect -y 1`. Look for the two PCA9685 boards at `0x40` and `0x41` and the MPU6050 at `0x68`.

Run each test separately. Stop each program with **Ctrl+C** before starting the next.

| Test | Command | Expected result |
| --- | --- | --- |
| AI Camera | `python ai_camera_object_detection.py --headless --no-draw` | Terminal output includes labels and bounding boxes when objects are detected. |
| LiDAR | `python lidar_viewer.py` | The printed web address opens a live scan. Move an object in front of the sensor and check that it appears ahead. |
| Camera stream | `python camera_web_stream.py` | The printed web address opens a live video feed. |

The default LiDAR device is `/dev/ttyUSB0`. Manual control expects a gamepad at `/dev/input/js0`. See [AI Camera setup](AI_CAMERA_OBJECT_DETECTION.md) and [web stream troubleshooting](CAMERA_WEB_STREAM.md) for more options.

### Hardware layout

| Three-joint leg assembly | Onboard electronics |
| :---: | :---: |
| [![CAD model of the hip, knee and foot joints](docs/leg-cad.png)](docs/leg-cad.png) | [![Hexapod with the cover removed, showing the Raspberry Pi, IMU, servo controllers and batteries](docs/electronics.jpg)](docs/electronics.jpg) |

### Servo wiring

Each leg uses three MG996R servos. These are the assignments in [controller_walk.py](controller_walk.py), with each entry shown as **board address : channel**.

| Leg | Foot | Knee | Hip |
| --- | --- | --- | --- |
| 1 | 0x40 : 0 | 0x40 : 1 | 0x40 : 2 |
| 2 | 0x40 : 13 | 0x40 : 5 | 0x40 : 6 |
| 3 | 0x40 : 12 | 0x40 : 9 | 0x40 : 10 |
| 4 | 0x41 : 0 | 0x41 : 1 | 0x41 : 2 |
| 5 | 0x41 : 4 | 0x41 : 5 | 0x41 : 6 |
| 6 | **0x40 : 3** | 0x41 : 9 | 0x41 : 10 |

Leg 6's foot is on a different board from its knee and hip. Check the wiring, servo neutral positions, and joint limits against your build. Support the chassis with the legs clear of the ground for the first powered test. Keep the servo power disconnect within reach.

## Controls and monitoring

**Manual:** Use the left stick to walk and steer, the D-pad to sidestep, and the right stick to adjust posture. **A** sits, **Y** stands, **B** turns counterclockwise, and **X** turns clockwise. Release the movement controls to pause.

**Obstacle avoidance:** Use the terminal running the program. **W** starts or resumes walking, **S** stops walking and resets the detour, **O** stands without walking, and **P** releases the servos. Support the robot before releasing them.

**Following:** Press **Space** to pause or resume, or **Q** or **Esc** to quit.

**Dashboard:** In manual or obstacle avoidance mode, open the address printed by the Pi, typically `http://<pi-address>:8000/`. Use a trusted local network; the stream has no login. The dashboard is for monitoring. Viewing the LiDAR scan in manual mode does not enable autonomous avoidance.

[![Browser dashboard with the live camera feed on the left and a top-down LiDAR scan on the right](docs/dashboard.jpg)](docs/dashboard.jpg)

### When the robot stops

In obstacle avoidance mode, the robot holds its stance if a forward LiDAR return is within 0.20 m, the reader reports an error, or no packet arrives for more than 1.5 seconds. A hold keeps the servos engaged. The camera startup check does not detect a frozen feed later in the run, so a displayed detection may be out of date.

To disable servo signals after a program exits, support the chassis and run `python release_servos.py`. This disables PWM on both boards; it does not disconnect motor power.
