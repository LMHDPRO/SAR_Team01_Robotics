# SAR 1.6 · Search-and-Rescue Mobile Manipulator

Team 01 built a mobile robot to find, approach and recover victim capsules in the IMEC4410 rescue arena at Universidad Anáhuac Mayab. A differential-drive base carries a four-axis arm and parallel-jaw gripper. The operator can drive from the desktop or the COCO handheld, align the base to an ArUco marker, and run a supervised pickup and placement routine. Wheel encoders, a BNO055 IMU, two camera views and a COIN-D6 LiDAR feed the desktop interface.

[Technical report (PDF)](docs/SAR_Team01_Technical_Report.pdf) · [Arena demonstration](https://youtube.com/shorts/zDdvGVW914k) · [Installation](#installation) · [Engineering files](#engineering-files)

| The assembled robot | Capsule handling in the arena |
| :---: | :---: |
| <img src="docs/photos/ISOMETRIC_FULL_AGV_PHOTO.jpeg" alt="Purple mobile base and raised arm beside a capsule marked with an ArUco tag" width="290"> | <img src="docs/photos/ROBOT_ON_MISSION.jpeg" alt="Robot reaching toward a capsule beside an arena barrier" width="290"> |

## Team 01

| Team member | Engineering role | Contributions |
| --- | --- | --- |
| José Eduardo Pardiñaz Mercado | Kinematics & Control Lead / Mechanical Co-Lead | Developed the Denavit–Hartenberg model, NR/LM/CCD inverse kinematics solvers, trajectory profiles and 3D signed-distance-field obstacle avoidance. Co-designed the AGV and arm in CAD, sliced parts for 3D printing and tracked bill-of-materials costs. |
| Alessandra Michelle Escalante Romero | Electronics, GUI/Software & Vision Lead | Developed the COCO OS firmware, PySide6 interface, two-camera ESP32-S3 ArUco pipeline and ICP-based SLAM with the COIN-D6 LiDAR. Designed the PCB schematics and layouts and exported the Gerber files. |
| Rodrigo Daniel Matuk Ríos | Mechanical & PCB Co-Lead | Assembled the complete hardware for the robotic arm, AGV and COCO gamepad. |
| Emilio López Baeza | Technical Documentation & Safety Lead | Compiled the technical report, analyzed hazards, verified the emergency-stop circuit and archived project photos and videos. |
| Jorge Alejandro Baeza Samaniego | Experimental Testing & Validation Lead | Commissioned subsystems, verified arena trials, tested payload lifting, logged drift and audited safety interlocks. |

## Engineering files

| Deliverable | Where to inspect it |
| --- | --- |
| Technical report and full-system bill of materials | [Submitted report](docs/SAR_Team01_Technical_Report.pdf) · [Itemized BOM, pp. 44–45](docs/SAR_Team01_Technical_Report.pdf#page=44) |
| Mechanical design | [Editable Fusion assemblies](CAD/Fusion360/) · [Manufacturing drawings](CAD/Drawings/) · [Printable STL parts](CAD/STL/) · [STEP models](CAD/STEP/) · [Tipping analysis](CAD/Reports/Tipping%20Stability%20Analysis%20Report.pdf) · [Exploded assembly video](https://youtu.be/W8Oo-bfB4B8) |
| AGV main board | [KiCad project](pcb/AGV_PCB/) · [Schematic](pcb/AGV_PCB/schematic.pdf) · [Layout](pcb/AGV_PCB/layout.pdf) · [Fabrication archive](pcb/AGV_PCB/production/AGV_PCB.zip) · [Board BOM](pcb/AGV_PCB/production/bom.csv) |
| COCO gamepad board | [KiCad project](pcb/GAMEPAD_ESP32/) · [Schematic](pcb/GAMEPAD_ESP32/schematic.pdf) · [Layout](pcb/GAMEPAD_ESP32/layout.pdf) · [Fabrication archive](pcb/GAMEPAD_ESP32/production/GAMEPAD_ESP32.zip) · [Board BOM](pcb/GAMEPAD_ESP32/production/bom.csv) |
| Simulation and validation | [Arm model, meshes and simulation scripts](simulation/Brazo_Robotico_ROS2_description/) · [Mechanical analysis plots](CAD/Plots/) · [FK and IK tests](tests/test_arm_kinematics.py) · [Experimental results, report §2.12](docs/SAR_Team01_Technical_Report.pdf#page=40) |
| Commissioning evidence | [Assembly photos](docs/photos/) · [Drive](https://youtube.com/shorts/f3SqqthJkYM) · [Arm motion](https://youtu.be/aHIOqu8nXa8) · [Visual alignment](https://youtu.be/uJ15G5qBwck) · [Routine execution](https://youtube.com/shorts/kt7Ebhx9FeU) · [Pickup and lift](https://www.youtube.com/watch?v=_X1cOZQSjVM) |

The team reported 9 successful single-capsule lifts in 10 trials, 7 successful three-victim missions in 10 trials, and 90 minutes of operation under continuous use. The report describes the trial conditions and error analysis. [Technical report, §§2.6 and 2.12](docs/SAR_Team01_Technical_Report.pdf)

## Hardware requirements

| Inside the AGV | COCO handheld controller |
| :---: | :---: |
| <img src="docs/photos/INSIDE_BOT.jpeg" alt="Open AGV chassis showing the electronics, wiring harness and display" width="290"> | <img src="docs/photos/COCO_GAMEPAD_FINAL.jpeg" alt="Assembled COCO gamepad with two joysticks, rotary encoder and OLED display" width="290"> |

| Subsystem | Components used |
| --- | --- |
| Mobile base | Printed chassis, two GA25-370 geared DC motors with encoders, two 120 mm drive wheels, two ball casters, XY-160D dual H-bridge, ESP32-S3 controller and AGV PCB |
| Manipulator | Printed arm and gripper, three DS3225 servos, three MG90S servos and PCA9685 PWM driver |
| Perception and network | BNO055 IMU, COIN-D6 LiDAR with TCP bridge, AGV and arm IP cameras, printed ArUco marker, calibration board and local Wi-Fi network |
| Operator station | PC running the desktop GUI. COCO uses a Nano ESP32, custom PCB, analog joysticks, encoder, buttons, deadman switch and SSD1306 OLED. An Xbox controller connected to the PC provides backup control. |
| Power and protection | 3S 11.1 V 4000 mAh LiPo, 5 V USB power bank, DC–DC converters, relay module, physical emergency stop, switches, fuses and wiring harness |

## Installation

Use 64-bit Python 3.11 on Windows and Git. The desktop environment uses PySide6 for Qt, pyqtgraph and Matplotlib for plots, NumPy for kinematics and scan processing, OpenCV contrib for ArUco, pyserial for serial interfaces, and pygame for Xbox input. The version constraints are in [requirements.txt](requirements.txt).

```powershell
git clone https://github.com/LMHDPRO/SAR_Robot_Controller.git
cd SAR_Robot_Controller
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe app.py
```

The desktop GUI and its offline previews run before connecting any devices. The separate PyBullet simulator additionally needs `pybullet`. The archived MATLAB Live Script was saved in **R2025b Update 3**. [Simulation package](simulation/Brazo_Robotico_ROS2_description/)

## Running the robot

1. **Firmware.** In each sketch folder, copy `wifi_secrets.example.h` to `wifi_secrets.h` on a fresh clone and enter the local Wi-Fi credentials. Open the matching `.ino` in Arduino IDE with the ESP32 board package. Install Adafruit BNO055, GFX, SSD1306 and PWM Servo Driver with their dependencies. Select the board and USB port for each unit and upload its sketch. COCO uses **Arduino Nano ESP32 → Pin Numbering → By GPIO number (legacy)**. The camera sketch uses the ESP32-S3-EYE pin map. [AGV](firmware/SAR_AGV/) · [COCO](firmware/COCO_Controller/) · [Camera](firmware/CameraWebServer_UAM/)
2. **Connect the GUI.** Start `app.py`, enter the AGV and COCO addresses and select **Connect AGV** (TCP 4211) and **Connect COCO** (TCP 4210). Check telemetry and the physical E-stop before enabling power. Choose PC, COCO or Xbox ownership in the toolbar. [Operator guide](docs/controller.md)
3. **Run vision.** Open the camera workspace, enter the AGV stream URL (`http://<camera-ip>:81/stream`), select the dictionary and enter the measured marker side in millimetres. Load the intrinsics for that camera or calibrate it with the checkerboard. Connect the feed, verify ID 12 and its measured distance, then save an alignment reference before starting the ArUco approach. The arm camera is configured in the arm workspace. [Vision code and bundled intrinsics](vision/)
4. **Run a routine or map a scan.** Load a JSON routine from **Rutinas**. For LiDAR, enter the bridge address and TCP port (default 9000) in **LiDAR / SLAM**. The operator can record and replay scans or export a local map. [Example routines](examples/) · [LiDAR setup](docs/LIDAR_SLAM.md)

## Repository structure

| Directory | Contents |
| --- | --- |
| [gui/](gui/) | Qt application, control engine, arm and camera workspaces, Xbox adapter and desktop settings. Root `app.py` launches `gui.main`. |
| [control/](control/) | Drive geometry, odometry, motion primitives, supervised pickup and routine blocks |
| [kinematics/](kinematics/) | Denavit–Hartenberg arm model, forward kinematics and numerical inverse kinematics |
| [vision/](vision/) | Capture, calibration, ArUco detection and alignment, and camera intrinsics |
| [navigation/](navigation/) | COIN-D6 protocol and acquisition, scan filters, LiDAR workspace, SLAM and map export |
| [firmware/](firmware/) | Arduino projects for the AGV, COCO and camera nodes |
| [simulation/](simulation/) | Robot description, URDF/Xacro, meshes, simulation scripts and MATLAB notebook |
| [CAD/](CAD/) · [pcb/](pcb/) | Mechanical source, drawings and analysis; electrical design and fabrication exports for both boards |
| [docs/](docs/) | Submitted report, operator guides, photographs and commissioning logs |
| [examples/](examples/) · [tests/](tests/) | Saved demo and final routines; automated unit and simulated integration tests |

## Software checks

From the repository root, run the tests with the same interpreter that launches the GUI.

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```
