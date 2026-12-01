# Operating SAR 1.6

## Control and sensing

| Workspace | What it does |
| --- | --- |
| **AGV** | Manual driving, wheel odometry, BNO055 heading hold and precision turns, wheel calibration, and a 50 cm ground-distance calibration. Global controls manage PC/COCO ownership, power, STOP, and E-STOP. |
| **Arm V7** | 3D preview, joint and Cartesian controls, gripper control, and path preview. Forward kinematics (FK) calculates the tool position from joint angles. Inverse kinematics (IK) solves for joint angles to reach an XYZ target. The four-axis model is separate from wrist rotation and gripper commands. |
| **IP Cameras · ArUco** | Independent AGV and arm video feeds with ArUco ID detection. Camera calibration and the physical marker size enable camera-frame pose and distance estimates. The AGV camera uses a saved reference for a supervised approach to ArUco ID 12. The full ArUco sequence starts PICK after alignment and fresh zero motor PWM. PICK and UNPICK also have individual controls. |
| **LiDAR / SLAM** | Live COIN-D6 scans, raw recording and offline replay, and experimental local 2D mapping. Scan matching can use encoder and IMU motion estimates. The workspace provides range summaries, guidance back to a saved pose, and NPZ/PNG map export. See the [LiDAR and SLAM guide](../docs/LIDAR_SLAM.md). |
| **Routines** | Build and save ordered programs with encoder/IMU moves, precision turns, waits, joint poses, XYZ poses via IK, and ArUco alignment. Global STOP cancels the running routine. |

In **Brazo · V7 → Control → Perfil articular**, **Lineal** is the startup default. Select **Quíntico** to preview a rest-to-rest joint move with the FK sliders or **Home**. The selected profile also applies to physical Home, manual pose commands, and arm poses in routines, including pickup and placement. Live PC slider commands use linear interpolation.

In **JOINTS**, move the arm joystick up or down to select a channel and return it to center before selecting again. Hold the deadman and turn the encoder for one degree per click. In the menu, use the AGV joystick to highlight **HOME**, **Brazo bajo**, **PICK**, **UNPICK**, or **ARUCO**, then press the encoder to accept. Center the sticks and hold the deadman to run the selected action. Releasing it cancels motion. **Brazo bajo** runs the three-second servo pose [108.5, 70, 180, 180] with wrist rotation at 90 degrees and the gripper at 75 degrees. **E-STOP** takes effect on encoder press and displays the latch state from Python. Reset it from the PC.

On COCO, release the deadman and hold **B** to open the menu. Turn the encoder on **IK** to select **CCD**, **Newton-Raphson**, or **Levenberg-Marquardt** for Cartesian moves in **DUAL** and **TCP**. On **PROFILE**, turn the encoder clockwise for **QUINTIC** or counterclockwise for **LINEAR**. The profile applies to arm moves from COCO, including **JOINTS**. COCO starts with CCD and LINEAR. These menu options use the updated desktop app, and physical quintic moves require SAR_AGV firmware with `ARMQ` support.

## Software modules

| Area | Files and responsibilities |
| --- | --- |
| **Application and drive** | [app.py](../gui/main.py) launches the desktop UI and coordinates device links, telemetry, motion, and stops. [core.py](../control/core.py) contains drive geometry, odometry, motion primitives, and calibration logic. [defaults.py](../control/defaults.py) defines startup settings. |
| **Arm and routines** | [arm.py](../kinematics/arm.py) implements Denavit–Hartenberg FK and numerical XYZ IK. [robotarm_v7.py](../gui/robotarm_v7.py) provides the V7 interface and 3D planning tools. [arm_workspace.py](../gui/arm_workspace.py) connects V7 to AGV commands and global stops. [routine_blocks.py](../control/routine_blocks.py) handles execution and completion for arm and ArUco blocks. |
| **Camera and vision** | [cameras.py](../gui/cameras.py) manages the two camera panels and capture processes. [camera_worker.py](../vision/camera_worker.py) reads frames, detects markers, and estimates pose. [camera_connection.py](../vision/camera_connection.py) handles arm-camera discovery and stream activation. [camera_calibration.py](../vision/camera_calibration.py) calibrates AGV camera intrinsics from checkerboard images. |
| **Alignment and handling** | [aruco_alignment.py](../vision/aruco_alignment.py) evaluates marker distance, reference alignment, and orientation during the approach. [pickup_sequence.py](../control/pickup_sequence.py) sequences the arm and gripper for pickup and release. |
| **LiDAR acquisition and mapping** | [coind6/](../navigation/coind6/) handles TCP input, replay, packet decoding, and scan assembly. [lidar_workspace.py](../navigation/lidar_workspace.py) manages the scan and map UI. [slam.py](../navigation/slam.py) performs local scan matching using iterative closest point (ICP). |
| **LiDAR calibration and display** | [lidar_calibration.py](../navigation/lidar_calibration.py) assists with mount alignment and masking. [lidar_filters.py](../navigation/lidar_filters.py) excludes chassis returns and configured angular sectors. [lidar_guidance.py](../navigation/lidar_guidance.py) calculates sector ranges and offsets to a saved pose. [lidar_exploration.py](../navigation/lidar_exploration.py) tracks observed cells for display. [map_export.py](../navigation/map_export.py) saves map points, trajectory, and metadata. |

## Respaldo con mando Xbox

Instala el complemento con `.\.venv\Scripts\python.exe -m pip install pygame==2.6.1`. Conecta el mando por USB o Bluetooth y pulsa **Dar Control XBOX** en SAR. La ventana del adaptador muestra el nombre del mando, botones, sticks y gatillos. Puedes comprobar las entradas con el AGV desconectado.

Con el AGV conectado y el control Xbox confirmado, centra los sticks y suelta los gatillos y RB. Pulsa **A** si los relés están apagados. En modo **TCP**, mantén **RB** y mueve el stick izquierdo hacia abajo para reversa, hacia arriba para avance o hacia un lado para girar. Suelta **RB** para detener el movimiento. **LB** solicita el paro de emergencia. **Recuperar Control PC** y **Dar Control COCO** permiten cambiar de mando desde SAR.

## Device connections

| Device | Connection from the PC |
| --- | --- |
| AGV | TCP 4211. Set the AGV IP in the global toolbar. |
| COCO | TCP 4210. Set the COCO IP in the global toolbar. |
| IP cameras | Enter the stream URL for each camera. The included sketch serves MJPEG at `http://<camera-ip>:81/stream`. For an arm camera running CameraIP-compatible firmware, enter its base URL to discover and activate the stream. |
| COIN-D6 | Enter the external bridge IP and TCP port in **LiDAR / SLAM**. The default port is 9000. |

For ArUco alignment, select the camera calibration, enter the printed marker's measured side length, and save a reference for ID 12. Verify the approach and arm path on the physical robot with STOP within reach. Arm positions reported by the controller are PWM-based estimates. LiDAR SLAM provides a local point map for operator guidance and analysis.

