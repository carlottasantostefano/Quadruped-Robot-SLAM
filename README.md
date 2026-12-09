# Low-cost Quadruped Robot SLAM

**Simultaneous Localization and Mapping using a servo-scanned Time-of-Flight sensor, MATLAB, Simulink and Arduino.**

`MATLAB` · `Simulink` · `Arduino Mega 2560` · `TCP/IP` · `Educational robotics`

Developed by **Carlotta Santostefano** and **Valeria Negru** at Sapienza University of Rome, BSc in Computer and Automation Engineering, academic year 2025/2026. Supervisor: Alessandro Giuseppi.

<p align="center">
  <img src="images/robot.jpg" alt="Quadruped platform illustration" width="650">
</p>

*Quadruped platform illustration from the project presentation.*

## Project overview

This project investigates how a low-cost quadruped can estimate its planar pose and incrementally reconstruct an unknown indoor environment without reliable continuous odometry or a commercial 2D LiDAR. A calibrated discrete motion model is combined with local scan-to-map matching and probabilistic occupancy grid mapping. The same overall approach is implemented in simulation and on a physical robot. Computation is performed on an external PC, while the robot handles sensing and locomotion.

A central design goal is accessibility: rather than purchasing a commercial 2D LiDAR, the project uses a low-cost scanning assembly built from a single-point distance sensor and a servo motor. This makes the platform particularly relevant for teaching, student projects and budget-constrained robotics experiments.

## At a glance

| Perception | Localization | Mapping |
| :---: | :---: | :---: |
| 21 range measurements | Calibrated discrete motion model | 200 × 200 occupancy grid |
| 180° field of view | Local scan-to-map matching | 2.5 cm cell size |
| 9° angular spacing | No continuous encoder odometry | 5 × 5 m mapping area |

## Prototype in action

| Physical prototype — calibration | Physical robot — map construction | Simulation — map construction |
| :---: | :---: | :---: |
| ![Robot during calibration](videos/motion_calibration.gif) | ![Physical robot mapping in MATLAB](videos/real_robot_mapping.gif) | ![Simulated mapping in MATLAB](videos/simulation_mapping.gif) |
| [Full calibration video](videos/motion_calibration.mp4) | [Full physical mapping video](videos/real_robot_mapping.mp4) | [Full simulation video](videos/simulation_mapping.mp4) |

These short looping excerpts are taken from the authors’ original recordings. The map animations show the MATLAB output, not a simultaneous camera view of the robot. They are illustrative excerpts of the documented experiments, not additional validation trials.

## Engineering contributions

- **Affordable environmental perception:** integration of a servo-scanned single-point ToF sensor as an alternative to a commercial 2D LiDAR.
- **Distributed robot–PC architecture:** sensor acquisition and locomotion on the embedded platform, with SLAM and reactive decisions off-board.
- **Wireless integration:** TCP/IP communication and a custom scan-request protocol integrated with the Freenove motion interface.
- **Experimental motion identification:** estimation of command-dependent planar displacements without relying on continuous encoder odometry.
- **Local pose correction:** scan-to-map scoring, conservative acceptance criteria and geometry-aware fusion.
- **Probabilistic mapping:** incremental log-odds occupancy updates using discrete ray tracing.
- **Simulation and physical experiments:** a Simulink test environment and a MATLAB implementation for the real robot, with documented results and limitations.

## Hardware and system architecture

| Component | Role |
| --- | --- |
| Freenove Quadruped Robot Kit | Four-legged mobile platform |
| Arduino Mega 2560 | Embedded control and sensor acquisition |
| VL53L0X ToF sensor | Single-direction distance measurement |
| SG90 scanning servo | Sequential angular scanning |
| ESP-01S (ESP8266) | Local Wi-Fi communication |
| External PC | MATLAB localization, mapping and reactive navigation |

The pseudo-LiDAR acquires 21 distance measurements across −90° to +90° in 9° increments. Three readings are median-filtered at each angle. Measurements outside the firmware's usable range are marked with the sentinel `9999`. The physical scanning process is sequential rather than simultaneous.

### Low-cost pseudo-LiDAR design

A key contribution of the project is the integration of a simple, affordable pseudo-LiDAR. A VL53L0X Time-of-Flight (ToF) sensor is mounted on a rotating SG90 servo using a mobile support. Since the sensor measures distance along only one direction, the servo sweeps it through a predefined angular sector to obtain a sparse planar scan without requiring a dedicated commercial 2D LiDAR.

<p align="center">
  <img src="images/pseudo_lidar.png" alt="Pseudo-LiDAR illustration showing the rotating ToF sensor and 180-degree scan sector" width="650">
</p>

*Illustration from the original project presentation (Italian annotations). The rays represent sequential measurements, not simultaneous beams.*

| Design characteristic | Implementation |
| --- | --- |
| Distance sensor | VL53L0X Time-of-Flight |
| Scanning actuator | SG90 servo motor |
| Angular coverage | 180° (−90° to +90°) |
| Angular step | 9° |
| Samples per scan | 21 |
| Measurement filtering | Median of three readings per angular position |
| Firmware maximum valid distance | 2,000 mm |
| Invalid measurement marker | `9999` |

At each angular position, the servo is allowed to settle before the sensor readings are collected. The Arduino aggregates the filtered distance measurements into a scan packet and sends it to the external MATLAB application. The range-angle pairs can then be projected into planar Cartesian coordinates and used for localization and occupancy grid updates.

#### Building the scanning assembly

1. Mount the VL53L0X sensor on the moving support of the scanning servo, so that its measurement direction changes with the servo angle.
2. Connect the ToF module through the Arduino I²C interface and the scanning servo control signal to digital pin 28, as defined in the supplied firmware. Verify the module voltage requirements, power supply and common ground before connecting hardware.
3. Set the physical servo positions from 0° to 180°, corresponding to logical angles from −90° to +90° relative to the robot's forward direction.
4. Allow the servo to settle, acquire three distance readings at each position and retain the median. Aggregate the 21 measurements and return the servo to its central position.
5. Send the scan packet to MATLAB over the local TCP/IP connection for processing.

This describes the implemented sensing principle and firmware interface; detailed mechanical drawings and a complete wiring diagram are not included. No unsupported bill of materials prices are stated.

**Why this matters:** the sensing assembly uses inexpensive, readily available components and avoids the purchase of a dedicated 2D LiDAR. It demonstrates how meaningful environmental perception and SLAM experiments can be achieved on a modest hardware budget, making the approach accessible to students and educational laboratories. No specific cost saving is claimed because a complete price comparison was not documented.

The trade-off is lower angular density, limited range and sequential acquisition, which can introduce distortions if the robot moves or vibrates during a scan. The calibrated motion model and conservative local map matching help address localization uncertainty, but do not eliminate these sensing limitations.


```mermaid
flowchart LR
    A[VL53L0X + scanning servo] --> B[Arduino Mega]
    B <--> C[ESP-01S Wi-Fi]
    C <-->|TCP/IP| D[MATLAB on PC]
    D --> E[Pose estimation and mapping]
    E --> F[Reactive motion decision]
    F --> D
    B --> G[Quadruped locomotion]
```

The robot operates as a TCP server on the local network (`192.168.4.1:5000`); MATLAB is the client. A custom scan request returns `PKT,d1,d2,...,d21,1`, with distances in millimetres. Motion commands use the Freenove binary protocol and completion acknowledgements.

## SLAM algorithm

```mermaid
flowchart TD
    A[Acquire and validate scan] --> B[Predict pose with calibrated motion model]
    B --> C[Local scan-to-map matching]
    C --> D{Reliable correction?}
    D -->|Yes| E[Fuse prediction and correction]
    D -->|No| F[Keep predicted pose]
    E --> G[Update occupancy grid]
    F --> G
    G --> H[Select next motion command]
    H --> A
```

### Localization

The planar pose is represented by `(x, y, theta)`. Discrete commands (forward, left, right and stop) are associated with body-frame motion increments. The physical motion model is calibrated by aligning scans taken before and after each elementary movement, rejecting unreliable trials and aggregating accepted estimates robustly.

#### Discrete motion model

For a command $u_k \in \{F,L,R,S\}$, let $(\Delta x_b,\Delta y_b,\Delta\theta)$ denote the calibrated body-frame motion increments. The predicted pose is obtained by transforming the translation into the map frame:

$$
\begin{aligned}
x_{k+1} &= x_k + \cos\theta_k\,\Delta x_b - \sin\theta_k\,\Delta y_b,\\
y_{k+1} &= y_k + \sin\theta_k\,\Delta x_b + \cos\theta_k\,\Delta y_b,\\
\theta_{k+1} &= \theta_k + \Delta\theta.
\end{aligned}
$$

The implementation wraps the heading to its principal angular interval. Calibration estimates the increments by comparing scans before and after each elementary movement; this is a command-based prediction, not a direct encoder measurement.

#### Local scan-to-map correction

During SLAM, the current scan is compared against a local region of the existing map. Candidate poses are scored using occupied and free-space distance maps, feature-dependent beam weights and regularization. Corrections are gated using match quality and displacement limits. In corridor-like environments, longitudinal corrections are downweighted because the geometry can be ambiguous. Orientation-only corrections are also supported.

### Mapping

The environment is represented by a 2D occupancy grid, initialized with unknown occupancy. Bresenham ray tracing identifies cells crossed by each measurement. Free and occupied evidence is accumulated in log-odds form with saturation limits. Map updates use the predicted or corrected pose according to match reliability and corridor conditions.

#### Probabilistic occupancy update

For cell $i$, the occupancy probability $p_i$ is represented by its log-odds:

$$
\ell_i = \log\left(\frac{p_i}{1-p_i}\right),\qquad
p_i = \frac{1}{1+e^{-\ell_i}}.
$$

Starting from $\ell_i=0$ (unknown occupancy), the implementation adds free-space or occupied evidence and clips the accumulated log-odds to the interval $[-8,8]$. Cells with probability at most 0.45 are displayed as free, and those with probability at least 0.55 as occupied. Intermediate values are displayed as uncertain. The physical and simulated implementations use different evidence increments, as specified in their original scripts.

| Parameter | Value |
| --- | --- |
| Map extent | 5 × 5 m |
| Grid resolution | 40 cells/m |
| Cell size | 2.5 cm |
| Grid dimensions | 200 × 200 |
| Scan samples | 21 |
| Angular field of view | 180° |
| SLAM range limits (simulation) | 0.05–3.0 m |
| SLAM range limits (physical robot) | 0.10–2.0 m |

### Reactive navigation

The PC chooses discrete motion commands based on frontal and lateral range measurements, maintaining turning state across cycles and detecting apparently stalled motion. This is reactive obstacle avoidance, not global path planning.

## Simulation

The Simulink model implements the virtual robot, environment, range sensor and data packet generation. MATLAB executes successive simulation chunks and uses the simulated ground-truth pose for evaluation, not for localization correction.

![Simulink model](images/simulink_model.png)

## Experimental results

<p align="center">
  <img src="images/robot_experimental.jpg" alt="Actual quadruped prototype used in experiments" width="460">
</p>

*Photograph of the physical prototype used for experimental testing.*

The following figures are original outputs included in the thesis documentation, rather than illustrative maps.

| Simulation | Physical robot |
| --- | --- |
| ![Simulation occupancy map](results/simulation_map.png) | ![Physical robot occupancy map](results/real_robot_map.png) |

White indicates free space, black occupied space, and gray unknown or uncertain occupancy. The physical map shows more noise and discontinuities than the simulation.

| Reported simulation metric | Mean | Maximum |
| --- | ---: | ---: |
| Position estimation error | 0.030 m | 0.064 m |
| Orientation estimation error | 0.72° | 1.56° |

For the physical robot, the reported map-based drift estimate was approximately 5–8 cm, inferred from a 2–3 cell deviation in a reference obstacle. This is not an independently measured trajectory error or a guaranteed maximum. These results refer to the documented experiments and have not been independently reproduced for this repository.

[Physical robot calibration plots](results/real_robot_calibration.png)

### Demonstrations

- [Motion calibration (MP4)](videos/motion_calibration.mp4)
- [Physical robot mapping (MP4)](videos/real_robot_mapping.mp4)
- [Simulation mapping (MP4)](videos/simulation_mapping.mp4)

## Repository structure

```text
simulation/
  calibra_modello_moto.m       Simulated motion calibration
  SLAM.m                     Simulation SLAM implementation
  simulazione_FIN.slx          Simulink model
real_robot/
  calibrazionewifi.m          Experimental motion calibration
  slamwifi.m                  Physical robot SLAM implementation
  firmware/arduino_tesi/
    arduino_tesi.ino           Embedded firmware
images/                       Platform illustrations, prototype photograph and model images
results/                      Documented experimental outputs
videos/                       Demonstration clips and animated excerpts
```

## Getting started

### Simulation

Requirements: MATLAB and Simulink (the supplied model was saved in R2025b), and Image Processing Toolbox (`bwdist`). Further model dependencies have not been verified by running MATLAB.

1. Open MATLAB and set the current folder to `simulation`.
2. Run `calibra_modello_moto.m` to generate `motion_calibration.mat`.
3. Run `SLAM.m` to launch the SLAM simulation and visualize the map and pose estimates.

### Physical robot

Requirements: assembled and mechanically calibrated Freenove quadruped, Arduino Mega 2560, VL53L0X, scanning servo, ESP-01S, Arduino IDE, Servo, Wire, Adafruit VL53L0X and the Freenove FNQR library.

**Important:** the project requires the custom FNQR communication extension that recognizes scan request `40` and returns the scan packet. The modified library is not included in the supplied files; the stock library alone is not sufficient. The physical workflow below is therefore conditional on restoring that dependency.

1. Review the firmware, set a unique local Wi-Fi password in `robot.SetWiFi`, and install the required libraries including the custom FNQR extension.
2. Upload `arduino_tesi.ino` to the Mega 2560 and connect the PC to the robot's Wi-Fi network.
3. With the robot in a clear, supervised test area, set MATLAB's current folder to `real_robot`.
4. Check the IP address and port in both MATLAB scripts; run `calibrazionewifi.m` to generate `motion_calibration_real_robot_wifi.mat`.
5. Run `slamwifi.m` to execute localization, mapping and reactive motion decisions.

Calibration files are generated locally and are not bundled. The physical implementation should be operated under supervision; its stop decision does not transmit a separate emergency-stop packet. The source scripts retain their original logic and Italian comments. The example Wi-Fi password has been replaced with a placeholder in the publication copy.

## Limitations and future work

- Sparse, sequential range scans and limited sensor range.
- Motion variability, mechanical tolerances, slip and surface-dependent calibration.
- Ambiguous geometry and accumulated drift; no global loop closure.
- Potential improvements include an IMU, denser 2D LiDAR, sensor fusion and global map optimization.

## Authors and academic context

This shared system was documented in two complementary undergraduate theses:

- **Carlotta Santostefano — Localization:** calibrated motion model, pose prediction, local map matching and pose fusion.
- **Valeria Negru — Mapping:** sensor acquisition, occupancy grid representation, incremental map updates and mapping validation.

Supervisor: Alessandro Giuseppi, Sapienza University of Rome. The full theses are not included.

## Credits and licensing

The project builds on the Freenove quadruped platform and associated libraries. Third-party components retain their respective licenses. No project-wide reuse license has been selected yet; publication and reuse permissions must be confirmed by the authors before public release.
