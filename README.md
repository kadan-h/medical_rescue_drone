
# Autonomous Medical Rescue Drone

## Project Overview

This project was developed at the Technion – Israel Institute of Technology and focuses on the development of an autonomous medical assistance drone based on the Crazyflie 2.0 platform.

The project combines quadrotor dynamic modeling, control system design, MATLAB/Simulink simulations, custom embedded firmware, and experimental flight testing for autonomous medical payload delivery.

## Repository Contents

- **[Autonomous_Medical_Delivery_Drone_git.pptx](./Autonomous_Medical_Delivery_Drone_git.pptx)** – Final project presentation, including project objectives, methodology, implementation, and experimental results.

- **[CRML Poster Autonomous Medical Drone.pptx](./CRML%20Poster%20Autonomous%20Medical%20Drone.pptx)** – Project poster providing a concise visual overview of the project, system design, control approach, and key results.

- **[Technion CRML Drone Project Report.pdf](./Technion%20CRML%20Drone%20Project%20Report.pdf)** – Detailed project report describing the theoretical background, system design, implementation, and results.

- **[Quad_Model_X.slx](./Quad_Model_X.slx)** – MATLAB/Simulink model of the quadrotor dynamics and control system.

- **[firmware-cf2-srr-xy-pi90.zip](./firmware-cf2-srr-xy-pi90.zip)** – Custom Crazyflie 2.0 firmware package implementing our flight controller.

- **[running_script_3.py](./running_script_3.py)** – Python script for executing autonomous flight missions, selecting the flight controller and positioning mode, monitoring telemetry, and recording flight logs.

## Main Project Features

- Quadrotor dynamic modeling and simulation.
- Custom flight controller implementation.
- Runtime selection between the original and custom flight controllers.
- Autonomous takeoff, forward flight, hovering, return, and landing.
- Lighthouse V2 positioning support (currently with limited reliability).
- Real-time telemetry and automatic flight data logging.
- Experimental flight testing using the Crazyflie 2.0 platform.

## Development Tools and Hardware

- MATLAB & Simulink
- Python
- Embedded C
- Crazyflie 2.0
- Crazyradio PA
- Lighthouse V2

---

Developed at the Technion – Israel Institute of Technology.
