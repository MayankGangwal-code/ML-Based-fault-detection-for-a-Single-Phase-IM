# Machine Learning-Based Fault Detection and Classification for a Single-Phase Induction Motor

## Overview
This project focuses on fault detection and classification in a single-phase induction motor using a MATLAB-based simulation approach.

The project includes motor modelling, dynamic simulation, and generated output data to study motor behaviour under different operating conditions.

## Objectives
- Develop a simulation model of a single-phase induction motor.
- Study motor dynamic behaviour.
- Analyse motor operating conditions.
- Support fault detection and classification through simulation-based analysis.

## Technologies Used
- MATLAB
- Simulink
- Machine Learning (project scope)

## Project Structure

```text
├── Output/
├── build_sp_motor_model.m
├── run_sp_digital_twin.m
├── sp_motor_dynamics.m
├── sp_motor_params.m
└── sp_motor_sfun.m
```

## Files Description
- `build_sp_motor_model.m` – Builds the motor simulation model.
- `run_sp_digital_twin.m` – Runs the digital-twin simulation.
- `sp_motor_dynamics.m` – Contains motor dynamic model functionality.
- `sp_motor_params.m` – Defines motor parameters.
- `sp_motor_sfun.m` – MATLAB S-function implementation.
- `Output/` – Contains generated project outputs.

## How to Run
1. Clone or download this repository.
2. Open MATLAB.
3. Navigate to the project directory.
4. Run the model-building script:
   `build_sp_motor_model`
5. Run the simulation:
   `run_sp_digital_twin`

**Note:** Ensure MATLAB and any required Simulink toolboxes are installed.

## Applications
- Induction motor condition monitoring.
- Simulation-based fault analysis.
- Motor performance and behaviour analysis.

## Author
Mayank Gangwal

[GitHub Profile](https://github.com/MayankGangwal-code)
