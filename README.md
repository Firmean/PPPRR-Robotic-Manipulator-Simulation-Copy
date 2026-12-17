5-DOF Robotic Manipulator Simulation & Trajectory Planning

A MATLAB-based simulation and trajectory-planning project involving a five-degree-of-freedom (5-DOF) PPPRR robotic manipulator using the ARTE robotics toolbox.

Project Overview

This project focuses on modelling, analysing, and simulating a 5-DOF robotic manipulator designed for automated pick-and-place and assembly operations.

The manipulator uses a PPPRR configuration, consisting of three prismatic joints and two revolute joints. The project explores robot kinematics, end-effector positioning, Jacobian calculations, trajectory generation, and motion constraint validation.

The simulation also demonstrates an automated assembly process involving the placement of washers and nuts onto four designated bolts.

Key Features

Robotic Manipulator Modelling: Modelled a 5-DOF PPPRR robotic manipulator using MATLAB and the ARTE robotics toolbox.

Forward Kinematics: Calculated homogeneous transformation matrices to determine end-effector position and orientation.

Jacobian Analysis: Computed Jacobian matrices for different robot configurations, including nut pick-up and placement positions.

Robot Configuration Analysis: Evaluated four different joint configurations and visualised the tool-tip coordinate frames.

Trajectory Planning: Implemented fifth-order polynomial trajectory interpolation for smooth robotic motion.

Motion Constraint Validation: Evaluated joint positions, velocities, accelerations, and joint-limit constraints.

Automated Pick-and-Place: Simulated the movement of a nut from a feeder to a designated bolt.

Assembly Simulation: Simulated the placement of four washers and four nuts onto four bolts, including a tightening motion.

Technologies & Tools

Technology

Application

MATLAB

Programming and simulation

ARTE Robotics Toolbox

Robot modelling and visualisation

Robotics Kinematics

Forward kinematics and Jacobian analysis

Fifth-Order Polynomial

Trajectory planning

STL Models

Robot workcell and component visualisation

Robot Configuration

Manipulator Type: PPPRR (5-DOF)

Joint 1: Prismatic

Joint 2: Prismatic

Joint 3: Prismatic

Joint 4: Revolute

Joint 5: Revolute

Project Tasks

Task

Description

Task 5

PPPRR robotic manipulator modelling and workcell initialisation

Task 6

Robot configuration and forward kinematics

Task 7

Jacobian calculations for picking and placing operations

Task 8

Analysis and visualisation of four robot configurations

Task 9

Fifth-order polynomial trajectory planning for nut pick-and-place

Task 10

Joint velocity and acceleration analysis with constraint validation

Task 11

Automated assembly simulation involving four washers and four nuts

Trajectory Planning

A fifth-order polynomial interpolation function is used to generate smooth motion between predefined via points.

The interpolation is defined as:

[
s(u)=10u^3-15u^4+6u^5
]

where (u) is the normalised trajectory parameter.

The trajectory calculations include:

Joint positions

Joint velocities

Joint accelerations

Cartesian tool-tip positions

Motion duration based on velocity and acceleration limits

Assembly Simulation

The final simulation demonstrates an automated assembly sequence involving:

Four designated bolts arranged in a workcell.

Four washers positioned onto the bolts.

Four nuts positioned and tightened onto the bolts.

Robotic pick-up, transportation, insertion, release, and retraction operations.

Requirements

Before running the simulation, ensure that you have:

MATLAB installed.

The ARTE robotics toolbox.

The required robot and workcell STL model files, including environment.stl, washer.stl, and nut.stl.

The required robot model files used by the ARTE graphics functions.

How to Run

Clone or download this repository.

Install and configure the ARTE robotics toolbox.

Ensure the required STL and robot model files are available in the project directory.

Open test2.m in MATLAB.

Update the artePath variable near the beginning of the script to point to your local ARTE toolbox directory (the directory containing init_lib.m).

Run the script.

Important: The current MATLAB script contains a machine-specific Windows ARTE directory path. Update this path before running it on another computer.

Generated Outputs

The simulation generates visualisations and data files, including:

Robot configuration visualisations.

Task8_Configuration_*.png

Task9_Trajectory.png

Task10_Trajectory_Velocities.png

Task11_FinalAssembly.png

MATLAB .mat files containing trajectory and simulation results.

Author

Tanveer Ahmed and team

Computer Engineering | Robotics & Automation

GitHub: @Firmean

This project demonstrates practical applications of robotic kinematics, trajectory planning, motion analysis, and automated assembly simulation using MATLAB.
