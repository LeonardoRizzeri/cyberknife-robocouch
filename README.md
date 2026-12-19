# CyberKnife and RoboCouch motion simulation

Medical robotics group project · University of Padua · Group 26

The MATLAB simulation coordinates a treatment arm and a moving couch. The goal is to preserve the geometric relationship between the beam and a target attached to the couch during motion.

## Walkthrough

- Load Denavit–Hartenberg parameters and link geometry for both mechanisms.
- Compute the couch pose and express the target in world coordinates.
- Construct the desired tool orientation and offset, solve the arm inverse kinematics and plan the approach through an intermediate pose.
- Inspect joint trajectories and animate target tracking while the couch moves.

## Reproducing the simulation

This repository contains the main simulation script. It requires the original project assets Cyber.mat and Couch.mat in the working directory and the following MATLAB helpers on the path.

| Purpose | Functions |
| --- | --- |
| Direct kinematics | fwdkinCyber, fwdkinCouch |
| Inverse kinematics | invkinCyber |
| Homogeneous transformations | transP, transY, transZ |
| Frame rendering | disframe |

Run main from the repository root in MATLAB with graphics and MPEG-4 VideoWriter support. Distances are in millimetres and angles in degrees. The script draws the robots and joint plots and writes approach and tracking videos. Use a clean working directory to avoid overwriting earlier exports.

The external helpers and geometry are not bundled. This academic simulation is not validated for clinical planning or robot control.
