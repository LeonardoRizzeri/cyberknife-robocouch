# CyberKnife and RoboCouch motion simulation

University of Padua · Medical Robotics · Group 26

The simulation moves a robotic couch and computes how a six-axis arm must move to keep its beam pointed at a target attached to the couch. It models rigid-body motion, without radiation dose or clinical validation.

[Watch the approach](results/Video_Robocouch_CyberKnife.mp4) · [Watch target tracking](results/videoFollow_cyber_to_couch.mp4)

## Motion and geometry

1. **Position the couch.** The couch base defines the world frame. The arm base sits 6,500 mm along the world x-axis. A cubic time law brings the couch to its final joint configuration in two seconds with zero endpoint velocities.
2. **Approach the target.** The target is at (0, 1600, 100) mm in couch frame 6. The desired tool pose uses a beam distance of 800 mm, azimuth of 0° and elevation of 45°. The arm passes through a waypoint before reaching that pose.
3. **Track the moving couch.** At each step, the script transforms the desired tool pose from the couch frame to the world frame and solves the arm inverse kinematics again.

## Run in MATLAB

Place your authorized copies of Cyber.mat and Couch.mat beside main.m. The course geometry files are excluded from this public repository.

Open this directory as the MATLAB working folder and run `main`. Use a MATLAB installation with graphics, exportgraphics and MPEG-4 VideoWriter support. The script clears the workspace, closes figures and writes two videos and two joint plots to the working folder. The original outputs below are stored separately under `results/`.

| File | Role |
| --- | --- |
| main.m | Final group script, originally main_gruppo26.m |
| fwdkinCouch.m, fwdkinCyber.m | Forward kinematics and link frames |
| invkinCyber.m, invT.m | Arm inverse kinematics and rigid transform inversion |
| transDH.m, transP.m, transX.m, transY.m, transZ.m | Modified DH transforms, translation and rotation |
| disframe.m, Raggio.m | Reference frames and beam rendering |
| transC.m, transE.m | Additional rotation conventions supplied with the project |

## Joint trajectories

The first couch joint is prismatic (mm). The remaining couch joints and all six arm joints are revolute (degrees).

![RoboCouch joint trajectories](results/Grafici_Andamento_Giunti_Couch.jpg)

![CyberKnife joint trajectories](results/Grafici_Andamento_Giunti_Cyber.jpg)
