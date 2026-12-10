# Senior-Design-Gantry-System

Automated mechanical gantry system built for the COMP 490/491 senior design class at CSUN (Fall 2026).

**Team:** Jael, Tex, Imprezz, Lance, Ricardo

## The idea

Moving heavy objects is hard and unsafe for one person, especially in small workspaces where industrial equipment doesn't fit. Our gantry is an expandable track system sized to the user's space. It moves a load on powered X and Y axes, either automatically or by manual commands, and takes interchangeable attachments for different tasks.

- **Who it's for:** hobbyists and small businesses or workshops.
- **How it's different:** existing gantries still need physical effort, move along one axis only, or are too specialized and too large for a small space. Ours gives powered X-Y movement on a multi-purpose platform.

## Core features

| Area | What it does |
|---|---|
| **Routing / movement** | Homes to a known starting position, accepts a target in workspace coordinates, plans a route around blocked areas, and moves there with smooth acceleration and deceleration. Refuses targets outside the workspace and any move before homing. |
| **Safety** | Limit switches at the ends of each axis, an emergency stop, and status for ready, moving, stopped and fault. After any stop or power loss, the system must find its position again before moving. |
| **Attachments** | One attachment for now (a hook), on a standardized mount so other attachments can be added later. |

Later goals include multiple attachments, scheduled tasks, obstacle detection, sway correction and saved routes.

## How it works

1. **Path planning:** the workspace is a grid with blocked cells. **A\*** search with the **Manhattan distance** heuristic finds the shortest route, moving one cell at a time along X or Y (no diagonals), which matches a gantry whose motors each drive one axis.
2. **Validation:** a move is rejected if the system isn't homed, the target is out of bounds or blocked, or no route exists.
3. **Motion:** the route is sent to the controller, which drives the stepper motors with smooth (S-curve) acceleration and checks limit switches and the E-stop as it goes.


## Status

- **Done:** project proposal, product vision and core feature list; A* path planning (Sprint 1); ESP32 breadboard prototype; browser route planner.
- **In progress:** moving from the breadboard prototype to a better version

## Video
https://drive.google.com/file/d/1ReHqhZsHpk1jFC8sqFVXUsaeGAIK-nU6/view?usp=sharing 