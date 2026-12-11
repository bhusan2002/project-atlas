# PROJECT ATLAS — LEVEL 4
## Integrated Robotic Welding System


## Problem Statement

You are part of an automation engineering team tasked with developing an industrial robotic welding system consisting of a FANUC robot with an R-30iB Plus controller, a Raspberry Pi, a PLC-controlled motorized linear track on which the robot is mounted, and a Migatronic Sigma welding machine with an Anybus etehrnet/IP adapter.

The system must allow an engineer to operate the entire workcell from a single command-line interface (CLI) running on the Raspberry Pi. The PLC retains control of the track, and the robot retains its own motion controller.

Your challenge is to study the provided manufacturer documentation, identify the available robot and welding control mechanisms, design the electrical and communication architecture, and develop a unified control abstraction. Demonstrate how high-level commands such as `movel()`, `movej()`, `move_track()` and `weld()` and all otehr controls which are in teh robot are translated into device-specific commands and feedback to perform a complete welding operation.

AI tools, documentation, internet resources and simulation frameworks are permitted.

## Task 1 — Documentation and Capability Discovery


You have been provided with the technical documentation of the FANUC robot and Migatronic welding machine.

Study the documentation and determine how these devices can be integrated, controlled and operated within the proposed automation system.

Identify the capabilities that can be utilized in your design and investigate any requirements or limitations that may influence your implementation.

You are expected to independently determine what information is relevant to solving the problem and justify your findings using the provided documentation.

Expected outcome: A technically justified understanding of the devices, their capabilities and how they can be utilized in your proposed system.

## Task 2 — Electrical and Communication Architecture

Draw on paper how all the hardwares .  Identify protocols, interfaces, signal directions, required hardware, electrical compatibility, feedback and control ownership for that robot according to the supported protocol. Explain how the system coordinates track positioning, robot movement and welding. Briefly sketch one alternative architecture and justify the trade-offs.

## Task 3 — Unified Control Abstraction and Pseudocode

Design on paper a common interface that exposes the relevant documented robot and welder capabilities and the PLC track controls. Define operation names, inputs, outputs, units, coordinate frames, device adapters, supported/unsupported operations and failure handling. Show how at least two documented robot control methods could be accommodated without rewriting application logic. Write pseudocode for the command-to-device-to-feedback flow and for a complete weld cycle. Design a CLI around your abstraction.

According to yours thinking add what other things should be their to design the system.

## Task 4 — Build and Demonstrate the System

Build a small runnable CLI and mock/simulation with the hardare.

From the CLI, demonstrate one complete simulated welding cycle: initialize the devices, position the track at Station A, verify arrival, approach the seam with the robot, configure a simulated welding recipe, coordinate simulated arc/process feedback with linear seam motion, finish the process, verify completion, retract the arm and move to Station B. Track travel and arm welding motion must be sequential in the baseline.


## Task 5 — Engineering Conclusion

Demonstrate your work and explain the supported control mechanisms, architecture and abstraction, one complete command and feedback trace, fault response, limitations and what would be needed for real hardware deployment. Distinguish documented capabilities, assumptions, implemented functions and tested behaviour.


## Final Submission

Hand-drawn architecture and representative circuit, capability inventory with references, control abstraction and pseudocode, runnable CLI prototype with simulation and command/feedback traces, and engineering conclusion.

The CLI demonstration is required for full completion; advanced graphical simulation and implementation of every documented operation are optional. If unable to complete every stage, demonstrate meaningful validated progress and explain the remaining challenges. All work is conceptual or simulation-based. AI-generated designs must be understood and defended by the candidate.
