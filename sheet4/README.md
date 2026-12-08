# Tutorial 4 – Dimension Reduction and Rate Equations  
Collective Robotics

This project contains the implementation of the two main tasks required in **Tutorial 4**, focusing on dimension reduction of swarm dynamics and delayed rate-equation models for collective robot behavior.

The implementation follows the specifications given in the assignment and includes simulations, numerical integration, and plotting of the results.

---

## Task 1 – Dimension Reduction of a Locust Swarm

A simulation of a locust swarm moving on a 1D ring is implemented.  
Each locust moves either left or right with constant speed and can change direction based on local neighborhood interactions or spontaneous switching.

The task includes:

- Simulation of a swarm of locusts on a ring with periodic boundary conditions  
- Tracking of the number of left-moving locusts over time  
- Dimension reduction of the high-dimensional swarm state to a 1D macroscopic variable  
- Construction of a transition histogram from repeated simulations  
- Estimation of transition probabilities between macroscopic states  
- Sampling and visualization of reduced-order dynamics  

### Files
- `exercise1.py` - Implementation of the locust swarm simulation and dimension reduction analysis  
- `utils.py` - Utility functions shared across exercises  

### Run
From the project root directory:
```bash
python3 exercise1.py
```

## Task 2 – Rate Equations with Delay and Homing

A macroscopic rate-equation model for swarm robots is implemented, describing transitions between **searching**, **avoiding**, and **homing** states.  
The model includes **time delays** and is solved numerically using forward Euler integration.

The task includes:

- Implementation of delayed rate equations for searching and avoiding robots  
- Numerical treatment of delay terms during early simulation times  
- Extension of the model with a homing state and delayed return to searching  
- Simulation of puck consumption dynamics  
- Comparison between scenarios with and without environmental reset  
- Visualization and interpretation of system behavior over time  

### Files
- `exercise2.py` - Implementation of delayed rate equations and homing model  
- `utils.py` - Helper functions for handling delayed values  

### Run
From the project root directory:
```bash
python3 exercise2.py
```