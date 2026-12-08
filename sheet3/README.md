# Tutorial 3 – Local Sampling and Anti-Agents
Collective Robotics

This zip file contains the implementation of the two tasks required in Tutorial 3:
Buffon’s Needle simulation and swarm aggregation with anti-agents.


## Task 1 – Buffon’s Needle

A Monte Carlo simulation of Buffon’s needle experiment is implemented using the reduced 1D formulation described in the assignment.  
The needle length is b = 0.7 and the distance between parallel lines is s = 1.

The task includes:
- Estimation of the intersection probability P
- Estimation of π using π = 2b / (sP)
- Analysis of the standard deviation of the estimator for increasing numbers of trials
- Construction of 95% binomial confidence intervals
- Empirical evaluation of the confidence interval coverage

### Run
From the project root directory:
```bash
python3 buffon_needles.py
```

## Task 2 – Anti-agents in swarm aggregation

A swarm aggregation scenario without objects is implemented, where robots move in a 2D environment and form clusters based on local neighborhood interactions.
A fraction of the robots act as anti-agents and locally instruct aggregated robots to leave clusters, with the leave behavior depending on cluster and neighborhood size.

The task includes:

- Simulation of swarm aggregation with homogeneous and heterogeneous agents
- Introduction of anti-agents with cluster-disruption behavior
- Evaluation of aggregation performance for different anti-agent percentages
- Measurement of performance as the largest cluster size after a fixed simulation time
- Statistical analysis through repeated simulation runs

### Run
From the project root directory:
```bash
python3 anti_aggregation.py
```

