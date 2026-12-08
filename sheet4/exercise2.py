import numpy as np
import matplotlib.pyplot as plt
import os
from utils import get_delayed_value

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# Parameters

alpha_r = 0.6 # avoidance rate
alpha_p = 0.2 # puck finding rate
tau_a = 2.0 # avoidance delay
ns0 = 1.0 # initial searching robots
m0 = 1.0 # initial pucks
dt = 0.01 # time step
T = 50.0 # simulation time

time = np.arange(0, T + dt, dt) 
delay_steps = int(tau_a / dt)

# 2a)

# Initialization of the state variables
ns = np.zeros(len(time)) 
m = np.zeros(len(time))
ns[0] = ns0 # initial searching robots
m[0] = m0 # initial available pucks

# Euler integration

for t in range(len(time) - 1):
    ns_delay = get_delayed_value(t, delay_steps, ns, ns0)

    dns = (-alpha_r * ns[t] * (ns[t] + 1) + alpha_r * ns_delay * (ns_delay + 1))
    dm = -alpha_p * ns[t] * m[t]

    ns[t + 1] = ns[t] + dt * dns
    m[t + 1] = m[t] + dt * dm

plt.figure(figsize=(8, 4))
plt.plot(time, ns, label=r"$n_s(t)$")
plt.plot(time, m, label=r"$m(t)$")
plt.xlabel("Time")
plt.ylabel("Value")
plt.title("Rate equations with delay (searching and avoiding)")
plt.legend()
plt.grid(True)
plt.tight_layout()

plt.savefig(os.path.join(BASE_DIR, "2a_searching_avoiding.png"), dpi=300)
plt.close()


# 2b)

# Homing Parameters
tau_h = 15.0 # time in homing mode
delay_h_steps = int(tau_h / dt) # delay in timesteps
T = 160.0 # simulation time

time = np.arange(0, T + dt, dt)

def simulate_homing(reset=False):
    ns = np.zeros(len(time))
    nh = np.zeros(len(time))
    m  = np.zeros(len(time))
    F  = np.zeros(len(time))  # flow of robots into homing mode
    ns[0] = ns0
    nh[0] = 0.0
    m[0]  = m0

    for t in range(len(time) - 1):
        # Optional reset of pucks at t=80
        if reset and abs(time[t] - 80.0) < dt:
            m[t] = 0.5

        ns_delay = get_delayed_value(t, delay_steps, ns, ns0)
        F[t] = alpha_p * ns[t] * m[t] # current flow
        F_delay = get_delayed_value(t, delay_h_steps, F, 0.0) # delayed flow

        dns = (-alpha_r * ns[t] * (ns[t] + 1) + alpha_r * ns_delay * (ns_delay + 1) - F[t] + F_delay)
        dnh = F[t] - F_delay
        dm  = -F[t]

        # Euler updates
        ns[t + 1] = ns[t] + dt * dns
        nh[t + 1] = nh[t] + dt * dnh
        m[t + 1]  = m[t]  + dt * dm

        # Avoid negative values
        ns[t + 1] = max(ns[t + 1], 0.0)
        nh[t + 1] = max(nh[t + 1], 0.0)
        m[t + 1]  = max(m[t + 1], 0.0)

    F[-1] = alpha_p * ns[-1] * m[-1] # Last flow update
    return ns, nh, m

# 2b.1: extended model without reset
ns, nh, m = simulate_homing(reset=False)

plt.figure(figsize=(8, 4))
plt.plot(time, ns, label=r"$n_s(t)$")
plt.plot(time, nh, label=r"$n_h(t)$")
plt.plot(time, m,  label=r"$m(t)$")
plt.xlabel("Time")
plt.ylabel("Value")
plt.title("Rate equations with homing (no reset)")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.savefig(os.path.join(BASE_DIR, "2b_homing_no_reset.png"), dpi=300)
plt.close()

# 2b.2: extended model with reset
ns, nh, m = simulate_homing(reset=True)

plt.figure(figsize=(8, 4))
plt.plot(time, ns, label=r"$n_s(t)$")
plt.plot(time, nh, label=r"$n_h(t)$")
plt.plot(time, m,  label=r"$m(t)$")
plt.xlabel("Time")
plt.ylabel("Value")
plt.title("Rate equations with homing (reset at t = 80)")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.savefig(os.path.join(BASE_DIR, "2b_homing_reset.png"), dpi=300)
plt.close()
