import numpy as np
import matplotlib.pyplot as plt
from tqdm import tqdm
from utils import run_locust_simulation, ring_distance
import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# Parameters

N = 20 # number of locusts
C = 1.0 # circumference of the ring
v0 = 0.001 # speed magnitude
r = 0.045 # perception range
P_flip = 0.015 # spontaneous flip probability
T = 500 # number of time steps

#1a)
# Run a single microscopic simulation
L_time = run_locust_simulation(N, C, v0, r, P_flip, T)

plt.figure(figsize=(8, 4))
plt.plot(L_time)
plt.xlabel("Time step")
plt.ylabel("Number of left-going locusts L(t)")
plt.title("Microscopic simulation")
plt.grid(True)
plt.tight_layout()

plt.savefig(os.path.join(BASE_DIR, "1a_microscopic_L.png"), dpi=300)
plt.close()


# 1b)
# We run the microscopic simulation many times in order to observe
# how the number of left-going locusts L changes from one time step
# to the next. For each transition, we count how often
# it occurs and store the result in the matrix A.

num_runs = 1000

A = np.zeros((N + 1, N + 1), dtype=int)

for _ in tqdm(range(num_runs), desc="Running microscopic simulations"):
    L_time = run_locust_simulation(N, C, v0, r, P_flip, T)

    for t in range(len(L_time) - 1):
        Lt = L_time[t]
        Lt1 = L_time[t + 1]
        A[Lt, Lt1] += 1

plt.figure(figsize=(6, 5))
plt.imshow(A, origin="lower", cmap="viridis")
plt.colorbar(label="Counts")
plt.xlabel(r"$L_{t+1}$")
plt.ylabel(r"$L_t$")
plt.title("Transition histogram $L_t \\to L_{t+1}$")
plt.tight_layout()

plt.savefig(os.path.join(BASE_DIR, "1b_transition_histogram.png"), dpi=300)
plt.close()

# 1c)
# We normalize the transition counts to obtain transition probabilities.

M = np.sum(A, axis=1) # times system is observed in state L = i


P = np.zeros_like(A, dtype=float)

for i in range(N + 1):
    if M[i] > 0:
        P[i, :] = A[i, :] / M[i]

T_red = 500
L_red = np.zeros(T_red, dtype=int)

L_red[0] = N // 2

for t in range(T_red - 1):
    current_L = L_red[t]
    L_red[t + 1] = np.random.choice(
        np.arange(N + 1),
        p=P[current_L]
    )

plt.figure(figsize=(8, 4))
plt.plot(L_red, lw=2)
plt.xlabel("Time step")
plt.ylabel("Number of left-going locusts L(t)")
plt.title("Reduced model (Markov chain on L)")
plt.grid(True)
plt.tight_layout()

plt.savefig(os.path.join(BASE_DIR, "1c_reduced_model.png"), dpi=300)
plt.close()


# The reduced Markov model reproduces the main macroscopic behavior
# observed in the microscopic simulation, in particular the tendency
# to reach polarized states where most locusts move in the same direction.
# By reducing the system to a single variable, spatial details are lost,
# but the overall dynamics of the number of left-going locusts L(t)
# are still well captured by the transition probabilities obtained
# from the microscopic simulations.
