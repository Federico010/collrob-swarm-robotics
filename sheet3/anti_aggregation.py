import os
import math
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# Task 2: Anti-agents in swarm aggregation

# This script implements a swarm aggregation model with a minority of anti-agents.
# Anti-agents locally instruct aggregated robots to leave clusters, with a leave
# probability depending on cluster size and neighborhood density.

seed = 42
rng = np.random.default_rng(seed)

OUTPUT_DIR = os.path.dirname(os.path.abspath(__file__))

# Tunable parameters
WORLD_SIZE = 10.0 # square [0, WORLD_SIZE) x [0, WORLD_SIZE)
N_ROBOTS = 60 # total robots
DT = 1.0 # discrete-time step
STEPS = 600 # simulation length

R_NEIGH = 1 # neighbor radius
AGG_THRESH = 4 # if a robot sees >= this many neighbors -> considered aggregated
P_STICK = 0.92 # prob to stay/slow when aggregated
SPEED_FREE = 0.12 # random-walk speed for non-aggregated robots
SPEED_STICKY = 0.03 # speed when aggregated

K0 = 7 # cluster size threshold where anti-agents start to be effective
LEAVE_BASE = 0.01 # small baseline probability for anti-agents
LEAVE_MAX = 0.35 # leave max probability for anti-agents
LEAVE_COOLDOWN = 6 # steps a robot remains in "leave mode" after being told to leave

# Parameters for (c)
ANTI_PERCENTAGES = [0.0, 0.01, 0.02, 0.03, 0.05, 0.06, 0.08, 0.10] # fraction of anti-agents
REPETITIONS = 40


# Useful to create a world with periodic boundary conditions
def torus_delta(a, b, L):
    """Shortest signed delta from a to b on a 1D torus of size L."""
    d = b - a
    d = (d + L/2) % L - L/2
    return d

def torus_dist(p, q, L):
    dx = torus_delta(p[0], q[0], L)
    dy = torus_delta(p[1], q[1], L)
    return math.hypot(dx, dy)


# Create proximity graph between robots and find connections
def connected_components(positions, L, r):
    """
    Returns connected components of the proximity graph.
    An edge exists if the torus distance is <= r.
    """
    N = positions.shape[0]
    visited = np.zeros(N, dtype=bool)
    comps = []

    for i in range(N): # for each robot
        if visited[i]:
            continue
        stack = [i]
        visited[i] = True
        comp = [i]
        while stack: # DFS
            u = stack.pop() 
            pu = positions[u]
            for v in range(N): 
                if visited[v]:
                    continue
                if torus_dist(pu, positions[v], L) <= r:
                    visited[v] = True
                    stack.append(v)
                    comp.append(v)
        comps.append(comp)
    return comps


# Simulation 
def run_simulation(anti_fraction, seed=None, return_trace=False, record_positions=False):
    """
    Runs one swarm aggregation simulation with a given fraction of anti-agents.
    """
    local_rng = np.random.default_rng(
        seed if seed is not None else rng.integers(1, 1_000_000_000)
    )

    N = N_ROBOTS
    n_anti = int(round(N * anti_fraction))
    anti_mask = np.zeros(N, dtype=bool)
    if n_anti > 0:
        anti_idx = local_rng.choice(N, size=n_anti, replace=False)
        anti_mask[anti_idx] = True

    # positions uniform random
    pos = local_rng.uniform(0, WORLD_SIZE, size=(N, 2))

    # leave timers
    leave_timer = np.zeros(N, dtype=int)

    # traces
    largest_trace = []
    positions_trace = [] if record_positions else None

    for t in range(STEPS):
        # compute neighborhood counts and aggregation status
        neigh_count = np.zeros(N, dtype=int)
        for i in range(N):
            for j in range(N):
                if i == j:
                    continue
                if torus_dist(pos[i], pos[j], WORLD_SIZE) <= R_NEIGH:
                    neigh_count[i] += 1

        aggregated = neigh_count >= AGG_THRESH

        # cluster detection
        comps = connected_components(pos, WORLD_SIZE, R_NEIGH)
        comp_sizes = np.array([len(c) for c in comps], dtype=int)
        largest = int(comp_sizes.max()) if len(comp_sizes) else 0
        largest_trace.append(largest)

        # map robot index to its cluster size
        cluster_size_of = np.zeros(N, dtype=int)
        for comp, size in zip(comps, comp_sizes):
            for idx in comp:
                cluster_size_of[idx] = size

        # anti agents performs leave instructions
        if n_anti > 0:
            anti_indices = np.where(anti_mask)[0]
            for a in anti_indices:
                pa = pos[a]
                candidates = []
                for j in range(N):
                    if j == a:
                        continue
                    if (torus_dist(pa, pos[j], WORLD_SIZE) <= R_NEIGH
                        and aggregated[j] and not anti_mask[j]):
                        candidates.append(j)

                if not candidates:
                    continue

                target = candidates[local_rng.integers(0, len(candidates))]
                k = cluster_size_of[target]
                local_density = neigh_count[target]

                # keep big clusters stable
                if k > 12:
                    continue

                # Small and sparse clusters should be broken, small and dense clusters should be preserved.
                ratio = k / (local_density + 1e-6)

                
                R0 = 2.0 # threshold ratio for leave probability
                x = (R0 - ratio) 

                sigmoid = 1.0 / (1.0 + math.exp(-x))
                p_leave = LEAVE_BASE + (LEAVE_MAX - LEAVE_BASE) * sigmoid # scaled leave probability


                if local_rng.random() < p_leave:
                    leave_timer[target] = LEAVE_COOLDOWN 

        # robot movement after leave instructions
        for i in range(N):
            if leave_timer[i] > 0:
                leave_timer[i] -= 1
                pi = pos[i]
                neighbors = []
                for j in range(N):
                    if i == j:
                        continue
                    if torus_dist(pi, pos[j], WORLD_SIZE) <= R_NEIGH:
                        neighbors.append(j)

                if neighbors: 
                    cx, cy = 0.0, 0.0
                    for j in neighbors: # compute centroid of neighbors
                        dx = torus_delta(pi[0], pos[j][0], WORLD_SIZE)
                        dy = torus_delta(pi[1], pos[j][1], WORLD_SIZE)
                        cx += dx
                        cy += dy
                    cx /= len(neighbors)
                    cy /= len(neighbors)

                    vx, vy = -cx, -cy
                    norm = math.hypot(vx, vy) + 1e-9
                    vx /= norm
                    vy /= norm

                    speed = SPEED_FREE * 1.4
                    angle = local_rng.uniform(-0.25, 0.25)
                    cos_a, sin_a = math.cos(angle), math.sin(angle)
                    rx = cos_a * vx - sin_a * vy
                    ry = sin_a * vx + cos_a * vy

                    pos[i, 0] = (pos[i, 0] + speed * rx * DT) % WORLD_SIZE
                    pos[i, 1] = (pos[i, 1] + speed * ry * DT) % WORLD_SIZE
                else:
                    ang = local_rng.uniform(0, 2*np.pi)
                    pos[i, 0] = (pos[i, 0] + SPEED_FREE * math.cos(ang) * DT) % WORLD_SIZE
                    pos[i, 1] = (pos[i, 1] + SPEED_FREE * math.sin(ang) * DT) % WORLD_SIZE
                continue

            if aggregated[i] and local_rng.random() < P_STICK: # stay/slow when aggregated
                ang = local_rng.uniform(0, 2*np.pi)
                pos[i, 0] = (pos[i, 0] + SPEED_STICKY * math.cos(ang) * DT) % WORLD_SIZE
                pos[i, 1] = (pos[i, 1] + SPEED_STICKY * math.sin(ang) * DT) % WORLD_SIZE
            else:
                ang = local_rng.uniform(0, 2*np.pi) # random walk
                pos[i, 0] = (pos[i, 0] + SPEED_FREE * math.cos(ang) * DT) % WORLD_SIZE
                pos[i, 1] = (pos[i, 1] + SPEED_FREE * math.sin(ang) * DT) % WORLD_SIZE

        if record_positions:
            positions_trace.append(pos.copy())

    final_largest = largest_trace[-1]

    if return_trace and record_positions:
        return (
            final_largest,
            np.array(largest_trace, dtype=int),
            np.array(positions_trace),
            anti_mask,
        )
    elif return_trace:
        return final_largest, np.array(largest_trace, dtype=int), anti_mask
    else:
        return final_largest


# Try various anti-agent % and measure performance
def run_experiments():
    means = []
    stds = []

    for p in ANTI_PERCENTAGES:
        results = []
        for rep in range(REPETITIONS):
            seed = int(rng.integers(1, 1_000_000_000))
            perf = run_simulation(p, seed=seed, return_trace=False)
            results.append(perf)
        results = np.array(results, dtype=float)
        means.append(results.mean())
        stds.append(results.std(ddof=1))

        print(f"Anti% ={100*p:5.1f}%, mean largest cluster={means[-1]:.2f}, std={stds[-1]:.2f}")

    means = np.array(means)
    stds = np.array(stds)
    return means, stds


def plot_results(means, stds):
    x = np.array(ANTI_PERCENTAGES) * 100.0

    plt.figure()
    plt.errorbar(x, means, yerr=stds, fmt='-o', capsize=4)
    plt.xlabel("Anti-agents (%)")
    plt.ylabel("Performance: largest cluster size at final time")
    plt.title(f"Anti-agents vs aggregation performance (N={N_ROBOTS}, steps={STEPS})")
    plt.grid(True)

    outpath = os.path.join(OUTPUT_DIR, "anti_agents_performance.png")
    plt.savefig(outpath, dpi=300, bbox_inches="tight")
    plt.close()
    print(f"Saved plot: {outpath}")


def visualize_one_run(anti_fraction=0.05, save_gif=True):
    """
    Creates an animation of one swarm run.
    Anti-agents are shown in red, normal agents in blue.
    """
    trace, positions, anti_mask = run_simulation(
        anti_fraction,
        seed=123,
        return_trace=True,
        record_positions=True
    )

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(0, WORLD_SIZE)
    ax.set_ylim(0, WORLD_SIZE)
    ax.set_aspect("equal")
    ax.set_title(f"Swarm aggregation (anti={anti_fraction*100:.1f}%)")

    # scatter plots
    normal_scatter = ax.scatter([], [], s=40, c="tab:blue", label="Normal agents")
    anti_scatter = ax.scatter([], [], s=40, c="tab:red", label="Anti-agents")

    text = ax.text(0.02, 0.95, "", transform=ax.transAxes)

    ax.legend(loc="lower right")

    def init(): # initialize animation
        normal_scatter.set_offsets(np.empty((0, 2)))
        anti_scatter.set_offsets(np.empty((0, 2)))
        text.set_text("")
        return normal_scatter, anti_scatter, text

    def update(frame): # update for each frame
        pos = positions[frame]
        normal_scatter.set_offsets(pos[~anti_mask])
        anti_scatter.set_offsets(pos[anti_mask])
        text.set_text(f"t = {frame}, largest cluster = {trace[frame]}")
        return normal_scatter, anti_scatter, text

    ani = animation.FuncAnimation(
        fig,
        update,
        frames=len(positions),
        init_func=init,
        interval=40,
        blit=True
    )

    if save_gif:
        outpath = os.path.join(OUTPUT_DIR,f"swarm_anti_{int(anti_fraction*100)}.gif")
        ani.save(outpath, writer="pillow", fps=25)
        print(f"Saved animation: {outpath}")

    plt.close()

# Main

if __name__ == "__main__":
    means, stds = run_experiments()
    plot_results(means, stds)

    visualize_one_run(anti_fraction=0.05)

# We observe a slight improvement for low percentages (≈5–6%), 
# while higher fractions deteriorate aggregation, in line with the non-monotonic effect 
# reported in the literature. However, the effect is parameter-sensitive and not always reproducible.