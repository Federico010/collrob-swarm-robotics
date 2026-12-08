import numpy as np


def ring_distance(x1, x2, C):
    """
    Computes the distance between two points on a ring of length C.
    """
    d = abs(x1 - x2)
    return min(d, C - d)

def run_locust_simulation(N, C, v0, r, P_flip, T):
    """
    Runs one microscopic simulation of the locust model.
    """
    # Initialization
    positions = np.random.uniform(0, C, N)
    directions = np.random.choice([-1, 1], size=N)

    L_time = []

    for t in range(T):
        new_directions = directions.copy()

        for i in range(N):
            neighbors = []

            # Check which locusts are within interaction radius
            for j in range(N):
                if i != j:
                    if ring_distance(positions[i], positions[j], C) <= r:
                        neighbors.append(directions[j])

            # Align with majority of neighbors
            if len(neighbors) > 0:
                majority = np.sign(np.sum(neighbors))
                if majority != 0 and majority != directions[i]:
                    new_directions[i] = majority

            # Spontaneous direction change
            if np.random.rand() < P_flip:
                new_directions[i] *= -1

        # Updates
        directions = new_directions
        positions = (positions + directions * v0) % C
        L_time.append(np.sum(directions == -1)) # Count left-going locusts

    return np.array(L_time)

def get_delayed_value(t_idx, delay_steps, history, initial_value):
    """
    Returns delayed value for a time series.
    If the delay is negative, the initial value is used.
    """
    if t_idx - delay_steps >= 0:
        return history[t_idx - delay_steps]
    else:
        return initial_value