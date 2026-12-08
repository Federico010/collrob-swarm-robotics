import numpy as np
import matplotlib.pyplot as plt
import os

# Task 1: Buffon's needle

# Monte Carlo simulation of Buffon's needle experiment for b = 0.7 and s = 1.
# The reduced 1D formulation is used, as described in the assignment.

# Parameters
b = 0.7 # needle length
s = 1.0 # distance between parallel lines
P_true = 2 * b / (s * np.pi) # theoretical intersection probability from Buffon's formula

rng = np.random.default_rng()

# Directory where this script is located
OUTPUT_DIR = os.path.dirname(os.path.abspath(__file__))

# Buffon's needle 
def buffon_experiment(n):
    """
    Perform one Buffon's needle experiment with n trials using the reduced
    formulation: d = U(0, s/2), theta = U(0, pi/2).
    """
    d = rng.uniform(0, s / 2, n)
    theta = rng.uniform(0, np.pi / 2, n)
    hits = (b / 2) * np.sin(theta) >= d
    return np.mean(hits)


# Estimate P and pi
def part_a():
    n = 100000
    P_hat = buffon_experiment(n)
    pi_hat = 2 * b / (s * P_hat)

    print("Part (a) Results:")
    print(f"Estimated P = {P_hat:.6f}")
    print(f"Estimated pi = {pi_hat:.6f}")
    print(f"True pi = {np.pi:.6f}")
    print()
# The estimated value of π converges to the true value as expected, validating the simulator.

# Standard deviation vs n
def part_b():
    n_values = np.arange(10, 1001, 10)
    std_values = []
    repetitions = 10_000

    for n in n_values:
        P_hats = []
        for _ in range(repetitions):
            P_hats.append(buffon_experiment(n))
        std_values.append(np.std(P_hats))

    plt.figure()
    plt.plot(n_values, std_values)
    plt.xlabel("Trials (n)")
    plt.ylabel("Standard deviation of \hat{P}")
    plt.title("Standard deviation vs Trials")
    plt.grid(True)

    plt.savefig(os.path.join(OUTPUT_DIR, "part_b.png"), dpi=300, bbox_inches="tight")
    plt.close()


# Probability estimate with CI
def part_c():
    max_n = 100
    P_hats, ci_low, ci_high = [], [], []
    hits = 0

    for n in range(1, max_n + 1):
        d = rng.uniform(0, s / 2)
        theta = rng.uniform(0, np.pi / 2)

        if (b / 2) * np.sin(theta) >= d:
            hits += 1

        P_hat = hits / n
        P_hats.append(P_hat)

        # 95% binomial proportion confidence interval (normal approximation)
        delta = 1.96 * np.sqrt(P_hat * (1 - P_hat) / n) if n > 1 else 0
        ci_low.append(P_hat - delta)
        ci_high.append(P_hat + delta)

    plt.figure()
    plt.plot(range(1, max_n + 1), P_hats, label="Estimated \hat{P}")
    plt.fill_between(range(1, max_n + 1), ci_low, ci_high, alpha=0.3,
                     label="95% Confidence Interval")
    plt.axhline(P_true, linestyle="--", color="black", label="True P")
    plt.xlabel("Trials (n)")
    plt.ylabel("Probability")
    plt.title("Probability estimate with 95% CI")
    plt.legend()
    plt.grid(True)

    plt.savefig(os.path.join(OUTPUT_DIR, "part_c.png"),dpi=300, bbox_inches="tight")
    plt.close()


# CI coverage test
def part_d():
    n_values = np.arange(10, 1001, 10)
    repetitions = 5000
    outside_ratios = []

    for n in n_values:
        outside = 0
        for _ in range(repetitions):
            P_hat = buffon_experiment(n)
            delta = 1.96 * np.sqrt(P_hat * (1 - P_hat) / n)
            if not (P_hat - delta <= P_true <= P_hat + delta):
                outside += 1
        outside_ratios.append(outside / repetitions)

    plt.figure()
    plt.plot(n_values, outside_ratios)
    plt.axhline(0.05, linestyle="--", color="black", label="Expected 5%")
    plt.xlabel("Trials (n)")
    plt.ylabel("Ratio outside CI")
    plt.title("Coverage of 95% Confidence Interval")
    plt.legend()
    plt.grid(True)

    plt.savefig(os.path.join(OUTPUT_DIR, "part_d.png"),dpi=300, bbox_inches="tight")
    plt.close()

    # From the plot we observe that for small numbers of trials the empirical ratio of confidence intervals 
    # not containing the true probability deviates from the expected 5%. 
    # As the number of trials increases, this ratio stabilizes around 5%, indicating that 
    # the normal approximation-based confidence interval becomes reliable in the large-sample regime.

if __name__ == "__main__":
    part_a()
    part_b()
    part_c()
    part_d()
