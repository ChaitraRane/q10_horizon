# Q10 — Prediction horizon study

The prediction was recorded before the first sweep: shortening the horizon may cause premature approach to the wall and loss of feasibility because torque influences the tip position through acceleration. This project preserves the exact Q9 nonlinear model, cost, torque limits, RK4 prediction (five 10 ms substeps per 50 ms control period), and 1 mm prediction clearance buffer. The plant is independently integrated using RK45 (maximum step 1 ms), and stationary-coordinate extrema are refined with root finding.

## Setup

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

For headless numerical simulation, install `requirements-headless.txt` instead. Windows activation: `.venv\Scripts\activate`.

## Run and display

```bash
# Original Q9 initialization: linear interpolation toward target, then shifted warm starts.
python run_q10.py
# Controlled comparison: identical feasible six-step initial plan prefix for each N.
python run_q10.py --seed-N 6 --max-N 5
# Re-run the smallest successful seeded horizon; show results.
python run_q10.py --N 4 --seed-N 6 --show
# Re-run the horizon immediately below it.
python run_q10.py --N 3 --seed-N 6 --show
# Offline diagnostic at the failed state (multistart local optimization).
python diagnose.py
# Replay the successful arm motion using saved data, without re-optimizing.
python replay.py --results results_seeded/N04 --gui --speed 0.2
# Display the result plots.
python replay.py --results results_seeded/N04 --show
# Replay the failed run, which stops after 0.05 s.
python replay.py --results results_seeded/N03 --gui --speed 0.2
# Generate an animated solid-body front elevation.
python replay.py --results results_seeded/N04 --gif
```

The six-step seed is obtained once before each sweep, not used as the online controller horizon. Each controller uses its own N for all receding-horizon optimizations. Subsequent guesses are shifted as in Q9. The baseline stops at the first successful N, having tested every smaller positive integer. No fallback torque is applied after optimization failure. Success requires all 80 optimizations over 4 s, numerical constraint satisfaction, terminal tip error <= 1 mm, and joint speed norm <= 0.01 rad/s. These numerical tolerances are explicitly chosen for this experiment.

## Results

| N | Horizon (s) | Original initialization | Common initial-plan prefix |
|---|---:|---|---|
| 1 | 0.05 | failure at 0.10 s | failure at 0.10 s |
| 2 | 0.10 | failure at 0.10 s | failure at 0.10 s |
| 3 | 0.15 | failure at 0.05 s | failure at 0.05 s |
| 4 | 0.20 | initial solver failure | success |
| 5 | 0.25 | initial solver failure | not needed |
| 6 | 0.30 | success | seed source |

The smallest successful tested horizon is N=4 with the common feasible seed; with the original Q9 initialization it is N=6. This is not a global lower bound across all nonlinear solvers, initial guesses, costs, and terminal constraints. A feasible N=6 plan contains feasible N=4 and N=5 prefixes, so their original initial solver failures are local numerical failures, not physical infeasibility certificates.

### N=4 success (seeded)

![Successful N=4](results_seeded/N04/q10.png)

Minimum tip x = -0.299013291 m (0.986709 mm clearance), minimum elbow x = -0.103813060 m, minimum tip y = 0.120008850 m, minimum elbow y = 0.457770141 m. Terminal tip error = 0.0104684 mm, joint velocity norm = 0.0000694501 rad/s. Applied torques remain within limits. No detected intersample constraint violation.

### N=3 failure (seeded)

![Failed N=3](results_seeded/N03/q10.png)

At the end of the initial 0.15 s prediction, the tip is only 1 mm from the wall and still moving toward it at 1.40023 m/s. After applying the first input (shoulder -7 Nm, elbow +3.46321 Nm), the next optimization at 0.05 s reports `Infeasible_Problem_Detected`; actual clearance at the stop is 0.189296 m. Offline max-min clearance optimization at that state returns -0.0333174 m from 15 initial guesses, supporting a loss of braking feasibility but not proving global infeasibility. No actual post-stop collision is claimed. This relates to Q8: torque enters the second derivative of wall clearance, so position-only feasibility over a short horizon need not preserve enough braking distance.

All individual four-panel plots, saved trajectories, torques and metrics are under `results/` and `results_seeded/`. The N=4/5 original runs stop before applying any input; their plots show only initial state and no torques. PyBullet is a visual replay of the exact mathematical plant, not an independent contact dynamics simulation. Cosmetic solid bodies have nonzero thickness; clearance pertains to ideal link centerlines. PyBullet GUI was not executed in the development environment. Solver timing does not establish a hard real-time guarantee.
