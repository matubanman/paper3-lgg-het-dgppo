# Experimental protocol for the revised controller

## Primary benchmark

The primary development benchmark uses one leader and six followers in an open
unknown region. Followers start at scattered stationary positions. The leader
traverses a closed coverage polyline and then follows its reverse to the
recovery location. Each follower uses only its own state and noisy local
range-bearing observations.

## Primary comparison

The complete controller uses the smooth LoS-Gabriel graph, graph-weighted
network transport, and local LOS realization. The transport-only comparator
uses the same local sensing and transport law while omitting the LOS realization.
Both controllers use the same leader path, dynamics, sampling, noise, and
initial states.

## Metrics

- all followers discovered and maximum discovery time
- physical LOS graph connectivity during the return phase
- Smooth LoS-Gabriel graph connectivity during the return phase
- minimum LOS segment clearance
- minimum obstacle clearance
- maximum network diameter, which is descriptive and does not encode a desired
  formation
- percentage of samples with a feasible local constrained command
- maximum constraint residual

## Current development result

The primary result file `results/connectivity_open_20seeds.csv` contains twenty
fixed-seed runs with \(\Delta t=0.10\) s, a 45 s coverage phase, and a 90 s
total horizon. The complete controller retained 100% return-phase physical and
LoS-Gabriel connectivity in all twenty runs. The transport-only comparator
retained 48.11% mean return-phase physical connectivity, with a 36.80
percentage-point sample standard deviation. These numbers remain simulation
evidence and should be reproduced after the final simulator calibration.

The earlier `results/connectivity_open_3seeds.csv` file is retained as a
development smoke test and is not the primary statistical summary.

The sparse obstacle stress scene is recorded in
results/connectivity_obstacles_20seeds.csv, with the earlier three-seed file
retained as a smoke test. All twenty runs discovered six followers and
retained 100% return-phase physical and LoS-Gabriel connectivity. The minimum
obstacle clearance averaged 0.2188 m with a 0.0264 m sample standard deviation
and ranged from 0.109 m to 0.235 m. After subtracting the 0.10-m body radius and 0.04-m buffer, the body-clearance metric ranged from -0.031 m to 0.095 m. The local differential-drive realization
was feasible for 98.27% of samples on average, with a 1.06 percentage-point
sample standard deviation and a range of 95.44%--99.33%. The maximum
constraint residual was 0.659 simulator velocity units. These runs support
obstacle-clearance and connectivity diagnostics, while the formal guarantee
remains conditional on local realization feasibility.
## Additional diagnostics and reporting boundary

The current evaluation includes the obstacle stress scene, a finite local-
observation noise sweep, a team-size sweep, temporary redundant-edge loss, and
an independently implemented binary hard-switch topology comparator. Any
sample in which the local constrained program is infeasible is reported as a
feasibility failure and is not treated as a safety certificate.
A four-level local-observation noise sweep is stored in
`results/connectivity_noise_sweep.csv`, with three seeds per level. The
complete controller retained 100% return-phase physical connectivity for all
levels. At the largest tested noise scale, the mean local realization
feasibility was 99.93% and the mean maximum residual was 0.00283 in simulator
velocity units. These results are robustness diagnostics, not a proof for
arbitrary noise magnitudes.
A team-size sweep is stored in `results/connectivity_team_size_sweep.csv`,
covering two through six followers with three seeds per size. All tested sizes
retained 100% return-phase physical connectivity and 100% local realization
feasibility. The maximum discovery time increased from 0 s for two followers
to 31.9 s for six followers in this particular coverage path. This is a
scenario-specific scalability diagnostic and does not establish a bound for
arbitrary team sizes.
An independent binary hard-switch LoS-Gabriel comparator is implemented through
the `topology="hard"` option in src/connectivity_retrieval_sim.py. It uses
the same local witness geometry and controller realization, while replacing
the C1 edge weight with a binary release rule. It is reserved for the final
topology-switching ablation and is not the transport-only baseline.
The topology-switching ablation records edge changes in
`results/connectivity_topology_switch_counts.csv`. Across three seeds, the
smooth rule produced a mean of 91.0 time samples with a topology change and
149.0 switched-edge transitions. The hard binary rule produced 257.7 changed
samples and 578.0 switched-edge transitions. These counts are descriptive
evidence for reduced chattering in this scenario, not a general theorem about
all switching signals.
