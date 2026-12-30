# Paper 3: Radio-Silent Multi-Robot LOS Discovery & Retrieval / LGG-Het-DGPPO

Code, Gazebo 11 3-D ROS simulation stack, multi-seed analytical benchmark suite, and IEEE Transactions LaTeX manuscript sources for radio-silent multi-robot follower discovery and multi-hop line-of-sight (LOS) retrieval under asymmetric map information.

## Repository Structure

- [`los_connectivity_retrieval/`](los_connectivity_retrieval/) — Complete radio-silent multi-robot discovery & retrieval package:
  - [`from_scratch/`](los_connectivity_retrieval/from_scratch/) — Deterministic 2-D differential-drive simulator (`connectivity_retrieval_sim.py`), classical Artificial Potential Field LOS external baseline (`apf_los_baseline.py`), multi-seed benchmark runners (`Open` $n=20$, `Nonconvex Obstacles` $n=20$, `Mapped Office` $30\times 22\,\mathrm{m}$ $n=10$), team-size/noise/ablation suites, CSV/JSON statistical summaries, and IEEE vector figure generators.
  - [`gazebo_sim/`](los_connectivity_retrieval/gazebo_sim/) — ROS Noetic + Gazebo 11 3-D rigid-body & $360^\circ$ LiDAR closed-loop simulation workspace (`refined`, `apf_los`, and `legacy` modes across `office`, `aws_hospital`, `willowgarage_west`, `ward_clinic`, `turtlebot3_house`, `forest`, `ego_swarm_8`, etc., with configurable total robot count `num_robots`).
- [`paper3_retrieval/`](paper3_retrieval/) — Restructured IEEE Transactions manuscript (`main.tex`, `references.tex`, `main.pdf`, and `figure/*.pdf`) incorporating witness-relaxed Smooth LoS-Gabriel theory, full-rank offset-point 2-D CBF-QP realization, and multi-scene comparisons against `APF-LOS` and `transport_only`.
- [`los_dgppo/`](los_dgppo/) & [`paper3/`](paper3/) — Earlier LGG-Het-DGPPO JAX/DGCBF and minimal analytical comparator package (see [`paper3/README.md`](paper3/README.md)).

## Quick Start

### 1. 2-D Multi-Seed Benchmarks & `APF-LOS` Comparison
```bash
cd los_connectivity_retrieval/from_scratch
python3 src/run_apf_los_benchmarks.py
python3 src/run_connectivity_team_size_sweep.py --num-robots 4 6 8 10 --scene office --controller proposed
```

### 2. Gazebo 11 + RViz 3-D Simulation
```bash
cd los_connectivity_retrieval/gazebo_sim
./run_gazebo_gui.sh office true refined        # Proposed controller (default 8 vehicles)
./run_gazebo_gui.sh office true apf_los        # Classical APF-LOS external baseline
./run_gazebo_gui.sh office true refined 6      # Custom vehicle count (1 Leader + 5 Followers)
```

## License

MIT License.
