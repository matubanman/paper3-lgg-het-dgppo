import csv
from pathlib import Path
rows = [
    ("C001","problem","The mission requires global LOS connectivity without a prescribed formation.","problem_statement","connectivity_problem_statement.md","draft"),
    ("C002","method","Smooth LoS-Gabriel uses local distance-occlusion stress and two-hop witnesses.","method","connectivity_controller_design.md","draft"),
    ("C003","theory","The minimum-stress visible neighbor is retained.","theory","formal_connectivity_theory.md","proof_draft"),
    ("C004","theory","The smooth subgraph preserves physical LOS connected components under reciprocal local geometry and triangle visibility.","theory","formal_connectivity_theory.md","proof_draft"),
    ("C005","theory","Maintained LOS distance and clearance sets are forward invariant when the local realization inequalities are feasible.","theory","formal_connectivity_theory.md","proof_draft"),
    ("C006","theory","Discoverable waiting robots activate in finite time under the swept-LOS condition.","theory","formal_connectivity_theory.md","proof_draft"),
    ("C007","theory","The active LOS graph remains connected under admissible activation and non-Zeno topology changes.","theory","formal_connectivity_theory.md","proof_draft"),
    ("C008","theory","The transport error is ISS with respect to leader velocity, sensing error, realization residual, and plant disturbance.","theory","formal_connectivity_theory.md","proof_draft"),
    ("C009","implementation","The main controller uses each robot's own directed local edge weights.","code","src/connectivity_retrieval_sim.py","reproduced"),
    ("C010","experiment","The complete controller discovers all six followers by 31.9 s in each of 20 open-region seeds.","result","results/connectivity_open_20seeds.csv","development_diagnostic"),
    ("C011","experiment","The complete controller retains 100% return-phase physical and reconstructed-graph connectivity across 20 open-region seeds.","result","results/connectivity_open_20seeds_summary.json","development_diagnostic"),
    ("C012","experiment","The transport-only comparator averages 48.11% return-phase physical connectivity in the 20-seed open benchmark.","result","results/connectivity_open_20seeds_summary.json","development_diagnostic"),
    ("C013","experiment","The sparse obstacle stress scene retains physical connectivity and positive center-to-boundary clearance in 20 independent seeds.","result","results/connectivity_obstacles_20seeds.csv","development_diagnostic"),
    ("C014","experiment","Connectivity remains 100% across the tested local-observation noise scales.","result","results/connectivity_noise_sweep.csv","development_diagnostic"),
    ("C015","experiment","The tested team sizes from two through six followers retain 100% return connectivity.","result","results/connectivity_team_size_sweep.csv","development_diagnostic"),
    ("C016","experiment","The smooth topology rule produces fewer edge transitions than the independent binary hard-switch rule in the tested scene.","result","results/connectivity_topology_switch_counts.csv","development_diagnostic"),
    ("C017","theory","Obstacle-clearance invariance is conditional on simultaneous feasibility of the LOS and obstacle inequalities.","theory","formal_connectivity_theory.md","proof_draft"),
    ("C018","theory","The directed local implementation inherits the nominal ISS margin only under an explicit bounded-Laplacian-perturbation condition.","theory","formal_connectivity_theory.md","proof_draft"),
    ("C019","limitation","The obstacle-scene local realization is not feasible at every sample and therefore does not establish an unconditional safety guarantee.","result","results/connectivity_obstacles_20seeds.csv","development_diagnostic"),
    ("C020","experiment","The temporary loss of one redundant LOS edge retained return connectivity in ten tested seeds.","result","results/connectivity_edge_dropout_10seeds.csv","development_diagnostic"),
    ("C021","limitation","The simulation results do not establish performance for arbitrary noise, obstacles, sensing ranges, team sizes, or hardware platforms.","limitation","manuscript_en_draft.tex","draft"),
]
out = Path("from_scratch/claim_evidence_audit.csv")
with out.open("w", newline="", encoding="utf-8") as f:
    writer = csv.writer(f)
    writer.writerow(["claim_id","section","claim","evidence_type","evidence_path","verification_status"])
    writer.writerows(rows)
print(out)
