import csv
from pathlib import Path
selected = {
"L01":"foundational range-connectivity control",
"L02":"connectivity and obstacle avoidance",
"L03":"nonholonomic connectivity and collision avoidance",
"L04":"intermittent connectivity control",
"L05":"connectivity scheduling",
"L06":"nonholonomic synchronized tracking",
"L07":"global network integrity with local induced subgraphs",
"L08":"event-triggered connectivity preservation",
"L09":"LOS connectivity with mixed tasks",
"L10":"rendezvous with connectivity preservation",
"L14":"uncertainty-aware decentralized collision avoidance",
"L15":"communication policy and decentralized avoidance",
"L18":"nonholonomic collision and deadlock avoidance",
"L19":"unknown-environment multi-robot planning",
"L20":"LOS relay deployment",
"L26":"connectivity-maintaining leader-follower tracking",
"L28":"distributed CBF realization",
"L29":"nonsmooth barrier functions",
"L30":"CBF under conflicting multi-agent tasks",
"L31":"safe multi-agent drone control",
"L32":"robust CBF safe reinforcement learning",
"L33":"safe exploration with CBFs",
"L34":"safe learning survey",
"L35":"safe robust multi-agent reinforcement learning",
"L36":"probabilistic CBF design for navigation",
"L37":"disturbance-observer CBF autonomous driving",
}
rows = list(csv.DictReader(open("literature_manifest.csv", encoding="utf-8-sig")))
by_id = {r["source_id"]: r for r in rows}
out = ["# Candidate final journal reference shortlist", "",
       "This shortlist contains 27 journal records selected by relevance and venue. DOI metadata is recorded in literature_manifest.csv. Full-text proposition locators and journal-ranking checks remain required before submission.", "",
       "| ID | Role | Venue | Year | DOI | Verification |", "|---|---|---|---:|---|---|"]
for sid, role in selected.items():
    r = by_id[sid]
    out.append(f"| {sid} | {role} | {r['journal']} | {r['year']} | {r['doi']} | {r['full_text_status']} |")
Path("from_scratch/final_reference_shortlist.md").write_text(chr(10).join(out), encoding="utf-8")
print("from_scratch/final_reference_shortlist.md")
