import csv
import os
import statistics
import matplotlib as mpl
import matplotlib.pyplot as plt

mpl.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8,
    "axes.labelsize": 8,
    "axes.titlesize": 9,
    "legend.fontsize": 7,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
})

root = os.path.dirname(os.path.dirname(__file__))
result_dir = os.path.join(root, "results")

def grouped(path, key):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    groups = {}
    for row in rows:
        groups.setdefault(row[key], []).append(row)
    return groups

noise = grouped(os.path.join(result_dir, "connectivity_noise_sweep.csv"), "noise_scale")
scales = sorted(noise, key=float)
connectivity = [statistics.mean(float(r["return_physical_connectivity_pct"]) for r in noise[s]) for s in scales]
feasibility = [statistics.mean(float(r["qp_feasible_pct"]) for r in noise[s]) for s in scales]
clearance = [statistics.mean(float(r["min_los_clearance"]) for r in noise[s]) for s in scales]
fig, ax1 = plt.subplots(figsize=(5.3, 3.1))
ax1.plot([float(s) for s in scales], connectivity, "o-", color="#059669", label="LOS connectivity")
ax1.plot([float(s) for s in scales], feasibility, "s--", color="#2563eb", label="feasible realization")
ax1.set_xlabel("noise scale")
ax1.set_ylabel("percentage (%)")
ax1.set_ylim(90, 101)
ax1.grid(alpha=0.2)
ax2 = ax1.twinx()
ax2.plot([float(s) for s in scales], clearance, "d-.", color="#d97706", label="minimum LOS clearance")
ax2.set_ylabel("minimum LOS clearance (m)")
ax2.set_ylim(0.15, 0.30)
lines = ax1.get_lines() + ax2.get_lines()
ax1.legend(lines, [l.get_label() for l in lines], frameon=False, loc="lower left")
ax1.set_title("Noise-sweep diagnostic, three seeds per level")
fig.tight_layout()
fig.savefig(os.path.join(result_dir, "connectivity_noise_sweep.pdf"), bbox_inches="tight")
fig.savefig(os.path.join(result_dir, "connectivity_noise_sweep.png"), dpi=300, bbox_inches="tight")
plt.close(fig)

team = grouped(os.path.join(result_dir, "connectivity_team_size_sweep.csv"), "follower_count")
sizes = sorted(team, key=int)
discover = [statistics.mean(float(r["discovery_time_max"]) for r in team[s]) for s in sizes]
diameter = [statistics.mean(float(r["max_network_diameter"]) for r in team[s]) for s in sizes]
fig, ax1 = plt.subplots(figsize=(5.3, 3.1))
ax1.plot([int(s) for s in sizes], discover, "o-", color="#7c3aed", label="maximum discovery time")
ax1.set_xlabel("number of followers")
ax1.set_ylabel("maximum discovery time (s)")
ax1.grid(alpha=0.2)
ax2 = ax1.twinx()
ax2.plot([int(s) for s in sizes], diameter, "s--", color="#dc2626", label="maximum network diameter")
ax2.set_ylabel("maximum network diameter (m)")
lines = ax1.get_lines() + ax2.get_lines()
ax1.legend(lines, [l.get_label() for l in lines], frameon=False, loc="upper left")
ax1.set_title("Team-size diagnostic, three seeds per size")
fig.tight_layout()
fig.savefig(os.path.join(result_dir, "connectivity_team_size_sweep.pdf"), bbox_inches="tight")
fig.savefig(os.path.join(result_dir, "connectivity_team_size_sweep.png"), dpi=300, bbox_inches="tight")
plt.close(fig)
print(result_dir)
