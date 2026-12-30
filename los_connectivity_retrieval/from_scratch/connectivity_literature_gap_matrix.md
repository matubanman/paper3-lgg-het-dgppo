# Literature gap matrix for the revised problem

The current manifest at `literature_manifest.csv` contains 37 retained
peer-reviewed journal records for structured screening. Full-text claim-level
verification remains required before submission.

| Literature group | Representative retained records | What they establish | Remaining gap for this study |
|---|---|---|---|
| Range-bounded connectivity control | Zavlanos and Pappas, 2008; Kan et al., 2012; Kantaros and Zavlanos, 2017; Chatzipanagiotis and Zavlanos, 2016 | Distributed controllers and potentials can preserve communication connectivity or coordinate motion | Edges are usually range-based, communication-assisted, or assumed active from the beginning |
| LOS-aware network control | Boldrer et al., 2021; Cai et al., 2017; Murayama and Iwasaki, 2023; Shetty et al., 2023 | LOS can be included in connectivity maintenance and task control | Local sensing without packet exchange, opportunistic activation, and global leader-rooted retrieval remain underdeveloped |
| Relay deployment and relay trees | RELINK, 2023; CARA, 2022; Tardós et al., 2018 | Relays can preserve communication paths during exploration and deployment | Tree or relay placement is often planned centrally, uses communication, or does not provide a stateless local topology rule |
| Switching and formation connectivity | Yoo and Park, 2018; Chen et al., 2023; Chen et al., 2024; Poonawala et al., 2015 | Switching-topology formation and nonholonomic tracking can be stabilized with connectivity constraints | A prescribed formation or relation graph is central, while the present task leaves the shape free |
| Intermittent connectivity and task planning | Kantaros and Zavlanos, 2017; related TAC work | Connectivity can be relaxed temporarily for task completion | The present task requires continuous LOS leader reachability during discovery and return without communication events |
| Decentralized collision avoidance | Lalish and Morgansen, 2012; Claes and Tuyls, 2018; Zhu et al., 2022; Zheng and Li, 2024 | Local sensing can support collision-free motion without a centralized planner | Collision avoidance alone does not preserve a multi-hop LOS information path |
| Barrier and constrained control | Tan and Dimarogonas, 2022; Glotfelter et al., 2017; Cohen and Belta, 2023 | Local constrained realizations can preserve forward-invariant sets | The proposed controller uses the constraint realization as part of a traditional LOS transport law, without an RL safety layer |
| Learning-based multi-robot navigation | H2GNN, 2022; other retained learning records | Learning can improve exploration or coordination in unknown environments | The current paper seeks a theorem-backed traditional controller and uses no learned closed-loop policy |

## Bounded research gap

The retained literature supports a bounded claim that existing work provides
important tools for range connectivity, LOS relay deployment, switching
formation control, or communication-free navigation. The current gap is the
combination of

1. opportunistic activation of initially scattered followers
2. no wireless communication and local LOS-only sensing
3. no prescribed formation or permanent parent-child graph
4. stateless, stress-based dynamic LOS subgraph reconstruction
5. traditional controller convergence and global connectivity proof
6. mission-level return after leader coverage.

The manuscript should avoid an absolute claim that no prior work studies any
one of these ingredients. The contribution is the integrated formulation and
the connectivity-equivalent Smooth LoS-Gabriel construction under the stated
assumptions.
