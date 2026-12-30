# Using the paper-writing skill in another agent

## Skill location in this workspace

Read this file first:

`from_scratch/skills/scientific-writing/SKILL.md`

The copied directory also contains the skill's templates, references, and local
audit scripts. The original global copy is at
`C:/Users/86132/.codex/skills/scientific-writing`.

## Startup instruction for the receiving agent

Paste the following instruction as the first task message:

> Use the local skill at
> `C:/Users/86132/Desktop/paper2/paper3/from_scratch/skills/scientific-writing/SKILL.md`.
> Read the complete skill file and any referenced files before editing the
> manuscript. Apply its evidence-binding, no-fabrication, storyline,
> literature-review, consistency-audit, and limitation-reporting requirements.
> The current project handoff is in
> `C:/Users/86132/Desktop/paper2/paper3/from_scratch/ANTIGRAVITY_HANDOFF.md`.
> Treat that handoff as project context, not as evidence. Inspect the current
> files and regenerate any numerical result before citing it.

## If the agent supports named skills

Register or import the directory
`from_scratch/skills/scientific-writing` under the name `scientific-writing`,
then invoke it with `$scientific-writing` or the agent's equivalent syntax.

## If the agent does not support named skills

Tell it to read `SKILL.md` directly. It must also read the referenced files in
the same directory, especially

- `references/evidence_workflow.md`
- `references/source_ledger.md`
- `references/imrad_structure.md`
- `references/figures_tables.md`
- `scripts/check_consistency.py`
- `scripts/check_references.py`
- `scripts/lint_manuscript.py`

## Local audit commands

Run these from the project root after preparing the corresponding manifests.

```powershell
python from_scratch/skills/scientific-writing/scripts/lint_manuscript.py --help
python from_scratch/skills/scientific-writing/scripts/check_references.py --help
python from_scratch/skills/scientific-writing/scripts/check_consistency.py --help
```

The receiving agent must not claim that a manuscript is submission-ready merely
because a script passes. Human verification of sources, claims, results, and
journal requirements remains necessary.

## Required project-specific constraints

- English manuscript is the formal version. Chinese is a translation.
- The leader may use the supplied office global map.
- Followers remain map-free and communication-free.
- No prescribed formation, fixed parent-child tree, or RL safety correction
  layer is part of the current primary design.
- Office results are currently diagnostic and must not be reported as successful
  until a current multi-seed audit supports that claim.
