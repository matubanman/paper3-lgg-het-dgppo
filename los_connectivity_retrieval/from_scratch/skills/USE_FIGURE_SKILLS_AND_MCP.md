# Using the figure skills and MCP in another agent

## Portable figure-skill bundle

The selected figure skills have been copied to

`C:/Users/86132/Desktop/paper2/paper3/from_scratch/skills/figure-skills/`

Important entry points are

- `fig-analyze/SKILL.md` for evidence-grounded figure planning
- `fig-draw/SKILL.md` for FigureSpec compilation, rendering, and RenderAudit
- `scientific-visualization/SKILL.md` for truthful quantitative plots
- `research-paper-architecture-figures/SKILL.md` for paper-level figure plans
- `academic-figure-skill/SKILL.md` for publication layout and visual QA
- `tikz-scientific-figures/SKILL.md` for reproducible vector diagrams
- `fig-pptx/SKILL.md` only after the user accepts a figure and requests an
  editable PowerPoint

Other bundled alternatives are `paperbanana-cc`, `scientific-schematics`,
`ccf-figure`, `sci-figures`, and `visio-scientific-figures`.

## Startup prompt for the receiving agent

Use this as the first message for a figure task:

> Read the complete local skill files at
> `C:/Users/86132/Desktop/paper2/paper3/from_scratch/skills/figure-skills/fig-analyze/SKILL.md`,
> `.../fig-draw/SKILL.md`, and
> `.../scientific-visualization/SKILL.md` before making figures.
> Use `fig-analyze` first for the manuscript or repository, then compile a
> `FigurePlan` and `FigureSpec` with `fig-draw`. Preserve evidence-backed
> labels, quantities, topology, and captions. Validate the FigureSpec before
> rendering, save all outputs under the workspace with absolute paths, inspect
> the original-resolution image, and complete `RenderAudit` before delivery.
> Do not invent data, edges, metrics, citations, or results. The project
> handoff is in
> `C:/Users/86132/Desktop/paper2/paper3/from_scratch/ANTIGRAVITY_HANDOFF.md`.

## Recommended workflow for this paper

### Architecture or method diagram

`fig-analyze` → `research-paper-architecture-figures` → `fig-draw`

Use this for the leader-map / follower-local-sensing information boundary,
Smooth LoS-Gabriel reconstruction, controller pipeline, and proof roadmap.

### Quantitative results

`scientific-visualization` or `academic-figure-skill`

Use verified CSV/JSON records only. Keep the source data and plotting script
beside the output figure. Report denominators, seeds, units, uncertainty, and
failed cases in the caption or audit record.

### Exact vector diagram

Use `tikz-scientific-figures` for equations, graphs, barriers, and geometric
schematics that require exact editable lines and labels.

### Editable PowerPoint

Use `fig-pptx` only after the raster/vector figure has passed the figure audit
and the user explicitly requests an editable PPTX.

## MCP and renderer boundary

Copying a skill directory does not install or expose an MCP server. MCP tools
belong to the receiving agent's runtime host. The receiving agent must inspect
its own enabled tool list and use the exact exposed name and schema.

The `fig-draw` skill permits these renderer classes

1. a native image tool such as Codex `image_gen.imagegen`
2. an Antigravity `image-generator` or compatible image MCP
3. the local Nano Banana adapter or API CLI
4. deterministic HTML/SVG, Matplotlib, or TikZ rendering

The current Codex host does not expose a dedicated figure `image-generator`
MCP in its tool inventory. Therefore an external agent must not assume that
such a tool exists. If it has no image MCP, it should use the deterministic
vector or plotting backend and state that limitation.

The local figure runtime is

```powershell
$HOME/.codex/figure-tools/venv/Scripts/python.exe
```

For `fig-draw`, follow the local validation and audit commands in its skill
file. In particular, validate the FigureSpec with `validate_figure_spec.py`,
then initialize and validate `RenderAudit` after rendering. If no renderer is
available, leave the validated FigureSpec in the workspace and report the
missing capability instead of fabricating a rendered result.

## Project-specific figure constraints

- The leader may use the office global map.
- Followers must be shown as map-free and communication-free.
- No fixed formation or permanent parent-child tree should appear in the
  architecture figure.
- A figure may show an office diagnostic failure, but it must be labeled as a
  limitation until current multi-seed evidence supports success.
- English manuscript labels are authoritative. The Chinese figures should be
  translations with identical topology, quantities, and symbols.
