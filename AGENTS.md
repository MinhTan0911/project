# AR4 project — rules for every session (`/home/tan/f_project`)

## Project memory (requested by user 2026-10-02)
- Before any work, read [PROJECT_MEMORY.md](PROJECT_MEMORY.md): sections 1 and 5, last 2–3 log entries.
- Memory is past evidence: check the actual files before editing; separate old test results from checks run this turn.
- After each meaningful change/batch (including research or reviews that change project state), append a dated log entry: request, changed paths, decisions, checks + results, limits, next step. Keep section 1 accurate; mark superseded conclusions. Keep only recent log entries; archive older ones to `backups/PROJECT_MEMORY_*.md.gz` before trimming. Record failed work honestly.
- PROJECT_MEMORY.md is the only project memory: no competing files, no logs/binaries/credentials pasted in, nothing duplicated into Claude global memory. If it can't be updated, say so.
- Sub-agents don't read/edit it; the primary passes them the facts.

## Models (Claude Code)
- Primary: Sonnet for routine work, Opus for planning/cross-subsystem review (user picks via `/model`).
- Agents in `.claude/agents/`: `ar4-implementer` (one phase), `ar4-build-fixer` (known build error), `ar4-investigator` (TF/protocol/timing bugs), `Explore` (broad search).
- Spawn only when it saves context; small edits inline. Give agents phase, allowed paths, facts, acceptance checks; one writer per file. Never claim a model ran without tool evidence or promise savings without `/cost`.

## Reads
- Never read build/, install/, log/, bags, meshes, vendor trees unless an error points there. Use scoped `rg` and line ranges.

## Boundaries
- Work only in `/home/tan/f_project`; `/home/tan/project` is read-only reference.
- Follow the user's latest explicit decision; an older proposal or ambiguous numbered reply is not a new requirement.
- ROS 2 Jazzy (check installed APIs), Python launch files, C++17 for perception/control.
- Control split: PC = IK/FK, trajectory planning/sampling, unit conversion. Teensy = USB/RS485, local supervision. MKS = motor closed loop. No Teensy PID, IK or trajectory planner.
- Mock is the default. Manuals don't prove installed firmware/calibration/behavior. Never invent MKS packets, mechanics or stop confirmation.
- No flash, homing or robot motion unless the user explicitly authorizes it.
- Preserve existing changes; run checks that fit the change (docs-only → doc check, not robot tests).
- Design contracts and routing: `src/ar4-bin-picking-docs (2)/AGENTS.md`.
