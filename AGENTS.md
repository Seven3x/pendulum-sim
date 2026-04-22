# Agent Handoff Guide

This repository uses `agent_logs/` as the handoff and status center for all future agents.

Start here before making changes:

1. Read [agent_logs/README.md](agent_logs/README.md).
2. Read the newest status log in `agent_logs/`.
3. Review current git status before editing.

Working rules for agents in this repo:

- Preserve the experiment-facing interface: `Pos Ref / Angle Ref / Pos / Angle / Acc`.
- Treat [倒立摆_Simulink结构整理_修订版_mermaid.md](倒立摆_Simulink结构整理_修订版_mermaid.md) as the reference for the real Simulink control structure.
- Treat [倒立摆系统建模过程与结果整理.md](倒立摆系统建模过程与结果整理.md) as the reference for the plant model and state-space equations.
- Keep `agent_logs/` updated when you make meaningful progress, change assumptions, or uncover risks.
- When changes are meaningful and coherent, create a git commit so the next agent can pick up from a stable point.

Suggested handoff workflow:

1. Update or add a status log under `agent_logs/`.
2. Keep notes concise: current state, what changed, open risks, and recommended next step.
3. Commit code and log updates together when they belong to the same milestone.
