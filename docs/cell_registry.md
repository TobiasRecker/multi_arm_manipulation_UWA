# Cell Registry (`#cell`)

The **Cell Registry** is the third main section in the `UWA Robot Power` web server (`scripts/skill_library_server.py`), alongside **Program library** and **Asset Library**.

## Reload the local server

Use **Restart UWA Robot Power** next to **Program library** in the desktop
window. When **RESTARTED · Program library is ready** appears, reload the
Cell Registry browser tab. The local address stays the same when restarting
an available server. A pending Motion Review, an ongoing power or stop/resume
action, or a running Library program must finish before the window restarts.

On versions without the button, **Quit** in the UWA Robot Power status icon
menu exits the app. The dock's close action can hide the window in the tray.
Open UWA Robot Power again from the applications menu and use **Program
library** to open the new server's address.

## Features

1. **Cell Revisions & Recent Changes**
   - Displays the active `cell_layout_calibrated.yaml` revision ID, active hardware calibration profile (`uwa_cell_description/config/calibration/*/profile.json`), ROSmini `model_signature`, the last recorded catalog checker, URDF mount status, and Git `HEAD`. The ROSmini model signature comes from a cache whose current model inputs pass their hash checks.
   - Lists calibration profile revisions chronologically with `CURRENT` badge and diffs against each previous profile, plus recent cell-related Git commits.
2. **Read-Only N100 Protection Comparison & TODO Inbox**
   - Click **Refresh N100 status** to query the active N100 minimal protection runtime (`protection.sh status --mode hardware`) read-only via SSH. Live collision-data availability is reported separately, with the affected arms when available.
   - **Collision geometry matches** means the joint definitions, collision bodies, mesh contents and SRDF exclusions match across hosts. It can appear with two different runtime signatures because the signatures include host-dependent mesh paths. The N100 model files used in this comparison must report the same signature as the running protection service. Task and controller bindings remain attached to their original runtime signatures.
   - The check uses the desktop launcher's `UWA_MINIMAL_RUNTIME`. When starting the web server directly, set this variable to the absolute path of the active protection runtime on the N100.
   - Cell Registry agents never modify N100 protection, driver, or safety files. Instead, N100 suggestions raised during checks are appended to [`docs/n100_protection_todos.md`](n100_protection_todos.md) for the next authorized N100 maintenance pass.
3. **Unified Asset & Program Compatibility Matrix**
   - Inspects all repo assets under `uwa_cell_description/assets/` (SHA-256 integrity, anchor frames, `physical_dimensions.json` comparison, layout/URDF usage, saved revision verification) and all Object-Scan drafts.
   - **Open avocado carton** is compatible for its documented uses. The row shows the source mesh dimensions used by the static scene and the measured dimensions used by the scaled 1:1 Gazebo drawing model. The exception is bound to the checked manifest and measurement files, the matching scene object, and the enabled measured-carton profile. The standard dimension warning applies if those inputs change.
   - The inventory includes the four UR arms, four Robotiq grippers, four wrist cameras, two overview cameras and their supports, two worktables, fixed and mobile ChArUco boards, tabletop fixtures and tools. Each compatible entry shows the verified use of its registered files. CAD fit, live calibration and motion approval have their own evidence.
   - The trajectory table shows how many entries have both a matching ROSmini model and intact controller data. Older records remain available in the catalog. The planner checks the relevant checker identity, scene and start before reuse.
   - The preferred 264.576-second held-carton drawing sequence and the 49.090-second wood frame model plan are listed with their published offline scope.
   - A published Object Scan draft carries its observed coverage and pending measurements. A draft still requires a separate manipulation qualification.
4. **Automated Check/Update Agents, Escalation & Chat Popup**
   - Clicking **Check / Update** bundles the active cell revision, findings, asset manifests, and active multi-agent `work/*.md` exclusions and starts a background agent via `setup/agent_tools/antigravity/agy acp`.
   - Starts on **Gemini 4 Hydrogen (Low)** (`gemini-4-hydrogen`, `low`) and automatically (or manually via **Escalate to stronger model**) escalates to **Gemini 4 Hydrogen (High)** / strongest available model when needed.
   - Rows waiting for operator input (`status == "needs_input"`) are highlighted in amber with an **Input needed** badge and a sidebar counter badge; clicking **Reply to agent** opens the interactive chat popup.
5. **Isolated Git Worktree & One-Click Revert**
   - Repo asset edits run inside an isolated Git worktree (`cell-registry/<asset>-<jobid>`) and never touch N100/safety files or files claimed in active `work/*.md` entries.
   - Clean edits are selectively committed onto the main checkout (preserving unrelated uncommitted work) and can be undone either via **Revert Git commit** in the popup or in the terminal via `git revert --no-edit <commit_sha>`.
