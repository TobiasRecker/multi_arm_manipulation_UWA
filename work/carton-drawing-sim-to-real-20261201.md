# 1:1 Sim-to-Real Karton-Bemal-Demo (UR7e links hinten), 01.12.2026

- Agent: Antigravity. Status: in Arbeit. Begonnen: 01.12.2026, ~15:18 Australia/Perth.
- Nutzerauftrag: Karton-Bemal-Demo auf das neue eingemessene Zellmodell (`3f196081…` / N100 `c3b777bd…`), den vermessenen Karton (`440 × 342,5 × 180 mm` nominal, `440 × 345 × 180 mm` Kollisionshülle), **`left_rear` (UR7e)** mit realem Stift+Adapter (`pen_grasp_v1`, Spitze `283,5 mm` entlang `tool0 +Z`), reine 3-Flächen-Zeichenfolge ohne Bohrpunkte und Berücksichtigung der neuen rechten Tischklemme/Rohr/Board (`right_table_mount`) 1:1 für Simulation und echte Zelle umsetzen.
- Betroffene Dateien/Bereiche:
  - `tools/task_obstacles.py`
  - `tools/plan_carton_drawing_1to1.py` (neu)
  - `uwa_cell_tasks/uwa_cell_tasks/core.py`, `scene.py`, `runtime.py`, `contact_drawing.py`, `box_drawing.py`
  - `uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml` (neu)
  - `uwa_cell_tasks/test/test_carton_drawing_1to1.py` (neu)
  - `docs/carton_air_demo.md`, `HANDOVER.md`
  - Ausgabeordner: `setup/tasks/carton-drawing-1to1-20261201/`
- Unberührt: Codex' laufende Dateien aus `work/carton-weigh-source-recovery-20261201.md`, `cell_layout_calibrated.yaml`, `profile.json`, `cell.urdf.xacro`, N100-Hardware und aktives Schutzprogramm.
- Keine Hardware-/N100-Leases beansprucht. Keine realen Roboterbefehle.
