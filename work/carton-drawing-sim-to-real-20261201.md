# 1:1 Sim-to-Real Karton-Bemal-Demo (UR7e links hinten), 01.12.2026

- Agent: Antigravity. Status: **abgeschlossen**. Begonnen: 01.12.2026, ~15:18 Australia/Perth; abgeschlossen und freigegeben: 01.12.2026, ~16:22 Australia/Perth.
- Nutzerauftrag: Karton-Bemal-Demo auf das eingemessene Zellmodell (`3f196081…` / N100 `c3b777bd…`), den vermessenen Karton (`440 × 342,5 × 180 mm` nominal, `440 × 345 × 180 mm` Kollisionshülle), **`left_rear` (UR7e)** mit realem Stift+Adapter (`pen_grasp_v1`, Spitze `283,5 mm` entlang `tool0 +Z`), reine 3-Flächen-Zeichenfolge ohne Bohrpunkte sowie konservative Kollisionsprüfung der rechten Tischklemme samt Stange und mobilem Board (`right_table_mount`) 1:1 für Simulation und echte Zelle umsetzen.
- Geänderte / erstellte Dateien (freigegeben, uncommittet auf Nutzerentscheidung):
  - `uwa_cell_tasks/uwa_cell_tasks/{core,operating,scene,runtime,box_drawing,contact_drawing}.py`
  - `uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml`
  - `uwa_cell_tasks/test/test_carton_drawing_1to1.py`
  - `tools/task_obstacles.py`, `tools/plan_carton_drawing_1to1.py`
  - `docs/carton_air_demo.md`, `HANDOVER.md`, `~/UWA_ws/HANDOVER.md`
  - Ausgabeordner: `setup/tasks/carton-drawing-1to1-20261201/` (`hardware_0p1/`, `gazebo_1p0/`, `gazebo_scene/`, `viewer.html`, `presentation-search.json`)
- Verifikation nach letzten Code-Änderungen:
  - `colcon build --packages-select uwa_cell_tasks --symlink-install` erfolgreich.
  - `plan_carton_drawing_1to1.py` + unabhängiger Audit über `hardware_0p1/`: `30` Phasen, `378,238 s` Dauer (`0,1 rad/s`), `min_neighbor_gap = 75,299 mm` (`>= 40 mm`), `max_closure = 0,000008 mm`, `max_pen_tip_error = 0,0 mm`, `peak_joint_vel = 0,098799 rad/s`, `peak_joint_acc = 0,191665 rad/s²`, `peak_tcp_vel = 0,063339 m/s`, `left_front` stationär (`2,66e-15 rad`), alle SHA-256-Hashes und FCL-Prüfungen (inkl. `task_obstacle_right_table_clamp_and_board` und `task_obstacle_right_table_tube`) bestanden; `executable: false`.
  - `pytest` (`test_carton_drawing_1to1.py`, `test_core.py`, `test_operating.py`, `test_box_drawing_cli.py`, `test_workpiece_paths.py`): `42 passed in 0.79s`.
  - Gazebo-Verifikation: `prepare_scene(...)`, `ContactDrawing.compile(...)` über alle `30` Trajektorien bei `1,0 rad/s` (`compile_max_marker_err_mm = 0,0`), Headless-`gz sim -s -r --iterations 5 .../gazebo_scene/world.sdf` Exit-Code `0`.
- Unberührt & freigegeben: Alle Dateien aus `work/carton-weigh-source-recovery-20261201.md` (`prepare_carton_weigh.py`, `run_carton_cycle.py`, `package_carton_asset.py`, `test_carton_weigh_workflow.py`), `cell_layout_calibrated.yaml`, `profile.json`, `cell.urdf.xacro` sowie N100-Hardware/Schutzprogramm. Alle betroffenen Dateien und Ressourcen hiermit ausdrücklich wieder freigegeben.
