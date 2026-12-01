# Gazebo 1:1-Live-Lauf & Motion-Review/N100-Bindung für Karton-Bemal-Demo, 01.12.2026

- Agent: Antigravity. Status: in Arbeit. Begonnen: 01.12.2026, ~17:15 Australia/Perth.
- Nutzerauftrag:
  1. 1:1-Karton-Bemal-Demo (`setup/tasks/carton-drawing-1to1-20261201/gazebo_scene`) live in Gazebo + RViz auf Domain `64` (`/uwa_grasp_drawing_1to1`) ausführen.
  2. Motion-Review- und aktuelle N100-Zustandsbindung gegen `hardware_0p1/proof.json` rein lesend (ohne Roboterbefehle) vorbereiten.
  3. Geänderte/neue Dateien in `src/multi_arm_manipulation_UWA` sauber lokal committen.
- Betroffene Dateien/Bereiche:
  - `tools/prepare_carton_drawing_1to1_review.py` (neu)
  - `uwa_cell_tasks/test/test_carton_drawing_1to1.py`
  - `HANDOVER.md`, `~/UWA_ws/HANDOVER.md`
  - Ausgabeordner: `setup/tasks/carton-drawing-1to1-20261201/gazebo_live_run01/`, `setup/tasks/carton-drawing-1to1-20261201/n100_review/`
- Unberührt: N100-Hardware/Treiber/Schutzprogramm (`uwa-minimal-protection.service`), `cell_layout_calibrated.yaml`, `profile.json`, `cell.urdf.xacro` sowie fremde/abgeschlossene `work/*.md`-Bereiche.
