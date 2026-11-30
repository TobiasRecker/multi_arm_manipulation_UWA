# Karton-Trajektorien-Datenbank für 1:1-Wiederverwendung (Offline-Hardwareformat + Gazebo-Prüfung)

- Agent: Antigravity, 30.11.2026 (Australia/Perth). Status: in Arbeit.
- Auftrag:
  - `TrajectoryCatalog` (`MAX_VARIANTS` auf 50 anheben) und `run_carton_reuse_plan.py` (Kandidatenauswahl nach räumlicher Nähe zur Ziel-Kartonpose) erweitern und per Offline-Tests absichern.
  - Systematische Datenbank geprüfter Hardware-Trajektorien (`0,1 rad/s`, `83,33 mm/s` TCP, aktuelle Modellsignatur) ab gemeinsamer UR-Home-Pose (`[0, -pi/2, 0, -pi/2, 0, 0]`) über ein Positions-/Orientierungsraster auf dem rechten Tisch für `carton-supported-simulation-v1` und `carton-supported-weigh-v1` erzeugen, FCL-prüfen und zunächst in einem separaten Kandidatenkatalog unter `setup/tasks/` sammeln.
  - Trefferquote und Planungszeitersparnis der 1:1-Wiederverwendung an ungesehenen verschobenen Kartonposen messen; repräsentative Griffe zusätzlich in Gazebo (Domain 64, ohne Hardware-/Kamera-Zugriff) auf Kontakt/Einfahrt prüfen.
- Betroffene Dateien/Bereiche:
  - `tools/carton_trajectory_catalog.py`
  - `tools/run_carton_reuse_plan.py`
  - Neues Offline-Batch-Skript `tools/build_carton_trajectory_db.py` (o. ä.)
  - Gezielte Tests in `uwa_cell_tasks/test/test_carton_trajectory_catalog.py` und zugehörige Reuse-Tests
  - Ergebnis-/Kandidatenkatalog unter `setup/tasks/carton-trajectory-db-20261130/`
- Abgrenzung zu parallelen Arbeiten:
  - `work/pro-board-right-rebond-20261130.md` (Codex) ist aktiv für das rechte PRO-Board auf Hardware. Keine Änderungen an PRO-Board-Dateien, Kalibrierungen, Kameras, N100-Diensten oder produktivem `setup/tasks/uwa_program_library/trajectory-catalog/`.
- Geplante Dienstneustarts: keine (reine Offline-Planung + isolierte Gazebo-Prüfung Domain 64).

