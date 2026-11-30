# Karton-Trajektorien-Datenbank für 1:1-Wiederverwendung (Offline-Hardwareformat)

- Agent: Antigravity, 30.11.2026, 16:23 AWST (Australia/Perth). Status: **abgeschlossen** — alle betroffenen Dateien und Ressourcen ausdrücklich freigegeben.
- Durchgeführte Änderungen:
  - `tools/carton_trajectory_catalog.py`: `MAX_VARIANTS = 50` (optionaler `max_variants`-Parameter).
  - `tools/run_carton_reuse_plan.py`: räumliche Nächster-Nachbar-Auswahl nach maximalem Greifwand-Mittelpunktversatz (`_pose_distance`), plus automatische `reusable_high`-Sweep-Zertifizierung und `trajectory_reuse_scope`-Anbindung bei Neuplanungen (`certify_fresh_approach`).
  - `tools/build_carton_trajectory_db.py`: neues Offline-Batch-Skript für systematische Tischraster-Generierung, FCL-Prüfung, Katalogaufnahme und Benchmark-Vergleich.
  - `uwa_cell_tasks/test/test_carton_trajectory_catalog.py`, `uwa_cell_tasks/test/test_carton_approach_reuse.py`: Tests angepasst/ergänzt; 16/16 Tests bestanden (`test_carton_trajectory_catalog.py`, `test_carton_approach_reuse.py`, `test_carton_library_reuse.py`).
- Ergebnisse (`setup/tasks/carton-trajectory-db-20261130/`):
  - `carton-supported-weigh-v1`: 22/22 Rasterposen offline FCL-geprüft bestanden, 15/22 parallel in den Kandidatenkatalog (`trajectory-catalog/`) aufgenommen, 7/22 seriell dokumentiert.
  - 6/6 ungesehene verschobene Benchmark-Posen: 100 % `REUSED 1:1`, 57,7–74,8 % Fahrzeit übernommen, 1,54×–3,10× schnellere Offline-Planung (18,8–37,7 s → 11,3–12,6 s); bei 52°/70° zusätzlich Umwandlung von seriell (~88–89 s) auf parallel (~58 s).
  - Exakter Posentreffer `(0,42; 0,00; 90°)`: 100 % `REUSED 1:1` (`high` + `entry`) in 3,84 s.
  - Befund `carton-supported-simulation-v1`: `run_carton_open_entry.py` (in `checker_identity`) bricht bei `entry_inward_shift_m = 0.0` an einem 0-s-`ALIGN`-Segment ab; nicht eigenmächtig geändert (N100-Abstimmung nötig).
- Keine Hardware-, Kamera-, N100- oder Schutzänderungen; produktiver `setup/tasks/uwa_program_library/trajectory-catalog/` unverändert. Ergebnisse nach `HANDOVER.md` übertragen; Eintrag abgeschlossen und freigegeben.
