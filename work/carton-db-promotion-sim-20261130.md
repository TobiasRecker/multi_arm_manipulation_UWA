# Produktivübernahme weigh-v1-Datenbank + Zero-ALIGN-Fix & simulation-v1-Datenbank

- Agent: Antigravity, 30.11.2026, 16:50 AWST (Australia/Perth). Status: **abgeschlossen** — alle betroffenen Dateien und Ressourcen ausdrücklich freigegeben.
- Durchgeführte Arbeiten:
  - `tools/run_carton_open_entry.py`: `reviewed_entry_parts()` ergänzt (überspringt 0-rad-`ALIGN`-Segmente `≤ 1e-9 rad` mit Stetigkeitsprüfung am Übergang); Test in `uwa_cell_tasks/test/test_carton_open_entry.py` ergänzt; 22/22 gezielte Tests bestanden.
  - Atomare Synchronisation von `tools/run_carton_open_entry.py` (`05dc89ea…`) mit Sicherungskopie (`tasks/zero-align-entry-20261130/run_carton_open_entry.py.bak`, alt `7e425dc9…`) in aktive N100-Runtime `ros-joint.t7QsG7Bj`; `checker_identity`-Vergleich ROSmini (`n100-checker`) vs. N100 bitgenau bestanden (`2be41883…`, `diff_keys=[]`). Kein Dienstneustart, Schutzprogramm unverändert.
  - 22-Posen-Datenbank + 6-Posen-Benchmark für `carton-supported-simulation-v1` unter `setup/tasks/carton-trajectory-sim-db-20261130/` erzeugt (20/22 parallel bestanden, 6/6 `REUSED 1:1`, 77,6–85,1 % Fahrzeit übernommen, 1,56×–1,72× schneller, 52°-Pose durch DB gerettet).
  - Produktivkatalog `setup/tasks/uwa_program_library/trajectory-catalog/` befüllt: `carton-supported-weigh-v1` 17/17 (`2 real_executed` + `15 offline_qualified` re-zertifiziert), `carton-supported-simulation-v1` 20/20 (`20 offline_qualified`).
- Ergebnisse in `HANDOVER.md` eingetragen; alle Dateien/Ressourcen freigegeben.
