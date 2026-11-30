# Produktivübernahme weigh-v1-Datenbank + Zero-ALIGN-Fix & simulation-v1-Datenbank

- Agent: Antigravity, 30.11.2026, 16:25 AWST (Australia/Perth). Status: in Arbeit.
- Auftrag (Nutzerfreigabe 30.11.2026):
  1. Die 15 geprüften parallelen `carton-supported-weigh-v1`-Trajektorien (aus `setup/tasks/carton-trajectory-db-20261130/`) zusätzlich zu den 2 bestehenden realen Läufen in `setup/tasks/uwa_program_library/trajectory-catalog/` übernehmen.
  2. Zero-`ALIGN`-Fix in `tools/run_carton_open_entry.py` (bei `entry_inward_shift_m = 0.0` ein 0-s-`ALIGN`-Segment sauber überspringen) inkl. Unit-Test; N100-Prüferabgleich separat prüfen.
  3. 22-Posen-Datenbank + 6-Posen-Benchmark für `carton-supported-simulation-v1` offline erzeugen (`setup/tasks/carton-trajectory-sim-db-20261130/`) und geprüfte Parallel-Trajektorien in den Produktivkatalog übernehmen.
- Betroffene Dateien/Bereiche:
  - `tools/run_carton_open_entry.py`
  - `uwa_cell_tasks/test/test_carton_open_entry.py`
  - `setup/tasks/uwa_program_library/trajectory-catalog/`
  - `setup/tasks/carton-trajectory-db-20261130/` (Re-Zertifizierung auf finalen Prüferhash)
  - `setup/tasks/carton-trajectory-sim-db-20261130/`
- Geplante Dienstneustarts / Hardwareaktionen: keine; N100-Schutzprogramm und Hardware unberührt.
