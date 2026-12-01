# Kombinierte Karton-Trajektorien-Datenbank auf Standard-Signatur 3f196081 (inkl. Kamerastangen & Wiegehub)

- Agent: Antigravity, 01.12.2026, 10:23 AWST (Australia/Perth). Status: in Arbeit.
- Auftrag (Nutzerfreigabe 01.12.2026):
  - Die 54 vorhandenen `1,400 m`-Trajektorien aus `setup/tasks/carton-pro-offline-db-20261130/home-start/trajectory-catalog/` als Seed-Katalog gegen das neue Standardlayout `cell_layout_calibrated.yaml` (`3f1960812ef0…`, inkl. zweier Kamerastangen-Kollisionszylinder und geneigtem Wiegehub `--weigh`) nachprüfen und re-zertifizieren.
  - Für alle 29 Rasterposen × 2 Programme (`carton-supported-weigh-v1`, `carton-supported-simulation-v1`) ab UR-Home vollständig geprüfte Trajektorien inkl. `--weigh` erzeugen (bei Kamerastangen-Kollision oder fehlendem Seed automatische Neuplanung) und an 12 ungesehenen Posen (inkl. archivierter realer Kartonlage) benchmarken.
- Betroffene Dateien/Bereiche:
  - `tools/build_carton_trajectory_db.py` (Option `--seed-catalog` + Erfassung, welche Seed-Trajektorien 1:1 erhalten blieben)
  - Ergebnisverzeichnis `setup/tasks/carton-std-3f196081-db-20261201/`
- Abgrenzung: `work/measured-layout-n100-cutover-20261130.md` (Codex) ist noch als `In Arbeit` vermerkt. Keine Zugriffe auf N100, Hardware, Kameras, `cell_layout_calibrated.yaml` oder Produktivkatalog während dieses Laufs.
- Geplante Dienstneustarts: keine (reine Offline-Rechnung, Domain 74 / LOCALHOST).
