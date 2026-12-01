# Kombinierte Karton-Trajektorien-Datenbank auf eingemessenem PRO-Offline-Layout

- Agent: Antigravity, 30.11.2026, 17:29 AWST (Australia/Perth). Status: in Arbeit.
- Grundlage: Nutzerwunsch + abgeschlossene Codex-Umsetzung [physical_cell_offline.md](../docs/physical_cell_offline.md) (`cell_layout_pro_offline.yaml`, rechter Basisabstand `1,400215 m`) + [carton-grid-extension-gemini-20261130.md](carton-grid-extension-gemini-20261130.md).
- Auftrag:
  - `tools/build_carton_trajectory_db.py` um `--pro-offline-layout` (über `prepare_carton_pro_offline.isolated_prefix`) sowie exakte 4×4-Posen auf der eingemessenen rechten Tischoberfläche (`T_world_table_top['right']`) erweitern.
  - Kombiniertes 29-Posen-Raster (14 innere PRO-Board-Posen Richtung Tischspalt `U ∈ {140, 190, 240} mm × V ∈ {530, 590, 650, 710} mm` plus `±10°`, sowie 15 voll aufliegende rechte Tischposen `V ∈ {150, 270, 390} mm` inkl. `±30°`) für `carton-supported-weigh-v1` und `carton-supported-simulation-v1` ab UR-Home rechnen (Hochanfahrt + offene Einfahrt; ausdrücklich ohne `--weigh`, da der aktuelle Wiegeprüfer im geneigten `0,44°`-Tischmodell noch nicht freigegeben ist).
  - Benchmark an 6 ungesehenen Posen (inkl. der echten archivierten Kartonlage `carton-near-side.offline-pose.json`) sowie getrennte Iststart-Prüfung (`observations-before-plan.json`).
  - Ablage strikt im eigenen Katalog-Namespace `setup/tasks/carton-pro-offline-db-20261130/` (Standard-Produktivkatalog und N100-Schutzstand bleiben unberührt).
- Betroffene Dateien/Bereiche:
  - `tools/build_carton_trajectory_db.py`
  - `setup/tasks/carton-pro-offline-db-20261130/`
- Geplante Dienstneustarts / Hardwareaktionen: keine (reine Offline-Rechnung).
