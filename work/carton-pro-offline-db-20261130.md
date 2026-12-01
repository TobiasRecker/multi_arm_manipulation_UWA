# Kombinierte Karton-Trajektorien-Datenbank auf eingemessenem PRO-Offline-Layout

- Agent: Antigravity, 01.12.2026, 10:19 AWST (Australia/Perth). Status: **abgeschlossen (Zwischenstand gesichert, Ressourcen freigegeben)** — wartet auf Nutzerentscheidung für Neuberechnung/Nachprüfung auf neuer Standard-Signatur `3f1960812ef0…`.
- Stand `setup/tasks/carton-pro-offline-db-20261130/home-start/` (vor Server-Neustart auf `model_signature f22027e26918…` ohne Kamerastangen und ohne `--weigh`):
  - Alle **58/58** Rasterposen (29 je Programm) abgeschlossen; **54 parallele Trajektorien** in `home-start/trajectory-catalog/` aufgenommen (`26 carton-supported-weigh-v1` + `28 carton-supported-simulation-v1`).
  - Benchmark `carton-supported-weigh-v1` (6/6 abgeschlossen): **6/6 `REUSED 1:1`**, `68,6–82,0 %` Fahrzeit übernommen, **1,42×–3,37×** schneller (archivierte reale Kartonlage `U=191, V=647`: `82,0 %`, `48,2 s → 14,3 s`, **3,37×**). Die 6 `simulation-v1`-Benchmarks wurden durch den Server-Neustart unterbrochen.
- Zwischenzeitliche Modelländerung durch Codex (`work/measured-layout-and-tilted-support-20261130.md`):
  - `cell_layout_calibrated.yaml` enthält nun die zwei Kamerastangen-Kollisionszylinder (USB-OAK-Stange + OAK4-Mittelsäule) und geneigte Wiegehübe -> neue Standard-Signatur `3f1960812ef0fff7a62ca57ea4c8b948d2241a672b7944250a92766745bcdffd`.
  - `work/measured-layout-n100-cutover-20261130.md` ist noch als `In Arbeit` vermerkt; keine N100-/Hardware-/Standardlayout-Zugriffe durchgeführt.
- Alle eigenen Datei- und Workflow-Ansprüche ausdrücklich freigegeben.
