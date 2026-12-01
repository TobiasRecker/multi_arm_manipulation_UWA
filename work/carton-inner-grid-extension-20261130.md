# Erweiterung Kartonraster Richtung innerer Tischrand / Tischspalt (PRO-Board-Bezug)

- Agent: Antigravity, 30.11.2026, 17:13 AWST (Australia/Perth). Status: **abgeschlossen** — alle betroffenen Dateien und Ressourcen ausdrücklich freigegeben.
- Grundlage: Nutzerwunsch + Codex-Übergabe [carton-grid-extension-gemini-20261130.md](carton-grid-extension-gemini-20261130.md).
- Durchgeführte Arbeiten:
  - `tools/build_carton_trajectory_db.py`: um `--poses-json`, `--weigh`, `--observations`, `--start-label` sowie `weigh-plan/proof.json`-Prüfung erweitert.
  - PRO-Board-Stichprobe (`setup/tasks/carton-inner-grid-20261130/inner-grid-poses.json`): 14 Posen (`U ∈ {140, 190, 240} mm × V ∈ {530, 590, 650, 710} mm` bei `Yaw = 86,8°` plus `±10°` bei `(190, 650)`) inkl. protokolliertem nominalem Tischrand-Überstand.
  - `home-start/` (`UR_HOME`, `--weigh`):
    - `carton-supported-weigh-v1`: 14/14 bestanden (13/14 parallel im Kandidatenkatalog, 1 seriell bei `(240, 710)`), 4/4 Benchmarks `REUSED 1:1` (77,9–81,8 %, 2,77×–3,07× schneller; reale Lage `U=192, V=648`: 81,8 %, 2,88×).
    - `carton-supported-simulation-v1`: 11/14 parallel im Kandidatenkatalog, 3/14 an der 40-mm-Grenze `left_front/right_front` abgelehnt (`(140, 650)`, `(190, 710)`, `(140, 710)`), 4/4 Benchmarks `REUSED 1:1` (85,9–88,8 %, 3,55×–3,78× schneller; reale Lage `U=192, V=648`: 88,8 %, 3,78×).
  - `recorded-start/` (`observations-before-plan.json`, `--weigh`, streng getrennt von `UR_HOME`): 2/2 parallel bestanden an der realen Kartonlage (`weigh-v1` 45,6 s, `simulation-v1` 68,3 s).
- Produktivkatalog, N100, Hardware und Kameras unverändert. Ergebnisse in `HANDOVER.md` eingetragen; alle Dateien/Ressourcen freigegeben.
