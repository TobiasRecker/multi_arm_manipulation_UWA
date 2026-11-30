# Bahnreferenzen für die Program Library

- Agent: Codex Katalog. Status: abgeschlossen, 30.11.2026, Australia/Perth.
- Bereich: lokaler Bahnkatalog und zugehörige Offline-Tests.
- `TrajectoryCatalog` speichert SHA256-gebundene Controllergruppen einmalig,
  führt bis zu drei unterschiedliche Referenzen je Phase und übernimmt
  Ausführungsbelege über den Program-Library-Worker.
- Sieben gezielte Tests bestanden. Aus 7d124f9a… und der Offline-Luftprobe
  lokal eine Hochanfahrt, eine Einfahrt und 62 Folgegruppen probeweise in
  einen temporären Katalog aufgenommen. Die Sollwertkennungen stimmen mit
  den jeweiligen Archiven überein. Der Import mit echten Abschlussbelegen
  akzeptierte die belegte Hochanfahrt und Einfahrt aus 7d124f9a….
- Geplante Dienstneustarts: keine.
