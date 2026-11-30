# 1:1-Bahnen für den Kartonansatz

- Agent Codex /root/approach, 30.11.2026 AWST. Status abgeschlossen.
- Offline-Planer `tools/run_carton_reuse_plan.py` und gezielte Tests.
  Bestehende N100- und Prüferquellen dienen unverändert zur Dateiabnahme.
- Aktuelle Modellbindung, paralleler Anschluss und neue Prüfberichte.
  Aktive Dienste, Kameras und Roboter werden für diese Prüfung nicht benötigt.
- Abnahme: Archiv-Hochanfahrt 7d124… identisch in Controllerwerten,
  anschließend neue Einfahrt und erfolgreicher Offline-Wiegenachweis.
  Beim synthetischen Versatz von 50 mm bleiben 35,218 von 46,013 Sekunden
  Controllerfahrt samt Übernahmenachweis erhalten. Die Offline-Vorbereitung
  dauert 9,482 statt 16,009 Sekunden im Vergleichslauf. Bei unveränderter
  Szene werden Hochanfahrt und Einfahrt in 2,581 Sekunden übernommen.
- Normales Staging und erneutes Lesen der beiden Review-Bündel bestätigen
  dieselben Controllerdigests und durchgehende Gruppengrenzen. Längere
  Quellen mit einem nicht passenden Ende bieten frühere Stillstandspunkte
  als nächste Kandidaten an. 16 gezielte Tests bestanden.
- Negativfall: 400 mm synthetischer Versatz in Welt −Y, gültiger Start.
  Die aktuelle FCL-Prüfung verwirft die alte Hochanfahrt bei rechts vorne.
- Replay- und Stage-Belege unter `setup/tasks/carton-trajectory-reuse.U7grQKmE/`.
