# Fortsetzung des Kartongriffs zum Drehen und Zeichnen, 02.12.2026

- Codex. Status abgeschlossen und freigegeben. Eigene Programmdateien,
  Program Library und lokale Planung freigegeben. Keine Hardware- oder
  Kamera-Lease übernommen.
- **Turn and draw held carton** in der installierten Program Library.
  Planen mit frischem Vierarmstart und bestätigter durchgehender Aufnahme.
  Echtbetrieb zuerst als ausdrückliche Motion Review und Trockenlauf.
  Aufrechte Endpose mit gehaltenem Karton. Keine Greiferkommandos.
- Modellabgleich zum Hub `5e5ec108` von 18:03 AWST mit tatsächlicher
  N100-Stellung. Beide alten Gelenkfolgen wurden bei abweichender
  Griffschließung verworfen. Die gespeicherte Karton- und Werkzeuggeometrie
  aus `bound_e009a722` bestand mit neuen Gelenkbahnen: 28 Phasen,
  487,974 s nominal, 130,431 mm kleinster Nachbararmabstand,
  17.598 Zustände der Controllerinterpolation.
- Library-Lauf `5ff0bad0a87c4308bf7e87cbe26272e4` mit interaktiver
  Vorschau, Qualifikation und separat geprüftem Dispatch-Format. Lokales
  Neuladen per Prozesswechsel nach freier Library, freier Motion Review
  und ohne aktive Actions. Neues Programm, Status und HTML-/JSON-Artefakte
  im Browser geprüft. Anschließender N100-Status ohne verfügbare Armdaten.
  Kein realer Lauf und kein Bild beauftragt.
- Offline-Demo mit archiviertem Griff `e009a722`: 26 Phasen ab
  `approach_y_max` mit identischen Positionen, Ableitungen, Zeitpunkten
  und Gruppen der drei beteiligten Arme. 361,431 s einschließlich
  Anschluss, 130,403 mm kleinster Nachbararmabstand. 77 Tests bestanden.
