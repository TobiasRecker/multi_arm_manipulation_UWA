# PRO-Boards im regulären Kamerapfad

- Status: Punkt2 umgesetzt und geprüft; Vorgehen3/4 dokumentiert,
  30.11.2026, Australia/Perth, Codex. Referenzübertragung ausstehend.
- Nutzer bestätigt beide Boards befestigt und bedruckte Flächen exakt3mm
  über Tischplatte (Nutzerangabe, keine eigene Höhenmessung).
- Auftrag: neue Boarddefinitionen im regulären Auswertepfad übernehmen.
  Punkte3/4: bestes Vorgehen zum Übertragen der Referenzen und Registrieren
  beider OAKs erläutern. Keine neue Roboterfahrt aus dieser Frage ableiten.
- Bereiche: eigene Hardware-Boarddefinition, OAK-Suchkonfiguration und
  Bild-/Sitzungsverbraucher, gezielte Offlineprüfungen, Dokumentation in
  beiden Repositories. Aktive Schutzsoftware, native Sicherheit und
  Geschwindigkeiten bleiben unberührt. Keine Dienstneustarts geplant.
- Simulation und historische Kalibrierquellen erhalten; neue Boardframe-
  Zuordnung nicht durch Umbenennen alter T_base_board-Werte vortäuschen.

## Abschluss

Regulärer OAK-Suchpfad, Karton-Sitzung mit dynamischem ID-Bereich, Karton-
Bildprüfung, linke Stift-Bildprüfung und feste Capture-Auswahl auf eigene
PRO-Hardwaredefinition umgestellt. Neue Quell-/Taskhashbindung umfasst
Definition, Zuordnung und Helper. Symlink-installierte feste Capture-
Implementierung zeigt auf den aktualisierten Quellstand. Keine laufende
GUI/Sitzung neu geladen oder N100-Taskquellen übertragen; neue Aufnahme-
Prozesse verwenden den aktuellen Quellstand. Historische Layout-/Basisquellen
und mobile A4-Definition erhalten.

Neue Basisdatei bleibt explizit pending_reference_transfer mit leerem robots-
Objekt. Kamera-zu-Board-Messung möglich, neue Robotikreferenz bis passender
Frameübertragung nicht veröffentlichen oder verwenden. Keine zusätzliche
Laufzeitüberwachung und keine Änderung am Schutzprogramm.

110 gezielte Tests im letzten gemeinsamen Lauf bestanden, Protokoll:
`setup/tasks/pro-board-runtime-20261130/pytest-final.txt`. Erstlauf einiger
Stift-Ausführungstests scheiterte am fehlenden protection_backend-Modul
der älteren installierten Motion-Kopie; erneuter Test mit aktuellem Motion-
Quellpaket bestand. Keine Schutzquelle dafür bearbeitet oder installiert.

Regulärer Boarddetektor an gespeicherten nativen Installationsfotos:
35Marker/54ChArUco-Ecken je Board in beiden Kameras. Metrischer OAK4-Prüffit
rechts2,225px oberhalb der unveränderten2px-Grenze; kein angenommener Fit.
Links1,769px; USB links0,461/rechts1,054px. Fotos vor der abschließenden
Befestigungsbestätigung; endgültige Referenz braucht neue Aufnahmen.
Bildmessnachweis `setup/tasks/pro-board-runtime-20261130/regular-detector-validation.json`.
Vorgehen für Wrist-gestützte Referenzübertragung und anschließende externe
Kameraregistrierung unter `docs/pro_board_commissioning.md`.
