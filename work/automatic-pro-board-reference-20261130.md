# Automatische Messreihe für die befestigten PRO-Boards

- Status: Softwareanpassung und Offlineprüfung abgeschlossen,30.11.2026, Codex.
  Reale Folgearbeit inzwischen unter `work/pro-board-series-20261130.md`
  abgeschlossen: beide41-Bild-Reihen und geprüftes Kandidatenpaket vorhanden.
  Software-/Taskquellen und Hardware ausdrücklich wieder freigegeben.
- Nutzer präzisiert: Arme fahren automatisch um die festen Tischboards;
  nicht die manuelle mobile Sechskamera-Aufnahme. OAK-Registrierung danach.
- Nutzerhinweis: OAK4 könnte sich übers Wochenende gesetzt haben, thermische
  Änderungen möglich. Alte OAK-Pose nicht als verlässlichen Messanker verwenden.
- Wiederverwenden: handeye_hardware, geprüfte Aufnahmewege, unabhängige
  Prüfaufnahmen, Unterbrechung/Fortsetzung und Minimal-Ausführung.
- Neu: getrennte vorbereitete PRO-Aufnahmekonfiguration und reine Boardlagen-
  Auswertung mit fest übernommenen individuellen Intrinsics und Hand-Auge.
  0,1rad/s beibehalten. Keine Schutzänderung, keine reale Fahrt/Power/Play,
  keine automatische Referenzaktivierung oder OAK-Kalibrierung.
- Bereiche: Hardware-Aufnahme/Offlineauswertung, Layout-Wörterbuchvalidierung,
  gezielte Softwaretests und Dokumentation. Keine Dienstneustarts geplant.

## Ergebnis

Neue vorbereitete Konfiguration für den vorhandenen handeye_hardware-Ablauf,
keine neue Robotersteuerung. `prepare-board-reference` friert das bestehende
Roboter-/Wristmodell ein und setzt die neue PRO-Geometrie als Aufnahmeziel.
Erste Zielansicht mit75cm Höhe/45cm seitlichem Versatz und gemessenem
Hauptpunkt; Kameraparameter nicht neu fitten. Pose des Boards im Tischframe
ausdrücklich nur Planungsannahme, im Solver nicht als Prior benutzt.

Neuer Solver fit_reference schätzt ausschließlich die starre Boardlage aus
den Trainingsbildern und bekannten Flanschposen. Prüfaufnahmen gehen weder
in Startwert noch Zielfunktion ein. Bestehende1px-/5mm-/0,5Grad-Kriterien und
Mindestansichtszahlen erhalten. Keine Ausreißer entfernt. Alte Intrinsics und
T_tool0_camera bleiben unverändert, OAK-Posen keine Eingaben des Fits.
Quelldateien/Optik SHA256-gebunden, Ergebnis aktiviert=false.

41Ansichten pro Rear-Arm wie im bewährten Gerüst, davon33Fit/8Prüfung.
Neuer Modus0,1rad/s/0,2rad/s², historische Aufnahmemodi getrennt erhalten.
Geprüfte Einzelpfade, Rollen, Resume und Minimal-Ausführung wiederverwendet.
Gemeinsamer Ausführungsclient verwendet im neuen Modus das operative
Standardmodell; neue Boardgeometrie wird im endlichen Offlinepfad geprüft.
Keine Schutzänderung oder neue Laufzeitwächter.

`assemble-board-reference` überträgt beide gültigen Rear-Ergebnisse über die
übernommenen Front/Rear-Basisrelationen zu einem Vierarm-Kandidaten; dessen
Status bleibt candidate_not_activated. Referenzübernahme und OAK-Registrierung
bleiben spätere Schritte nach den neuen realen Aufnahmen.

Vorbereitung: `setup/calibration/pro_boards_20261130/acquisition_v3/`,
`layout.yaml` und `acquisition-profile.json`. v1/v2 waren reine Zwischenstände
der Sichtauslegung; keine davon angefahren oder als Kalibrierung übernommen.
CLI-Hilfe und echte Offlinevorbereitung auf ROSmini erfolgreich ausgeführt.
48 passende Tests bestanden, Protokoll
`setup/tasks/automatic-pro-board-reference-20261130/pytest-final.txt`.
Früherer Projektions-Test deckte unzureichenden Bildausschnitt der linken
Handkamera auf; seitlicher Versatz angepasst. Endstand passt rechnerisch mit
dem ganzen Träger in beide Rear-Bilder, noch keine reale Erreichbarkeitsprüfung.

Vor Benutzerstart müssen aktuelle Iststellungen/Szene aufgenommen und die
neuen Verbindungswege vollständig geplant werden. Danach passende Taskmodule
und Artefaktpfade auf N100 stagen, ohne Schutzinstallation zu ändern.
In diesem Auftrag keine Roboter-/Kamera-/Power-/Play-Aktion, keine Treiber-
oder Dienständerung und keine N100-Taskinstallation durchgeführt.
Bedienung: `docs/automatic_pro_board_reference.md`.
