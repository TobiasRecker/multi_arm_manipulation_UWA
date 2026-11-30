# Automatisches Kalibriergerüst für die neuen Tischboards

Stand30.11.2026. Nutzer wählt ausdrücklich den bereits bewährten Ablauf,
bei dem die Arme automatisch verschiedene Ansichten des festen Tischboards
anfahren. OAK-Registrierung folgt danach. Die OAK4 könnte sich laut Nutzer
übers Wochenende gesetzt haben; ihre historische Pose wird für diesen Fit
nicht als Anker verwendet.

## Wiederverwendung und Anpassung

Das vorhandene `handeye_hardware` führt weiterhin erste Ansicht, Aufnahme,
geprüfte Messreihe, Unterbrechung/Fortsetzung und Offlineauswertung aus.
Der neue vorbereitete Modus heißt `fixed_optics_board_reference`.

- Beide PRO-Boards: DICT_5X5_250,10x7Felder50mm, Marker36mm, bedruckte
  Oberfläche3mm über Tisch. Historische Layouts bleiben erhalten.
- Bestehende individuelle Intrinsics und `T_tool0_camera` bleiben fest.
  Die Auswertung bestimmt ausschließlich `T_base_newboard`.
- Pro Rear-Arm zunächst derselbe Umfang wie die bewährte Reihe: erste
  Fitaufnahme plus40 automatisch geplante Ansichten, insgesamt33Fit-/8Prüfbilder.
  Die Prüfrollen stehen vor der Aufnahme fest und bleiben beim Resume erhalten.
- Neue Sollgrenzen0,1rad/s und0,2rad/s². Keine Übernahme des historischen
 0,05rad/s-Aufnahmetempos. Geschätzte Laufzeit erst aus dem konkreten Plan.
- Die erste Zielansicht berücksichtigt das größere Muster, den individuellen
  Hauptpunkt und die Verzeichnung: Ausgangsentwurf0,75m über dem Board und
 0,45m seitlicher Versatz zur eigenen Armbasis. Das ist ein Sichtentwurf,
  noch kein Nachweis einer erreichbaren kollisionsfreien Anfahrt.
- Keine zusätzlichen Laufzeitwächter, Schutzänderungen oder automatische
  Rückfahrt. Bestehenden Minimal-Ausführungspfad verwenden.
  Der gemeinsame Ausführungsclient verwendet dabei weiter das operative
  Modell; die vorbereitete neue Boardgeometrie wird getrennt offline geprüft.

## Vorbereitete Konfiguration

Bereits erzeugt unter `setup/calibration/pro_boards_20261130/acquisition_v3/`:
`layout.yaml` und `acquisition-profile.json`. Die Kameraformate und festen
Fokuswerte stammen aus den vorhandenen individuellen Profilen, aktuell
Rear-VGA640x480 mit LR406/RR404. Keine VGA-Matrix auf HD hochskalieren.
Die tatsächlichen Einstellungen vor der ersten Aufnahme bestätigen.

Die Boardmittelpunkte x=-0,075m links und+0,075m rechts, jeweils y=0,
und die Querorientierung sind ausdrücklich **grobe Planungsannahmen** im
jeweiligen Tischframe. Sie benutzen keine OAK-Pose und gehen nicht als
Messprior in den Boardfit ein. Die Basen, Kinematik und Wrist-Optik des
bisher übernommenen Modells bleiben erhalten. Eine andere plausible
Planungslage kann beim Vorbereiten über `--left-center X Y` beziehungsweise
`--right-center X Y` angegeben werden. Aus der ersten erreichten Ansicht
ist vor der ganzen Serie die tatsächliche Mustersicht zu beurteilen.

Neue Vorbereitung aus einem eingerichteten ROSmini-Terminal:

```bash
source src/multi_arm_manipulation_UWA/scripts/control_env.bash
ros2 run uwa_cell_control handeye_hardware prepare-board-reference \
  --output setup/calibration/pro_boards_20261130/NEUE_VORBEREITUNG
```

Vorhandene Vorbereitungsordner werden nicht überschrieben.

## Ablauf der realen Messung

Realer Zwischenstand30.11.2026: erste Anfahrt links hinten erfolgreich
ausgeführt; Board vollständig sichtbar,54Ecken bei640x480, Profilfokus406
fest bestätigt. Diese Sichtbilder sind noch keine gelenkzugeordneten
Fitbeobachtungen. Details in `work/pro-board-first-approach-20261130.md`.

Fortschreibung: beide automatischen41-Bild-Reihen abgeschlossen. Links
besteht die reine Boardlagenmessung mit den beibehaltenen Optikwerten.
Rechts besteht dieser Ansatz nicht; eine separat geprüfte Neuberechnung
der Intrinsics und Hand-Auge-Werte aus denselben33Fit-/8Prüfbildern besteht.
Der alte Fehlfit bleibt erhalten. Geprüftes Paket:
`setup/calibration/pro_boards_20261130/reviewed_calibration_bundle_v1.json`.
Keine automatische Profilaktivierung oder OAK-Registrierung. Keine aktiven
Fahrziele; Hardware/Kameras und Taskquellen ausdrücklich freigegeben.
Aktueller Stand in `work/pro-board-series-20261130.md`.

1. Zunächst links hinten, danach rechts hinten. Aktuelle Gelenke und
   tatsächliche Szene aufnehmen. Alte Fahrwege ersetzen keine neue
   Prüfung aus den aktuellen Stellungen.
2. Erste Anfahrt mit `plan-view --layout ...` vorbereiten, Vorschau prüfen
   und den konkreten Weg über den bestehenden Ausführungspfad freigeben.
   Bild-/Mustervollständigkeit und passendes Kameraformat/Fokus bestätigen.
3. `capture --arm ... --layout ... --camera-source http_vga --session ...
   --sample-id sample_000 --role fit` speichert die erste Ansicht.
4. `plan-series --arm ... --layout ... --camera-source http_vga --count 40
   --output ...` plant die automatische Folge; Vorschau prüfen.
5. `run-series BATCH --session SESSION --check-only` prüft die gebundene
   Folge. Erst der eigene Aufruf ohne `--check-only` führt sie aus und
   wertet danach im neuen Boardmodus aus. Keine Roboterfahrt durch bloßes
   Vorbereiten oder Auswerten. Bei Unterbrechung vorhandenes `resume-series`
   für fehlende Ansichten neu planen, statt Bilder oder Pläne zu überschreiben.

**Rechneraufteilung:** Zustandsaufnahme und reale Ausführung auf N100,
Planung/Offlineprüfung auf ROSmini, größere Sweeps auf titanpc im Container.
`plan-view`, `plan-series` und `resume-series` können dafür mit
`--state-file SNAPSHOT.json` den vorhandenen N100-Export aus
`tools/observe_calibration_start.py` lesen. Die Datei dient nur der
Offlineplanung; bei Ausführung werden die aktuellen Starts erneut verglichen.

**Vor dem realen Start noch erforderlich:** konkrete neue Anfahrten,
Szenenprüfung sowie Übernahme der geänderten Taskmodule und gebundene
Pfad-/Modellzuordnung auf dem N100. Die bisherige Workspace-Anpassung hat
keine laufenden N100-Module verändert oder Dienste neu geladen. Die obigen
Aufrufe beschreiben die bekannten Phasen, keine bereits ausgeführte oder
auf N100 bereitgestellte Messreihe. Schutzsoftware nicht für das Staging ändern.

## Neue Offlineauswertung

`fit SESSION` erkennt den vorbereiteten Boardmodus automatisch. Es schreibt
`board_reference_result.json`, ohne Intrinsics oder Hand-Auge neu zu fitten.
Alle Fitbilder gehen in einen gemeinsamen starren Boardlagenfit ein.
Prüfbilder werden unabhängig mit der festen Lösung projiziert und auf
Konsistenz geprüft. Vorhandene Ergebnisgrenzen bleiben1px mediane
Prüf-Reprojektion,5mm Boardpositions-RMS und0,5Grad Rotations-RMS.
Fehlgeschlagene Resultate bleiben als solche erhalten. Quelldateien und
unveränderte Optik werden per SHA256 gebunden. Keine automatische Aktivierung.

Nach zwei bestandenen Rear-Ergebnissen:

```bash
ros2 run uwa_cell_control handeye_hardware assemble-board-reference \
  --left-result LINKS/board_reference_result.json \
  --right-result RECHTS/board_reference_result.json \
  --output NEUER_KANDIDAT.json
```

Aktueller Stand30.11.2026 nach zusätzlicher rechter Neubefestigung: rechte
41-Bild-Reihe mit den zuvor bildlich erfolgreichen40Controllertrajektorien
und frisch geprüftem Anschluss wiederholt. Neue rechte Boardlage mit fester
aktueller Wrist-Optik bestanden und auf ROSmini/N100 übernommen; linke
Boardlage/physische Basen unverändert. OAK4 mit1,88224px bis01.12.03:50AWST
und USB-OAK mit0,78570px bis03:52AWST gültig. Kein erneuter Schutzdienstneustart.
Zuvor war das neue rechte Wrist-Profil separat qualifiziert und nach Freigabe
am15:13AWST gemeinsam aktiviert worden. [Aktivierung und Belege](../HANDOVER.md).

Der Kandidat enthält vier neue Board-zu-Basis-Transformationen. Die
Front-Anbindung entsteht durch Übertragung über die unveränderten übernommenen
Front/Rear-Basisrelationen. Das Ergebnis ist `candidate_not_activated` und
ersetzt die aktive Referenz nicht selbst. Erst nach Prüfung/Übernahme kommt
die frische OAK4-/USB-OAK-Registrierung als nächster Arbeitsschritt.
