# Automatische PRO-Boardmessreihe

- Status: abgeschlossen für Aufnahme, Auswertung und geprüftes Kandidatenpaket.
  Rechte Auswertung mit alten Optikwerten nicht bestanden; neue rechte
  Optik aus derselben Messreihe separat qualifiziert.
  30.11.2026, Codex. Hardware, Wrist-/OAK-Kameras, N100-Ausführungsworkflow
  und Vierarmstellungen ausdrücklich wieder freigegeben. Kein aktives Ziel.
  Eigene Quell-/Dokumentationsdateien, private Taskmodule, Kalibrierworkflow
  und Hardware ausdrücklich freigegeben. Sitzungen/Kandidaten als benötigte
  Ergebnisse erhalten; keine laufenden eigenen Rechenjobs oder Aufnahmen.
  Auftrag: alles vorbereiten
  und nach nachgewiesenem Abschluss der parallelen N100-Schutzarbeiten
  beginnen. Keine weiteren Armbewegungen während dieser Arbeiten.
- Start: erfolgreiche erste Sicht links hinten; Fokus406 fest,54Ecken.
  Endgelenke und portable Modell-/Checkerbindung aus erster Anfahrt vorhanden.
- Eigene Bereiche: endliche Offline-Messreihenplanung auf titanpc,
  kamera-/taskseitige Vorbereitung und isoliertes N100-Task-Staging,
  Dokumentation. Schutzquellen, Treiberdienste und deren Abnahme nicht ändern.
- Parallelstand: Kandidat `ros-joint.t7QsG7Bj`, reale Übernahme/Abnahme läuft
  laut HANDOVER. Dienst allein als `active` reicht nicht als Fertigmeldung.
  Vor Start positiven Abschluss der Betriebsabnahme und tatsächlich aktive
  Runtime feststellen; neue Taskbindung daran erneut prüfen.

Aktueller Parallelstand: N100-Abnahme erfolgreich abgeschlossen; Program-
Library-Agent hat seine Dateien am30.11. um14:34 ausdrücklich freigegeben.
Keine fremden Dateien, Dienste oder Hardware-Leases für die Fortsetzung
übernommen. Eigene Quellen ausschließlich im bekannten Kalibriertask.
- Nutzerfreigabe zum Start nach Abschluss gilt weiter. Keine erneute
  pauschale Rückfrage allein wegen Wartens; konkrete Pfade offline prüfen
  und normale aufgabenbezogene Review-/Startbindung erhalten.

## Startvoraussetzungen erfüllt

- Reale N100-Abnahme dokumentiert abgeschlossen, Runtime jetzt
  `/home/rosmatch/uwa-ur-runtime/minimal-candidates/ros-joint.t7QsG7Bj`.
  `after-ready.json` und `final-verification.txt` im separaten Schutzauftrag
  bestätigen ROS READY aller vier Arme,596 vollständige Meldungen ohne
  Warnung/Konflikt, keine Trajektorien, Quellalter maximal69,655ms.
- Vollständige Folge auf titanpc geplant. Ein Übergang überschritt die
  vorhandene83,333mm/s-TCP-Grenze. Ansichten36/37 vertauscht und sämtliche
  betroffenen Wege erneut geprüft; keine Tempoabsenkung. Finale reine
  Fahrzeit218,803434084s,40Folgeansichten,33Fit-/8Prüfbilder einschließlich
  erster Aufnahme, alle sechs Armpaare und vollständige Öffnungshüllen.
- Finale Prüfung `pro-board-series-order-20261130-02`: Controller-Grenzratio
  1,0 bei0,1rad/s und0,2rad/s², größte TCP-Stichprobe74,442mm/s, kleinster
  Arm-Sphärenabstand253,279mm. Angenommene aufrechte Ständerhülle34x34x200cm,
  kontinuierliche untere Abstandsschranke185,590mm. Board-/Ständerlage sind
  weiterhin Bild-/Planungsannahmen, kein aktivierter neuer Zellbezug.
- Task unter `~/uwa-ur-runtime/tasks/pro-board-series-20261130/left-v1/`.
  Nur private Kamera-/Taskmodule, keine Schutz-/Treiberüberschreibung.
  Operative Modellgeometrie/Assets/Konfiguration und acht Checkerhashes mit
  vorigem Offlinekontext abgeglichen. Aktueller Start bestätigt.
- Erste reguläre Fitbeobachtung `sample_000` gespeichert:54Ecken,VGA640x480,
  fester Fokus406, drei unterschiedliche dekodierte Bildpayloads. Ganze
  Folge über reguläres `check_only` auf N100 bestanden, kein Fahrbefehl dabei.
- Gebundene Review `1412ab7658624fbb968090d6928a8567`, SHA
  `a42c1a7f1b7e84f572f91bfacea532a4feca5730a331a83c278c93e830522363`.
  Nutzer hat Start nach erfolgreichem Abschluss der Schutzarbeiten ausdrücklich
  beauftragt. Diese Bedingung ist erfüllt; konkrete Revision für Ausführung
  bestätigen, ohne pauschales Aufgabenvertrauen zu ändern.
-32gezielte Offline-Tests bestanden, einschließlich vollständiger PRO-
  Armpaarprüfung, unveränderter Punkte und normaler Reviewbindung je Segment.

## Linke Messreihe abgeschlossen

- Erste Beobachtung plus40Folgeansichten regulär aufgenommen,33Fit/8Prüfung.
  Alle41Beobachtungen akzeptiert,50–54Ecken pro Bild. Review erfolgreich beendet.
  Kein Rückweg oder Greifer-/Programmkommando. Linker Rear-Arm bleibt am
  letzten aufgenommenen Ziel stehen; alle anderen Arme während der Folge fest.
- Boardfit bestanden: unabhängige mediane Reprojektion0,165738px,
  Boardpositions-RMS0,277385mm, Rotations-RMS0,051875°. Interne Konsistenz,
  kein externer Nachweis absoluter Zellgenauigkeit. Keine Profilaktivierung.
- Ganze Sitzung lokal `setup/calibration/pro_boards_20261130/left-session/`.
  Eingabedateien/-bilder gegen sämtliche gespeicherten SHA256 geprüft;
  erneuter Offlinefit auf ROSmini stimmt in der Pose bis1e-12 mit dem
  N100-Ergebnis überein. Nachweis `local-verification.json`.

## Rechte erste Anfahrt und Sichtprüfung

- Titanpc-Lauf `pro-board-right-approach-20261130-01`, aus der vorgesehenen
  linken Endstellung; volle Kollisionsmodelle. Unveränderte0,1rad/s,
  28,498128120s, größte TCP-Stichprobe59,758mm/s, Controllergrenzratio1,0.
- Nach bestandener linker Reihe tatsächlichen Vierarmstart verglichen,
  maximale Differenz0,0000709rad. Neue Runtime-Modellgeometrie und Quellen
  erneut abgeglichen und Taskbindung aktualisiert. Review
  `ae9c9af99cdf4cdc9d625a742c8608ed` gebunden und aufgrund derselben
  bedingten Nutzerfreigabe ausgeführt. Controller erfolgreich nach31,436s.
- Rechtes Wrist-Bild640x480,54Ecken, fester Profilfokus404 bestätigt,
  drei unterschiedliche JPEG-Payloads. Sicht-/Planungsbild unter
  `setup/tasks/pro-board-series-20261130/right-first-view-image/`.
- Rechte vollständige Folge wird mit frischem Bild und tatsächlichem
  Anfahrtsende im Containerlauf `pro-board-right-series-20261130-01` geplant.
  Quelle weiter Wrist, keine OAK-Pose als Einmessanker.

## Rechte Folge geprüft, nativer Programmstatus unterbricht den Start

- Rechte40Folgeansichten einschließlich vollständiger Controllerintervall-
  prüfung bestanden:207,888852631s,0,1rad/s,0,2rad/s², Controllergrenzratio1,0,
  maximale TCP-Stichprobe82,054mm/s. Arm-Sphärenabstand mindestens400,826mm,
  Ständerhülle kontinuierlich mindestens253,589mm. Keine Ansichtsumsortierung
  oder Tempoabsenkung erforderlich.33Fit-/8Prüfbilder einschließlich Startbild.
- Erste reguläre rechte Fitbeobachtung `sample_000` gespeichert:54Ecken,
  Fokus404 fest,VGA640x480. Ganze Folge auf N100 `check_only` bestanden.
  Rechte Sitzung auf N100 `.../pro-board-series-20261130/right-v1/session/`.
- Review `045f96bcaa1142ed93d86b9933823b3c` für die geprüfte Folge gestartet;
  beim ersten Segment Timeout. Sollzeit1,44762026s, vorhandenes unpausiertes
  Ausführungsbudget15,2381013s. Ursache des Befehlsstillstands: natives
  `ros.urp` rechts hinten stand aufSTOPPED, SicherheitNORMAL, AntriebeRUNNING.
  Journaleintrag Reverse-Verbindung ab14:13:33AWST getrennt; GUI-Status
  bestätigtSTOPPED um14:13:44. Auslöser des nativen Programmendes offen.
- Tatsächlich gemessene größte Gelenkänderung zum Start0,0000371rad,
  aktuelle sechs Geschwindigkeiten0; Controllerphase-0,196246855s und
  vorgemerktes Ziel `e22f1209-4e34-42a3-86e2-70f3e29eadec` noch aktiv.
  Kein behaupteter Kollisions-/Geschwindigkeitsstopp; Schutzdaten verfügbar,
  Konflikt- und Warnlisten leer. Kein weiterer Fahrbefehl ausgelöst.
- Ausschließlich dieses fehlgeschlagene Ziel per action-Cancel storniert,
  return_code0 und UUID bestätigt; danach alle vier `action_active=false`.
  Kein globaler Stopp, kein DashboardStop/Play, kein Dienst-/Codeeingriff.
  Fehlversuch und Nachweise lokal unter
  `setup/tasks/pro-board-series-20261130/right-failed-attempt-v1/` erhalten.
- Separate Nutzerfreigabe ausschließlich für DashboardPlay des bereits
  geladenen `ros.urp` rechts hinten angefragt, Antwort ausstehend. Grund:
  Workspace-AGENTS erklärt Power/Brake/Play als getrennte explizite
  Bedienaktionen; die bisherige Review schloss Programmstarts aus.
- Fortsetzung erneut ohne Fahrt geprüft und als eigene Revision vorbereitet:
  `4a9c181e3870447cb3ee7741d4378985`, SHA
  `49a480f2241cc535736a7dc76b279d28a3457dec3118d246432ce24f8c3f90c7`.
  Titel **PRO right board: loaded-program Play and 40 checked views**.
  Statuspending, `program_start_arms=[right_rear]`. Bisherige Revisionen
  erhalten; ursprüngliche Wegpunkte, Zeiten und Bildrollen unverändert.
- Nach ausdrücklicher Play-Freigabe oder entsprechender konkreter GUI-
  Freigabe: `startup-request.json` mit tatsächlicher Nutzerfreigabe versehen,
  diese Review/SHA bestätigen und `launch.bash execute` verwenden. Wrapper
  erlaubt über bestehendes `ur_bringup --review-*` nur Play für rechts hinten,
  keine Stop-/Power-/Brake-/Load-Befehle. Vorher kein Ziel aktiv. Nach Play
  regulärer Iststartvergleich und erneute segmentweise Reviewbindung.
  Auswertung der rechten Reihe anschließend lokal aufROSmini vorgesehen.

## Play ausdrücklich freigegeben und rechte Folge fortgesetzt

- Nutzer bestätigt „ja bitte“ und nach der Unterbrechung erneut „bitte
  weitermachen“. Dies gilt für den konkret angefragten Play-Schritt rechts
  hinten und die unverändert geprüfte rechte Messreihe.
- Vor Fortsetzung aktuelle vier Stellungen erneut gelesen. Größte Abweichung
  zum geprüften Start0,00007296rad, alle vier ohne aktive Ziele; keine
  globale Pause oder Kollisionsmeldung. Gebundene Review/SHA unverändert.
- Nur `ros.urp` rechts hinten über vorhandenes `ur_bringup --review-*`
  perPlay gestartet. Kein Stop, Power, Brake, Load oder Dienstneustart.
  Reguläre Aufnahme erfolgreich angelaufen; erste Folgeaufnahmen54Ecken.
- Aktive Revision `4a9c181e3870447cb3ee7741d4378985`, Ausführungskonsole auf
  N100 `.../right-v1/restart-v3-console.log`. Vollständige Auswertung und
  lokale Sicherung folgen nach Ende der Aufnahme. Bis dahin keine fremden
  Armbewegungen in diesen geprüften Vierarmzustand hinein auslösen.

## Abschluss und eigenständige rechte Optikqualifizierung

- Rechte Folge nach dem einzigen freigegebenenPlay vollständig beendet:
  erste Aufnahme plus40Folgeansichten,33Fit/8Prüfung,39–54Ecken pro Bild.
  Ausführungsreview `4a9c181e3870447cb3ee7741d4378985` ist `done`.
  Alle vier Controller ohne aktive Ziele, Kollisionsdaten verfügbar,
  keine Konflikte oder Warnungen. Hardware und Kameras freigegeben.
- `right-session/board_reference_result.json` ist der unveränderte Fehlfit
  mit alten Optikwerten:0,858178px/10,179mm/0,617125°. Kein Ergebnis durch
  Lockerung der1px/5mm/0,5°-Grenzen oder Bildausschluss passend gemacht.
- Containerdiagnose `pro-board-optics-diagnostic-20261130-01` auf titanpc:
  nur gespeicherte Eck-/Gelenkdaten, getrennte fit-/validation-Rollen.
  Neue Intrinsics mit altem Hand-Auge-Wert:fehlgeschlagen. Alte Intrinsics
  mit neuem Hand-Auge-Wert:bestanden,0,529951px/2,334618mm/0,095896°.
  Neue Intrinsics plus neue Hand-Auge-Werte:bestanden,
  0,280068px/1,534655mm/0,229958°. Alle33Fitbilder beibehalten, acht
  unabhängige Prüfbilder nicht für Parameterschätzung verwendet.
- Neue rechte Intrinsics: unabhängige Bildfehler0,112–0,214px. Hand-Auge-
  Änderung relativ zum bisherigen Profil5,656mm und2,980°. Das ist ein
  Parametervergleich; eine tatsächliche mechanische Bewegung der Kamera
  oder eine Ursache der älteren Modellabweichung ist nicht nachgewiesen.
- Geprüfter Kandidat `setup/calibration/pro_boards_20261130/right-recalibrated-optics-v1/`
  enthält getrennte Intrinsics-, Hand-Auge- und Boardreferenzdateien.
  Alle Originalbilder/-metadaten gegen die gespeicherten SHA256 geprüft;
  alle41rechten Beobachtungen erhalten. Alte aktive Profile unverändert.
- Vierarmige Boardzuordnung als `base_bindings_candidate_v1.json`,
  Paketmanifest `reviewed_calibration_bundle_v1.json` im Kalibrierwurzelordner.
  Bestehender Transfer über unveränderte adoptierte Basispaare verwendet.
  Neuer Ergebnistyp `wrist_recalibrated_board_reference` verlangt getrennt
  bestandene Optikprüfung und dokumentierte unabhängige Rollen; aktiviert
  keine Profile.33gezielte Offline-Tests bestanden.
- Eigene Dateien, Workflow, Kamera-/Roboterzugriff ausdrücklich freigegeben.
  Keine eigenen laufenden Rechenjobs. Relevante Ergebnisse lokal und auf
  N100 erhalten. Weitere Arbeit: rechtes geprüftes Wrist-Profil und beide
  Boardzuordnungen übernehmen, anschließend neue OAK-Registrierung.
  Dies ist ein separater Übernahmeschritt; aktuelles Paket bleibt
  `validated_candidate_not_activated`, aktive PRO-Datei weiterhin pending.
