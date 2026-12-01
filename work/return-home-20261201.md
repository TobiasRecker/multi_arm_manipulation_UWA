# Return to Home nach dem Karton-Wiegehub, 01.12.2026

- Codex, Diagnose und Katalogkorrektur abgeschlossen. Beansprucht waren die Return-to-Home-Planung und die
  Registrierung des heutigen abgeschlossenen Hubs in der Program Library.
  Gespeicherte N100-Nachweise werden lesend geprüft. Offline-Katalogarbeit,
  Kamera-Leases und Hardware bleiben für andere Arbeiten verfügbar.
- Die Anfrage um 11:39 AWST bezog den abgeschlossenen Hub vom 26.11. ein.
  Die damalige Layoutsignatur passt nicht zum eingemessenen Modell. Der
  heutige Fortsetzungslauf liegt außerhalb des regulären Library-Laufordners.
- Den heutigen Hub um 11:32:22 AWST als `7d4aec8d5934437184acb8574d040d9d`
  eingetragen. Hash des ausgeführten N100-Hubreviews gegen den lokalen
  Staging-Beleg und dessen Controllergruppen gegen den ROSmini-Nachweis
  geprüft. Die passgenaue Griffpose und Geometrie sind archiviert.
- Der Katalog liefert den neuen Datensatz. Dieselbe Anfrage mit dem heutigen
  Hub besteht den Modell- und Startabgleich. Der alte Fallprofilnachweis ist
  an die frühere Ablage gebunden. Das Modell ergibt 20,0 mm vertikalen Spalt
  und einen Überstand der Kartonhülle von rund 109 mm über der um 0,44°
  geneigten rechten Tischplatte. Der vorhandene Ablegeplaner setzt eine
  horizontale Auflage voraus. Keine Ablagebewegung oder Öffnung vorbereitet.
- 24 Return-to-Home-Tests bestanden. Browseroberfläche aus der Sitzung nicht
  erreichbar. Katalogaufruf und Compiler mit den gespeicherten Eingaben
  lokal geprüft. Eigene Dateien, Program-Library-Planung und alle
  beanspruchten Bereiche sind wieder freigegeben.
  [Ablageprüfung](../../../setup/tasks/return-home-20261201/placement-audit.json) ·
  [Hubnachweis](../../../setup/tasks/uwa_program_library/7d4aec8d5934437184acb8574d040d9d/recovered-lift.json).

## Fortsetzung nach Nutzerbestätigung

- Nutzer bestätigt die aktuelle Greifstelle als Ablage einschließlich
  kurzen Fallens aus der aktuellen Halteposition. Codex arbeitet an der
  Programmplanung, dem an diesen Hub gebundenen Profil und der Vorbereitung
  der Motion Review. Der Schutzdienst und andere Arbeitsbereiche bleiben
  für laufende Arbeiten verfügbar.
- Aktuelle N100-Beobachtung mit vollständigen Kollisionsdaten, ohne bekannte
  Kollision und bei freigegebenem Arbeitsraum. Fall aus der Halteposition
  nominell 19,97 mm. Geometrisch projizierte Kontaktfläche 0,100 m²,
  geometrische Kartonmitte ca. 76 mm innerhalb des Patches. Der
  5-mm-Vertikalzuschlag und die 5-mm-Landestreuung sind Planannahmen.
- Armbewegung vor dem Öffnen entfällt. Öffnen, Fall, paralleler 150-mm-Rückzug
  und parallele Homefahrt mit Landestreuung offline bestanden. Erster
  Versuch mit der vergrößerten Hülle meldete ChArUco-Kontakt. Überlappung
  auf dieses Paar und Höhenband beschränkt, nachdem der horizontale
  Freiraum der physischen Modellhaut mit Streuung geprüft war.
- Start des Live-Runners für die Motion Review durch die automatische
  Berechtigungsprüfung abgelehnt. Keine Öffnung und keine Bewegung während
  dieser Fortsetzung.
- Regulärer **Plan only**-Aufruf mit erneutem N100-Iststart und Hydrogen
  erfolgreich. Gemeinsamer Rückzug in 6,84 s und gemeinsame Homefahrt über
  `upright_then_base` in 44,77 s. Keine offenen Planungsblocker.
  24 Return-to-Home-Tests bestanden. Eigene Dateien und Planungsworkflow sind
  freigegeben. Die Bedienerfreigabe in der Program Library steht aus.
  [Planungsergebnis](../../../setup/tasks/return-home-20261201/plan-only-verified/progress.json).

## Erneute Fehlerdiagnose um 14:53 AWST

- Der frühere Return-to-Home-Lauf war um 12:11 AWST erfolgreich. Beim neuen
  Kartongriff wurde um 14:49 AWST das Schließen bestätigt. Der Wiegehub
  brach noch vor der Bahnübergabe ab, weil `prepare_carton_weigh.py` auf
  dem N100 von der im eingefrorenen Hubnachweis gebundenen Datei abwich.
  Die Gelenke lagen beim anschließenden Snapshot innerhalb von 0,040 mrad
  des neuen Hubstarts.
- Return to Home bezog um 14:50 AWST erneut den Hub von 11:32 Uhr ein.
  Die aktuellen Gelenke wichen um bis zu 0,109 rad rechts vorne und
  0,258 rad rechts hinten von diesem früheren Hubende ab. Toleranz
  0,0005 rad. Der darauf folgende Versuch scheiterte um 14:52 AWST schon
  beim Auffinden des ROS-Statusdienstes. Der N100-Dienst blieb aktiv.
  Die gleichartige lesende Abfrage um 14:53 AWST gelang und meldete
  vollständige Daten und keine bekannten Kollisionen. Keiner der beiden
  Return-to-Home-Versuche erreichte eine Bewegungs- oder Öffnungsphase.
- Diagnose abgeschlossen, keine Laufzeitquelle geändert und kein
  Hardwarezugriff beansprucht.
  [Kontaktlauf](../../../setup/tasks/carton-contact-resume-20261201/n100-contact-reviewed.log) ·
  [Fehlgeschlagene Statusabfrage](../../../setup/tasks/uwa_program_library/f4657d996e944f7c9787fc95d5625c41/n100-observation.log).

## Erneuter Ablauf nach dem bestätigten Hub um 15:20 AWST

- Codex, abgeschlossen. Beansprucht waren die Return-to-Home-Planung und bei
  erfolgreichem Nachweis die Vorbereitung des vom Nutzer beauftragten
  Live-Laufs über die Bedienerfreigaben. Diagnose und Änderung der
  Aufgabenabfrage betreffen den Library-Runner.
- Der neu qualifizierte Wiegehub um 15:20 AWST ist abgeschlossen.
  N100-Abgleich des neuen Hubendes rechts vorne 0,076 mrad und rechts
  hinten 0,022 mrad. Arbeitsraum freigegeben, keine offenen Reviews,
  vollständige Kollisionsdaten, keine bekannten Kontakte.
- Wiederholung ausschließlich der lesenden ROS-Statusabfrage nach einem
  Discovery-Timeout einmalig in den Library-Runner aufgenommen. Der
  vollständige Hubnachweis wird bereits vor Kontaktfreigabe und
  unmittelbar vor dem Schließen geprüft. Laufende Aufgabenversionen
  künftig bis zum Abschluss erhalten.
- Das neue Hubprofil bindet die rechte Tischplatte und die benachbarte
  linke Platte aus demselben Hubnachweis. Die rechte Auflage kam in der
  Modellprüfung zuerst zum Kontakt. Plan only mit Iststart bestanden.
  Gemeinsame 150-mm-Rückzugsfahrt in 6,89 s. 42 gezielte Tests bestanden.
- Live-Lauf `b3b583e1f4e7472284429067e8ea8050` regulär gestartet.
  Öffnungsfreigabe mit aktuellem Bild in Motion Review, ID
  `cc22dbe9b5c64fe58f13d39f9af64c40`. Beide Greifer um 15:34:07 AWST
  offen bestätigt, jeweils POS 3. Der Bediener bestätigte die Ablage im
  nächsten Review. Der N100 bestätigte um 15:40:48 AWST den gemeinsamen
  Rückzug und um 15:41:38 AWST die gemeinsame direkte Homefahrt.
  Maximale Abweichung vom Ziel an den rechten Armen je unter 0,07 mrad.
  Library-Status `done`, Exitcode 0. Reguläre Fahrzeit 42,09 s ohne
  Bedienerwartezeiten. Eigene Dateien, Library-Workflow, OAK4-Lease und
  Hardwarezugriff wieder freigegeben.
  [Programmlauf](../../../setup/tasks/uwa_program_library/b3b583e1f4e7472284429067e8ea8050/progress.json).

## Fehlendes Ablageprofil nach dem Hub von 17:03 AWST

- Codex, Offline-Diagnose abgeschlossen. Beansprucht waren nur die
  Return-to-Home-Planung für diesen Hub und der zugehörige Ergebnisordner.
  Hardware, Kamera und parallele Zeichen-Demo bleiben verfügbar.
- Der Return-to-Home-Lauf um 17:39 AWST wählte korrekt den abgeschlossenen
  20-mm-Hub `f860eb079d13429fa65ae2b96200df74`. Modell und Halterstellungen
  waren plausibel. Abbruch vor Ausführung beim fehlenden an diesen Hub
  gebundenen Fallprofil. Das allgemeine Profil stammt vom 26.11.
- Der erneute lesende N100-Abgleich um 18:13 AWST bestätigt Armstellungen
  innerhalb 0,061 mrad des Planungsstarts, vollständige Kollisionsdaten
  und keine bekannte Kollision. Offline mit provisorischem Profil
  stationäres Öffnen bei 19,92 mm nominellem Spalt, anschließend paralleler
  Rückzug und parallele Homefahrt bestanden. Die 5 mm Vertikalzugabe sind
  eine Modellannahme. Plan ausdrücklich für Live-Ausführung gesperrt.
  Freigabe der konkreten Fallhöhe und Ablage steht aus. Dateien, Workflow
  und alle beanspruchten Bereiche wieder freigegeben.
  [Offline-Ergebnis](../../../setup/tasks/return-home-20261201/recheck-1703/summary.json).

### Ablageprofil nach Nutzerfreigabe

- Codex, abgeschlossen. Der Nutzer erlaubt bis zu 50 mm Fallhöhe für den
  aktuellen Karton an seiner ursprünglichen Auflage. Das Profil ist an
  den Hub `f860eb079d13429fa65ae2b96200df74`, seine Geometrie und die
  Auflage gebunden. Der normale **Plan only**-Lauf mit aktuellem N100-Start
  bestand. Nominell 19,95 mm mit 5 mm Planungszugabe. Geprüfte Folge:
  stationäres Öffnen, gemeinsamer Rückzug und parallele Homefahrt.
  Öffnen und Rückzug erfordern die regulären Motion Reviews. Keine
  Befehle gesendet. Profil, Workflow und beanspruchte Dateien freigegeben.
  [Planungsnachweis](../../../setup/tasks/return-home-20261201/recheck-1703/accepted-profile-plan/progress.json).

### Vorauswahl für gespeicherten Kartonhub

- Codex, abgeschlossen. **Use recorded carton lift** setzt **Put down**
  und **Bounded drop** für die erfasste Griffgruppe. In einem isolierten
  Chrome-Test wurden Klick, beide Arm-IDs, erzeugte Anfrage, änderbare
  Optionen und das manuelle Formular geprüft. JavaScript-Syntaxprüfung
  bestanden. Formular und beanspruchte Dateien wieder freigegeben.
