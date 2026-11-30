# Erste reale Anfahrt zur PRO-Boardaufnahme

- Status: erste Anfahrt abgeschlossen,30.11.2026,13:42 AWST, Codex.
  Links hinten steht in erster Sichtposition; vollständige Mustersicht und
  fester Profilfokus bestätigt. Automatische Folgemessreihe noch nicht gestartet.
- Nutzer beauftragt Prüfung und anschließende Durchführung der Anfahrt.
  Zuerst links hinten zur ersten Ansicht,0,1rad/s. Konkrete Bahn vor
  Ausführung in der bestehenden Review/Vorschau bereitstellen.
- Bereiche: vorhandene N100-Zustandsaufnahme, endliche Offline-Anfahrplanung,
  Task-Staging/Review, Dokumentation. Keine Schutzquellenänderung,
  kein automatisches Schutzquittieren oder Tempoabsenkung.
- Neuer Befund aus paralleler Übergabe: zuletzt alle vier Schutz-Eingänge
  veraltet,0geprüfte Paare. Vor Start aktuellen Zustand lesend prüfen.
  Neueste lokale Exportreferenz ist noch24.11.; passende30.11.-GUI-Logs
  und aktueller N100-Status verwenden. Historische Armzustände nicht als
  frischen Planungsstart ausgeben.

## Aktueller lesender Befund, 13:04 AWST

Vorhandenes `protection.sh status --mode hardware` auf der aktiven N100-
Runtime abgefragt. Ergebnis: `collision_data_available=false`, alle vier
Arme in `unavailable_arms`, `pairs=[]`. Vier Controller bestätigt, alle
`action_active=false`, keine globale Pause. Das ist keine aktuelle
Gelenkaufnahme und kein Nachweis einer kollisionsfreien Szene.

Keine Fahrt oder Schutzänderung ausgeführt. Konkreter nächster Schritt zur
Freigabe vorgelegt: bestehenden Kollisionsdienst einmal neu starten, damit
RTDE-Verbindungen und Zeitzuordnung neu entstehen; währenddessen kurze
Unterbrechung der Kollisionsprüfung. Danach frische gemeinsame Gelenkdaten
und Kollisionsstatus prüfen, erst dann den aktuellen Anfahrtsstart exportieren.
Dieser Stand ist überholt: Nutzer hat den einmaligen Neustart ausdrücklich
freigegeben; siehe folgenden Abschnitt.

## Neustart und Planungsstart

- Neustart13:13:11 AWST nach erneuter Bestätigung aller vier Controller ohne
  aktive Trajektorie. Danach `collision_data_available=true`, keine fehlenden
  Arme, Konflikte oder Warnungen. Keine weiteren Dienstneustarts ausgeführt.
- Nutzerkorrektur: für reine Offlineplanung auch ältere gespeicherte
  ROS-Gelenkdaten nutzbar, solange Stellung bestätigt unverändert. Vor
  Ausführung Startvergleich. Kein neuer Laufzeit-Frischewächter.
- Bestehender N100-Modellexport und gemeinsame Istgelenke13:14 AWST unter
  `setup/tasks/pro-board-first-approach-20261130/observation-1314/`.
  ROS zusätzlich13:16 AWST unter `/uwa_hardware/<arm>/joint_states` gelesen.
  Drei Arme stimmen bis0,000072rad überein, RF unterscheidet sich um
  0,008385rad. Alter/Quelle beibehalten; kein ROS-Header als unabhängiger
  RTDE-Frischenachweis ausgegeben. Planung aus gemeinsamem direkten RTDE-Stand.

## Geprüfte Anfahrt

- Endlicher Containerlauf `pro-board-approach-20261130-03` auf titanpc,
  Ergebnis `setup/tasks/pro-board-first-approach-20261130/result03/output/`.
  Eingabekorrekturen bei Läufen01/02 dokumentiert durch deren Logs;03 bestanden.
- Nur `left_rear`,26,506787996s, unveränderte0,1rad/s-Grenze. Kein Rückweg,
  Greiferbefehl, Programmstart oder automatischer Messreihenstart.
- Operative kanonische Kollisionsgeometrie/Assets und sämtliche acht
  exportierten Checker-Modulhashes stimmen mit N100 überein. Vollständige
  Öffnungshüllen und aktuelle Stellung aller vier Arme enthalten. Bahn auch
  im PRO-Modell geprüft. Kleinster Arm-Sphärenabstand0,414330m.
- TCP-Stichprobe entlang der zeitgebundenen Bahn maximal0,04751m/s am
  tool0,0,04741m/s an der Greiferreferenz, vorhandene Grenze0,083333m/s.
- Szenenbild `setup/oak4/photos/20261130-131641-standard-8aa4756a/standard.png`.
  Zusätzlicher angenommener Ständerquader mit Mittelpunkt[-0,855,-0,02,1,9]m,
  Größe[0,34,0,34,2]m. Sichtbare Fußlage über linkes Board bildlich abgeschätzt;
  Board-Weltbezug weiterhin nur Planungsannahme. Vollvolumige Armhüllen mit
  analytischer Intervallinflation: untere Abstandsschranke0,091447m.
  Ständer außerhalb des angenommenen Quaders und unbekannte Szene nicht erfasst.

## Konkrete Freigabe vorbereitet

- N100-Taskverzeichnis `~/uwa-ur-runtime/tasks/pro-board-first-approach-20261130/review-v1/`.
  Private ReviewStore-Kopie mit zusätzlichem Tasknamen; operative Schutz-
  und Treibermodule unverändert. Kein dauerhaft neuer Schutzpfad.
- Review `16d231f81301472aad0ef022608f9b7b`, SHA
  `cec3df0c5656f93646a8116f90307bd234f63c5a5f93d5eabb1225c95bfd9ab7`.
  Titel **PRO board first view: left rear only, 26.5 s**. Status `pending`.
- Sequenz-SHA `553d2c38055bd18b2874cbebb86956d9b2d97e40c887ec469def6cd57e825755`.
  Vorbereitungsaufruf hat gebundene Quellen und Trajektorien auf N100 geprüft;
  keine Roboterbefehle. GUI-Freigabe startet allein keine Fahrt.
- Portable RViz-Meshes und26,5068s-Timeline geprüft. Drei gezielte Tests
  belegen Hash-/Arbeitsraum-/Entscheidungsbindung und fehlende Übernahme
  fremden Aufgabenvertrauens. Neuer Kalibrier-Task bleibt ausdrücklich freizugeben.
- Nach Prüfung/Freigabe der tatsächlichen Szene und konkreter Revision:
  `bash .../review-v1/launch.bash execute`. Wrapper beansprucht dieselbe
  Review und verwendet den vorhandenen Minimal-Executor; erneut Modell- und
  Iststartvergleich, keine neue Planung/Retimierung auf N100.

## Reale Ausführung und Bildprüfung abgeschlossen

- Nutzer gibt mit „kannst weitermachen“ die vorgelegte konkrete Anfahrt frei.
  Review/SHA unverändert über bestehende Entscheidungsschnittstelle bestätigt.
  Reale Ausführung ab13:34 AWST. Vorher alle vier aktuellen Stellungen mit
  Start verglichen: größte Differenz0,000084rad, innerhalb0,0005rad.
- Dieselbe eingefrorene26,5068s-Trajektorie ausschließlich links hinten
  ausgeführt,0,1rad/s unverändert. Controllerresultat erfolgreich,
  Gesamt-Ausführungszeit27,3607s, maximale Gelenk-Endabweichung0,0000662rad.
  Bei den drei stehen gebliebenen Armen größte Eingangs-/Enddifferenz
  0,0000477rad. Keine Kollisionsmeldung oder Schutzwarnung im Endprotokoll.
- Review `16d231f81301472aad0ef022608f9b7b` ist `done`; keine weitere Review
  ausstehend. Keine zweite Anfahrt, Rückfahrt, Greifer- oder Programmaktion.
- Controller-/Reviewnachweis lokal in
  `setup/tasks/pro-board-first-approach-20261130/n100-after-execution/`,
  kompakte Werte in `execution-summary.json` desselben Taskwurzelordners.
- Wrist-Sichtprüfung links hinten:640x480, alle54ChArUco-Ecken, vollständiger
  Boardrand sichtbar. Zunächst Autofokus aktiv; anschließend entsprechend
  bestehendem Profil Fokus406/focusAuto=false gesetzt und bestätigt.
  Erneut54Ecken und drei verschiedene JPEG-Payloads. Einstellungen/Rohbilder
  unter `first-view-image/` und `first-view-fixed-focus/` im Taskordner.
  Fester Fokus bleibt für die folgende Kalibrieraufnahme eingestellt.
- Diese Bilder sind Sicht-/Fokusprüfungen, noch keine mit zeitlich zugeordneten
  Gelenkdaten erfassten Fitbeobachtungen. Nächster Schritt: reguläre erste
  Messbeobachtung speichern, vollständige automatische Folge aus dieser
  erreichten Pose offline prüfen und separat als konkrete Bewegung freigeben.
