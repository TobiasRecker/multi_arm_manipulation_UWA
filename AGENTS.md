# Arbeitsregeln für die UWA-Roboterzelle

## Einstieg und Zusammenarbeit

- Plattform ist ROS 2 Lyrical, Ubuntu 26.04 und Gazebo Jetty. Setup, Build und
  Prüfkommandos stehen in der [README](README.md#build). Im UWA-Workspace gelten
  zusätzlich die [Workspace-Regeln](../../AGENTS.md).
- Vor Änderungen [ACTIVE_WORK.md](ACTIVE_WORK.md), aktive Einträge in
  [`work/`](../../work/) und `git status` des betroffenen Checkouts prüfen. Eigene
  Aufgabe mit Status, betroffenen Dateien, möglichen Neustarts und Ressourcen in `work/`
  eintragen. Fremde Arbeiten und gebundene Programmstände erhalten. Bei Überschneidungen
  Arbeit abgrenzen oder einen Worktree verwenden. Zum Abschluss Dateien, Dienste und
  Hardware ausdrücklich freigeben.
- Im betroffenen Paket suchen. Vor der Bearbeitung den passenden aktuellen Abschnitt in
  [HANDOVER.md](HANDOVER.md) und die einschlägigen [Detailregeln](AGENTS_DETAILS.md)
  lesen. Mit `rg -n '^## ' AGENTS_DETAILS.md` lassen sich die Abschnitte gezielt finden.
  Neuere konkrete Nutzerentscheidungen haben im selben Geltungsbereich Vorrang. Frühere
  UWA-Wächter und die 12-Stunden-OAK-Ablaufzeit gehören zum historischen Stand.
- Sprich Deutsch. Optionen, Empfehlungen und Fragen über die gesamte Antwort fortlaufend
  nummerieren. GUI-Texte bleiben Englisch. Große, kontrastreiche Bedienrückmeldungen mit
  Status, Fehlerdetail und erreichbarem Logexport erhalten.

## Betrieb und Freigaben

- **Umgebungen trennen.** Gazebo läuft lokal auf Domain 64 mit Partition `uwa_cell_sim`,
  OAK auf 65, reale URs auf 66, Mock auf 67, Parkvorschau auf 68 und
  Shared-View-Vorschau auf 70. ROSmini plant und prüft offline, der N100 betreibt die
  realen Treiber, Regelung, Ausführung und Schutz. Längere Rechenaufträge bevorzugt im
  eigenen Container auf titanpc. RViz zeigt Istzustände getrennt, ohne Kommandobrücke.
- **Reale Bedienung & einheitliche N100-Runtime (10.12.2026).** Jede Fahrt auf den
  konkreten Auftrag, den geprüften Controllerweg und die aktuellen Istzustände
  binden. Auf dem N100 laufen alle vier UR-Treiber (persistente User-Units
  `uwa-ur-driver-*.service`), `uwa-minimal-protection.service`, `power.sh` und
  `review.sh` einheitlich über `~/uwa-ur-runtime/active`; keine gemischten
  Einzelarm-Kandidaten oder In-Place-`.so`-Patches im Betrieb. Der Bediener
  setzt **Trust** pro Aufgabe. Höchstens eine gebündelte Motion Review pro
  Vorgang, auch für Return to Home mit `--all-phases`. Aufgabenbezogene
  Freigaben einholen. Reguläres Beenden von `ros.urp`, Standby und vollständiges
  Abschalten sind Bedienaktionen auf ausdrücklichen Auftrag (**Start + ROS**
  verbindet `ros.urp` bei fehlendem Reverse-Socket per `stop` + `play` neu).
  Native Schutzstopps wirksam lassen und weder umgehen noch automatisch quittieren.
- **Tempo (10.12.2026).** Ohne ausdrücklichen Auftrag die freigegebenen Grenzen beibehalten.
  Der gemeinsame Pilotregler beginnt bei `50 %` von `0,3 rad/s` und `250 mm/s` TCP
  (`0,15 rad/s` / `125 mm/s` im freien Raum – auch mit gehaltenem Objekt – und über
  `SphereModel.clearance_distances` + `proximity_scale` automatische Abstandsrampe auf
  `0,10 rad/s` / `83,3 mm/s` bei Roboter-zu-Roboter `100 → 60 mm` und Objekten/Umgebung
  `120 → 80 mm`; Kontakt-, Approach-, Retreat- und Probe-Phasen bleiben bei `0,10 rad/s`).
  Die Aufgabe bindet ihre gewählten Limits und Controllerzeiten. Bei Transfers/Drehungen
  `>= 15 s` außerhalb von Kontaktproben greift automatisches `retime_trajectory_group`
  (`_arc_length_resample` + `chord_parameterize` + `plan_time_optimal`) mit hartem
  `timing_efficiency`-Gate (ohne TCP-Deckel keine Schleichbahnen unter `55–60 %` einreichen).
  Gazebo bis 1 rad/s je Armgelenk, im genehmigten Aufgabenrahmen höchstes zulässiges
  Tempo. Keine zusätzliche Streckung zur Beobachtung. Die bestehende Offline-Prüfung
  verwenden. Gazebo dient Wiedergabe und Kontaktphysik ohne Laufzeitwächter sowie ohne
  Sicherheits-, Fehler-, Stillstands- oder Grenzwerttests.
- **Aktiver Schutz.** Maßgeblich sind der N100-C++-Kollisionskern (FCL, 40 mm
  Nachbararmmarge, bestehende Tischgrenzen) und die native UR-Sicherheit. Gemeinsamer
  Software-Stopp pausiert die vier Arme, ausdrückliches Resume setzt die erhaltene Bahn
  fort. Stoppsemantik des Pilotprofils beachten. Greifer bleiben ungestoppt und
  unüberwacht, ihre vollen Öffnungshüllen bleiben Geometrie. Fehlende Kollisionsdaten
  anzeigen, ohne UWA-Stopp auszulösen. Die 0,2-s-Grenze gehört zum Kollisionsdatenpfad.
  Geometrisch geprüfte Rückzüge verwenden, ohne `check_start()` oder FK-Drift-Abfragen
  in `reverse`, `after` oder `handoff`. Für Änderungen am Schutzprogramm vorher
  ausdrückliche Genehmigung einholen, sobald sie zusätzliche Laufzeit, Ressourcenbedarf
  oder Funktionen außerhalb des unmittelbaren Hardwareschutzes verursachen könnten. Bei
  unklarer Performancewirkung ebenfalls vorher fragen. Auswirkungen konkret benennen und
  erteilte Einzelgenehmigungen respektieren.
- **Schlanke Abläufe (Regeln 18–23 vom 07.12.2026).** Ohne konkreten physischen
  Schadenfall keine zusätzlichen Guards, Supervisoren, Watchdogs, Stillstands-,
  Geschwindigkeits-, Hash-, Zeit- oder Klickgates. Read-only, Planung und Diagnose offen
  halten. **Restart ROS driver…** betrifft genau den gewählten N100-Dienst, laufende
  Bewegung vorher beenden. Gehaltene Last darf im Griff bleiben. **Start + ROS** bedient
  das UR-Programm separat. `.run.lock`, Plan/Demo/Inspect, Standby und
  Dashboard-Shutdown-Fallbacks von fremden UI-Zuständen und Häkchen unabhängig halten.
  Keine Cross-Host-Uhrvergleiche, Clock-Busy-Waits, 12-h-Kameraabläufe,
  One-Shot-Sperren, Quellhash-Vergleiche nach Upload, Codex-Review-Wartepflicht,
  Work-Area-/Testreihen-Gates oder separate Trust-Ausnahme für den regulären
  Programmstart.
- **Pragmatische Diagnose & Nominalbetrieb (08.12.2026).** Nominalmodus ohne
  Messdatei (`carton-closed-gripper-contact.json`) nutzbar halten;
  Bedienerbestätigungen zum Kartonhalt gelten statt Stützbox- oder
  `support_bounds`-Workarounds. Bei `0` Planer-Lösungen erst eigene Vorfilter,
  Toleranzen, Schleifenreihenfolge/Budget und Werkzeugbreite an allen Zielen
  prüfen. Nach Library-Edits auf Server-Neustart hinweisen.
- **Abweichungen und Diagnose.** Start-/Gelenkvergleich auf beteiligte Arme begrenzen.
  Richtwerte sind 0,01 rad Startkorridor, 1–2 s Zustandsfrische beim Startvergleich, 10
  mm / 0,02 rad Handgelenk-FK, `1e-4` Monotonie-Slack und `ACT=1/STA=3/FLT=0/POS` am
  Greifer. Aufgabengeometrie separat prüfen. Bei rein optischer Nachführabweichung
  Hinweis und weiter, bei unklaren Folgen Messwert, Abstand und Vorgang dem Bediener
  nennen. Bei unerwartetem Stopp zuerst [Safety log und
  N100-Betrieb](../../setup/n100/ur-runtime/README.md) oder [aktuellen
  Export](../../setup/logs/uwa-control/latest-export.txt) lesen. Phase, Arm, Auslöser,
  Bewegung und Grenzwert belegen.

## Planung und Modellgrundlage

- Die gesamte Folge mit realen Aufgabenlimits und tatsächlichem Controllerinterpolanten
  offline prüfen. Werkstückrahmen, vermessene Geometrie, feste Griffe und
  Messunsicherheit einzeln erfassen. Begrenzenden Arm und Werkzeugfreiheiten
  berücksichtigen. Gleichzeitige Bewegung bevorzugen, soweit vollständig nachgewiesen.
  Bei eingeschränkter Folge den konkreten Blocker nennen.
- Bewährte Controllerdaten bei kompatiblem Griff und Zellstand bevorzugen. Aktuelle
  Grenzen, Freiraum, Startanschluss und Endlage prüfen. Reine Offlineplanung darf bei
  bestätigter unveränderter Stellung gespeicherte Gelenkdaten verwenden. Vor realer
  Ausführung frische Istwerte verwenden. Laufende Library-Aufgaben an die geprüfte Bahn
  und den Modellstand binden.
- Zentralen Zellstand mit `cell_layout.yaml`, getrenntem Nominalmodell, übernommenen
  Kalibrierungen und `config/hardware_inventory.yaml` verwenden. Zellachsen X rechts, Y
  hinten, Z oben. Arm-Montage bezieht sich auf URDF `base_link`. Bestehende
  Basisanbindungen aller vier URs gelten als übernommen. Nutzermessung, Schätzung,
  Modell und Nachweis kenntlich machen.

## Nach Thema nachlesen

| Aufgabe | Einstieg |
| --- | --- |
| UWA Robot Power, UR-Start, Betrieb und Minimal-Schutz | [Robot Power](docs/ur_power_gui.md), [UR-Start](docs/ur_bringup.md), [Minimal-Schutz](docs/minimal_hardware_protection.md), [Genehmigung und Einzelentscheidungen](AGENTS_DETAILS.md#genehmigungspflicht-für-änderungen-am-sicherheitsprogramm-24112026) |
| Kartongriff, Zeichnen, Synchronisieren und erster Eckkontakt | [Motion Review](docs/carton_motion_review.md), [Zeichnen](docs/carton_air_demo.md#turn-and-draw-held-carton), [Synchronisieren](docs/carton_sync_grasp.md), [Eckkontakt](docs/carton_corner_contact.md) |
| Bahnplanung, Toleranzen und Werkzeugfreiheiten | [Mehrarm-Pipeline](docs/manipulation_pipeline.md), [Toleranzkorridor](docs/carton_tolerance_corridor.md), [Operationsdaten](docs/tool_operation_freedoms.md), [Holzrahmen](docs/wood_frame_demo.md) |
| Heimfahrt, gehaltene Last und Ablegen | [Return to Home](docs/return_to_home.md) |
| Zellrevisionen, Objekterfassung und Agenten | [Cell Registry](docs/cell_registry.md), [Object Scan und Asset Library](docs/object_scan_library.md), [N100-TODOs](docs/n100_protection_todos.md), [Agentenrechte](AGENTS_DETAILS.md#cell-registry-git-worktree-update-und-n100-todo-ablage-nutzerentscheidung-01122026) |
| Kameras, Modelle und Kalibrierung | [OAK-Übersicht](docs/oak_overview.md), [PRO-Board](docs/automatic_pro_board_reference.md), [Hand-Auge](docs/hardware_handeye.md), [übernommene Kalibrierungen](docs/applied_calibrations.md), [Digitaler Zwilling](docs/rviz_digital_twin.md) |
| Gazebo-Demos, Kontakt und Prüfungen | [Gazebo-Kartonvideo](docs/gazebo_carton_video.md), [Antasten](docs/seek_contact.md), [README](README.md#verify) |
| Weitere Konstruktions- und Bedienregeln | [Fachliche Leitplanken](AGENTS_DETAILS.md#fachliche-leitplanken), [Bedienerwartungen](AGENTS_DETAILS.md#verbindliche-bedienerwartungen) |

Bei Layoutänderungen Modell und TF, bei Regleränderungen Offlinebahn und
Simulation oder Mock, bei App-Änderungen den installierten Desktop-Eintrag
prüfen. Automatisierte Tests mit simulierten Hardware-Schnittstellen
ausführen und echte Dashboard-, ROS- und Greiferbefehle dabei ausschließen. Ergebnisse und Grenzen mit Datum und Beleg im passenden
[HANDOVER-Abschnitt](HANDOVER.md) festhalten.
