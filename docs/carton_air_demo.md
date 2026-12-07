# Karton-Bemal-Demo (1:1 Sim-to-Real & Historie)

## Turn and draw held carton

Der [Offline-Pilot für Werkstücktoleranzen](carton_tolerance_corridor.md)
prüft Längen- und Griffvarianten auf derselben Referenzbahn und bindet
einen lokalen Vierarmstart separat an.
Der [Offline-Kartonwechsel](carton_workpiece_transfer.md) übernimmt dieselbe
Zeichenaufgabe für ein anderes Karton-Asset aus dessen eigenem Greifplan.

In **UWA Robot Power → Program library** nutzt **Turn and draw held carton**
einen abgeschlossenen **Supported carton grasp** mit Wiegehub als Referenz.
Beide rechten Arme halten den Karton in der bestätigten Griffrelation. Für
den Trockenlauf müssen beide linken Greifer leer sein. **Plan held carton**
liest die vier Iststellungen und erzeugt eine Bewegungsvorschau und einen
Prüfnachweis.

Der Anschluss führt in die bekannte Arbeitslage und in die Vorpose vor
dem ersten Kreis. So entfallen das Anfahren der alten Aufnahmepose und
der erneute Griff. Der Planer prüft zuerst die unveränderten gespeicherten
Controllerdaten. Bei einem anderen Griff prüft er die gespeicherte Karton-
und Werkzeugbahn mit neu berechneten Gelenkstellungen und gemeinsamen Zeiten.
Wenn auch das keinen vollständigen Nachweis ergibt, prüft er eine neue
Drei-Flächen-Bahn. Jede Variante muss den Anschluss und die gesamte Folge
mit den aktuellen Stillstandspositionen der anderen Arme bestehen.

Das [Operationsprofil des Stifts](tool_operation_freedoms.md) erlaubt
zusätzlich geprüfte Rollvarianten bei gleicher Zeichenbahn. Der Planer
vergleicht die Varianten gemeinsam mit den Präsentations- und
Rückfahrten. Start, Endhaltung, Zeichenspur und Tempo werden für den
Zeitvergleich gebunden. Eine vollständig geprüfte, schnellere Folge
kann die gespeicherte Referenz ersetzen. Der Laufbericht zeigt die
Auswahl und beide Sollzeiten.

**Review dry run** bereitet die gleiche Folge für Motion Review auf dem N100
vor. In der Freigabe erscheinen das aktuelle OAK4-Bild, der getragene Karton
und die virtuelle Stiftspitze. Die tatsächliche Bahn beginnt erst nach
ausdrücklicher Freigabe. Links hinten fährt leer mit. Die beiden rechten Arme
drehen den Karton anschließend aufrecht und halten ihn in der Arbeitslage.
Keine Greiferaktion gehört zu dieser Folge. Die Erprobung mit echtem Stift
und Oberflächenkontakt ist noch offen.

Die Wägeanzeige `INCONCLUSIVE` bleibt als Messdiagnose sichtbar. Der
Trockenlauf vergleicht vor der Motion Review einmal die vertikalen
Kraftmediane am gehaltenen Karton mit denen nach dem abgeschlossenen Hub.
Für den Vergleich müssen Gelenkstellung, TCP und Payload zusammenpassen.
Eine Kraftänderung im Betrag **über 10 N** an einem rechten Arm wird
in **Motion Review** mit den Abweichungen beider Halter, aktuellem Foto
und geprüfter Bahn hervorgehoben. Der Bediener entscheidet dort über
Freigabe, Ablehnung oder Neuplanung. Bei fehlendem vergleichbarem
Messfenster zeigt Motion Review den Hinweis zur Sichtprüfung.
Die Kraftmessung endet vor der Fahrt.

### Wiederholen mit gehaltenem Karton

**Carton is still held**, **Plan held carton** und **Review dry run** sind
jederzeit sichtbar und anklickbar. Die Program Library verwendet die jüngste
abgeschlossene Zeichen- oder Griffreferenz. Fehlt eine Referenz, meldet
die Planung das beim Start. Bestätige, dass
beide rechten Greifer den Karton jetzt an den gespeicherten Griffpunkten
halten. Der Karton kann für einen Test zwischenzeitlich von Hand entnommen
und in derselben Lage und Orientierung wieder eingesetzt werden.
Bestätige zusätzlich **Both left grippers are empty**. Die Planung liest die aktuellen
N100-Gelenke. Liegt der Start im Korridor der geprüften Zeichen-Vorpose,
kann die Folge dort direkt beginnen. Andernfalls prüft der Planer, ob
beide Halter mit den gespeicherten Griffen zur selben aktuellen Kartonpose
passen. Bei passender Griffgeometrie plant und prüft er den Anschluss
aus der gemessenen Stellung oder berechnet die Folge neu. Stimmen die
Halter geometrisch nicht überein, muss die aktuelle Objektpose mit
beiden Griffen neu gebunden werden. Die Entscheidung zur Realfahrt
erfolgt in **Motion Review**. Der ursprüngliche Wiegehub ist als
Kraftreferenz an eine andere Pose gebunden.

### Trust und Speed limit

In **UWA Robot Power → Motion review → Task settings** **Turn and draw held
carton** auswählen. **Apply trust** und **Apply speed** speichern die Werte
für diese Aufgabe. Mit 33⅓ % gelten 0,1 rad/s je Gelenk und 83,33 mm/s am
Werkzeug. 50 % entsprechen 0,15 rad/s und 125 mm/s. Der offline berechnete
Ablauf verwendet die eingestellten Obergrenzen und höchstens 0,2 rad/s²
Gelenkbeschleunigung. Alle tragenden Arme erhalten die gemeinsamen
Phasenzeiten. Eine Tempoänderung erfordert eine neu geprüfte Bahn mit
aktueller Motion Review. Auch bei **Confident** erfordert der als high
eingestufte reale Trockenlauf eine ausdrückliche Freigabe.

## 1:1 Sim-to-Real Karton-Bemal-Demo (UR7e links hinten, 01.12.2026)

Aktiver Nachfolger der veralteten `left_front`-/`run05`-Luftprobe für das eingemessene Zellmodell (`3f1960812ef0fff7a62ca57ea4c8b948d2241a672b7944250a92766745bcdffd`) und das aktuelle Hardware-Inventar (`config/hardware_inventory.yaml`):

- **Arbeits- und Trägerarme:** `left_rear` (UR7e) führt den Stift; `right_front` und `right_rear` (UR5e) halten den Karton; `left_front` (UR5) bleibt geparkt (`max_delta = 2,66e-15 rad`).
- **Vermessener Karton & Ablage:** `uwa_cell_description/assets/carton_avocado_v1/physical_dimensions.json` (`440 × 342,5 × 180 mm` nominal, `440 × 345 × 180 mm` dünnwandige Kollisionshülle), Start auf `right_table_top` (`[0,19125, -0,200, 0,003]`, `Rz(+90°)`, vollständig auf der `400 × 550 mm` `right_charuco_plate` abgestützt und `> 155 mm` frei zur rechten Klemme).
- **Reales Stift-CAD (`pen_grasp_v1`):** `adapter-1.stl`, `adapter-2.stl`, `21 mm` Schaft (`r = 10,5 mm`), Spitze exakt bei `283,5 mm` entlang `left_rear_tool0 +Z`. Dadurch ist die geplante Bahn **1:1** sowohl für den ersten Trockenlauf **ohne physischen Stift** als auch danach **mit gegriffenem Stift** (`pen-left-rear-v1`) qualifiziert.
- **Rechte Tischbefestigung (`right_table_mount`):** Konservative FCL- und Gazebo-Hüllboxen aus `uwa_cell_description/assets/right_table_mount/assembly.dae` (`uwa_cell_tasks/scene.py:right_table_mount_obstacles` & `tools/task_obstacles.py`):
  - `task_obstacle_right_table_clamp_and_board` (`15 mm` allseitiger Sicherheitszuschlag um Klemme, Schraubstock, Schiene und mobiles `450 × 360 × 3 mm` Board)
  - `task_obstacle_right_table_tube` (`40 mm` radialer Zuschlag und `100 mm` Deckenzuschlag um die `Ø 19 × 1200 mm` Edelstahlstange)
- **Aufgabenfolge (reine 3-Flächen-Bemalung ohne Bohrpunkte):** `lift` -> `worker_to_drawing_start` -> `y_max`-Kreis (`r = 25 mm`) -> `present_z_min` (`roll 80°`, `yaw -25°`) -> *Haus vom Nikolaus* (`docs/examples/nikolaus_surface_path.json`) + Bodenkreis (`r = 25 mm`) -> `present_y_min` (`roll 180°`, `yaw -25°`) -> `y_min`-Kreis (`r = 25 mm`) -> `return_from_y_min` -> `return_box` -> `reverse_worker_to_drawing_start` -> `set_down`.
- **Werkzeuge, Konfiguration & Ausgabepaket:**
  - Planer & Qualifizierer: `tools/plan_carton_drawing_1to1.py`
  - Gazebo-Konfiguration (`1,0 rad/s`): `uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml`
  - Qualifiziertes Paket: `setup/tasks/carton-drawing-1to1-20261201/` mit `hardware_0p1/` (`0,1 rad/s`, `1/12 m/s` TCP, `0,2 rad/s²`), `gazebo_1p0/drawing_recipe.json`, `gazebo_scene/` und `viewer.html`.
- **Verifizierte Prüfnachweise (01.12.2026):**
  - `hardware_0p1/proof.json`: `30` Phasen, Gesamtdauer `378,238 s` (`executable: false`, `robot_commands_sent: false`), min. Nachbararmabstand `75,299 mm` (`>= 40 mm`), max. Griffschließfehler `0,000008 mm` (`< 0,1 mm`), Stiftspitzenfehler `0,0 mm` (`<= 0,25 mm`), Spitzenwerte `0,098799 rad/s` (`<= 0,1`), `0,191665 rad/s²` (`<= 0,2`), `0,063339 m/s` TCP (`<= 0,083333 m/s`), vollständige SHA-256- und FCL-Prüfung (inkl. `right_table_mount` & Kamerapole).
  - Gazebo-End-to-End-Prüfung: `prepare_scene(...)`, `ContactDrawing.compile(...)` über alle `30` Trajektorien bei `1,0 rad/s` (`compile_max_marker_err_mm: 0,0`) und Headless-`gz sim -s -r --iterations 5` ohne Kollision bestanden.
  - Vor realer Ausführung weiterhin erforderlich: explizite Motion Review sowie aktuelle N100-Istzustands- und Objektlagebindung (Hardware-Laden geladener Objekte ist weiterhin separat freizugeben).

---

## Historisch / Überholt (26.–30.11.2026): Dreiarmprobe ohne Werkzeug (`left_front` + `run05`)

> Hinweis: Die folgenden Abschnitte beschreiben den früheren `left_front`-Luftversuch auf Basis des alten `404 × 342 × 163 mm`-Assets und `house_drill_home_20261120_01/run05` (`54` Phasen inkl. Axialbohrungen) und sind durch das obige `1:1`-Paket unter `setup/tasks/carton-drawing-1to1-20261201/` abgelöst.

Nutzerauftrag26.11.2026: Nach abgeschlossenem Kartongriff die bereits in
Gazebo gezeigte Haus-/Kreis-/Axialfolge für reale Arme vorbereiten. Der
linke Vorderarm fährt leer mit; keine Stiftaufnahme. Ein mathematischer
Punkt300mm entlang Tool0+Z ersetzt die virtuelle Stiftspitze. Er ist keine
reale Werkzeuggeometrie, kein Kontakt und kein Materialeingriff.

`tools/prepare_carton_air_demo.py pack` bindet einen abgeschlossenen
Library-Wiegehub, dessen Kartonmodell und eine aktuelle Vierarmaufnahme.
Rechter Iststart muss zum erfolgreichen20-mm-Hub passen. Die beiden
Handgelenke müssen auf eine gemeinsame aktuelle Kartonpose schließen.
Inhaltsgebundene Modellkennung vergleicht Mesh-Hashes statt rechnerabhängiger
Dateipfade. Die ursprüngliche pathabhängige Kennung wird nicht blind umgangen.

Referenz sind54 tatsächlich abgeschlossene Gazebo-Phasen aus
`setup/tasks/house_drill_home_20261120_01/run05/drawing-trajectories/`.
Kartongeometrie und Werkzeugbezug werden aus dem damaligen Zellmodell
rekonstruiert; die Übertragung bindet entweder den gemessenen Griff oder ausdrücklich eine
hypothetische Neuaufnahme mit den exakten Referenzgriffen.
Der übrige linke Arm steht derzeit nahe der Stiftaufnahme und behindert die
Unterseitenpräsentation. Eine vorgeschaltete Parkfahrt wird deshalb mit
dem aktuell gehaltenen Karton geprüft. Der Nutzer hat ausdrücklich bestätigt, dass dieser Greifer leer ist.
Die konkrete Parkfahrt bleibt Bestandteil der Gesamtprüfung und Motion Review.

Zusätzlich zu den54 Referenzphasen werden die aktuelle Kartonpose und die
Arbeitspräsentation durch zwei geprüfte Ausrichtphasen verbunden. Eine
bloße Welttransformation der neuen53°-Kartonpose würde den Arbeitsarm um
1,23m von seiner Basis weg verlangen. Die freie Anfahrt vergleicht mehrere
IK-Zweige sowie direkte und aufgerichtete Gelenkwege einschließlich der
vollständigen Zwischengeometrie. Die Arbeitslage kann als expliziter
`--work-offset x y z` verschoben werden; kein Einlernen alter Gelenkwinkel.

`draft` ist ausschließlich eine grobe Verwerfungsprüfung auf titanpc.
Das Artefakt bleibt ausdrücklich `executable:false`, auch bei bestandenem
Entwurf. Reale vollständige Greiferöffnungshüllen und Selbst-/Umgebungs-
kollisionen werden geprüft, ebenso40mm an den vier Nachbararmpaaren.
Eine separate getragene Kartonhülle berücksichtigt nominale Padkontakte;
die nominalen Fingerstellungen werden nicht als gemessene Stellungen
ausgegeben. Keine Tisch-/Arm-/Greiferkollision wird pauschal freigegeben.

Eine spätere Ausführung erfordert erst die dichte Prüfung der tatsächlichen
Controllerinterpolation,0,1rad/s-/TCP-/Beschleunigungsgrenzen, feste
Griffrelationen, geometrischen Aufgabenbahnen und aller Anschlüsse sowie
die Freigabe der konkreten versionierten Realbahn in Motion Review.
`tools/qualify_carton_air_demo.py` bereitet hierfür die Dateiqualifikation
vor: gemeinsame ganzzahlig gerundete Controllerzeiten, reale Gelenk-/TCP-/
Beschleunigungsgrenzen, Endpunkte in Ruhe, feste Griffrelationen und Vergleich
der virtuellen lokalen Werkzeugbahn mit den archivierten Controllerbahnen.
Auch dieses Artefakt bleibt `executable:false`; es ist kein Ausführungszugang.

In den aktuellen Entwürfen parkt der Arbeitsarm vor beiden großen
Kartonpräsentationen und der ersten Rückdrehung. Beide Tragarme bleiben
gemeinsam geführt. Danach wird der leere Arbeitsarm erneut zur jeweiligen
Fläche gefahren. Die Gegenwand hat eine freie Drehlage um ihre Normale:
eine solche Präsentationsänderung erhält ihre Normale und den Kartonmittelpunkt.
Eine zusätzliche, ausdrücklich protokollierte Lageänderung nur der letzten
Präsentation verändert die vorherige Unterseitenlage nicht. Bei großen
Übergängen können direkte räumliche Interpolation und begrenzte Ausweichbögen
als neue Kandidaten geprüft werden; keine alte Gelenkfolge wird blind abgespielt.

`--regrasp-reference-branch` bezeichnet ausschließlich eine hypothetische
zukünftige Neuaufnahme mit anderen Halterkonfigurationen. Startart und
Nichtausführbarkeit werden ausdrücklich protokolliert. Diese Werte dürfen
niemals als Fortsetzung des aktuell schwebend gehaltenen Kartons ausgegeben
oder ohne tischgestützte Neuaufnahme an Controller gesendet werden.
Gemeinsamer nomineller Zeitbezug allein ist kein Nachweis der realen
Griffkopplung bei großen Drehungen. Der bestehende Return-to-Home-Stand
hat dafür noch kein `loaded_sync`-Profil. Seine begrenzte3-mm-Absenkung
qualifiziert keine großen Transport-/Drehbewegungen dieser neuen Aufgabe;
eine solche Qualifikation darf nicht durch diesen Entwurf vorgetäuscht werden.
Der Entwurf öffnet keine Greifer und kehrt nach seinem Schlussabstieg
zunächst zur gehaltenen Ausgangshöhe zurück; er setzt den Karton nicht
automatisch ab. Keine Änderungen am Schutzdienst oder an Controllern.

Für den Nutzerauftrag mit unverändertem Kamerahalter enthält `input.json`
eine explizit protokollierte `task_obstacles`-Box. Ihre bild-/kalibrierungs-
basierten Grenzen sind eine Schätzung. Sie ergänzt nur die endlichen
Offline-Szenen; der aktive Schutzdienst wird nicht geändert. Überdeckung
mit festen Tischkörpern ist zulässig, Roboter und Karton bleiben geprüft.
Freie Arbeitsarmwege vergleichen direkte und aufgerichtete Wege mit
getrennter Basisdrehung; bei Bedarf folgt eine begrenzte deterministische
RRT-Connect-Suche. Jede Kante bleibt vollständig geometrisch geprüft.

Das eigene Rezept `carton-supported-simulation-v1` übernimmt die exakten
Objekt/Tool0-Transformationen und Halterzweige aus `run05/group.json`, ohne
die bisherige zusätzliche Einwärtsverschiebung. Es ändert kein Legacy-
Rezept und erhält den Kraftreferenz-/Wiegehubablauf. Für den Griff und Hub
prüft die vorhandene physische Assethaut nur erlaubte Fingerspitzenkontakte;
die konservative Außenhülle prüft weiter Arme, Kameras und Umgebung. Die
Wanddicke bleibt eine Assetschätzung. Ein bestandener hypothetischer
Folgeplan ersetzt weder die neue Lokalisierung nach Ablegen noch die
vollständige Prüfung der realen Neuaufnahme.

Stand der realen Fortsetzung26.11.2026: Der ursprüngliche Karton wurde regulär
freigegeben, beide rechten Arme sind Home. Ein endlicher Folgeexecutor und ein
Library-Profil `live-carton-simulation-grip.json` sind vorbereitet. Die ganze
Folge wird vor der ersten Anfahrt gebunden; nach dem neuen Griff wird die bereits
beauftragte endliche Wiegeauswertung auf plausible Last beider Arme geprüft.
Es gibt keine Kraftüberwachung während des späteren Transports. Der komplette
Luftversuch erhält eine eigene High-Motion-Review mit tatsächlichem Haltebild.
Die RViz-Vorschau hängt die Kartongeometrie starr an den Halter und zeigt nur
einen mathematischen300mm-Referenzpunkt am leeren Arbeitsgreifer.

Die ersten Neuaufnahmeläufe stoppten vor jeder neuen Fahrt: zunächst
Aufgabenversionsabgleich, danach48,581mm Kamerazentrumsdifferenz statt30mm.
Gezielte Diagnose zeigt unveränderte feste Marker und Eckhöhen18–19cm in
Triangulation und OAK4-Tiefe gegenüber15,9–16,3cm im Bildschätzungs-Asset.
Das ist noch keine unabhängige Vermessung. Der neue Versuch ist bis zur
Klärung der physischen Außenmaße lokal deaktiviert; Originalkonfiguration,
Schutzdienst, Antriebe und bestehende Grenzen bleiben erhalten.
Ein anderer Kartonkörper darf nicht unter dem alten Objektnachweis ausgeführt
werden. Robotermodell und unveränderte Bahnteile getrennt weiterverwenden;
betroffene Objekt-/Griff-/Anschlussgeometrie neu nachweisen.
