# Antasten mit Greifer oder Werkzeug

## Durchgehendes Antasten in der realen Zelle

**Probe held carton** in der Program Library plant einen Freihub und fünf
Kontakte in der Mitte der zugewandten Kartonwand. Vorgabe sind 4 N Auslösung,
17,5 mm/s TCP-Sollvorschub und höchstens 30 mm Suchweg. Links hinten tastet mit
dem nominalen geschlossenen Greifer. Die beiden rechten Arme halten den
Karton. Die Motion Review zeigt die Anfahrten, Tastwege und Rückzüge der
gesamten Reihe. Der Offline-Demo verwendet den archivierten Griff.

Die Vorgaben für den Sollvorschub sind **Slow** bei 10 mm/s, **Normal** bei
17,5 mm/s und **Fast** bei 25 mm/s. 25 mm/s sind die vorläufige Obergrenze für
neue Läufe. Eine Erhöhung kann nach weiteren Tests bewertet werden. Die
passenden Grenzwerte beider Kontaktflächen stehen in der
[Asset Library](object_scan_library.md#taktile-lokalisierung).

Für den Weg vom gemessenen Stopp zurück zum Vorhaltepunkt ist der
Sollvorschub standardmäßig doppelt so hoch wie beim Antasten. Die Program
Library bietet einen optionalen Wert unter **Withdrawal speed (mm/s)**.
Im CLI gilt `--withdrawal-speed-mm-s`, im Python-Aufruf `withdrawal_speed_m_s`.
Die Bahn verbindet die geprüften Rückzugsintervalle von Stillstand zu
Stillstand und hält die freigegebenen TCP-, Gelenk-, Beschleunigungs- und
Ruckgrenzen ein. Diese Grenzen und kurze Wege können den erreichbaren
Vorschub begrenzen.

Der N100-Controller tariert an jedem freien Vorpunkt. Er prüft die axiale
Kraftänderung mit dem Gerätezeitstempel aus demselben RTDE-Paket. Bei einem
Treffer bremst er auf der geprüften Bahn. Die Kraftschwelle ist der Auslösewert.
Die Kraftspitze bis zum bestätigten Stillstand, der Nachlauf und die
Wiederholbarkeit werden im Bericht separat ausgewiesen. Die beiden Halter
liefern einen unabhängigen, zeitlich über die Empfangszeit auf N100
zugeordneten Kraftverlauf. Ihre Messung steuert die Fahrt nicht.

Bei einem bestätigten Krafttreffer kann der positionsgeregelte Tastcontroller
die Bahnzeit mit einer eigenen glatten Rampe anhalten. Die beiden Enden der
Rampe haben jeweils Steigung und Krümmung null. Der Regler wählt die Dauer
aus den Ableitungsgrenzen der freigegebenen Quintik und der vorhandenen
Gelenkbeschleunigungsgrenze. Auf dem N100 beträgt diese Grenze derzeit
0,2 rad/s². Die Tastbremse verwendet die geprüften Punkte derselben Bahn.
Für gemeinsame Pause, Abbruch und Messausfall gilt die bisherige Rampe.
Das gilt auch, wenn die Tastbahn oder der Regler die separate Rampe nicht
unterstützt oder die berechnete Rampe länger als die bisherige wäre.

`tools/plan_probe.py::probe_plan` erzeugt dieselbe ausführbare Planstruktur
für einen einzelnen Tastauftrag. Der Aufrufer gibt Arm, physische Tastspitze
in `tool0`, Richtung (`world` oder `tool`), Weg, Tempo und Schwelle an und
stellt die Abstandsprüfung für die konkrete Werkzeug- und Objektgeometrie.
Der Ausführungsadapter bindet jedes Tastziel über `PrepareProbe` an seine
Trajektorien-UUID. `GetProbeStatus` liefert Auslöse- und Stopppose, die
Kraftwerte und die Bahnphase für den geprüften Rückzug.

Zur Aktivierung einen isolierten N100-Kandidaten mit dem erweiterten Treiber
und Controller bauen. Die Unit `uwa-ur-driver-left-rear.service` muss auf
diesen Kandidaten zeigen. Ein Neustart einer bereits bestehenden Unit lädt
weiter deren bisheriges Arbeitsverzeichnis. Den Wechsel nur im Leerlauf
nach Freigabe vornehmen. Die Library liest die Installation aus dem
Arbeitsverzeichnis des laufenden linken hinteren Treibers. Änderungen an der
Library werden durch Neuladen von `skill_library_server.py` beziehungsweise
**UWA Robot Power** übernommen. Für die Folgereihe erst die Kraftspitzen
und den Nachlauf des 4-N-Piloten auswerten.

## Gazebo-Beispiel mit Stiftspitze

`seek_contact` führt einen kraftabhängigen Schritt zwischen zwei geplanten
Bewegungen aus. Die rechten Arme halten den Karton in der bekannten
Zeichenpose. Der Arbeitsarm fährt zur Vorposition, tastet entlang der
Flächennormale und zieht sich vom erreichten Zustand zurück. Anschließend
parkt er und die Haltegruppe setzt den Karton ab.

## Rezept

[Erstes Aufgabenrezept](../uwa_cell_tasks/config/seek_contact.json).
`uv_m` liegt im lokalen Flächenrahmen des zentrierten Werkstücks,
`tool.length_m` misst von Tool0 bis zum äußersten Punkt entlang +Z.
Der Gazebo-Adapter nutzt den linken vorderen Arm der Zeichenpräsentation.
Der erste Lauf verwendet 5 mm Vorabstand, 8 mm Suchweg, maximal 20 mm/s und
eine Auslöseschwelle von 2 N. Die Werte sind Simulationsparameter.
Das Profil des Home-Laufs stellt für den Transport bis zu 1 rad/s je
Armgelenk und den im Lauf verwendeten Pad-Reibwert 20 ein.

## Bedienung auf ROSmini

Aus dem Workspace mit einem **neuen** Szenen- und Laufverzeichnis arbeiten.
Die beiden Szenen nacheinander verwenden, da der Gazebo-Weltname gemeinsam ist.

```bash
source src/multi_arm_manipulation_UWA/scripts/env.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
base="$UWA_WS/setup/tasks/house_drill_home_20261120_01"
case_dir="$UWA_WS/setup/tasks/seek_contact_example/nominal"
skill="$UWA_WS/src/multi_arm_manipulation_UWA/uwa_cell_tasks/config/seek_contact.json"
ros2 run uwa_cell_tasks cell_task prepare --output "$case_dir/scene" \
  --layout "$base/layout05.yaml" --config "$base/profile.yaml" \
  --drawing-recipe "$base/fixed-drawing-recipe.json" --skill-recipe "$skill"
ros2 launch uwa_cell_tasks grasp.launch.py scene:="$case_dir/scene" \
  layout:="$base/layout05.yaml" namespace:=/uwa_grasp_seek_example
```

Im zweiten Terminal dieselbe Umgebung und die Variablen setzen und starten.

```bash
ros2 run uwa_cell_tasks cell_task run --scene "$case_dir/scene" \
  --output "$case_dir/run" --namespace /uwa_grasp_seek_example \
  --layout "$base/layout05.yaml" \
  --reference "$UWA_WS/setup/tracking/models/carton_avocado_v1/reference.npz"
```

Die drei bestehenden Bild-/Planreviews über
`tools/inspect_manipulation_review.py` bedienen. Für die vorstehende
Oberfläche bei `prepare` zusätzlich `--surface-offset-mm 2` angeben.
Ein lokaler 24-mm-Quadrataufsatz gehört zur Gazebo-Kontaktgeometrie.
Beide Versuche verwenden dieselbe Sollwand und dasselbe Skill-Rezept.

## Kraft und Ergebnis

Das feste Sensorgelenk zwischen Tool0 und Stift liefert die übertragene
Kraft in seinen eigenen Achsen. Positives Z misst die vom Arm auf das
Werkzeug übertragene Druckkraft. In der Vorposition wird diese Komponente
tariert. Das erste gültige 10-ms-Fenster oberhalb oder auf der Schwelle
löst die Stornierung des laufenden Suchziels aus. Der gemeinsame
Controller behält die Halterziele. Erst nach seiner Abschlussantwort wird
der Rückzug aus den tatsächlich gemessenen Gelenkpositionen geprüft und gesendet.

`seek-result.json` enthält Ergebnis, Treffer und Übergabepose im zentrierten
Werkstückrahmen, Spitzendruckkraft und Nachlauf. `seek-force-trace.json`
enthält Kraft und TCP-Weg mit Zeitstempeln aus der Physik. Der direkte
Spitze-Wand-Kontakt wird separat ausgewertet. Ein regulär abgefahrener
Suchweg ohne Schwellentreffer beendet den Schritt mit `travel_exhausted`.
Fehlende Messabdeckung, Bedienabbruch und Controllerfehler haben eigene
Ergebnisse. Die nächste Bewegung setzt einen bestätigten Treffer voraus.

## Vorführung vom 23. November 2026

Beide Läufe endeten mit `DONE`. Die vorstehende Wand löste 1,993 mm
früher aus. Messergebnisse, Modellgrenzen und Quelldaten stehen im
[Laufbericht](../../../setup/tasks/seek_contact_20261123/report/report.md).
Den Vergleich kann man mit `tools/compare_seek_contact.py NOMINELL/run
VORSTEHEND/run AUSGABE` aus den beiden Laufverzeichnissen neu erzeugen.

## Eine Ecke am real gehaltenen Karton antasten

**Touch eight corners of held carton** nutzt links hinten den geschlossenen,
leeren Greifer. In der Kontaktphase bleiben die beiden rechten Halter in
ihrer geprüften Pose. Die Freigabe umfasst alle einzeln geprüften
Teilstrecken von höchstens 0,5 mm und deren Rückwege.

Der N100 liest die drei nativen RTDE-Kraftsignale bei 20 Hz. Nach 0,1 s
Setzzeit nimmt er an der Vorposition ein Tarafenster von 1 s auf. Nach
jedem Schritt folgt ein Messfenster von 0,35 s. Die Kraftauswertung nutzt
die auf die Zustellrichtung projizierten Änderungen. Dafür vergleicht sie
die Reaktion des Arbeitsarms mit der vorzeichenrichtig addierten
Gegenkraft der Halter. Erreicht eine Seite 4 N, endet der Vorschub
an dieser Stellung. Zur Bestätigung muss auch die andere Seite mindestens 2 N in der
erwarteten Richtung und mehr als ihre gemessene Streuung liefern.

Der gemessene Kraftanstieg und die geometrische Zuordnung innerhalb
von 10 mm ergeben gemeinsam den Ecktreffer. Der Pilot protokolliert die
Kraftfenster an den gemessenen Endstellungen. Für Kraftspitzen zwischen
zwei Endstellungen sind diese Fenster zeitlich zu grob. Nach einem
Treffer, einem unklaren Befund oder einem ausgeschöpften Suchweg folgt
der geprüfte Rückweg, sofern die aktuelle Stellung zum Start des
Rückwegs passt. Ein Controllerfehler oder eine abweichende Stellung
beendet den Ablauf an der erreichten Position.
