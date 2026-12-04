# Werkstücktoleranzen für Turn and draw held carton

Der Offline-Pilot verwendet die 26 Controllerphasen der 264,576-s-Referenz
für den gehaltenen Avocado-Karton. Im Toleranzkorridor folgt der Werkstückmittelpunkt
derselben Positions- und Orientierungskurve. Die Zeichnung bleibt metrisch auf den
ursprünglichen Arbeitsflächen verankert, etwa der Kreis mit 25 mm Radius.
Für jede Variante gelten dieselben Controllerzeiten und Aufgabengrenzen.
[Zeichenprogramm](carton_air_demo.md#turn-and-draw-held-carton)

| Eingabe | Bedeutung im Kartonrahmen |
| --- | --- |
| `length_mm` | Abweichung von 440 mm Nennlänge in X. Die Stirnwände und die zugehörigen Griffziele wandern je um den halben Betrag um den festen Mittelpunkt. |
| `grip_y_mm` | Zusätzlicher fester Versatz des rechten vorderen Griffs in Y, tangential zu seiner Stirnwand. |

Die beiden Halter folgen der veränderten Werkstückgeometrie auf dem
archivierten IK-Zweig. Länge und Griffversatz werden kombiniert geprüft.
Breite, Höhe und Grifforientierung sind in diesem Modell fest. Bei der
zentrierten Längenänderung bleiben die referenzierten Y- und Z-Flächen
und die linke Werkzeugbahn gleich.

## Offline-Vergleich starten

Im Workspace `~/UWA_ws` mit dem installierten Lyrical-Workspace und einem
neuen Ausgabeordner ausführen.

```bash
cell=src/multi_arm_manipulation_UWA
source "$cell/scripts/env.bash"
export PYTHONPATH="$cell/uwa_cell_motion:$cell/uwa_cell_tasks:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
result=setup/tasks/carton-tolerance-example
python3 "$cell/tools/compare_carton_tolerance.py" --output "$result"
```

Die Standardreferenz ist das geprüfte Paket unter
`setup/tasks/carton-interaction-20261203/program-library/published-repeat-check`.
Die Ausgabe `report.json` hält die Geometrie- und Controllerbindung,
die deterministischen Einzelvarianten und die Intervallprüfung fest.
Die ausgewählten Rand- und Vergleichsfälle werden mit dem bestehenden
FCL-Prüfpfad kontrolliert. `--skip-audit` überspringt diese Gegenprobe.
`--length-box-mm MIN MAX` und `--grip-box-mm MIN MAX` prüfen gezielt
einen benutzerdefinierten Bereich innerhalb der Modellgrenzen. Die beiden
Intervalle dürfen asymmetrisch sein. Die Originalzeiten der Referenz
lassen Längen- und Griffreserve je Vorzeichen unterschiedlich ausfallen.
`--measurement-budget-mm WERT` verlangt zusätzlich diese Mindestreserve
für die Summe der beiden absoluten Messfehler bei festem Controllerbefehl.
Die Vorgabe beträgt 0,01 mm. Der nachgewiesene Modellbereich liegt bei
**+0,5 bis +2,0 mm Länge** und **0 bis +0,5 mm Griffversatz**. Die
Originalzeit beträgt 264,576 s. [Nachweis mit Messreserve](../../../setup/tasks/carton-tolerance-corridor-20261204/measurement-reserve/report.json)

- `proven` bedeutet, dass der gesamte angegebene Bereich mit den
  modellierten Körpern, Kontakten und Controllerbedingungen geprüft wurde.
- `violated` meldet eine konkrete Verletzung, etwa einen Geschwindigkeitswert
  an einer Controllerstützstelle. Der Bericht nennt Phase und Grenzwert.
- `unproven` bedeutet, dass mindestens eine Schranke offen bleibt. Der Bericht
  nennt den zuerst offenen Zeitraum oder das erreichte Prüfbudget. Eine
  Variante lässt sich separat mit der bestehenden Offline-Prüfung untersuchen.

## Gemessene Variante einsetzen

Ein Bericht mit `proven_box_m` und zugehöriger `controller-family.npz`
erlaubt das Ableiten eines einzelnen Offline-Modells. Beide Messwerte und
beide absoluten Fehlergrenzen in Millimetern angeben. Beide Messintervalle
müssen in den nachgewiesenen Bereich passen. Zusätzlich muss die Summe der
Fehlergrenzen unter `fixed_command_error_budget_m` liegen. Diese Reserve
deckt ab, dass dieselbe Gelenkbahn für den Messwert und die nahe wahre
Geometrie verwendet wird. Die Zahlen im Beispiel dienen als Aufrufmuster.

```bash
python3 "$cell/tools/compare_carton_tolerance.py" \
  --instantiate "$result/report.json" \
  --length-mm 1.0 --length-error-mm 0.001 \
  --grip-y-mm 0.25 --grip-y-error-mm 0.001 \
  --output setup/tasks/carton-tolerance-instance-example
```

`instance-model.json` enthält die angepassten Controllerpunkte und den
erwarteten Einstieg in die erste Phase. Die Instanzprüfung vergleicht die
Prüfsummen von Referenz, Modell und gespeicherter Controllerfamilie. Mit
`--start-snapshot PFAD` kann man einen lokalen Vierarm-Snapshot binden.
Der Planer prüft den simulierten Griffschluss und berechnet einen separat
geprüften Anschluss an den Einstieg. Der geparkte linke vordere Arm muss zur
Referenz passen. Für eine Realfahrt gilt die reguläre Motion Review.

## Geltungsbereich

Die Geometrieprüfung übernimmt die archivierten Ausnahmen für die
vorgesehenen Finger-Karton-Kontakte. Je Pad prüft sie einen Punkt aus dem
Fingermodell im durchgehenden Bereich der Stirnwand. Dieser Nachweis gilt
in der Wandebene. Tatsächliche Padauflage, Haltekraft und Kartonverformung
brauchen eine eigene physische Prüfung. Für eine reale Instanz sind eine
aktuelle Griffbindung und Vermessung mit bekannter Unsicherheit erforderlich.
Die vorhandene OAK4-Posebestimmung setzt die Kartonmaße als Eingabe voraus.
[Kartonlokalisierung](carton_geometry_localization.md)

## Einzelprüfung mit lokaler Korrektur und Wiederverwendung

`--individual` prüft einen einzelnen exakten Modellkarton. Es verwendet die
festen Griffe der Variante und sucht in den Tragphasen nach Kollisionsabschnitten.
Dort vergleicht es zwei örtlich begrenzte Verschiebungen.
Die Verschiebung ist entweder in Weltkoordinaten konstant oder dreht sich
mit dem Karton. Beide werden glatt ein- und ausgeblendet. In den Zeichenphasen
folgen die Halter und der Arbeitsarm derselben Bahn wie vor der Korrektur.

```bash
python3 "$cell/tools/compare_carton_tolerance.py" --individual \
  --length-mm 4.4 --grip-y-mm 0 --anchor-arm right_rear \
  --output setup/tasks/carton-tolerance-individual-example
```

Bei +4,4 mm Länge und nominellem tangentialem Griffversatz bestand die
Verschiebung um 2,2 mm entlang der mitrotierenden Karton-X-Achse. Sie greift
in `present_y_min` und `return_from_y_min` ein. Im kritischen Abschnitt fährt
der rechte hintere Halter seine nominale Gelenkbahn. Die gegenüberliegende
Griffpose wandert kinematisch um bis zu 4,4 mm relativ zur Referenz.

Der Erstlauf prüft die geänderten Phasen kontinuierlich im Modell und
alle 26 Phasen mit der vorhandenen FCL-Einzelprüfung. `report.json` enthält
Kollisionspaar, Korrekturfenster und Prüfzeiten. `individual-model.json`
enthält die vollständige Offline-Steuerfolge. Der Nachweis wird lokal
unter `setup/tasks/carton-tolerance-proof-cache` gespeichert. Der geprüfte
+4,4-mm-Fall ist dort hinterlegt. `--cache-dir` kann einen eigenen Speicher
vorgeben.

Für eine Wiederholung denselben Aufruf mit neuem Ausgabeordner verwenden.
Der Nachweis bindet Referenz, Zellmodell, Prüfer, Zeitgrenzen, Maße und
Griffparameter. Bei Übereinstimmung meldet der Bericht `cache: reused`.
Bei veränderten Maßen oder Griffparametern können die gespeicherten
Korrekturfenster die Suche beschleunigen. Die örtliche Korrektur und der
vollständige FCL-Lauf werden für die neue Variante geprüft. Ein Start aus
`--start-snapshot PFAD` wird getrennt gebunden. Weicht er ab, wird der
Anschluss zur geprüften Bahn separat geplant und geprüft.

Auf ROSmini brauchte der erstmalige +4,4-mm-Modelllauf 33,03 s,
davon 18,47 s für Suche und lokale Korrekturprüfung und 13,41 s für
die 26-phasige Gegenprobe mit sechs FCL-Workern. Drei Wiederholungen mit
identischem Vierarmstart dauerten 89–103 ms. Ein synthetisch um 4 mm
versetzter Start mit zusätzlichem Arbeitsarmversatz brauchte 1,98 s
einschließlich separat geprüftem Anschluss. Die Messung beginnt bei
vorliegender Referenzbahn. Der +4,4-mm-Beleg gilt für die exakte
Modellvariante. Für einen Messbereich mit Unsicherheit gilt die
Korridorprüfung. [Erstprüfung](../../../setup/tasks/carton-program-proof-reuse-20261204/initial/report.json) ·
[Wiederholung](../../../setup/tasks/carton-program-proof-reuse-20261204/repeat-2/report.json) ·
[Anschluss](../../../setup/tasks/carton-program-proof-reuse-20261204/repeat-shifted/report.json)

Beim selben +4,3-mm-Modell brauchten Suche und lokale Prüfung mit den
beiden +4,4-mm-Korrekturfenstern 16,49 s und mit leerem Speicher 18,16 s.
Für den Gesamtlauf wurden 30,90 s beziehungsweise 33,26 s gemessen. Beide
Varianten bestanden die vollständige Prüfung. [Mit Korrekturfenstern](../../../setup/tasks/carton-program-proof-reuse-20261204/changed-4p3/report.json) ·
[Ohne Korrekturfenster](../../../setup/tasks/carton-program-proof-reuse-20261204/changed-4p3-cold/report.json)
