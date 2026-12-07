# Kartonwechsel zwischen Supported carton grasp und Turn and draw held carton

Der Offline-Lauf plant Greifen und Zeichnen mit einer einmaligen Asset-Auswahl.
Der Greifplan bindet die Objektpose, die nominellen Schließstellungen und beide
festen Objekt-zu-Werkzeug-Transformationen. Der Zeichenplan übernimmt genau
diesen Hubendzustand. [Greifprogramm](carton_motion_review.md) ·
[Zeichenprogramm](carton_air_demo.md#turn-and-draw-held-carton)

## Vergleich ausführen

Aus `~/UWA_ws` mit installiertem Lyrical-Workspace ausführen. Das Beispiel
verwendet den schmalen Dreifachkarton und die archivierte Vierarmbeobachtung.
Die Geometrie stammt aus dem Bildfit vom 12.11.2026. Die nominellen Maße sind
524 × 102 × 100 mm, die Trennwände liegen bei 172 und 347 mm. Modelliert sind
Boden, Außenwände und beide Trennwände mit angenommenen 2,5 mm Wandstärke.
[Digitalisierung](object_digitization.md)

```bash
cell=src/multi_arm_manipulation_UWA
source "$cell/scripts/env.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 "$cell/tools/compare_carton_workpieces.py" \
  --asset carton_three_compartment_v1 \
  --output setup/tasks/carton-workpiece-example
```

Im Vergleich starten beide Zeichenplaner aus demselben geprüften Hubendzustand.
Einer nutzt die archivierte Zeichenbahn als Startwert, der andere berechnet
die Präsentations- und Zeichenbahn neu. Der Vergleich führt den Ablauf mit
Bahnreferenz auch für `carton_avocado_v1` durch. Die Option `--mode seeded`
plant nur das gewählte Asset mit Bahnreferenz. `--mode cold` plant beide
Programme für dieses Asset neu.
`--grasp-reference` und `--drawing-reference` wählen andere archivierte
Eingaben. Mit `--object-pose` lässt sich für das gewählte Asset eine lokale
Registrierungsdatei mit `T_world_object_candidate` im Weltframe angeben.
Verwende pro Aufruf ein neues Ausgabeverzeichnis. Der Lauf liest
lokale Dateien und erzeugt Offline-Pläne und Prüfberichte.

`comparison.json` fasst die Fälle mit Planungszeit, Arm-Sollfahrzeit und
Prüfnachweisen zusammen. Vergleiche die Zeiten des Zeichenplaners separat.
Die Gesamtplanungszeit enthält in beiden Fällen denselben Greiflauf.
`result.json` hält auch einen blockierten Fall mit
seiner Ursache fest. Der Greifreport unterscheidet die modellierte Geometrie
von der physischen Padauflage und Lastaufnahme. Die üblichen Projektgrenzen
für Nachbarabstand, Gelenk- und TCP-Tempo gelten in der Offline-Prüfung.

## Was vom Karton abhängt

Die Auflagepose, Stirnwandziele und festen Griffe gehören zum konkreten
Exemplar. Die verbindende Anfahrt und die Bewegungen mit geschlossenem Griff
werden für seine Geometrie geprüft. Die Kartonbewegung und die Gelenklösungen
der Archivbahn dienen als Startwerte. Die drei Kreise und das Haus bleiben
metrisch auf den benannten Flächen verankert. Für einen realen Lauf müssen
Maße, Lage, Padauflage und Lastverteilung am konkreten Karton erfasst und die
tatsächliche Bahn über Motion Review geprüft werden.

## Ein Motiv auf der zugewandten Seite ändern

Der [Weihnachtsbaum](examples/christmas_tree_surface_path.json) ist ein
geschlossener metrischer Linienzug auf `y_max`. In der Flächenkoordinate
`v` liegen höhere Punkte bei kleineren Werten. Der Baum ist 50 mm breit und
48 mm hoch. Seine rechte Astspitze trifft den bisherigen Kontaktpunkt des
Kreises. Dadurch können die Anfahrt und der Rückzug an derselben Stelle
anschließen.

```bash
cell=src/multi_arm_manipulation_UWA
source "$cell/scripts/env.bash"
run=setup/tasks/carton-workpiece-transfer-20261207/verified-main/seeded
python3 "$cell/tools/compare_carton_motif.py" \
  --reference "$run/drawing" \
  --hold "$run/grasp/hold.json" \
  --motif "$cell/docs/examples/christmas_tree_surface_path.json" \
  --output setup/tasks/carton-motif-example
```

Der Lauf plant die Kanten des Motivs und prüft den interpolierten Pfad im
archivierten Kollisionsmodell. Der Arbeitsarm kehrt an dieselben
Gelenkstellungen in Ruhe zurück. Die übrigen Phasen können ihren Beleg beim
passenden Modell, Werkzeug und Griff behalten. Bei einem anderen
Kontaktpunkt gehören Anfahrt und Rückzug zur Anpassung. Die Messung
unterscheidet Bearbeitungs-, Planungs- und Sollfahrzeit.
