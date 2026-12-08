# Pfostenhalter für die Holzrahmen-Demo

Pro aufrechtem Holzbalken wird ein Halter gedruckt. Die sechs Rippen
versteifen die Aufnahme gegen seitliche Last. Der Balken wird von oben
eingesteckt und steht durch die offene Unterseite direkt auf der
Montagefläche. Die 48 mm hohe Aufnahme lässt den oberen Montagebereich
für den Querbalken und den Schrauber frei.

| Maß | Nennwert |
| --- | ---: |
| Balkenquerschnitt laut Auftrag | 70 × 35 mm |
| Lichte Aufnahme | 71 × 36 mm |
| Spiel bei Nennmaß | 0,5 mm je Seite |
| Grundplatte / Gesamthöhe | 112 × 90 × 7 mm / 48 mm |
| Wanddicke am geraden Sitz | 5 mm |
| Befestigung je Halter | 4 × Ø 5,5 mm, Lochabstand 94 × 66 mm |

## Druck und Montage

1. Beide Balken am unteren Ende an mehreren Stellen messen. Bei abweichenden
   Maßen kann der Generator die Öffnung auf das größte gemessene Maß plus
   Druckspiel anpassen. Die 70-mm-Seite ist im Modell parallel zum Querbalken
   vorgesehen.
2. [STL](pfostenhalter-70x35.stl) zweimal in Millimetern importieren.
   Die Grundplatte liegt druckfertig auf dem Druckbett. PETG, 0,2 mm
   Schichthöhe, fünf Wandlinien und 35 % Infill sind Startwerte für den
   Probedruck ohne Stützen.
3. Die Halter über die vier Bohrungen mit M5 und flachen Unterlegscheiben
   auf einer festen Montagefläche verschrauben. Eine gemeinsame, am
   Tisch festgeklemmte Montageplatte funktioniert als abnehmbare Montage.
   Bei nominalen Balken mit Spiel können dünne harte Passstreifen am Sitz
   den Pfosten ausrichten. Die Passung ist im CAD geprüft. Probedruck und
   Belastungsprüfung am montierten Aufbau stehen aus.

Der Pfostenabstand richtet sich nach dem realen Aufbau. Die bisherige
[Demo](../../docs/wood_frame_demo.md) verwendet im Simulationsrezept
38 × 38 mm große Pfosten und 340 mm Achsabstand als Modellreferenz.

## CAD und Asset Library

- [STEP](pfostenhalter-70x35.step) enthält den Volumenkörper in Millimetern.
- [GLB](pfostenhalter-70x35.glb) enthält den separaten Halter in Metern
  mit Y als Hochachse. Im CAD zeigen X entlang der breiten Seite, Y entlang
  der kurzen Seite und Z nach oben. Der Ursprung liegt mittig in der
  Öffnung auf der Montagefläche. In GLB entspricht CAD-Z der positiven
  Y-Achse und CAD-Y der negativen Z-Achse.
- Nach dem Scan pro Pfosten die gemessenen Maße und die Pose der
  Montagefläche erfassen. Den Halter als eigenes CAD-Modell mit den
  gescannten Pfosten verknüpfen. Der Entwurf liegt zur späteren Übernahme
  bereit.

Den Entwurf mit einer Python-Umgebung mit CadQuery neu erzeugen, zum Beispiel
vom Zell-Repo aus mit der vorhandenen Workspace-CAD-Umgebung. Die Ausgaben
im Wunschordner enthalten STL, STEP und GLB.

```bash
../../.venvs/light-panel-cad/bin/python hardware/wood_frame_upright/make_holder.py \
  --width 70 --depth 35 --clearance 0.5 --output /tmp/wood-frame-holder
```
