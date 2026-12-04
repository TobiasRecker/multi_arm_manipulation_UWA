# Werkzeugprofile und Freiheitsgrade von Operationen

Die **Asset Library** zeigt die Operationsprofile des Stifts mit Adapter
und des Robotiq 2F-85. Die Werkzeugkarte führt die vorhandenen CAD- und
Montagequellen mit ihrer Revision. **Bounds needed** bezeichnet eine
Freiheit, für die im konkreten Auftrag eine Grenze zu wählen oder zu
erfragen ist. Die Profile verwenden vorhandene Konstruktionsdaten.
Eine vermessene Kontaktlage am montierten Werkzeug ist eine eigene
Eingabe für die konkrete Planung.

## Auftrag aus einem Prompt auflösen

1. Werkzeug, Operation, Werkstückreferenz und Kontaktmerkmal aus dem
   Auftrag bestimmen. In der Asset Library stehen passende Operationen
   und geometrische Quellen. Bei mehreren plausiblen Werkzeugen den
   konkreten Kandidaten mit dem Bediener klären.
2. Für jede gewünschte Freiheit den Rahmen und die zulässige Spanne
   festlegen. Einen bekannten Werkzeugbereich mit dem engeren
   Vorgangslimit schneiden. Eine offene Grenze entweder ausdrücklich
   am Nominalwert halten oder den Bediener danach fragen.
3. Kandidaten für die ganze Folge behalten, auch wenn eine etwas
   andere Schulter-, Ellenbogen- oder Handgelenkstellung am ersten
   Ziel sinnvoller für die späteren Anschlüsse ist. Start, Folge und
   Endanschluss an die Szene binden. Den tatsächlichen Controllerweg
   jeder gewählten Verbindung prüfen.

| Anwendung | Wählbare Koordinaten | Referenz |
|---|---|---|
| Zeichnen mit Rundstift | Periodische Drehung um die Stiftachse, begrenztes Kippen um zwei Tangenten | Flächenrahmen, physische Spitze |
| Axiales Bohren | Periodische Drehung um die Bohrerachse | Bohrpunkt und Sollachse. Axialer Vorschub gehört zur Bahn |
| Schreiben mit Keilmarker | Ein begrenzter Kippwinkel | Für die Aufgabe benannte Flächentangente und ausgerichtete Markerkante |
| Greifaufnahme | Begrenzte Translation entlang einer vorab benannten Richtung | Werkstückbezogene Kontaktzone. Die Wahl gilt bis zum Lösen |

Bohrer und Keilmarker sind Anwendungsbeispiele. Für ihr konkretes
Werkzeug können weitere Profile ergänzt werden. Vor der Greifaufnahme
legt der Auftrag fest, ob die Verschiebung entlang der Einfahrachse
oder beispielsweise entlang der Griffhöhe wirken darf.

## Schnittstellen

Die eingebauten Profile liegen als `operations.json` im jeweiligen
Asset-Verzeichnis. Eine Freiheit nennt ID, Art (`rotation` oder
`translation`), Achse (`x`, `y` oder `z`), Rahmen (`task` oder
`feature`) und Zeitpunkt der Wahl (`waypoint` oder `acquisition`).
Bereiche verwenden Radiant und Meter. `periodic` bezeichnet eine
volle Drehung ohne feste Naht. `null` lässt die Grenze offen.

`tools/resolve_tool_operation.py` gibt `resolved` mit den
aufgelösten Koordinaten oder `needs_input` mit konkreten Fragen
aus. Ohne `freedoms` verwendet der Aufruf die Hinweise aus dem Asset.
In einer expliziten Zuordnung bleiben ausgelassene Koordinaten am
Nominalwert. `null` als Aufgabenwert übernimmt die bekannte
Assetgrenze. `[0, 0]` legt die Koordinate ausdrücklich auf den
Nominalwert fest. Für freie Rollwahl bei nominaler Kippung genügt
diese Eingabe.

```json
{
  "asset_id": "pen_grasp_v1",
  "operation": "draw",
  "freedoms": {"roll": null}
}
```

Mit dem optionalen `goal`-Block erzeugt derselbe Aufruf kartesische
Zielalternativen für `uwa_cell_motion.candidates.enumerate_candidates`.
Er benötigt `world_from_task`, `task_from_feature` und
`link_from_feature` als 4×4-Transformationen und den Namen
`target_link`. Der Zielbezug hält bei einer Rotation den physischen
Kontaktpunkt fest und berechnet daraus die Pose des Roboterlinks.
Die Liste `samples` protokolliert die Wahl für jede Alternative.
Ein gekürztes Suchraster wird ausdrücklich angezeigt.

`uwa_cell_motion.operation_route.select_operation_route` nimmt
geprüfte Phasenvarianten pro Schritt und eine aufgabenspezifische
Prüffunktion für die Anschlüsse entgegen. Es bewertet die Summe
der geprüften Fahrzeiten einschließlich Start und Ende. Der Adapter
führt vollständige Gelenkstellungen, Werkstückpose, Modellrevision
und bei einer aufgenommenen Last die gewählte Griffrelation im
Zustand mit. Eine nach der Aufnahme veränderte Griffrelation ist
ein eigener Prozessschritt. Ergebnisse der Zielwahl und
Folgensuche sind Offline-Artefakte. Die vorhandene Bahnprüfung
und Motion Review gelten für eine konkrete Realfahrt.

## Einsatz in den Kartonprogrammen

**Turn and draw held carton** und **Touch eight corners of held carton**
verwenden das gemeinsame Profil des Stifts bei der Bahnwahl. Beide
Rezepturen lassen die Längsachsendrehung zu und behalten ihre
vorgegebene Stiftachse. Die Werkzeugrotation wird im Rahmen der
jeweiligen Phase geprüft. Vergleichsmaß ist die vollständige
Controllerzeit bei gleichem Start, Ende und Tempo.

Die Program Library zeigt im Laufbericht die verwendete Werkzeugoperation
und die Routenauswahl. Die Länge der Suche und die verglichenen Routen
gehören zum Offline-Nachweis. Die Einzelkontaktfreigabe für einen
geschlossenen physischen Greifer verwendet dessen vermessene
Kontaktgeometrie.
