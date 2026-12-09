# Acht Ecken des gehaltenen Kartons

**UWA Robot Power → Program library → Touch eight corners of held carton**
verwendet **Carton is still held** wie das Zeichen- und das
Synchronisationsprogramm. Als Referenz dient der jüngste abgeschlossene
Wiegehub oder Zeichenlauf. Prüfen und bestätigen, dass beide rechten
Greifer den Karton aktuell an den gespeicherten Griffpunkten halten.
**Plan corners** verwendet die aktuelle Vierarmstellung und den virtuellen
Stift. **Plan from archived grasp** nutzt die archivierte Wiederholung. Links
hinten führt das Werkzeug. Der freie linke Vorderarm bleibt in seiner
nachgewiesenen Stellung.

Die acht Ziel-IDs und ihre Reihenfolge stehen im
[Rezept](../config/carton_programs/carton-corners-v1.json). In der aufrechten
Ausgangslage ist die linke Seite `y_max`. Bis zu 10 mm Abstand von der
jeweiligen Ecke sind als Treffer zulässig. Die benachbarten Flächen können in
dieser Kugel als Kontaktstelle dienen. Der Planer verbindet die geprüften
Such- und Rückzugswege über freie Bewegung und koordinierte Präsentationen.
Der Posevergleich verwendet dieselben Ecken und Limits für die archivierten
Präsentationen bis 180° und die Suche mit variierten Posen.

Für die ersten vier Ecken mit virtuellem Stift vergleicht **Plan corners**
zusätzlich mehrere Roll- und Gelenkvarianten über die Folge. Es versucht eine
gerade kartesische Verbindung, wenn der Karton für den Abschnitt stillsteht.
Mit in die Bewertung geht der Anschluss an die nachgewiesene Gegenseite ein.
Vollständiger Rückweg, Start- und Endhaltung gehören zur Qualifikation.

## Offline wiederholen

```bash
cell=src/multi_arm_manipulation_UWA
source "$cell/scripts/env.bash"
export PYTHONPATH="$cell/uwa_cell_motion:$cell/uwa_cell_tasks:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 "$cell/tools/plan_carton_corners.py" \
    --output setup/tasks/carton-corners-offline
```

Die Ausgabe enthält Controllergruppen, Status jedes Prüfpfads,
Grenzwerte, Sollzeit, Planungsaufwand und geprüfte Modellabstände.
`benchmark.json` führt auch unvollständige Routen mit ihrem erreichten
Präfix. Nur eine vollständige Rückkehr erlaubt einen gültigen Vergleich
der Gesamtdauer. Die Modellvorschau zeigt die ausgeführte Controllerfolge
bis zum maximal geprüften Suchweg. Physische Messzeiten fallen zusätzlich an.

## Erster Kontaktpilot

**Review first corner** bereitet genau eine erreichbare linke Ecke vor.
Den aktuellen Griff, beide leeren linken Greifer und den geschlossenen
Greifer links hinten bestätigen. Die Freigabe zeigt die
aktuelle OAK4-Aufnahme sowie Anfahrt, begrenzten Suchweg und Rückzug.
Der reale Lauf verwendet ein eigenes Trust- und Transporttempo in
**Motion review → Task settings**. Der eingestellte Startwert entspricht
0,1 rad/s und 83,33 mm/s. Die Zustellung verwendet höchstens 5 mm/s.

Standardmäßig verwendet der Pilot den vordersten Punkt eines geschlossenen
Robotiq-Fingers aus dem Zellmodell und die Nominalecke des Karton-Assets.
Bei abweichenden Halterschätzungen prüft der Planer die Mittelpose und beide
aus den ursprünglichen Griffbeziehungen berechneten Einzelposen. Für obere
Ecken prüft er zusätzlich einen seitlichen Versatz von 1 mm, der der zweiten
Backe Platz lassen kann. Der räumliche Toleranzradius beträgt nominal 12 mm.
Die Suche läuft axial entlang `left_rear_tool0 +Z`, der Zustellrichtung des
Greifers. Für die Nominalvariante liegt der erwartete Kontakt nach 25 mm.
Der geprüfte Korridor behandelt eine axiale Abweichung von ±3 mm. Der erste
mögliche Kontakt liegt damit bei 22 mm, der letzte bei 28 mm. Der gesamte
Suchweg ist höchstens 30 mm. Der Kraftanstieg lokalisiert den Kontakt entlang
der Achse. Der Bericht enthält das Intervall im Welt- und Kartonrahmen.

Das aktuelle Nominalrezept erprobt die Seitenwand 10 mm unter dem oberen
Rand. Beide Fingerspitzen dürfen in einem Radius von 18 mm um den gewählten
Wandpunkt Kontakt haben. Die übrigen Greiferteile bleiben in der
Kollisionsprüfung. Die Zustellachse bleibt annähernd horizontal.
Nach einem Lauf ohne Kraftkontakt kann das Rezept den angenommenen
Wandpunkt entlang derselben Achse näher zur Zellenmitte versetzen. Für den
Wiederholversuch beträgt die Korrektur 10 mm. Der Such- und Rückweg wird aus
dem korrigierten Vorpunkt mit höchstens 30 mm Suchweg neu geprüft.

Ein optionales genauer vermessenes Profil in
`setup/skill_library/carton-closed-gripper-contact.json` wählt die bisherige
Messvariante. Die Koordinaten sind in Metern.

| Feld | Messbezug |
|---|---|
| `schema_version`, `kind`, `arm` | `1`, `closed_gripper`, `left_rear` |
| `contact_link` | `left_rear_robotiq_85_left_finger_tip_link` oder die entsprechende rechte Fingerspitze |
| `tool0_point_m`, `tool_uncertainty_m` | Vermessener Kontaktpunkt im Werkzeugrahmen und obere Unsicherheit |
| `jaw_rad`, `closed_position_raw` | Geschlossene Robotiq-Stellung im Modell und zugehöriger gemessener Registerwert `POS` |
| `measurement_reference` | Verweis auf den Messbeleg der physischen Geometrie |
| `corners` | Objekt mit Eck-ID und je `centered_carton_m` für die Lage im zentrierten Kartonrahmen und `uncertainty_m` für deren obere Unsicherheit |

Die [Messvariante](../config/carton_programs/carton-corners-contact-v1.json)
verwendet eine vermessene linke Ecke und höchstens 3 mm Weg ab dem
frühestmöglichen Kontakt. Ihre summierte Messunsicherheit muss unter
1,5 mm liegen. In der Messvariante gilt ein räumlicher Toleranzradius von
10 mm. Die Zustellung besteht aus bis zu 60 Teilstrecken
von höchstens 0,5 mm. Jeder mögliche Rückweg ist vorab geprüft.
**Motion Review** bindet das Paket, das aktuelle Bild und die gewählte Aufgabe.

Am Vorpunkt werden die drei UR-Kraftsignale tariert. Die beiden rechten
Arme bleiben während der Suche an ihrer geprüften Haltepose. Nach jedem
Schritt erfasst der N100 ein endliches gemeinsames Kraftfenster ab dem
ersten Paket des zuletzt verfügbaren Kraftdatenstroms. Der Arbeitsarm und
die vorzeichenrichtig addierten Halterkräfte werden auf dieselbe Achse
projiziert. Ab 4 N auf einem Kanal endet der Vorschub. Die Bestätigung
braucht ein gleichgerichtet ausgewertetes Gegenkraftsignal aus dem
anderen Kanal und einen möglichen Kontakt im Toleranzradius der Variante.

Die Versuchsausgabe enthält Ergebnis, Suchweg, räumliches Trefferintervall
und den bestätigten Rückzug. Die Kraftspur legt Einzelwerte, Zeitstempel,
Kraftprojektionen und unvollständige Messfenster offen. Bei unklarem
Kontakt oder erschöpftem Suchweg erfolgt der bereits geprüfte Rückweg
aus passender Iststellung. Ein unbestätigter Controllerzustand beendet
die Ausführung zur Bedienerdiagnose. [Kraftadapter](seek_contact.md#eine-ecke-am-real-gehaltenen-karton-antasten)

## Vier zugewandte Ecken

**Review four facing corners** plant die vier Ziele auf der Seite `y_max`
aus der aktuellen Stellung. Die vier nominalen Wandpunkte bilden ein
gemeinsames Rechteck. Die zugewandte Seite verwendet 11 mm Randabstand
oben, 12 mm an den beiden Seitenkanten sowie 10 mm unten. Das hält den oberen
Punkt neben dem Ausschnitt auf der Wand. Die Vorschau markiert die gewählten
Wandpunkte. Bei einer benötigten Präsentation bewegen die beiden rechten
Arme den gehaltenen Karton gemeinsam.

Der [durchgehende Antast-Skill](seek_contact.md#durchgehendes-antasten-in-der-realen-zelle)
verwendet an den Eckzielen **Slow** mit 10 mm/s Soll und 4 N Auslösung.
Der N100 tariert an jedem Vorpunkt. Er bremst beim Krafttreffer entlang der
geprüften Bahn. Der linke hintere Arm zieht aus dem gemessenen Stopp zum
Vorhaltepunkt mit 20 mm/s Soll zurück. **Withdrawal speed (mm/s)** erlaubt
eine andere Vorgabe innerhalb der freigegebenen Bewegungsgrenzen.
Beide rechten Arme halten den Karton am Ende in der
Antastposition. Eine Motion Review zeigt die gesamte Folge. Die Library
meldet das Kraftergebnis je Ziel.

**Review eight corners** beginnt auf der aktuell zugewandten Wand und dreht
den gehaltenen Karton für die zweite Wand. Die beiden Rechtecke entsprechen
einander durch Punktspiegelung am Kartonmittelpunkt. Jeder der acht Hübe
läuft senkrecht zur präsentierten Wand in derselben Richtung in der Zelle.
Die Motion Review bindet beide Präsentationen, alle Tastwege und Rückzüge.
Eine ausgeschöpfte Suche wird nach dem Rückzug als fehlender Kontakt
protokolliert. Die Folge schließt nur bei acht Kraftkontakten erfolgreich ab.

Für die Vier- und Acht-Ecken-Motion-Review öffnet sich ab Einreichung ein
Freigabefenster von 30 Minuten.
