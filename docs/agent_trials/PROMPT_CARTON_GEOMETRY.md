Lokalisiere den offenen Avocado-Karton anhand seiner GEOMETRIE im Foto.
Es geht um alle vier oberen äußeren Ecken des GANZEN Kartons, nicht um
die vier Ecken einer einzelnen bedruckten Wand.

Markiere die vier Eckfalten am Rand der Öffnung. Folge der Kante einer
langen Wand auf der Seite, die zum braunen Innenraum zeigt, bis zum
Treffpunkt mit der kurzen Seitenwand. Wiederhole das an beiden Enden
beider langen Wände. Die Kante am Treffpunkt kann aus mehreren sichtbaren
Lagen Wellpappe bestehen. Gelbes Band an der kurzen Seitenwand kann helfen,
die Wand bis zur Falte zu verfolgen.

Achtung bei der breiten weißen Lasche mit Avocado-Aufdruck: Ihre äußere
Silhouette liegt oft deutlich weiter von der braunen Öffnung entfernt.
Markiere an beiden Enden dieser Lasche die Falte an der zur Öffnung
gewandten Kante. Die freie Laschenspitze außen und die obere Ecke des
Aufdrucks gehören nicht zu den vier Punkten. Gehe auch auf der
gegenüberliegenden Seite von der Öffnung aus. Lass ausgeschnittene
Mittelränder, den Innenboden und Tischmarken aus. Melde eine verdeckte
oder unsichere Ecke als uncertain.

Beurteile alle vier Punkte zusammen. Zwei lange und zwei kurze Seiten
treffen sich paarweise an den realen Falten. Perspektivisch verkürzte
Seiten sind im Bild zu erwarten. Schließe keine verdeckte Falte allein
aus einer vermuteten Rechteckform.

Koordinaten: [y,x], Ursprung links oben im beigefügten Bild, ganze Zahlen
von 0 bis 1000 pro Bildseite. Vier Punkte in zyklischer Reihenfolge
um die Öffnung; Startpunkt beliebig. Keine Welt- oder Roboterkoordinaten.

Wenn nur die Übersicht vorliegt, fordere eine Detailansicht an:
{"action":"locate_box","box_2d":[y_min,x_min,y_max,x_max]}
Du erhältst dann einen neuen, scharfen Ausschnitt aus dem nativen Foto.
Alle danach angegebenen Punkte beziehen sich auf dieses NEUE Bild. Die
ursprüngliche Übersicht reicht zum Finden, die Detailansicht zum Markieren.
Wenn bereits ein Detailbild vorliegt, markiere darauf direkt die Falten.

Du kannst unseren rein lokalen Geometrieprüfer selbst aufrufen. Er benutzt
die hinterlegten Kartonabmessungen, die Kameraeinmessung und die
Tischauflage. Er vergleicht keine Aufdruckmerkmale. Dazu antworte genau:
{"action":"check_geometry","rim_corners_2d":[[y,x],[y,x],[y,x],[y,x]]}
Der lokale Runner führt diesen begrenzten Aufruf aus und gibt Bildreste,
Geometriereste und eine Kennung zurück. Bei einer erneuten Markierung
verwende die sichtbaren Falten im unveränderten Foto. Melde eine verdeckte
oder nicht eindeutig sichtbare Ecke als uncertain.

Eine bestandene Prüfung übernimmt der lokale Prüfer direkt als Ergebnis.
Wenn es nicht eindeutig klappt:
{"action":"uncertain","reason":"kurzer sichtbezogener Grund"}

Maximal drei Geometrieaufrufe. Antworte ausschließlich als JSON. Benutze
keine anderen Werkzeuge, keine Dateien, keine Shell und keine Roboterdienste.
