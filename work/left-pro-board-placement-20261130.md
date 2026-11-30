# Linkes PRO-Board vor dem Festkleben

- Status: umgelegte Position aus beiden Kameras bestätigt und zum Befestigen
  empfohlen, 30.11.2026 (Australia/Perth), Codex. Nutzer bestätigt anschließend
  befestigt, bedruckte Fläche3mm über Tischplatte.
- Nutzer meldet alle professionell gedruckten Boards fertig; linkes Board
  liegt lose auf dem Tisch. Gewünscht: konkrete Verschiebung bzw. 90-Grad-
  Drehung anhand der aktuellen Lage empfehlen, vor dem Festkleben.
- Bereiche: vorhandener OAK-Fotopfad, lokale Bildauswertung, dieser Nachweis
  und HANDOVER.md. Keine Roboteraktion, Schutzänderung, Dienstneustarts oder
  Aktivierung einer neuen Kamera-/Boardreferenz.
- Neue PRO-v1-Definition verwenden; Altboard-IDs/Geometrie sind für den neuen
  Ausdruck ungeeignet. Sichtbarkeit nicht als metrische Zellkalibrierung ausgeben.

## Aktuelle Aufnahmen und Befund

OAK4 nativ8000x6000/Fokus107 über bestehenden Standardfotopfad:
`setup/oak4/photos/20261130-120628-standard-31892142/standard.png`.
Erster Zugriff im Sandboxnetz scheiterte ohne Foto; erneuter Netzwerkzugriff
erfolgreich. USB-OAK am N100, Kamera-only mit Fokus112, nativ4056x3040:
`setup/tasks/left-pro-board-placement-20261130/native.png` und `metadata.json`.
USB-Factoryhash vor/nach identisch, Kameralease freigegeben. Nur Anzeige180Grad
gedreht, Messung an unverändertem Rohbild.

Beide Kameras erkennen bereits35/35Marker und54/54ChArUco-Ecken des neuen
linken Boards (DICT_5X5_250, IDs0–34). Aktuelle Orientierung hat550mm Tiefe
zur Tischspaltrichtung und400mm quer zwischen den Armseiten. Quer mittig
bleiben; die aktuelle Pose ist optisch bereits brauchbar.

## Empfohlene lose Probe

90Grad drehen, so dass550mm quer zwischen den Armseiten liegen und400mm
in Richtung Tischspalt. Mittelpunkt etwa75mm nach außen verschieben,
vom Tischspalt und der gegenüberliegenden OAK4 weg. Damit bleibt die
äußere Plattenkante ungefähr an ihrem bisherigen Platz und die innere
Kante liegt150mm weiter vom Tischspalt entfernt. Vorteil ist mehr freie
Arbeitsfläche zur Zellmitte; kein behaupteter genauerer Kamerawinkel.

Kurze planare Projektion aus den aktuell gemessenen54Ecken je Kamera,
ohne alte Welt-/Basisanbindung: Vorschlag bleibt in beiden Bildern.
Minimale projizierte Randreserve der ganzen Platte: OAK4 aktuell1744px,
Vorschlag1741px; USB aktuell237px, Vorschlag230px. Mittenrotation allein
ergäbe1849/448px. Grobe Bildfeldrechnung ohne explizite Linsenentzerrung,
keine metrische Außenkalibrierung oder Verdeckungsfreiheit bei Roboterfahrt.
In der USB-Ansicht liegt ein loses Greiferkabel nahe der linken oberen
Kante des Vorschlags. Reale neue Lage einschließlich Kabel und Greifer
erneut aus beiden Kameras prüfen, bevor geklebt wird. Noch keine neue
Pose fotografiert; vollständige Erkennung bisher nur für die aktuelle Lage.

Nachweis und reproduzierbare Projektion:
`setup/tasks/left-pro-board-placement-20261130/compare_layout.py`,
`{oak4,usb}-measurement.json`, `layout-comparison.json`,
`positionsempfehlung.jpg`. Keine aktive Referenz ersetzt. Neue Boardlage
nach endgültiger Befestigung gezielt an bestehende Tisch-/Basisbezüge anbinden.

## Nach Umlegen erneut geprüft, ca.12:10AWST

Nutzer fragt nach der geänderten Lage. Zwei frische Standardfotos:
OAK4 `setup/oak4/photos/20261130-121027-standard-8985f3c9/standard.png`,
USB-OAK `setup/tasks/left-pro-board-placement-20261130/pose02/native.png`.
Beide erkennen weiterhin35/35Marker und54/54Ecken mit den richtigen IDs.
Sichtprüfung beider Ansichten: Muster vollständig und frei; Greiferkabel
liegt nahe der oberen linken weißen Randzone, verdeckt keine Mustermerkmale.
Neue Querorientierung und Platz zur Tischmitte entsprechen der Empfehlung.

Grobe Ebenenabbildung gegenüber vorheriger Aufnahme: Mittelpunkt etwa66mm
nach außen verschoben und5mm quer, beide Kameraschätzungen übereinstimmend.
Diese Näherung ist keine unabhängige metrische Kalibrierung. Gesamte Platte
mit mindestens1760px(OAK4)/250px(USB) Randreserve im jeweiligen nativen Bild.
Kein Grund für weitere Positionskorrektur aus diesen beiden Ansichten.
Empfehlung: Lage beibehalten, Ecklage vor Kleben markieren und plan befestigen;
danach neuen Boardbezug gezielt einmessen. Keine Befestigung behauptet.
Nachweis `setup/tasks/left-pro-board-placement-20261130/pose02/verification.json`.
