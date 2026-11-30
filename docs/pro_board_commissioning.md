# Befestigte PRO-Boards einmessen

Stand30.11.2026. Nutzer bestätigt beide Boards befestigt und die bedruckte
Oberfläche3mm über der Tischplatte. Diese Höhe ist eine Nutzerangabe.

Nutzerentscheidung desselben Tages: das bisherige automatische Gerüst mit
Armfahrten um die festen Boards wiederverwenden. [Angepasster automatischer
Ablauf](automatic_pro_board_reference.md). OAK4 könnte sich übers Wochenende
gesetzt haben; deren historische Pose wird nicht als Einmessanker benutzt.

## Umgestellte Definition

`uwa_cell_description/config/hardware_charuco_pro_v1.yaml` enthält die
beiden realen festen Boards: DICT_5X5_250,10x7Felder50mm, Marker36mm,
weißer Rand25mm,550x400mm-Platten. IDs links0–34, rechts50–84,
legacy_pattern=false, schwarzer Markerrand ein Modul.

Der reguläre OAK-Suchpfad friert diese Definition ein. Die feste Kamera-
Capture-Auswahl left/right/both und die bildseitigen Karton-/Stiftprüfer
verwenden dieselbe Geometrie. Die Definition des mobilen A4-Altboards ist
weiterhin separat; diese Umstellung betrifft die beiden festen Tischboards.
Neue PRO-Basiszuordnung:
`uwa_cell_description/config/calibration/pro_boards_20261130/base_bindings.json`.
Seit30.11.2026 nach abgeschlossener automatischer Wrist-Reihe als `registered`
übernommen. Sie enthält die neuen Boardframes bei unveränderten übernommenen
physischen Basisrelationen. [Messung und aktuelle Aktivierung](../HANDOVER.md).

Bilddetektion und Kamera-zu-Board-Fit sind ausführbar. Das Veröffentlichen
oder Verwenden einer neuen12h-Robotikreferenz verlangt eine zum neuen Board-
Definitionshash passende Basiszuordnung. Die bisherigen physischen Basis-
referenzen bleiben Ausgangspunkt; neue Musterursprünge und Achsen dürfen
nicht mit den alten T_base_board-Zahlen gleichgesetzt werden.

## Empfohlenes Vorgehen

1. Nach Befestigung Kontrollstrecken in beiden Achsen prüfen,3mm-Höhe
   dokumentieren. Beide Muster bleiben während der Messung fest.
2. Vorhandene individuelle Wrist-Intrinsics und Hand-Auge-Transformationen
   nutzen. Pro Tisch zunächst die bereits kalibrierte Rear-Handkamera
   verwenden und mehrere aktuelle Aufnahmen mit zugeordneten Gelenkständen
   aus unterschiedlichen geeigneten Ansichten aufnehmen. Konkrete Anfahrwege
   zuvor gegen die aktuelle Szene offline prüfen und über Motion Review
   ausführen; aus dieser Ablaufempfehlung folgt keine Fahrfreigabe.
3. Aus `T_base_camera = FK(q) * T_tool_camera` und gemessenem `T_camera_newboard`
   die neue Boardpose `T_base_newboard` bestimmen. In den beibehaltenen
   Zell-/Basisbezug übertragen. Mehrere Ansichten auf Konsistenz prüfen,
   zusätzliche Bilder vom Fit ausschließen und möglichst mit einer zweiten
   angebundenen Handkamera pro Tisch gegenprüfen. Keine neue Hand-Auge-
   Kalibrierung allein aus dieser Boardlagenmessung behaupten.
4. Beide externen OAKs mit ihren eigenen passenden ID-/Fokus-/Auflösungs-
   Intrinsics aufnehmen. Kamera-zu-Board-Fits und relative Zweiboard-Geometrie
   gegen die neu angebundenen Boards prüfen. Erst danach die jeweiligen
  12h-Sitzungen veröffentlichen und den Zweikamerabezug gegenprüfen.

Reine OAK-Bilder beider Boards liefern deren relative Geometrie, aber ohne
bekannte Roboter-/Boardanbindung keinen neuen absoluten Roboterbezug. Eine
Übertragung über historische Kameraposen setzt eine nachgewiesen unveränderte
Kameramontage voraus; die Wrist-gestützte Übertragung vermeidet diese Annahme.
Armbasisbindungen, native UR-Kinematik, Wrist-Montagen und Stereo-Werksdaten
werden durch den Boardwechsel allein nicht neu geschätzt.

## Bisherige Prüfung

Aktueller Nachlauf30.11. nach Ablösen und vollflächigem Neuverkleben rechts:
rechte41-Bild-Reihe wiederholt, neue Boardlage mit festen Wrist-Werten
bestanden (0,245410px/1,636718mm/0,211256° interne Prüfstreuung) und auf
ROSmini/N100 übernommen. Linke Messung und physische Basisrelationen erhalten.
OAK4 jetzt1,88224px/35Marker, gültig bis01.12.03:50:08AWST; USB-OAK
0,785702px/35Marker bis03:52:46AWST. Beide12h-Referenzen frisch für die
neue rechte Boardlage validiert; unveränderte2px-Grenze. Frühere rechte
Sitzungen ausdrücklich widerrufen. Ein neues rechtes Wrist-Profil bestand
bereits vor der Neubefestigung seine Qualitätsprüfung; dessen gemeinsame
ROSmini-/N100-Aktivierung ist nach konkreter Freigabe um15:13AWST erfolgt:
gleiches neues Profil und übereinstimmende kanonische Kollisionsmodelle,
Schutzstatus RUNNING mit vollständigen Daten und ohne aktive Fahrziele.24gezielte
Nachlauftests bestanden; Quellen-/Fristprüfung der USB-Sitzung erfolgreich.

52 gezielte Offline-Tests für neue Definition, Referenzpublikation,
Zeitfenster, Capture und Quellenbindung bestanden. Weitere58Tests zu
Stift-/Zweikamerapfaden bestanden mit dem aktuellen Motion-Quellpaket im
Testpfad. Ein erster Lauf über die ältere installierte Motion-Paketkopie
scheiterte an einem fehlenden Modul; keine Schutzquelle dafür geändert.

Regulärer Detektor am nativen Installations-Fotosatz von12:18AWST:
beide Boards aus beiden Kameras je35Marker/54ChArUco-Ecken erkannt.
Prüf-RMS an zurückgehaltenen Markern: OAK4 links1,769px/rechts2,225px,
USB links0,461px/rechts1,054px. OAK4 rechts liegt über der bisherigen2px-
Grenze und ist kein akzeptierter metrischer Fit. Bei der Registrierung
gezielt Optik/Fokus-/Bildfit prüfen, ohne Grenzwerte zu lockern oder allein
deshalb das Board umzusetzen. Diese Bilder entstanden vor der abschließenden
Befestigungsbestätigung; die endgültige Einmessung braucht neue Aufnahmen.

Nachweis: `setup/tasks/pro-board-runtime-20261130/regular-detector-validation.json`.
Keine Kamera-/Roboteraktion, Referenzaktivierung, N100-Task-Deployment oder
Dienstneustarts durch diese Softwareumstellung. Vor späterer Ausführung
die gebundenen Taskquellen regulär auf N100 übernehmen; die Schutzsoftware
ist von dieser Umstellung unberührt.
