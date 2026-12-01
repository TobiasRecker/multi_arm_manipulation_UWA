# Kartonraster am inneren Rand des rechten Tisches

Übergabe für Gemini/Antigravity, 30.11.2026 AWST. Vorbereitung für eine
spätere Offline-Berechnung. Der laufende Katalogauftrag und seine Dateien
bleiben bei Antigravity. Diese Übergabe beansprucht keine Rechen- oder
Hardware-Leases.

1. Das Raster **Richtung Tischspalt, ungefähr quer zur langen Kartonkante**
   erweitern. In der eingemessenen rechten PRO-Board-Ebene entspricht das
   größerem V. U und V sind die beiden lokalen Musterachsen, gemessen ab
   dessen Ursprung. Der aktuelle Kartonmittelpunkt liegt ungefähr bei
   **U = 192 mm, V = 648 mm**. Die nächste bisherige Rasterlage liegt
   im selben Bezug bei ca. U = 306 mm, V = 469 mm. Die alte Abdeckung
   endet auf V bei rund 469 mm. Der gesuchte Bereich liegt also insgesamt
   etwa 180 mm weiter Richtung Tischspalt, mit Schwerpunkt weiter in
   Richtung kleineres U. Die Achse der langen Kartonkante liegt in der
   Board-Ebene ungefähr 3° zur U-Achse, modulo 180°.
2. Als erste kleine Stichprobe U ≈ **140, 190, 240 mm** und V ≈
   **590, 650, 710 mm** verwenden. Die aktuelle Ausrichtung zuerst rechnen,
   am mittleren Punkt zusätzlich ±10° relativ dazu. Für beide Arme das
   jeweils nahe Kartonende verwenden. Die Stichprobe beschreibt Mittelpunkte.
   Tatsächlichen Tischrand, Kartonauflage, möglichen Überstand und Planbarkeit
   je Punkt erfassen. Kandidaten mit ungeklärter oder instabiler Auflage
   zurückstellen. Die
   aktuelle Lage bei Bedarf zuerst direkt prüfen, bevor das Raster erweitert wird.
3. Das Raster erst im **hardwarebezogenen Offline-Modell** auswerten.
   Das alte Weltlayout setzt die rechte Basisrelation entlang der Hauptachse
   auf 1,350 m statt der eingemessenen 1,400 m. Darin landet der aktuelle
   Karton rechnerisch teilweise jenseits der nominalen Tischkante. Das
   beschreibt die Modellabweichung. Keine alten Weltkoordinaten als
   Rastergrenzen und keine alte Modellsignatur als aktuellen Bahnnachweis
   verwenden. Die neue Version an die verwendeten Geometriequellen binden.
4. Kandidaten zunächst in einem separaten Offline-Katalog rechnen. Je Pose
   die Vierarmszene, parallele Hochanfahrt, Einfahrt und den Hub des
   Wiegegriffs prüfen. Home-Starts und den tatsächlichen Start aus der
   Kartonprobe getrennt kennzeichnen. Für 1:1-Übernahme müssen Controllerdaten
   und gebundener Start passen. Eine nahe Rasterpose darf als IK-Startwert
   auch bei anderem Armstart verwendet werden.

[Vorheriger Rastervergleich](../../../setup/tasks/carton-pro-frame-correction-20261130/shared-frame-and-catalog-check.json) · [Vorhandenes Raster](../../../setup/tasks/carton-trajectory-db-20261130/summary.json) · [Zellmodell-Audit](../../../setup/tasks/physical-cell-model-20261130/board-graph-candidate.json)

Das [eingemessene Layout](../docs/physical_cell_offline.md) ist jetzt der
Offline-Standard und berücksichtigt die Kamerastangen. Für die Neuberechnung
Modellsignatur `3f1960812ef0fff7a62ca57ea4c8b948d2241a672b7944250a92766745bcdffd`
aus dem aktuellen Standardmodell verwenden. Gemischte Runs von früheren
Signaturen neu prüfen. Die ungefähr 3°
sind auf die U-Achse des Boards bezogen. Die rund 86,8° sind ein Winkel im
alten Weltbezug. Der Wiegeprüfer prüft jede Auflage für sich und akzeptiert
geneigte Platten. Qualifizierte Wiegehübe je Rasterpunkt mit `--weigh`
separat nachweisen. Der gespeicherte reale Iststart besteht den Offline-Hub.
