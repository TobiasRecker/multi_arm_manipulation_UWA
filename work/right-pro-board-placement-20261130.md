# Zweites PRO-Board vor Befestigung

- Status: Lage aus beiden Kameras bestätigt und zum Beibehalten empfohlen,
  30.11.2026, Australia/Perth. Nutzer bestätigt anschließend befestigt,
  bedruckte Fläche3mm über Tischplatte.
- Nutzer fragt, ob das zweite Board ebenfalls passend liegt. Neue PRO-v1-
  Definition des rechten Boards, IDs50–84,10x7Felder50mm/Marker36mm verwenden.
- Nur vorhandene Kamera-Fotopfade und lokale Bildauswertung, anschließend
  dieser Nachweis und HANDOVER.md. Keine Roboteraktion, Dienstneustarts oder
  Schutz-/Kalibrieränderung. Fremde parallele Aufgaben erhalten.

## Ergebnis der frischen Bilder, ca.12:18AWST

OAK4: `setup/oak4/photos/20261130-121817-standard-330d1013/standard.png`,
nativ8000x6000/Fokus107. USB-OAK vom bestehenden N100-Kamerapfad:
`setup/tasks/right-pro-board-placement-20261130/native.png`,
nativ4056x3040/Fokus112; Factoryhash vor/nach identisch, Lease freigegeben.
USB-Bild nur für die Anzeige180Grad gedreht.

Rechtes Board erkannt mit35/35eigenen IDs50–84 und54/54ChArUco-Ecken in
BEIDEN Kameras. Linkes Board gleichzeitig ebenfalls35/35 und54/54 in beiden.
Grobe Projektion der ganzen rechten Platte aus aktuellen Boardecken:
kleinste Bildrandreserve OAK4 etwa555px, USB etwa198px. Neue Referenz nicht
aktiviert; dies ist ein Sicht-/Bildfeldbefund, kein absoluter Genauigkeitsnachweis.

Visuelle Kontrolle beider aktuellen Aufnahmen: rechte Platte liegt quer,
zwischen den Armseiten mittig, freie Musterfläche und Platz zum Tischspalt.
Keine aktuelle Musterverdeckung durch Greifer, Kabel oder Karton. Empfehlung:
Position beibehalten, markieren und plan befestigen. Danach neue Boardbezüge
gezielt einmessen; tatsächliches Kleben nicht behauptet.

Messwerte und Bilder:
`setup/tasks/right-pro-board-placement-20261130/verification.json`,
`oak4-overview.jpg`, `usb-upright.jpg`, `metadata.json`.

## Einordnung des nötigen Kalibrierumfangs

Auf Rückfrage des Nutzers30.11.: Boardaustausch erfordert neue metrische
Boarddefinitionen und Übertragung der neuen Musterursprünge/-achsen und
Oberflächenhöhen auf den bestehenden Zell-/Roboterbezug. Übernommene
physische Armbasisbindungen erhalten, alte T_base_board-Zahlen jedoch nicht
unverändert einem verschobenen/gedrehten neuen Musterframe zuordnen.
Danach beide externen Kameras zu den neuen Referenzen registrieren und die
jeweiligen zwölfstündigen Library-Sitzungen erneuern; räumlichen Gegencheck
mit unabhängigen Aufnahmen durchführen. Aus Druck-/Klebekontrollen Maßstab
und Oberflächenhöhe festhalten.

Unveränderte individuelle Kamera-Intrinsics (passende ID/Fokus/Auflösung),
Wrist-Hand-Auge-Montagen, native UR-Kinematik und OAK-Stereowerkskalibrierung
werden durch Boardaustausch allein nicht neu kalibriert. Bewegte Kameramontage
bzw. geänderte Optik gesondert beurteilen. Keine pauschale komplette
Vierarm-Hand-Auge-Messreihe aus dem Boardwechsel ableiten.

Gelesener Stand: regulärer Fotokalibrierpfad verweist in
`src/oak_camera_calibration/config/oak4_charuco_search.json` noch auf
`cell_layout.yaml` mit DICT_4X4_100/7x5/40/28mm. Neue PRO-v1-Definition
bislang eigene Druckdefinition und lokale Sichtauswertung. Vor neuer
Library-Kalibrierung die neuen Maße/IDs und passende Referenztransformationen
im Verbraucher übernehmen. Diese Rückfrage hat keine Implementierung oder
Kalibrieraktivierung ausgelöst.
