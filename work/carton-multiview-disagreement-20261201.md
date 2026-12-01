# Kartonprogramm: Zweikamera-Abweichung am 01.12.2026

- Codex, Offline-Diagnose abgeschlossen. Lauf `707bfa1864ed4addb1120401489bd701`.
  Verwendet werden die vorhandenen Bilder, Gemini-Protokolle und eingefrorenen
  Geometriemessungen. Modell, Freigabegrenzen und Hardwarezugriff sind frei.
- OAK4 und OAK Pro bestanden den jeweiligen Einzelfit (1,466 und 0,213 mm
  maximaler Eckrest). Der Weltvergleich der Kartonmitten ergab 48,529 mm
  und 0,564°. Die Lage wurde vor der Bahnplanung verworfen.
- Beide ersten Gemini-Markierungen entstanden ohne gezeichnete Soll-Ecken.
  Spätere Markierungen rückten nach Rückmeldung sehr nahe an die Projektion
  des angenommenen Modells. Der niedrige Eckrest ist daher keine unabhängige
  Bestätigung der Lage. Diagnostische Triangulation der ersten Markierungen
  ergibt Eckhöhen 176–195 mm, der letzten 182–188 mm. Das Mesh setzt 159–163 mm
  an. Die triangulierten Höhen hängen von den Bildpunkten und Kamerasitzungen
  ab. Die aktuelle native Boardprüfung ergab 2,264 px RMS für OAK4 und
  0,783 px für OAK Pro. Die separate OAK4-RGB-D-Boardprojektion war ebenfalls
  auffällig. Eine absolute Kameraverschiebung ist damit nicht bestimmt.
- Sensitivitätsrechnung aus identischen zuletzt akzeptierten Bildpunkten:
  20 mm höhere Modellecken ergeben 7,337 mm Zentrumsdifferenz, 25 mm
  ergeben 3,267 mm. Keine Fitgrenze oder laufende Geometrie geändert.
  Ähnlicher Höhenbefund ist für den 26.11. dokumentiert. Physische Längen,
  Breiten und die vier Eckhöhen sind zur Modellkorrektur noch einzumessen.
- Empfohlener Ablauf im Zweifelsfall: Gemini markiert sichtbare Eckfalten
  erneut auf den unveränderten Bildern und meldet Verdeckung. Die lokale
  Geometrie entscheidet anhand dieser Bildmessungen und des vermessenen
  Kartons. Zusammen mit einem unabhängigen Referenzcheck am Board reicht
  das zur gezielten Ursachenprüfung. Kein Gemini-Aufruf, keine Kamera- oder
  Hardware-Lease. Eigene Dateien und Diagnoseworkflow freigegeben.
  [Laufentscheidung](../../../setup/tasks/uwa_program_library/707bfa1864ed4addb1120401489bd701/multiview/decision.json) ·
  [Offline-Diagnose](../../../setup/tasks/carton-multiview-disagreement-20261201/geometry-diagnostics.json).
