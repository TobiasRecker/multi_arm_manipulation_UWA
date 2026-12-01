# Rechte Tischklemme im virtuellen Zellmodell

- Agent: Codex. Stand: 01.12.2026 AWST. Status: abgeschlossen.
- Nutzerauftrag: Rohrhalterung, Unterbacke, Edelstahlrohr Ø19 × 1200 mm,
  mobiles ChArUco-Board und Boardhalter mittig an der rechten Außenkante
  des rechten Tisches in der neuen virtuellen Zelle darstellen.
- Betroffen: gemeinsame visuelle URDF-Beschreibung, neues CAD-Mesh,
  Beschreibungspaket und Projektübergabe. Keine Hardware-Leases;
  laufende Offline-Bahnnachweise und Simulationsdienste bleiben verfügbar.
- Montage aus der eingemessenen Tischebene und halber Tischbreite abgeleitet.
  Oberteil, Unterbacke, Rohr, Führung und Schelle stammen aus dem vorhandenen
  CAD. Die Zeichnung der bedruckten Seite wurde aus der Druckvorlage übernommen.
- Geprüft: Rohr Ø19 × 1200 mm, Board 450 × 360 mm, alle Marker-IDs 100–130,
  mittiger Anker auf (+0,4424554) m lokal und 30 mm Rohrachsversatz
  nach innen. Kalibrierte Kollisionssignatur identisch; nominale URDF
  bytegleich. Die RViz-Auflösung aus der portablen Review-URDF ist bestätigt.
- Gazebo und RViz auf ROSmini ohne Hardwareüberlagerung gestartet. Die neue
  Visual-Geometrie ist in Gazebo registriert und in beiden Fenstern sichtbar.
- Bestehende Beschreibungstests: 28 bestanden, drei vorhandene
  Erwartungsabweichungen auch mit dem Ausgangs-Xacro reproduziert
  (abweichende nominale Basen und zwei Prüfungen auf exakt horizontale Boards).
- Nachweise: [Gazebo](../../../setup/tasks/right-table-mount-twin-20261201/gazebo.png)
  und [RViz](../../../setup/tasks/right-table-mount-twin-20261201/rviz.png).
- Dateien, Simulationsworkflow und Hardwarezugriff wieder freigegeben.
  Die befristete Vorschau `uwa-right-mount-preview-verified.service` nutzt
  Domain 64 und `uwa_cell_sim`. Sie kann von nachfolgenden Agenten verwendet
  oder gezielt beendet werden. Keine Hardware-Leases.
