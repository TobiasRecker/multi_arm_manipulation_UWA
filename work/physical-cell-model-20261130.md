# Hardwarebezogenes Zellmodell und Kartonraster für Gemini

- Codex, 30.11.2026 AWST. Status abgeschlossen, eigene Ressourcen freigegeben.
- Nutzerentscheidung: Simulation und Offlineplanung bilden die echte Zelle ab
  und liefern Nachweise für reale Aufgaben. Eingemessene Geometrie hat Vorrang.
- Bereiche: Quellzuordnung der nominalen Sockelwerte, vorhandene Boarddaten
  und Offline-Frame-Audit im separaten Ergebnisordner. Keine Kamera-, ROS-,
  Gazebo-, Schutz- oder Produktivkatalog-Leases beansprucht.
- Nominale Sockelwerte stammen aus `cell_layout.yaml` und werden vom
  kalibrierten Profil geerbt. Messmatrix blieb ein zusätzlicher Frame.
- Beide Archive liefern je zwei gültige Board-Fits. Kandidaten für einen
  gemeinsamen Vierarmbezug unterscheiden sich auf der Tischverbindung um
  22,78 mm und 0,430°. Quellenbelege unter
  `setup/tasks/physical-cell-model-20261130/board-graph-candidate.json`.
- Lokale [Gemini-Übergabe](carton-grid-extension-gemini-20261130.md) mit
  Richtung und Rasterpunkten gespeichert. Ablauf- und Geometrieumstellung
  stehen bis zur Prüfung der Tisch-/Umgebungsgeometrie aus. Kein Zugriff
  auf laufende Antigravity-Rechnungen, Kataloge oder die echte Zelle.
- Nach Nutzerfrage zum Vorgehen: isoliertes Diagnose-URDF mit übernommener
  rechter Basisrelation verifiziert. Abstand 1,400215 m; Board und Karton
  schließen aus beiden rechten Basen. Kameradifferenz der Tischverbindung
  rund 20,39 mm normal zur Boardfläche und 10,16 mm in der Ebene. Keine
  Standard-, Hardware-, Fremdworkflow- oder Schutzänderung; eigene Dateien
  und Arbeitsansprüche freigegeben.
