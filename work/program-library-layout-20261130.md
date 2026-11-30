# Program Library: Layout-Überarbeitung, Sidebar-Untermenüs & Karton-Videovorschau

- **Agent:** Antigravity
- **Status:** in Arbeit (30.11.2026, 13:54 AWST)
- **Nutzerauftrag (30.11.2026):**
  - Aufklappbare Untermenüs in der linken Navigationsleiste unter `Program library` (Programmliste) und `Asset Library` (Assetliste) für direkten Sprung ohne Rückweg.
  - Platzsparenderes, übersichtlicheres Desktop-Layout für 2560×1440 (3-Spalten-Raster mit Gruppierung *Manipulation* / *Calibration & Scanning*, kompaktere Typografie/Abstände, Entfernung der doppelten Asset-Karte unten, entzerrte Detail- und Asset-Ansicht).
  - Aussagekräftige kurze Endlos-Videovorschau statt statischem Bild bei `Supported carton grasp` (aus vorhandenem Gazebo-Video `setup/tasks/carton_video_20261124/uwa-carton-gazebo-2x.mp4`, modusabhängig Greif-Clip / Greif+Zeichnen-Clip, plus HTTP-Range-Auslieferung).
- **Betroffene Dateien:**
  - `scripts/skill_library/index.html`
  - `scripts/skill_library/styles.css`
  - `scripts/skill_library/app.js`
  - `scripts/skill_library/object-scan.js`
  - `scripts/skill_library_server.py`
  - Neue statische Medien unter `output/videos/` (und ggf. Posterbild unter `output/images/`)
  - Tests unter `uwa_cell_tasks/test/`
- **Nicht berührt:** Keine N100-/ROS-/Gazebo-/Kamera-/Schutzdienste, keine laufenden `pro-board-*`-Dateien anderer Agenten.
- **Geplante Prüfungen:** Bestehende Library-Pytests + neuer Range-/Static-Test, JS-Prüfung, visuelle Browserprüfung gegen isolierte lokale `skill_library_server.py`-Instanz bei 2560×1440 und schmalerer Breite.
