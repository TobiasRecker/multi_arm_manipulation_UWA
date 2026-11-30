# Program Library: Gazebo-Ogre2-Vorschauanimationen für alle Programme

- **Agent:** Antigravity
- **Status:** in Arbeit (30.11.2026, 14:39 AWST)
- **Nutzerauftrag (30.11.2026):** Auch für die weiteren Programme der Program Library (*Pick pen from holder*, *Return to Home*, *OAK camera calibration*, *Multi-camera calibration capture*, *Object scan*) aussagekräftige Gazebo-Vorschauanimationen erstellen und in die Program Library einbinden.
- **Vorgehen:** Wiederverwendung der bestehenden nativen Gazebo-Rendering-/Ogre2-Pipeline (`carton-render.sif` auf `titanpc` via `setup/titanpc/compute.py`), gespeist aus den bereits geprüften Offline-Trajektorien/Posen (ohne ROS-/Gazebo-Simulator-Start, ohne Hardware-/N100-Zugriff).
- **Betroffene Dateien:**
  - `setup/tasks/library_previews_20261130/` (Arbeits-/Render-Eingabe & Ergebnis)
  - `src/multi_arm_manipulation_UWA/output/videos/` & `output/images/`
  - `src/multi_arm_manipulation_UWA/scripts/skill_library_server.py`
  - `src/multi_arm_manipulation_UWA/scripts/skill_library/app.js` & `styles.css`
  - `src/multi_arm_manipulation_UWA/uwa_cell_tasks/test/test_skill_library_media.py`
- **Nicht berührt:** Keine N100-/ROS-/Kamera-/Schutzdienste, keine Dateien anderer Agenten (`pro-board-*`).
