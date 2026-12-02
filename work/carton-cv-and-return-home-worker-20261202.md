# Karton-OpenCV-ROI, lokales Ecken-Snapping und persistenter Return-to-Home-Worker, 02.12.2026

- **Agent:** Antigravity
- **Status:** abgeschlossen
- **Abgeschlossen:** 2026-12-02 11:10 Australia/Perth
- **Umgesetzte Änderungen (Nutzerfreigabe Punkte 1–3; ohne Änderung an `uwa-minimal-protection.service`, UR-Treibern, `0,1 rad/s`-Tempo oder `checker_identity()`):**
  1. **Gedownsampelte Karton-ROI-Erkennung (`tools/carton_geometry.py:propose_carton_roi`, `tools/carton_geometry_agent.py`):**
     - Sucht im gedownsampelten Crop (`<= 960 px`, Kantenlänge) über Karton-Braun-Kern (`MORPH_OPEN`/`MORPH_CLOSE`), adaptive Schwellwertkanten (`adaptiveThreshold`) und benachbarte Grün-/Gelb-Konturen den Karton vorab in ~150–225 ms (inkl. einmaligem PNG-Decodieren) parallel zum `agy acp`-Handshake.
     - Übergibt `gemini-detail.jpg` direkt als Startbild, sodass `locate_box` entfällt; bei `uncertain` oder `locate_box` in Runde 1 fällt `observe()` automatisch auf den normalen Übersichts-Flow zurück.
  2. **Konservatives (`<= 10 mm`) rein bildbasiertes Ecken-Snapping (`tools/carton_geometry.py:refine_corners_local`, `tools/carton_geometry_agent.py`):**
     - Greift nur bei knappen Fehlschlägen (`max_corner_error_mm <= 18,0 mm`, `leave_one_out_angle_spread_deg <= 1,5°`).
     - Testet ausschließlich reale Bildecken (`goodFeaturesToTrack` auf Grauwert + `adaptiveThreshold` im nativen Bild im Radius `<= 10 mm`, `14–48 px`) unter der unveränderten `evaluate()`-Prüfung (10 mm / 2°) und übernimmt das Ergebnis **nur**, wenn die Prüfung damit besteht (`applied=True`); sonst bleibt Geminis Vorschlag für `detail_tiles` unverändert.
  3. **Persistenter N100-Return-to-Home-Worker & ROSmini-Pre-Scale (`tools/execute_return_home.py`, `tools/run_return_home.py`):**
     - `execute_return_home.py --serve-phases` lädt Plan, `ReviewStore`, `lightweight_hardware_problem`, `model_identity` und `motion_context()` genau einmal und verarbeitet beliebig viele Phasen über stdin/stdout (`WORKER_READY`, `PHASE_DONE`).
     - `_prepare_display_jpeg()` erzeugt das 1920×1440-Review-Vorschaubild `display.jpg` auf ROSmini (parallel zum Worker-Start für Phase 0); `_return_home_photo()` auf N100 prüft nur den PNG-Header, hasht das Original-PNG und vermeidet das 2,54-s-Resizing auf N100.
- **Verifikation & Benchmark:**
  - **174 Unit-Tests in 4,54 s bestanden** (`test_carton_geometry.py`, `test_carton_multiview.py`, `test_reviewed_carton.py`, `test_minimal_backend.py`, `test_minimal_carton_transport.py`, `test_return_home.py`, `test_lightweight_hardware_model.py`, `test_pen_program.py`, `test_minimal_multi_camera_program.py`).
  - **Offline-Benchmark auf 8 realen Programm-Library-Fotos:** OpenCV-ROI in 6/8 Fällen direkt gefunden (**4/4 `oak_usb`, 2/4 `oak4`**; Rest sauberer Fallback), **0–225 ms**; lokales `<= 10 mm`-Snapping rettete **3/3 knappe `check_geometry`-Fälle** sofort (`12,5 -> 6,8 mm`, `13,2 -> 5,1 mm`, `16,8 -> 6,6 mm` in 53–156 ms) ohne die groben Fehlschläge (> 18 mm) anzutasten.
  - **N100-Abgleich:** `tools/carton_geometry.py` (`7761f801cf1058019886c674d47159a8b4695aa77e597cbeea274b66c0b8949c`) und `tools/carton_geometry_agent.py` (`3eb446f9beaea520dbc8f0c7bb2e2ad67bf92f65a8f0c5f2d65267dda16186e5`) mit Sicherung (`~/uwa-ur-runtime/tasks/backup-carton-cv-20261202/`) nach `ros-joint.t7QsG7Bj` übertragen und per SHA256 verifiziert.
- **Freigabe:** Alle bearbeiteten Dateien und N100-Zugriffe wieder freigegeben.
