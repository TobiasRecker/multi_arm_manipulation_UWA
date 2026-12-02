# Gazebo 1:1-Live-Lauf & Motion-Review/N100-Bindung für Karton-Bemal-Demo, 01.–02.12.2026

- Agent: Antigravity. Status: **abgeschlossen**. Begonnen: 01.12.2026, ~17:15 Australia/Perth; abgeschlossen und freigegeben: 02.12.2026, ~11:10 Australia/Perth.
- Nutzerauftrag:
  1. 1:1-Karton-Bemal-Demo (`setup/tasks/carton-drawing-1to1-20261201/gazebo_scene`) live in Gazebo + RViz auf Domain `64` (`/uwa_grasp_drawing_1to1`) ausführen.
  2. Motion-Review- und aktuelle N100-Zustandsbindung gegen `hardware_0p1/proof.json` rein lesend (ohne Roboterbefehle) vorbereiten.
  3. Geänderte/neue Dateien in `src/multi_arm_manipulation_UWA` sauber lokal committen.
- Umgesetzte Änderungen & Artefakte:
  - `uwa_cell_tasks/uwa_cell_tasks/observation.py`: `OakFeatureFallback` wird für die Überblickskamera `oak` nun regulär als Rückfall nach `TexturePose == LOST` genutzt (nicht nur bei `seek_contact`), damit der `440 × 342,5 × 180 mm`-Karton auch hinter dem `right_table_mount`-Rohr bildbasiert erkannt wird (`27` Inliers, `0,721 px` RMS).
  - `uwa_cell_tasks/uwa_cell_tasks/planning.py`: `support_exemptions` berücksichtigt neben `right_table_plate` nun auch das flache Aufliegen auf `right_charuco_plate` (`-.0015 <= dz <= .0065 m`), jeweils sofort gelöscht beim Abheben.
  - `uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml`: `maximum_observation_age_s: 15.0` für SIFT-Fallback im Subprozess.
  - `tools/prepare_carton_drawing_1to1_review.py` (neu): verifiziert `hardware_0p1/proof.json` (`30` Phasen, SHA-256, `check_boundaries`, `speed_envelope`), liest rein lesend den N100-Status + 4-Arm-Snapshot (`ros-joint.t7QsG7Bj`), vergleicht `model_identity`, berechnet Achsabweichungen, prüft FCL inkl. `right_table_mount`, erzeugt `preview.urdf` + `review_bundle.json` + `binding_report.json` und validiert das Ticket gegen einen isolierten `ReviewStore`.
  - `uwa_cell_tasks/test/test_carton_drawing_1to1.py`: Unit-Tests `test_support_exemptions_charuco_plate` und `test_prepare_review_offline_snapshot` ergänzt.
  - Laufzeit-/Ausgabedateien: `setup/tasks/carton-drawing-1to1-20261201/measured_tracking_reference/reference.npz`, `gazebo_live_run01/`, `n100_review/`.
- Verifizierte Prüfergebnisse:
  - **Live-Gazebo-Lauf (`gazebo_live_run01`, `/uwa_grasp_drawing_1to1`, RViz):** `state = "DONE"`, Kandidat `wall_0_0.5`, realer physischer Griff + Hub ohne synthetische Kopplung (`actual_hub_m = 0,157541 m`, `asset_origin_hub_m = 0,157345 m`, `physically_attached = false`), alle `30` Trajektorien in Gazebo bei `1,0 rad/s` abgespielt (`drawing_total_duration_s = 98,301 s`, `max_marker_err_mm = 1e-06`), `set_down` + `release = true`; Gazebo/RViz danach sauber beendet.
  - **Rein lesende N100-Bindung (`n100_review/binding_report.json`):** `model_identity_match = true` (`9b2cda2b96a008d885a20f5fb4930b721a79d34a75573e779829f1adf3613597` auf ROSmini `3f196081…` & N100 `c3b777bd…`), `protection_backend = "minimal"`, `known_collisions = []`, `unavailable_arms = []`, `live_collision_free = true`, `executable = false`, isoliertes Review-Ticket `90878f28b02f41198e74367e921a0cc8`. Voraussetzungen für reale Ausführung: Arbeitsraumfreigabe, Arme/Karton in gebundener Startpose, aktuelles Nachgreif-OAK4-Bild und Operator-Approve.
  - **`pytest`** nach letzter Codeänderung: `44 passed in 5.38s` (`test_carton_drawing_1to1.py`, `test_core.py`, `test_operating.py`, `test_box_drawing_cli.py`, `test_workpiece_paths.py`).
- Unberührt & freigegeben: N100-Hardware/Schutzprogramm (`uwa-minimal-protection.service`), `cell_layout_calibrated.yaml`, `profile.json`, `cell.urdf.xacro` sowie alle laufenden Dateien aus `work/carton-cv-and-return-home-worker-20261202.md`. Alle hier beanspruchten Dateien und Ressourcen wieder freigegeben.
