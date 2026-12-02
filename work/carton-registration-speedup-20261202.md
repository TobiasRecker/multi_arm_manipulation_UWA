# Beschleunigung von Karton-Registrierung, Multiview-Fallback und N100-Share-Abfrage, 02.12.2026

- **Agent:** Antigravity
- **Status:** abgeschlossen
- **Abgeschlossen:** 2026-12-02 10:26 Australia/Perth
- **Umgesetzte Änderungen (Nutzerfreigabe Punkte 1–3; ohne Änderung an `uwa-minimal-protection.service`, UR-Treibern, `0,1 rad/s`-Tempo oder Gazebo-/Mal-Dateien):**
  1. **Keine überflüssige 5. `uncertain`-Runde + weniger 48-MP-PNG-Decodes (`tools/carton_geometry_agent.py`, `tools/carton_geometry.py`, `tools/register_carton_geometry.py`):**
     - `observe()` bricht nach dem 3. fehlgeschlagenen Geometrie-Check (`checks >= 3`) sofort lokal mit `RuntimeError` ab statt eine weitere Cloud-Runde an Gemini zu senden.
     - `_load_native_and_preview()` öffnet und decodiert das native 48-MP-Bild nur noch einmal im Arbeitsspeicher und startet **parallel** zum `agy acp`-Handshake via `asyncio.gather()`.
     - `overlay()` und `detail_tiles()` arbeiten direkt auf dem geladenen Bild; `detail_tiles()` nutzt `(512, 512)`/`quality=88`; `register_carton_geometry.py` verlinkt vorhandene `*-proposal.jpg` direkt nach `landmark-preview.jpg` / `pose-preview.jpg` statt das 48-MP-Bild nochmals zu laden.
  2. **Schnellerer Multiview-Fallback (`tools/carton_geometry_agent.py`, `tools/register_carton_geometry.py`, `tools/run_carton_program.py`):**
     - `run_live()` / `register_multiview()` setzen beim ersten Kameraerfolg `.multiview-peer-accepted`; über `--peer-accepted-flag` bricht die andere Kamera nach 2 fehlgeschlagenen `check_geometry`-Checks ab, sobald die Gegenseite schon eine gültige Pose hat.
  3. **`n100-description-share` parallel zu `offline_plan` (`tools/run_carton_program.py`):**
     - `_query_n100_description_share()` läuft per `ThreadPoolExecutor` zeitgleich zu `offline_plan` und wird via `description_resources` an `transfer_approach()` übergeben.
- **Messung Punkt 4 (Return to Home auf N100, Lauf `b3b583e1` / `824a260e`, rein lesend):**
  - Cache auf N100 unter `~/.cache/uwa_cell/lightweight_hardware_model/` vorhanden und aktiv (`lightweight_hardware_problem` warm = **0,22 s**, `model_identity` = **0,03 s**, `speed_envelope` = **0,01 s**).
  - Verbleibende Startzeit pro Phase setzt sich zusammen aus Python-/ROS-Imports (**1,34 s**), `observe()`-Snapshot (**0,79 s**), `ReviewStore.status()` (**0,04 s**), einmaliger Foto-Prüfung/Skalierung bei Kontakt-/Rückzugsphasen (`entry_photo` auf 48-MP-PNG = **2,54 s**) sowie SSH-/Prozessstart je Phase.
- **Verifikation & N100-Abgleich:**
  - **169 Unit-Tests in 5,25 s bestanden** (`test_carton_geometry.py`, `test_carton_multiview.py`, `test_reviewed_carton.py`, `test_minimal_backend.py`, `test_minimal_carton_transport.py`, `test_return_home.py`, `test_lightweight_hardware_model.py`, `test_pen_program.py`, `test_minimal_multi_camera_program.py`).
  - Bei gemeinsamem Lauf inkl. `test_camera_library_program.py` scheiterte nur der vorbestehende fremde Test `test_camera_program_cannot_start_robot_modes` (erwartet leeres `tmp_path`, `skill_library_server.Runs` legt nun `cell-registry` an); 141 andere Tests bestanden.
  - Die drei SHA256-geprüften Geometrie-Dateien wurden mit Sicherung (`~/uwa-ur-runtime/tasks/backup-carton-reg-20261202/`) in den aktiven N100-Kandidaten (`ros-joint.t7QsG7Bj`) übertragen und per identischem SHA256 verifiziert:
    - `carton_geometry.py`: `ad83458d9a61ef4c305c6ed75421d3c38da9a20f48c37fb9e72ed66d3b8d02c1`
    - `carton_geometry_agent.py`: `c372ba4a1111348e66bb4317dc83f2baa1d8fdc537c04631f49fdd0bc138804b`
    - `register_carton_geometry.py`: `b41bc27b5b95150e4c552acffb3a63960862e011307b3756ba61f91e3409d8ea`
- **Freigabe:** Alle bearbeiteten Dateien sowie lokale und N100-Zugriffe wieder freigegeben.
