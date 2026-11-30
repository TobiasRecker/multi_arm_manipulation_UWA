# PRO-Kalibrierung übernehmen und OAK neu einmessen

- Agent: Codex /root; begonnen 30.11.2026 nach Nutzerauftrag „okay super, dann lass uns weitermachen“.
- Status: Profilübernahme/Neuladen abgeschlossen und geprüft; OAK4-Bildfit weiterhin offen. Konkrete Nutzerfreigabe: „ja, du darfst das Profil neu laden“ (30.11.2026).
- Umfang: geprüfte PRO-Boardbindungen und rechte Wrist-Optik versioniert übernehmen; neue zeitgebundene OAK4-/USB-OAK-Referenzen aufnehmen und prüfen.
- Beanspruchte Dateien: neues Kalibrierprofil/PRO-Bindungen unter `uwa_cell_description/config/calibration/`, gegebenenfalls `cell_layout_calibrated.yaml`, zugehörige Ergebnisdateien und Dokumentation. Keine Änderungen an fremden Library-Vorschaudateien.
- Aktueller Zugriff: Kalibrierdateien/Standardlayout ROSmini und N100 sowie neuer Schutzmodellexport; Nutzer erlaubt Neuladen des bestehenden Schutzdienstes bei ruhenden Armen. Keine Armbewegung oder Änderung der Schutzlogik. Kameras derzeit nicht beansprucht.
- Parallel laufende Library-Preview-Arbeit laut eigenem Worklog ohne Hardware-/Kamerazugriff; deren Dateien bleiben erhalten.
- Vor Aktivierung: akzeptierte physische Basisbindungen unverändert erhalten; Profil validieren und Auswirkungen auf Modell-/Runtime-Bindung konkret prüfen.

## Ergebnis

- Neue PRO-Bindungen registriert. Neue rechte Intrinsics/Hand-Auge in eigenem Profil `hardware_20261130_pro_optics_v1`; Loader besteht. Historische Quellen der festen Basisbindungen bleiben bytegleich.
- Vollständige bisherige/neue Hardwaremodelle mit Greifer-Öffnungshüllen offline exportiert. Sämtliche Hüllkugeln, Kollisionskörper, SRDF und Schutzparameter identisch. Ausschließlich rechter Wrist-Optikjoint verändert; dadurch neue Modellsignatur. Nach konkreter Freigabe Standardlayout auf ROSmini sowie N100-Runtime/Underlay umgestellt; bestehender Schutzdienst15:13:24AWST neu geladen. Neue Invocation `efad200ea0a743deb8fd3a1e8f3d1e0d`. Keine Treiber-/Controllerneustarts, nativen Programmeingriffe oder Roboterziele.
- Abschließende Prüfung: aktive N100-Standardsignatur identisch zum geladenen Schutzmodell `c7dddcf7d7e2fbd386526b1445e012b9c8a3376eda062107a64e0bb397a86b33`. Pfadunabhängiger Kollisionshash auf ROSmini/N100 gleich, Profile und alte Basisbindungen SHA-identisch. Schutz RUNNING, Kollisionsdaten vollständig, keine Warnungen/Kollisionen, viermal `action_active=false`. Backups und lokaler/ferner Prüfbericht erhalten.
- USB-OAK:35Marker/0,885387px, gültig30.11.14:58:31–01.12.02:58:31 AWST; regulärer Validator besteht.
- OAK4: Standardbild2,738623px, reguläre Suche Fokus107 mit2,271838px, gezielter ISO400-/Kurzbelichtungsvergleich2,298977px.2px-Grenze unverändert, keine OAK4-Sitzung veröffentlicht. Linkes Board1,261211px. Optik-/Bildmodellursache offen; keine Änderungen an produktivem Detektor oder K/D. Diagnosen bleiben unveröffentlichte Diagnosen.
- Zieltests an registrierte PRO-Frames angepasst: bisherige Tests setzten noch die absichtlich leere Vorregistrierung voraus. Erhaltene Basisrelationen und Sperre für pending/falsche Definition/fehlenden Arm jetzt explizit geprüft.24gezielte Tests bestanden (PRO-Definition/Publikation, Kameralibrary, Boardreferenz).
- Betroffene Testdatei zusätzlich `uwa_cell_tasks/test/test_pro_board_reference.py`; fremde Library-Dateien erhalten.
- **Freigabe nach Profilübernahme:** Alle eigenen Übernahme-/Prüfprozesse und Kameraworkflows beendet. OAK4-Transaktionslease nachweislich frei; USB-Metadaten bestätigen Kamera geschlossen und Lease freigegeben. Sämtliche beanspruchten Kameras, Hardware, Dateien und Workflows für parallele Arbeiten ausdrücklich wieder freigegeben. Ergebnisprofile aktiv, Backups erhalten; keine aktive Robotikaufgabe aus dieser Arbeit.
