# Bildpfad für Supported Carton Grasp

- Agent: Codex
- Status: abgeschlossen, 02.12.2026 13:36 Australia/Perth
- Bei einer gültigen Einzelpose startet der Projektionscheck parallel zum noch laufenden zweiten Fit. Der normale Multiview-Entscheid vergleicht weiterhin zwei gültige Fits. Bei Einzelpose nutzt er den vorgezogenen Befund nur mit unveränderten, SHA256-gebundenen Eingaben und Bildbelegen.
- `tools/carton_projection_shadow.py` prüft den projizierten Kartonrand offline. Sechs Archivfälle waren auswertbar, davon drei bestätigt und drei unklar. Alle 30 künstlich verschobenen oder verdeckten Kontrollen blieben unklar. Für `e009a722` betrug der Median 0,82 s einschließlich PNG-Decode. Die Live-Entscheidung verwendet Gemini.
- Die Kontaktvorschau aus dem frischen Einfahrbild enthält eine Übersicht und zwei Ausschnitte anhand der kalibrierten Kartonpose und gemessenen Endstellung. Bildaufbereitung und Übertragung laufen parallel zu Kameraabschluss und Kraftreferenz. Der N100 prüft die Bindung an Original, Aufnahmemetadaten und den tatsächlichen Einfahrzustand. Bei fehlender oder unpassender Vorschau erzeugt er die Vollbildansicht aus dem Original.
- Die Probe mit archivierten Einfahrdaten von `e009a722` ergab 1912 × 618 Pixel und 264 kB. Die lokale Messung der Review-Bildverarbeitung ergab 1,168 s für die Aufbereitung aus PNG und 0,045 s für die Prüfsummenprüfung und Übernahme der fertigen Vorschau. Die Ende-zu-Ende-Zeit auf der echten Zelle steht noch aus.
- Die aktuelle Programmvariante beinhaltet weiterhin den gemeinsamen 20-mm-Hub und die Wägung. Für andere Abläufe kann der separate tischgestützte Haltepfad sinnvoll sein.
- 132 gezielte Tests bestanden im UWA-Checkout. Fünf bereits im Ausgangsstand fehlschlagende Motion-Review-Mocktests wurden separat abgeglichen. `git diff --check` und lesender `PREFLIGHT_OK` mit passenden Task- und Trajektorienprüfer-Prüfsummen auf ROSmini/N100 bestätigt.
- Die zwei N100-Taskdateien wurden im aktiven Kandidaten `ros-joint.t7QsG7Bj` gesichert und übernommen. Sicherung unter `tasks/backup-carton-review-vision-20261202.JBmskA/original` relativ zum N100-Kandidaten.
- Freigabe: Bearbeitete Dateien und Programmabläufe wieder freigegeben.
