# Neustart in UWA Robot Power, 01.12.2026

- Codex, abgeschlossen. Nutzerauftrag: sichtbarer Neustart-Button in der englischen GUI, der auch den lokalen Library-Server neu lädt.
- **Restart UWA Robot Power** steht neben **Program library**. Der Button beendet die lokale GUI samt Kindserver und startet die Anwendung mit demselben Aufruf und Webport neu. Ein belegter Library-Lauf, eine offene Motion Review oder ein laufender Power-/Stop-/Resume-Befehl führen zu einer sichtbaren Warte-Meldung. Die vorhandene N100-Arbeitsraumfreigabe wird vom Neustart nicht widerrufen.
- 29 Tests bestanden. Zusätzlich isolierter echter `execve` aus der Qt-Oberfläche mit Mock-Transport geprüft: neuer Library-Server-PID, gleicher Loopback-Port, Cell Registry nach Neustart per HTTP 200 erreichbar. Der laufende Desktop-Prozess wurde nicht beendet. Die aktuelle Instanz zeigt den Button beim nächsten vollständigen Start.
- `scripts/ur_power_gui.py`, `uwa_cell_control/test/test_power_protection_gui.py`, `docs/cell_registry.md` und alle beanspruchten Workflows freigegeben. N100-Schutz, Hardware und laufende fremde Arbeiten blieben verfügbar.
