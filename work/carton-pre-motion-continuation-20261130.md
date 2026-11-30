# Fortsetzung Kartonvorbereitung

- Codex, 30.11.2026 AWST. Status abgeschlossen, Ressourcen freigegeben.
- Nutzer bittet um Fortsetzung des Kartonablaufs bis vor der ersten Bewegung.
- Bereiche: freier Program-Library-Auftragslock, OAK4/USB-Aufnahmen mit
  vorhandenen Kameraleases, lesender N100-Snapshot und lokale Offlineplanung.
  Keine Ansprüche auf laufende fremde Arbeiten oder auf Armaktionen.
- Ergebnisse unter `setup/tasks/carton-pre-motion-continuation-20261130/`.
- Beide neuen PRO-Kamerasitzungen regulär gültig. Native OAK4- und USB-
  Bilder aufgenommen. Erster HQ-RGB-D-Versuch mit Stereo-Zeitabweichung
  abgebrochen, einmalige Wiederholung vollständig bestanden.
- OAK4-Kartonfit blieb mit besten 11,020 mm über der 10-mm-Grenze.
  USB-OAK bestand mit maximal 0,351 mm Eckrest, OAK4 bestätigte die
  projizierte Lage im regulären Kategoriecheck (`single_confirmed`).
- Beide passiven N100-Snapshots stimmen bis 0,000061 rad überein. Die
  gespeicherten Bahnstarts passen nicht, Differenz bis 1,57 bzw. 1,58 rad.
  Neuplanung meldet `right_rear: no Cartesian IK solution` bei 1,327 m
  Basis-Ziel-Distanz. Angezeigte fehlende `evidence.json` ist ein Folgefehler.
- Separater Live-Vorabgleich meldet abweichendes `run_carton_cycle.py` auf
  N100. Kein Ausführungsticket, keine Arm- oder Greiferbefehle und keine
  Deployment-Änderungen. Kameras geschlossen, OAK4- und Library-Lease frei.
  Eigene Hardware-, Datei- und Workflowansprüche ausdrücklich beendet.
