# N100-Übernahme des eingemessenen Layouts und Kartonvorbereitung

- Codex, begonnen 30.11.2026 AWST. Abgeschlossen am 01.12.2026.
- Nutzerfreigabe für den aktiven N100-Kollisionsschutz: „Ja, auf dem N100
  umstellen“. Freigabe bezieht sich auf das eingemessene Modell einschließlich
  zweier zusätzlicher Kamera-Kollisionskörper und möglicher Rechenzeit.
- Zugriff für Modellabgleich, isolierte N100-Vorprüfung, Übernahme des
  passenden Modells und Schutzstatus. Vor Umschalten vier ruhende Arme ohne
  aktive Ziele prüfen. Keine Bewegung oder Greiferaktion beauftragt.
- Kamera und Program Library zunächst nur lesend. Die Kartonvorbereitung
  endet vor der ersten Bewegung. Keine Beanspruchung fremder Offline-Raster.

## Fortsetzung 01.12.2026 AWST

- Vor der Modellübernahme wurde eine vorhandene Kollisionspause festgestellt.
  Der Nutzer schließt physischen Tischkontakt aus. 47 Schutzwerte mit
  24 Nullwinkeln gespeichert. Native RTDE-Ausgaben zeigten Nullwinkel in
  `BOOTING` und `POWER_OFF`. Nach dem Hochfahren las der Schutz normale
  Gelenkwinkel, meldete keine Kontakte und `OPERATOR RESUME`.
- Aktive Geometrie nach bestätigtem Stillstand und leeren Fahrzielen
  übernommen. Signatur `c3b777bdd1b266a861953f32feb3e062745ccbd55148fa30a95b6d6a0c673be9`.
  Vollständige Kollisionsdaten, keine Kontakte vor und nach dem Umschalten.
  PRO-Registrierungsdateien für die Program Library mit Backup abgeglichen.
- Getrennte Freigabe des Nutzers „Ja, umsetzen und offline prüfen“ für den
  RTDE-Startfilter. Vier Loopback-Tests bestanden. Filter nicht auf N100
  installiert. Keine Arm- oder Greiferkommandos gesendet.
- Kameras neu referenziert. Die aktuelle Kartonpose wurde durch USB-OAK
  bestimmt und im OAK4-Gegenbild bestätigt. Planung aus einer frischen
  N100-Beobachtung offline bis 20-mm-Hub erfolgreich. Beide rechten Arme
  durchgängig parallel. Erster IK-Versuch mit fernem Greifende abgelehnt,
  äquivalente 180°-Repräsentation mit nahen Greifenden erfolgreich.
  Regulärer N100-Vorabgleich bestanden, kein Ausführungsticket.
- Beide Kameraleases und alle eigenen Bereiche für Hardware, Modelle,
  Dateien und Workflows ausdrücklich freigegeben. Phasen, Abnahmen und
  Offline-RTDE-Tests unter `setup/tasks/measured-layout-n100-cutover-20261130/`.
