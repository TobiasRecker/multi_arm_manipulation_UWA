# Kartonprogramm: OAK4-Stereoaufnahme, 01.12.2026

- Codex, abgeschlossen. Beansprucht waren der Stereo-HDR-Aufnahmecode und seine
  Offlineprüfung. N100 und Program Library werden für die Diagnose gelesen.
- Der Lauf `2bb8b15ddb594c299becc113d1911107` brach um 12:14:30 AWST
  bereits während der OAK4-Aufnahme ab. Der Stereo-HDR-Messlauf verwarf
  eine Gruppe wegen Zeit- oder Sequenzabweichung. Der alte Bericht lässt
  diese beiden Ursachen nicht auseinanderhalten. Keine Bahn geplant und
  kein Bewegungsziel gesendet.
- Der N100-Safety-Log-Abruf für 12:03–12:18 AWST lieferte keine
  zugänglichen Journalzeilen und keinen zugeordneten Freigabe- oder
  Ausführungseintrag. Die belegte Abbruchstelle stammt aus Kamera- und
  Programmlog. Der frühere Home-Lauf endete um 12:11 AWST regulär.
- Die Kamera verwirft unpassende Gruppen und wartet innerhalb der bisherigen
  Frist von sechs Sekunden je Abschnitt auf passende Gruppen. Der Bericht
  hält Anzahl und letzte Abweichung anhand der Rohmetadaten fest. 52
  Kamera-Tests bestanden. Am Gerät über denselben Karton-Aufruf um 12:18
  AWST 16 Tiefen- und 18 Farbbilder mit Fokus 107 vollständig gespeichert.
  Beim Kameracheck fielen keine Gruppen durch. Kartonpose und Bahn für den
  neuen Standort sind offen.
- Eigene Dateien, Aufnahmeworkflow und OAK4-Lease wieder freigegeben.
  [Fehlerbericht](../../../setup/oak4/rgbd/20261201-121428-rgbd_hq-0d4b0ea1/metadata.json) ·
  [Erfolgreicher Kameracheck](../../../setup/tasks/carton-rgbd-retry-20261201/camera-check/metadata.json) ·
  [Safety-Log-Abruf](../../../setup/tasks/carton-rgbd-retry-20261201/n100-safety-log.json).
