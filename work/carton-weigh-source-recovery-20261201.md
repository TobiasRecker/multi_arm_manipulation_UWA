# Wiegehub nach Versionsabweichung, 01.12.2026

- Codex, abgeschlossen. Nutzerauftrag, den Fehler im Wiegehub von
  `9ae67da4f03149b4b1f562f74ad96329` zu beheben. Beansprucht sind die
  Karton-Aufgabenprüfung und die Offline-Nachqualifizierung dieses Hubs.
- Der N100-Safety-Log ordnet 14:49:53 AWST die Aufgabenablehnung zur
  geänderten `prepare_carton_weigh.py` zu. Kraftreferenz und Schließbefehle
  waren erfolgreich. Der Hub wurde vor der Armübergabe abgelehnt.
- Den vollständigen Hubnachweis vor die Kontaktfreigabe und erneut vor
  das Schließen gezogen. 47 gezielte Tests bestanden. Ausschließlich
  `run_carton_cycle.py` auf dem N100 mit Sicherung aktualisiert. Der alte
  Hubnachweis wurde mit der neuen Vorprüfung erwartungsgemäß früh verworfen.
- Derselbe Hub mit aktuellem Prüfer offline bis zum N100-Staging neu
  nachgewiesen. Start, Controllerpunkte, Geschwindigkeitsgrenzen,
  N100-Modellsignatur und Dauer 1,179381465 s stimmen 1:1 überein.
- N100 bestätigt alle vier Stellungen innerhalb 0,120 mrad des Hubstarts.
  Beide Greifer melden weiterhin Objektkontakt, POS 197/205 wie beim
  Originalgriff. Das aktuelle OAK4-Foto zeigt den geschlossenen Griff.
  Nach Kompensation der kamerabedingten Verschiebung am festen Board
  lagen drei Merkmale an der sichtbaren Kartonwand rund 1–2 mm entlang
  der Wand auseinander. Dies ist ein relativer Bildbefund.
- Kontaktfreigabe `367a59125c4d40a5b1833c7cf825020d` nur für den
  20-mm-Hub und die Gewichtsbestimmung eingereicht. Erst nach Bedienerklick.
  Die ursprüngliche Kraftreferenz und der bestätigte Griff gehören weiter
  zum Lauf. OAK4-Lease wieder frei.
  [N100-Nachweis](../../../setup/tasks/carton-lift-recovery-20261201/n100-weigh-proof-check.json) ·
  [Bildvergleich](../../../setup/tasks/carton-lift-recovery-20261201/closed-grasp-board-compensated.json).
- Der Bediener genehmigte den eigenständigen Hub. N100 bestätigte um
  15:20:06 AWST einen ausgeführten gemeinsamen Hub und gehaltenen Karton.
  Keine Greiferwiederholung. Der automatisch berechnete Wägewert von
  2,671 kg wird wegen deutlicher Abweichung zum vorherigen Lauf offengelegt.
  Die unbelastete Referenz ist 30,3 min älter, der rechte hintere
  Kraftzuwachs dominiert mit 22,32 N von insgesamt 26,19 N. Ursache der
  Abweichung offen, tatsächliches Gewicht dadurch nicht bestätigt.
- Der ursprüngliche Program-Library-Lauf ist einschließlich der
  Fortsetzung und seiner vorherigen Ablehnungen archiviert. Hochanfahrt
  und Einfahrt als `real_executed` im Bahnkatalog, aktueller 20-mm-Hub
  als letzter gehaltener Karton für Return to Home verfügbar. Die
  beanspruchten Arbeitsdateien, Kamerazugriff und Ausführungsworkflow
  sind wieder freigegeben. Physischer Endstand: Karton angehoben und gehalten.
  [Hubabschluss](../../../setup/tasks/carton-lift-recovery-20261201/completed/weighing/result.json).
