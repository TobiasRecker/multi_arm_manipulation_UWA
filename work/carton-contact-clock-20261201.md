# Kartonablauf: Einfahrfoto-Uhrabgleich, 01.12.2026

- Codex, abgeschlossen. Beansprucht war die lokale Vorbereitung der
  Kontaktfreigabe in der Program Library. Der N100 wurde lesend geprüft.
- Lauf `9ae67da4f03149b4b1f562f74ad96329` bestand Kartonlokalisierung,
  Bahnprüfung und Motion Review. Beide rechten Arme absolvierten gemeinsam
  Hochanfahrt und offene Einfahrt. Der Ablauf blieb vor dem Schließen.
- OAK4 meldete `finished_at` 13:05:21,377 AWST. N100 protokollierte die
  zweite Prüfung um 13:05:20,748 AWST. Das Foto lag aus Sicht der
  prüfenden Uhr noch 0,629 s in der Zukunft. Drei SSH-Zeitvergleiche
  ergeben 6,15–6,17 s Rückstand des N100 zur ROSmini-Uhr. Der aktuelle
  Safety-Log-Bericht enthält die Aufgabenablehnung, der Schutzjournalteil
  hatte keine zugänglichen Zeilen.
- Der lokale Runner wartet nach dem Upload nun bis zur unveränderten
  Fotozeit auf dem N100, höchstens 15 s, bevor er die Kontaktfreigabe
  anfordert. Die Eingangsprüfung der unveränderten Foto-Metadaten bleibt
  bestehen. Der sofortige Wiederholungsversuch entfällt. 93 Tests bestanden.
- Lesender N100-Test mit synthetischer Fotozeit wartete 6,338 s. Dieselbe
  native Aufnahme aus dem Lauf bestand jetzt die Original-Zeitprüfung.
  Der gespeicherte Hardwarebeleg lautet `BOTH_OPEN_AT_WALL_HELD_NO_CLOSE`.
  Keine Kontaktfreigabe geöffnet, keine Fahrt oder Schließbewegung gestartet.
  N100-Uhr und Schutzdienst nicht geändert. Eigene Dateien und Aufgabenworkflow
  wieder freigegeben.
  [Uhrvergleich](../../../setup/tasks/carton-contact-clock-20261201/clock-comparison.json) ·
  [Bildnachweis](../../../setup/tasks/carton-contact-clock-20261201/n100-original-entry-photo-check.json).

## Gemeinsame Rechnerzeit vorbereitet

- Codex, Vorbereitung abgeschlossen. Auf beiden Rechnern ist Chrony 4.8
  aktiv. ROSmini synchronisiert mit Ubuntu-NTS, der N100 hat keine
  erreichbare bzw. ausgewählte Zeitquelle. Direktes Zell-Ethernet geprüft.
- Server-/Client-Dateien und Abnahmeplan unter
  [setup/n100/time-sync](../../../setup/n100/time-sync/README.md).
  Nutzeranfrage zur Serverwahl mit ROSmini als Referenz beantwortet.
  Aktivierung wartet auf das Wartungsfenster und die interaktive
  N100-Admin-Authentifizierung. Nur lesende Hostprüfung. Eigene Dateien
  und Zugriff auf den Uhrdiagnose-Workflow wieder freigegeben.

## Aktivierung der gemeinsamen Rechnerzeit

- Codex. Der Nutzer hat die Aktivierung auf beiden PCs beauftragt und
  ausschließlich ROSmini als N100-Zeitquelle gewünscht. ROSmini liefert
  NTP auf UDP/123 der Zell-Ethernet-Adresse, ausschließlich an den N100.
  Anfrage vom N100 bestand mit 0,27 ms LAN-Laufzeit, Abweichung 6,29 s.
- Erste per lokalem sudo eingetragene N100-Quelle wurde empfangen, aber
  nicht gewählt. Der authentifizierte Client mit eigenem einzigen
  Quellverzeichnis wurde anschließend vom Bediener aktiviert. Lesender
  Check bestätigt `192.168.8.209` als einzige aktive und gewählte Quelle,
  `NTPSynchronized=yes` und drei LAN-Messwerte mit 0,20–0,27 ms Abweichung.
  Temporäre Schlüsseldatei entfernt. Eigene Dateien und Zugriff für
  andere Arbeiten freigegeben.
  [Konfiguration](../../../setup/n100/time-sync/README.md).
