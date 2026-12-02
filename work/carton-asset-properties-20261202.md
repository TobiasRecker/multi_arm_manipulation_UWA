# Avocado-Karton in der Asset Library, 02.12.2026

- Neue Datei properties.json im Karton-Asset abgelegt. Sie ergänzt die vorhandenen 3D- und Maßdaten. Versionsgebundener Return-to-Home-Lauf und laufender Webserver behalten bis zur Freigabe ihren Stand. Keine Ressourcen dauerhaft beansprucht.
- Asset-Library-Ansicht und Planeranbindung isoliert getestet. Übernahme vorbereitet.
- Codex, Übernahme. Beansprucht: Karton-Asset-Eigenschaften, Return-to-Home-Compiler, Katalog, Asset-Library-Ansicht, zugehörige Tests und Dokumentation.
- Fallhöhe, Ablagebereiche und Massenschätzung im Karton-Asset gespeichert. Die Fallhöhe und Bereiche kommen im Katalog und im Planer aus derselben Datei. Frühere Ablageprofile bleiben archiviert.
- Masse aus Wiegehub e009a722, 0,58 kg als nicht eindeutige Schätzung. Gemessene Außenmaße aus physical_dimensions.json.
- 38 gezielte Unit-Tests, Offline-Replay vom letzten Kartonhub und isolierte Browser-, API- und Downloadprüfung bestanden. Der OAK4-Auslöser berücksichtigt jetzt den Abschlusszeitpunkt der vorigen N100-Phase. Fehlerlauf a152a9a8: Auslösung 1,059 ms zu früh; beide Greifer geöffnet, kein Rückzug gesendet. Dateien und Program-Library-Workflow freigegeben.
