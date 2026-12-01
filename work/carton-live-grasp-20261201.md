# Realer Kartongriff am 01.12.2026

- Codex, abgeschlossen am 01.12.2026. Nutzerauftrag, mit dem eigentlichen
  Kartongreifprogramm fortzufahren.
- Beansprucht für diesen Ablauf: Program Library, OAK4/USB-OAK nach Lease und Motion Review des konkreten tischgestützten Kartonablaufs. N100-Schutzprogramm, übrige Arbeiten und Offline-Kataloge sind nicht Bestandteil des Auftrags.
- Frische HQ-Tiefe und zwei native Farbfotos im normalen Ablauf aufgenommen.
  USB-OAK-Fit vom OAK4-Gegenbild bestätigt. Symmetrische Kartonpose vor
  Planung auf nahe Greifenden ausgerichtet. Parallele Hochanfahrt und offene
  Einfahrt 35,74 s plus 7,69 s. Gemeinsamer 20-mm-Wiegehub 1,17 s geplant.
- Erste Übergabe vor Bewegung abgelehnt, weil der N100 `setup/tasks` auf
  einen anderen Laufzeitordner verlinkt. Die Übergabe bindet Nachweise
  nun an den vom N100 aufgelösten Pfad. 44 gezielte Tests bestanden.
  Zweite Übergabe mit erneut abgeglichenem Iststart. Alle drei geprüften
  Controllergruppen sind exakt gleich geblieben. Die Motion Review wurde
  dem Bediener angezeigt.
- Die Hochanfahrt wurde vom Bediener freigegeben und parallel ausgeführt.
  Der Nutzer bestätigt, dass Synchronität und Tempo gut waren und bei
  vergleichbaren Fahrten vorerst beibehalten werden sollen.
- Greiferöffnung am Hochpunkt rechts vorne erfolgreich. Rechts hinten
  zunächst `FOR=255` bei Soll `FOR=0`; kein bestätigtes Öffnen und keine
  Einfahrt. Safety Log enthält keinen passenden Kollisionsstopp.
  Nach lesender Prüfung von Ausgangsstellung, Arbeitsraum und Registerzustand
  genau eine explizite Öffnung rechts hinten mit `FOR=0`, `SPE=16` ausgeführt.
  Beide Greifer zurückgelesen offen und unbeladen, `OBJ=3 POS=3 PRE=0`,
  `ACT=1 STA=3 FLT=0`, `FOR=0 SPE=16`.
- Neue Motion Review nur für die geprüfte offene Einfahrt ab Hochpunkt
  eingereicht. Keine Wiederholung der bereits vollendeten Hochanfahrt.
- Bediener gab die offene Einfahrt frei. N100 bestätigte beide Arme in
  der offenen Greifpose. Kein Kollisionsstopp. Die Bildprüfung vor dem
  Schließen lehnte zunächst die Abschlusszeit des OAK4-Bildes ab. Beim
  letzten unmittelbaren Prüfversuch lag `finished_at` am ROSmini um
  0,756 s über der N100-Prüfzeit. Arbeitsraum- und Einfahrtbeleg blieben
  gebunden. Nach erneutem Aufruf der unveränderten Prüfung wurde das
  Einfahrbild akzeptiert. Kontaktfreigabe geöffnet, ohne Armfahrt zu wiederholen.
- Nach Freigabe durch den Bediener um 11:32 AWST Griff und gemeinsamer
  20-mm-Hub erfolgreich. Wägeschätzung 443 g. Der Nutzer bestätigte den
  beobachteten Griff und Hub. Der Ablauf endete mit gehaltenem Karton.
- Die Program Library hat Hochanfahrt und Einfahrt als `real_executed`
  übernommen. Die Katalogaufnahme prüft bei einer Fortsetzung die ursprüngliche
  Freigabe für die Hochanfahrt und die zweite Freigabe für die Einfahrt
  gegen dieselben Staging-Nachweise. 22 gezielte Tests bestanden.
  [Katalogaufnahme](../../../setup/tasks/carton-live-grasp-20261201/catalog-evidence/carton-live-grasp-20261201/catalog-admission.json) ·
  [Abschlussnachweis](../../../setup/tasks/carton-live-grasp-20261201/contact-after-clock-check/n100-contact-workflow.json).
- Eigene Arbeitsdateien, Program-Library-Ablauf, OAK4, USB-OAK und sonstiger
  Hardwarezugriff sind wieder freigegeben. Der Karton verblieb in Halteposition.
