# WS26-MasterA-Projekt

## Implementierung

### Muskelsteuerung per Tastatur

Beim Simulationsstart öffnet sich ein
Tastaturfenster. Solange das Fenster fokussiert ist, aktiviert das Drücken
einer Taste den zugehörigen Muskel mit dem maximalen Ansteuerungssignal
(u = 1); beim Loslassen wird das Signal auf 0 gesetzt.

| Taste | Muskel              |
| ----- | ------------------- |
| A     | Hand - Flexor       |
| S     | Hand - Extensor     |
| D     | Schulter - Flexor   |
| F     | Schulter - Extensor |
| G     | Unterarm - Flexor   |
| H     | Unterarm - Extensor |

Beim Fokusverlust des Tastaturfensters und beim Schließen der Simulation
werden alle Muskelaktivierungen auf 0 gesetzt.

~~\* Arm und Muskeln fertig bauen (Schulter, Handgelenk usw.).~~

* Muskeln parametrisieren und initialisieren,
  in der Literatur nachschauen, wie man die parametrisieren muss. angle limits per joint? e.g. upper arm cannot be inside lower arm
  * to test: controller der range-of-motion abtastet? oder mit key input?

* Eventuell andere Visualisierung:
  den Arm menschenähnlicher aussehen lassen und Muskeln sichtbar machen,
  Torso-block hinzufügen – ist auch nützlich zum Testen und Debuggen.

* Steuerung bauen, um einen Kreis (fixer Mittelpunkt, fixer Radius, also eventuell hardcoden)
  mit den Fingerspitzen zu zeichnen.

* Wenn Zeit bleibt: Kreise mit beliebigen Mittelpunkten zeichnen.

* Wenn Zeit bleibt: Kreise mit beliebigem Radius zeichnen.

* Wenn Zeit bleibt: auf allgemeine Pfade verallgemeinern
  (z. B. Ellipsen, Quadrate, Strichmännchen malen, Schreibschrift schreiben?).

## Vortrag

**Motivation or potential research question that can be answered with this project**

* entwicklung von bagger-armen, baumstamm-greifer(forstarbeit), greifarmen bei kränen, industri-robotern oder so?
* irgendwas mit leuten mit lähmungen, zittern, prothesen, etc im arm?
* leute die rechten arm verlieren und jetzt mit links schreiben/greifen lernen müssen

**Theory slide with explanation of at least one element (e.g. how is contact modeled, how is**\
**the control set up, how are joints modeled, ...)**

**Slide stating: Welche biologischen Konzepte haben wir verwendet?
Welche Annahmen sind biologisch, welche nicht (sind also Vereinfachungen)?
Was müsste man tun, damit es biologisch realistisch wird?**

* lenghts of upper/lower arm and hand+fingers are realistic

