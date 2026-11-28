# MeetUp – Entwicklungsstand nach dem v0.3.25-Audit

**Ausgangsbasis:** GitHub `ronmichel/MeetUp`, Commit `4fb8b96a951a6ad46d947fa8e0da288ad1164b92`, exakt aus dem bereitgestellten ZIP. Der lokale Git-Basiscommit `11c6c1b` enthält denselben Dateibaum, aber nicht die ursprüngliche GitHub-Historie. Keine Änderungen wurden auf GitHub veröffentlicht.

**Release-Gate: OFFEN.** Die Versionsnummer bleibt absichtlich 0.3.25. Dieser Entwicklungsstand ist noch kein freigegebenes v0.3.26-Release. Der Nutzer hat eine Freigabe erst nach Abschluss aller Arbeiten gewünscht; die verbleibenden Architekturarbeiten und die reale Produktionsvalidierung sind unten dokumentiert. Keine neue Laufzeitabhängigkeit und keine neue Migrationsroutine wurden eingeführt.

## 1. Chronologische Commits und ausgeführte Tests

Alle Angaben beziehen sich auf lokale Offline-Tests. Die Zahlen der gezielten Tests sind keine addierbaren unabhängigen Testmengen; die Auswahl überlappt. Die Basis hatte 659 bestandene Tests und 142 Subtests (20,13 s). Die letzte vollständige Testsuite nach den Code- und Teständerungen hatte 680 bestandene Tests und 142 Subtests (20,20 s).

| Commit | Änderung | Gezielte Tests bestanden |
|---|---|---:|
| `b1726d6` | Korrektes Snapping an Grenzen teilweise gesperrter Kanten; Prüfung von Radius, Connector und Richtung | 38 + 4 Subtests |
| `59c2b82` | Beim Empfang frische Antwort für aktuelle Suche erhalten; HTTP-Zeit separat messen; Deadline erneut prüfen | 69 + 40 |
| `0e8f241` | Unvollständige PBF-Wege konservativ behandeln, Indexformat versionieren | 34 |
| `4d957c8` | Lange Straßen und lange Abfragesegmente nicht aus Traffic-Matching verlieren | 62 + 8 |
| `a8739cf` | Laufzeitprüfung indirekter MeetUp-Rückkopplung über HA-Personen | 56 + 2 |
| `034efdc` | Einheitliche nominale ETA und pessimistische Schranke für Zwischen- und Endergebnisse | 50 + 51 |
| `d33600c` | Unveränderlicher, profilgebundener CostOverlay; gecachte Kanten- und Basiszeitindizes | 101 + 6 |
| `516827c` | Gebündelte PBF-Knotenabfragen; Dateidentität über Stat-Fingerabdrücke zwischenspeichern | 53 |
| `c1f648a` | Inkrementeller OSM-Merge mit strikt geprüftem Append-Pfad | 62 |
| `77db86e` | Inkrementellen Merge auch bei zuvor nicht routungsrelevanten Konflikten sicher zurücksetzen | 30 |
| `a7c690f` | Saubere statische Graphen auch bei Traffic speichern; fehlgeschlagene Writes erneut versuchen | 26 |
| `8f85977` | Inkrementelle mobile Fußgängersuche mit exakten Distanzlabels und Rückpropagation | 60 + 2 |
| `e75789b` | Kalt-Merge-Instrumentierung erhalten; neue RAM-Indizes bei Cache-Löschung zurücksetzen | 50 |
| `afd4a8c` | Kontinuierliches Minimax mit exakten unteren Hüllkurven statt aller Paarvergleiche | 77 + 4; 400 zufällige Funktionssätze |
| `51ac1f5` | Inkrementelle Aggregation bei hinzugekommenen Vektorkacheln | 96 + 25 |
| `4ac2b85` | Byteorientierte Payload- und PBF-Batch-Limits | 93 + 23 |
| `c2ce894` | Tiefe unveränderliche Tile-Rohdaten und Inhaltsfingerabdrücke | 77 |
| `c0d7afc` | Prüfsummengebundene Merge-Metadaten im Prepared-Graph; Warmstart ohne Roh-Merge | 50 |
| `7991c97` | Gemeinsamer kompatibler OSM-Rohcache mit geschützten aktiven Kacheln | 65 + 21 |
| `7c906d8` | Slotted Edge/Feature/Observation/Side/Candidate-Objekte; weniger Python-Objekt-Overhead | 81 |
| `27b9174` | Nominalsolver bei identischen Kosten überspringen; Schranken erneut prüfen | 77 + 6 |
| `800c8b6` | Unabhängige Floyd–Warshall-Referenzprüfung auf gerichteten Festzielnetzen mit 2–4 Teilnehmern | 10.000 zufällige Netze |

Die folgenden Prüfungen wurden am finalen Codezustand erfolgreich ausgeführt:

```sh
python -m pytest -q
MEETUP_REFERENCE_TRIALS=10000 python -m pytest -q tests/test_hardening_0326.py -k independent_all_pairs_reference
python scripts/check_release.py
python -m compileall -q custom_components/meetup tests scripts
git diff --check 11c6c1b..HEAD
```

Die Referenzsimulation enthält asymmetrische Richtungszeiten, gerichtete Kanten, erreichbare und unerreichbare Ziele, sowie zwei bis vier Teilnehmer. Sie beschränkt sich bewusst auf Festziele mit exakten Vertex-Snaps ohne Turn-Restrictions. Sie ist kein unabhängiger Beweis für alle kontinuierlichen, geometrischen oder Traffic-Schranken. Der Hüllkurventest vergleicht 400 zufällige Funktionssätze mit der vollständigen Schnittpunktenumeration. Die vollständige Suite enthält auch die vorhandenen Tests für Abbiegebeschränkungen, GPS-, Zonen- und Moduswechsel, Grenzen, Traffic sowie Cache-Verhalten.

## 2. Gemessene Performance

Vergleich des identischen synthetischen PBF-Grid-Szenarios und derselben Routingparameter auf demselben Ausführungscontainer. Keine Netzwerkanfragen. Jeweils ein Durchlauf pro Version und Grid-Größe; daher keine stabilen Produktionslatenzen, keine Konfidenzintervalle. Alle gezeigten Reisezeiten und Modelllücken stimmen innerhalb desselben Szenarios exakt überein. Die Werte zeigen sowohl Verbesserungen als auch Regressionen.

| Messgröße (Sekunden) | 40×40 v0.3.25 | 40×40 Entwicklung | 100×100 v0.3.25 | 100×100 Entwicklung |
|---|---:|---:|---:|---:|
| PBF-Indexaufbau | 0.144 | 0.139 | 0.924 | 0.872 |
| Kalte Fußgängersuche | 0.354 | 0.365 | 2.372 | 2.376 |
| Warme Fußgängersuche | 0.014 | 0.014 | 0.083 | 0.085 |
| Wechsel zu Auto/Festziel | 0.917 | 0.852 | 4.401 | 4.351 |
| Graphaufbau innerhalb Autowechsel | 0.244 | 0.134 | 0.981 | 0.747 |
| Mixed-Solver innerhalb Autowechsel | 0.425 | 0.482 | 2.502 | 2.441 |
| Warme Autosuche | 0.063 | 0.063 | 0.790 | 0.843 |
| Prepared-Graph speichern | 0.055 | 0.029 | 0.310 | 0.193 |
| Prepared-Graph laden + Nachweis | 0.331 | 0.202 | 2.268 | 2.262 |
| Kalt neu bauen + Nachweis | 0.347 | 0.341 | 2.206 | 2.454 |

40×40: 10.960 Fixture-Knoten, 3.120 Ways, Fußgänger-ETA 19.793,713531 s, Auto-ETA 3.298,952255 s, jeweils Modelllücke 0 s. 100×100: 69.400 Fixture-Knoten, 19.800 Ways, Fußgänger-ETA 19.612,867053 s, Auto-ETA 3.268,811176 s, jeweils Modelllücke 0 s. Der direkte Prepared-Benchmark verwendet den bisherigen Save-Aufruf ohne die optionalen Merge-Metadaten. Ein separater Regressionstest stellt sicher, dass der neue Pfad mit Metadaten wirklich keinen Roh-Merge ausführt.

Traffic-Matching mit 2.208 Kanten, 96 Features, 2.208 Polyliniensegmenten, Median über mehrere Wiederholungen:

| Messgröße (Sekunden) | v0.3.25 | Entwicklung |
|---|---:|---:|
| Alle Kacheln neu | 0.166259 | 0.155756 |
| Unveränderte Kacheln | 0.000002 | 0.000002 |
| Eine Kachel ersetzt | 0.089030 | 0.084590 |
| Expansion ohne Wiederverwendung | 0.220196 | 0.210564 |
| Expansion mit Wiederverwendung | 0.034174 | 0.036727 |

Alle Beobachtungsoutputs identisch. Dieser vorhandene Benchmark misst nicht gezielt den neuen Append-only-Overlay-Pfad; dessen Gleichheit mit einer kalten Aggregation ist separat getestet. Keine allgemeine Beschleunigung aus diesen kleinen Messreihen ableiten. Die neuen Fingerabdrücke und unveränderlichen Rohdaten haben beim kalten Einlesen auch Kosten.

Reproduzierbare Benchmark-Kommandos:

```sh
python tests/benchmark_traffic_cache.py
python scripts/benchmark_local_search.py --fixture /tmp/meetup-grid40 --side 40 --car-switch --fixed-target
python scripts/benchmark_local_search.py --fixture /tmp/meetup-grid100 --side 100 --car-switch --fixed-target
```

Für die Basisversion dieselben Kommandos im unveränderten Repository ausführen, mit eigenen Fixture-Verzeichnissen.

## 3. Status der Audit-Befunde

- BUG-01 bis BUG-08: alle durch konkrete Änderungen behandelt. Bei BUG-03 bleibt die CPU-Zeit des gesamten Refreshs außerhalb eines expliziten Wall-clock-Budgets; Netzwerkzeit und HTTP-Deadline sind nun getrennt. Bei BUG-05 ist die Lösung absichtlich konservativ: fehlt einem PBF-Way ein Knoten, ist die Ausdehnung nicht beweisbar, daher kann die gesamte Extraktabdeckung für lokale Kachelzertifizierung verworfen werden.
- PERF-01: inkrementeller Merge bei nachweislich append-only, widerspruchsfreien Tile-Daten; vollständiger Fallback bei Ersetzung/Änderung/Konflikt. Die Graphbuilder selbst prüfen weiterhin alte Eingabedaten und kopieren teilweise Referenzstrukturen.
- PERF-02: mobile Fußgänger mit endlichem Vertex-Cutoff, identischen Snaps/Geschwindigkeiten, unveränderter Graphpräfixstruktur und ohne bevorzugten Treffpunkt können exakte Labels fortschreiben. Festziel-Fußgängersuche, Auto-Zustandsrouting, Mixed und Traffic-Distanzen sind noch nicht allgemein inkrementell. Vollständige Suche bleibt der sichere Standard.
- PERF-03/04: nominale Traffic-Suche bei unverändertem Overlay übersprungen, unveränderliche Kostenvalidierung und Profilindizes geteilt; unabhängige optimistische/pessimistische Beweise bleiben erhalten. Es gibt noch keinen vollständig dynamischen Mehrmodell-Solver.
- PERF-05: Hüllkurvenpfad mit Rückfall auf ursprüngliche Paarvergleichsstrategie für kleine Linienmengen.
- PERF-06: inkrementelle Vektor-Overlay-Aggregation innerhalb einer Traffic-Suche; bei Raster, Ersetzungen oder anderen Graphen vollständiger Abgleich.
- PERF-07/08: Prepared-Graph für Traffic-Nutzer, Kachel-Fingerabdrücke, Metadaten und früher Restore, mit Prüfsummen und sicherem Fallback.
- PERF-09: PBF-Index-Batching, gecachte Dateiidentität; SQLite-Verbindungen nicht über unabhängige Refreshes offen gehalten.
- PERF-10: gemeinsame Traffic-Payload-Begrenzung (64 MiB), Such-Snapshot-Begrenzung (128 MiB), aggregierte PBF-Batch-Limits und slotted Datensätze; **keine harte Prozess-RAM-Grenze**. Graphen, abgeleitete Matching-Indizes und alle Python-Overheads sind noch nicht vollständig bilanziert.

## 4. Cache- und Betriebsänderungen

Der neue gemeinsame rohe OSM-Cache liegt unter `.storage/meetup.shared.tiles/`. Overpass-only-Einträge teilen sich einen Scope; Einträge mit derselben normalisierten lokalen PBF-Pfadkonfiguration ebenfalls. Verschiedene PBF-Pfade bleiben isoliert. Aktive Kacheln anderer geladenen Instanzen werden bei Clear/Prune geschützt. Ein Clear kann gemeinsame inaktive Kacheln entfernen. Der Cache speichert Rohkarten, keine Personenpositionen oder berechneten Treffpunkte; die bestehenden pro-Entry-Daten und Prepared-Snapshots bleiben getrennt. Nicht kompatible private Overpass-Datenquellen sind derzeit nicht separat gescoped; bei benutzerdefinierten Servern mit anderer OSM-Semantik muss die Scope-Regel vor Produktion überprüft werden. Mehrere Einträge teilen nicht automatisch einen laufenden HTTP-Download. Es gibt keine Migration des alten per-Entry-Rohcaches; alte Cacheverzeichnisse werden nicht automatisch gelöscht. Dies kann zunächst zu neuer lokaler Extraktion oder Overpass-Anfragen führen.

Der PBF-Index hat `INDEX_SCHEMA=3`, seine Quellenidentität `SOURCE_IDENTITY_SCHEMA=2`. Der Index wird bei Bedarf aus der vorhandenen PBF-Datei neu erstellt; keine Datenbankmigration. Alte PBF-Kacheln werden aufgrund der veränderten Identität nicht als aktuelle Daten verwendet. Auch das binäre Prepared-Format ist versioniert und kann automatisch aus Rohdaten neu gebaut werden. Keine Änderung an den Konfigurationseinträgen erforderlich; eine Neuinstallation ist für einen isolierten Entwicklungs-/Testbetrieb sinnvoll. Bei einem abgelaufenen HTTP-Deadline während der persistenten Reservierung kann eine bereits gespeicherte Budgetreservierung ohne abgeschickte Anfrage gezählt werden (fail-closed); kein realer API-Aufruf erfolgt in diesem Fall.

## 5. Noch offene Release-Gates

1. Dynamische kürzeste Wege für Auto-, Mixed- und Traffic-Zustandsgraphen einschließlich Abbiegebeschränkungen, Snap-Änderungen und Kostensteigerungen/-senkungen; keine unbewiesene Wiederverwendung alter Labels.
2. Kompakte numerische Grapharrays/CSR und eine umfassende byteorientierte Bilanz mit Prozess-RSS-Messungen. Die Slots reduzieren Objekt-Overhead, ersetzen aber keine kompakte Graphrepräsentation.
3. GPS-Unsicherheit asynchron nach Veröffentlichung berechnen und nur auf dieselbe Generation anwenden; Lebenszyklus, Cancellation und Updates absichern. Derzeit weiterhin im Executor, aber vom Refresh abgewartet.
4. Größere gebündelte/dedup­lizierte Cache-Schreibvorgänge und Multi-Entry-Netzwerk-Deduplication, vollständige inkrementelle Raster-/Mixed-Overlay-Verarbeitung.
5. Unabhängige Referenztests für zusätzliche Szenarien (kontinuierlicher Mixed-/Traffic-Minimax, Turn-Restrictions, Modellschranken bei beliebigen Graphänderungen), große Benchmarks bis zu 1 Mio. Kanten, reale Eventloop-/RSS-/Flash-Messungen, 72-Stunden-Soak-Test und tatsächliche Home-Assistant-/TomTom-/Bayern-PBF-Integrationstests. Offline-HA-Shims sind kein Live-Kompatibilitätsnachweis.

Rust/C++ wurde entsprechend der ursprünglichen Empfehlung nicht eingeführt. Es handelt sich um ein optionales späteres Projekt, nicht um eine notwendige Voraussetzung für die Python-Optimierungen.

Keine Freigabe und kein GitHub-Push, solange diese Einschränkungen nicht bewertet und die noch erforderlichen Tests durchgeführt worden sind. Fehlerfreiheit lässt sich durch die erfolgreichen Tests nicht garantieren.
