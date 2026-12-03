# Teil I · Entwicklerdokumentation {#teil-entwickler .teil .unnumbered}

::: teilkopf
Für Entwicklerinnen und Entwickler, die am Code weiterarbeiten. Vorausgesetzt
werden Python, Grundkenntnisse in ROS 2 und MoveIt 2 sowie Robotik-Grundbegriffe
(Forward und Inverse Kinematics, Time Parameterization). Alle Angaben beziehen
sich auf den Stand im Repository vom Oktober 2026 (`urdf_gui.py` Fassung 2.3).
Abkürzungen und Fachbegriffe erklärt das Verzeichnis vor diesem Teil; die
Installation beschreibt Teil II, Abschnitt 2.
:::

## 1 Zweck und Umfang

Die Software ist eine Tkinter-Oberfläche für ROS 2 (Humble und Jazzy) und
MoveIt 2. Welche Distribution läuft, erkennt sie selbst (Abschnitt 4.15). Sie

- lädt eine URDF, zeigt Gelenke, Links und Frames an und lässt das Modell
  bearbeiten (Glieder anhängen, einfügen, herausnehmen, Kopplungen, Aussehen),
- rechnet die Forward Kinematics (FK) selbst und sendet alle Frames auf `/tf`,
  dazu `robot_description` und `/joint_states` (Anzeige in RViz2),
- startet `move_group` als eigenen Kindprozess mit einer selbst erzeugten
  Parameterdatei (URDF, SRDF, Joint Limits, IK-Solver, Pilz-Pipeline),
- plant Einzelfahrten (PTP/LIN mit Pilz) und Punktfolgen mit drei
  vergleichbaren Verfahren – **Pilz**, **TOTG** und **Intrinsic** –,
- tastet die geplanten Bahnen selbst im 20-ms-Takt ab („fährt“ sie also nur
  virtuell über `/tf` und `/joint_states`; es gibt keinen Controller),
- zeichnet die TCP-Bahn mit 25 Hz auf und schreibt sie als CSV.

Ein zweites, eigenständiges Programm, `bahn_viewer3.py`, zeigt aufgezeichnete und
geplante Bahnen in 3D an und vergleicht mehrere Bahnen.

Kommentare, Docstrings, Meldungen und Beschriftungen sind deutsch (ohne
Umlaute); die Bezeichner sind teils deutsch, teils englisch (Abschnitt 1.2).
Docstrings erklären bewusst das *Warum* einer Entscheidung; bei Änderungen
lohnt es sich, sie zu lesen, bevor man eine scheinbar überflüssige Prüfung
entfernt.

### 1.1 Stände der Dateien

Jede Datei, die eine Schnittstelle zu einer anderen hat, trägt eine
Stand-Nummer. Die Oberfläche prüft sie beim Start bzw. beim Auftrag.

| Datei | Konstante | Wert | geprüft durch |
|---|---|---|---|
| `moveit_konfig` | `STAND` | 3 | `urdf_gui.MODUL_STAENDE` / `pruefe_stand()` beim Import, Abbruch bei Abweichung; 3 seit Fassung 2.4 (Humble-Form der Parameterdatei) |
| `ros_bruecke` | `STAND` | 3 | ebenso; 3 seit Fassung 2.5 (`request_uebergabe`) |
| `einstellungen`, `totg_prozess` | `STAND` | 2 | ebenso |
| `stil`, `matrix`, `anzeige`, `urdf_modell`, `kinematik`, `bahn`, `ros_fassung`, `bahn_uebergabe` | `STAND` | 1 | ebenso (`bahn_uebergabe` seit 2.5) |
| `totg_folge.py` | `STAND` | 2 | `urdf_gui.py` verlangt ≥ 2; geht als `stand` in den TOTG-Auftrag |
| `totg_rechner.py` | `STAND` | 2 | lehnt Aufträge mit höherem `stand` ab |
| `totg_nachbau.py` | `STAND` | 1 | geht als `totg_nachbau_stand` in die Antwort (nur unter Humble) |
| `intrinsic_folge.py` | `STAND` / `AUFTRAG_STAND` | 1 / 6 | `urdf_gui.py` verlangt genau 1; `AUFTRAG_STAND` geht in den Auftrag |
| `intrinsic_lin_rechner.py` | `STAND` / `WRAPPER_STAND` | 6 / 3 | lehnt Aufträge mit höherem Stand ab; verlangt Wrapper ≥ 3 |
| `intrinsic_lin_auftrag.py` | `STAND` | 1 | – (Hilfsskript) |
| `copp_folge.py` | `STAND` / `AUFTRAG_STAND` | 1 / 1 | `urdf_gui.py` verlangt genau 1; `AUFTRAG_STAND` geht als `stand` in den Auftrag |
| `copp_rechner.py` | `STAND` / `WRAPPER_STAND` | 1 / 1 | lehnt Aufträge mit höherem Stand ab; `WRAPPER_STAND` geht in den Wrapper-Auftrag, `--pruefen` verlangt Wrapper ≥ 1 |
| `copp_wrapper` (`src/auftrag.rs`) | `STAND` | 1 | lehnt Aufträge mit höherem Stand ab („Wrapper neu bauen“); `--pruefen` nennt ihn |

### 1.2 Namen im Code: Deutsch und Englisch

Der Code mischt beide Sprachen, auch innerhalb einer Datei und manchmal
innerhalb eines Namens (`_seq_achsziel_uebernehmen`). Das ist mit den Fassungen
gewachsen: Die älteren Kernteile (Modell, Kinematik, Fahren, ROS, MoveIt) sind
englisch benannt, die später hinzugekommenen Teile (Drehkonvention, Punktfolge,
TOTG, Intrinsic, Kindprozesse) deutsch. Es gibt kein Modul, in dem eine Sprache
die andere vollständig ersetzt hätte. Das Muster:

| Bereich | Sprache | Beispiele |
|---|---|---|
| Kommentare, Docstrings, Meldungen, Beschriftungen | Deutsch, ohne Umlaute | „Uebernehmen“, „Plan verworfen: …“ |
| Dateinamen | Deutsch | `einstellungen.py`, `ros_bruecke.py`, `sequenz.py` |
| ältere Kernteile | Englisch | `UrdfViewer`, `RosBridge`, `MoveItConfig`, `TrajectoryPlayer`, `PathRecorder`, `forward_kinematics`, `append_limb`, `_drive_plan` |
| neuere Teile | Deutsch | `Folge`, `Punkt`, `Befund`, `lies_liste`, `anfrage`, `antwort_lesen`, `TotgProzess.starten`, `Anzeigekonvention.zerlege`, `MoveItKinematik` |
| Namen, die ROS oder MoveIt vorgeben | Englisch, unverändert | `velocity_scaling`, `planner_id`, `blend_radius`, `max_trans_vel`, `path_tolerance`, `resample_dt` |
| Nutzlast an `RosBridge` | Englisch (Felder der ROS-Nachrichten) | `group`, `goal`, `start`, `tolerance` |
| JSON-Schlüssel der Kindprozesse und des Wrappers | Deutsch, außer MoveIt-Namen | `wegpunkte`, `abschnitte`, `umkehr`, `posen`, aber `velocity_scaling` |
| Konstanten | überwiegend Englisch | `IPO_TICK_MS`, `TF_RATE_HZ`; deutsch u. a. `FRIST_S`, `FOLGE_START_TOL`, `MODUL_STAENDE` |
| Zustände | englischer Name, deutscher Wert | `STATE_READY = "BEREIT"`, `STATE_MOVING = "FAHREN"` |
| Methoden von `UrdfViewer` | Englisch; im Bereich Punktfolge auch Deutsch oder gemischt | `_seq_read`, `_totg_send`, `_seq_herkunft_bauen`, `_tick_rumpf` |
| Kopfzeilen der CSV | Deutsch | `#roboter`, `#drehkonvention`, `#verfahren` |

Für Erweiterungen gilt: der Sprache des umgebenden Moduls folgen und Namen, die
ROS oder MoveIt vorgeben, nie übersetzen. Häufige deutsche Namen und ihre
englische Entsprechung:

| Name im Code | englisch | Bedeutung |
|---|---|---|
| `auftrag`, `antwort` | request, response | Daten an einen Kindprozess und sein Ergebnis |
| `Folge`, `Punkt`, `Schritt` | sequence, point, step | Punktfolge, Zeile der Liste, aufgelöste Zeile |
| `Befund` (`fehler`, `warnung`, `hinweis`) | finding | Ergebnis einer Prüfung |
| `nutzlast` | payload | Daten der Anfrage an `/plan_sequence_path` |
| `lage`, `achsziel` | pose, joint goal | Ziel als Lage bzw. als Achswerte |
| `fahrart`, `tempo`, `beschleunigung`, `radius` | motion type, velocity/acceleration scaling, blend radius | Felder der Punktliste |
| `wegpunkte`, `abschnitte`, `teilbahnen`, `umkehr` | waypoints, segments, sub-trajectories, reversal | Aufbau einer Folge |
| `grenzen`, `frist`, `stand` | limits, timeout, version | |
| `herkunft` | provenance | Verfahren und Parameter, die in die CSV geschrieben werden |
| `rechner` | solver | Kindprozess-Skript (`totg_rechner.py`, `intrinsic_lin_rechner.py`) |
| `verschleifen`, `ueberschleifen`, `rundung` | blend, corner rounding | Übergänge an den Ecken |
| `abtastung`, `neuabtastung` | sampling, resampling | |
| `kugel` (`kugeln_pruefen`) | blend sphere | Überschleifkugel um einen Punkt |
| `ecke`, `eckwerte` | corner, corner metrics | Abstand und Geschwindigkeit an einem Zwischenpunkt |
| `ast_folgen` | follow IK branch | Weiterrechnen auf einem anderen IK-Ast |
| `lies_…`, `pruefe_…`, `baue`, `zerlege` | read, check, build, decompose | Verben am Namensanfang |

Eine Vereinheitlichung wäre eine reine Umbenennung, berührt aber die
JSON-Schlüssel (neuer `AUFTRAG_STAND`), die Tests, die `urdf_gui.py` als
Quelltext lesen, und die Kopfzeilen bestehender CSV-Dateien. Sie steht deshalb
als offener Punkt im Ausblick (Teil II, Abschnitt 13).

## 2 Systemumgebung und Start

### 2.1 Voraussetzungen

Die Installation Schritt für Schritt steht in Teil II, Abschnitt 2.

| Komponente | Zweck | Hinweis |
|---|---|---|
| ROS 2 Jazzy oder Humble, `rclpy`, `tf2_ros` | TF, Topics, Services | ohne ROS startet die GUI trotzdem („Nur Anzeige und FK“) |
| MoveIt 2 mit Pilz-Planner (`moveit_ros_move_group`) | Planung, IK | getestet mit `moveit_core` 2.12.4; unter Humble 2.5.x (Abschnitt 4.15) |
| `moveit_py` (`ros-jazzy-moveit-py` bzw. `ros-humble-moveit-py`) | TOTG- und Intrinsic-Rechner; unter Humble nur Intrinsic | `python3 totg_rechner.py --pruefen`, `python3 intrinsic_lin_rechner.py --pruefen` |
| RViz2 | Anzeige | optional (`rviz:=false`) |
| Python 3.12 (Jazzy) bzw. 3.10 (Humble) mit `tkinter`, `PyYAML` | GUI, Parameterdateien | NumPy nur im Intrinsic-Rechner (Singulärwerte); Code ohne Sprachmittel nach 3.10 |
| `intrinsic_toppra_wrapper` | Kurve, Resampling, TOPP-RA aus Intrinsic Core | fertig im Projekt (`intrinsic_toppra_wrapper/bin/`), Pfad über `INTRINSIC_WRAPPER`; Selbstbau mit Bazel |
| Pillow (optional) | JPEG/PNG-Export im Bahn-Viewer | sonst PostScript (`.eps`) |

### 2.2 Starten

```bash
source /opt/ros/jazzy/setup.bash                   # bzw. /opt/ros/humble/setup.bash
cd ~/Display
ros2 launch display_launch4.py                     # GUI + RViz2
ros2 launch display_launch4.py urdf:=/pfad/robot.urdf
ros2 launch display_launch4.py rviz:=false software_gl:=false
python3 urdf_gui.py [URDF]                         # ohne Launch
python3 bahn_viewer3.py [CSV ...]                  # ohne ROS
```

`display_launch4.py` wird nicht als Package installiert; es löst alle Pfade
relativ zu sich selbst auf und muss neben `urdf_gui.py` liegen.

| Launch-Argument | Standard | Wirkung |
|---|---|---|
| `urdf` | `bmKinematic.urdf` neben dem Skript | geladenes Modell (Argument an `urdf_gui.py`) |
| `rviz` | `true` | RViz2 mit 1,5 s Verzögerung mitstarten |
| `rviz_config` | `display2.rviz` | RViz-Konfiguration |
| `software_gl` | `true` | setzt `LIBGL_ALWAYS_SOFTWARE=1` (unter WSL nötig) |
| `intrinsic_wrapper` | `$INTRINSIC_WRAPPER` oder `~/intrinsic-core/bazel-bin/intrinsic_toppra_wrapper/intrinsic_toppra_wrapper` | wird als Umgebungsvariable `INTRINSIC_WRAPPER` an die GUI gereicht |

Die GUI läuft als `ExecuteProcess` mit `on_exit=Shutdown`: Schließt man das
Fenster, endet das gesamte Launch. Ohne URDF-Argument gilt `URDF_PATH` aus
`einstellungen.py`, also `bmKinematic.urdf` neben den Skripten.

| Umgebungsvariable | Wirkung |
|---|---|
| `INTRINSIC_WRAPPER` | Pfad zum Intrinsic-Wrapper (setzt auch das Launch-Argument) |
| `URDF_GUI_URDF` | URDF ohne Startargument |
| `URDF_GUI_SICHERUNG` | Ablage für Sicherungen der URDF |
| `URDF_GUI_BAHNEN` | Ablage für CSV-Bahnen |
| `LIBGL_ALWAYS_SOFTWARE` | Software-Rendering für RViz (über `software_gl`) |

## 3 Architektur

### 3.1 Prozesse und Threads

![Prozesse und Threads zur Laufzeit](bilder/architektur_prozesse.svg){width=100%}

Zur Laufzeit gibt es bis zu sechs Arten von Prozessen:

1. **`urdf_gui.py`** – ein Prozess mit zwei Threads:
   - *GUI-Thread* (Tk-`mainloop`): alle Fenster, die State Machine, die
     Interpolation der Bahn, der Recorder. Er fasst ROS **nie** an.
   - *Executor-Thread* der `RosBridge`: ein `SingleThreadedExecutor` mit drei
     Timern (TF 30 Hz, Aufträge 20 Hz, Probe 1 Hz) in einer eigenen
     `spin_once`-Schleife, die Exceptions fängt, statt zu sterben. Seit 2.5
     gehen dort auch die Nachrichten von „An ROS 2“ hinaus (Abschnitt 5.12).
2. **`move_group`** – gestartet von `MoveItProcess` als Kindprozess in eigener
   Prozessgruppe, mit eindeutigem Node-Namen `move_group_gui<PID>_<n>`.
3. **`totg_rechner.py` / `intrinsic_lin_rechner.py`** – je Auftrag ein kurzer
   Kindprozess (über `TotgProzess`), weil `moveit_py` einen eigenen
   rclcpp-Node mitbringt, der nicht in den GUI-Prozess gehört.
4. **`intrinsic_toppra_wrapper`** – C++-Programm aus Intrinsic Core, je
   Rechenschritt einmal vom Intrinsic-Rechner aufgerufen.
5. **`copp_rechner.py` → `copp_wrapper`** (seit 2.5) – je COPP-Auftrag ein
   Kindprozess über `TotgProzess`, der einmal den Rust-Wrapper ruft. Ohne
   MoveItPy; eigener Prozess trotzdem, damit der GUI-Thread nie wartet und
   ein hängender Löser sich mit der Prozessgruppe beenden lässt.
6. **RViz2** – reiner Anzeiger.

### 3.2 Schichten und Module

![Module und ihre Abhängigkeiten](bilder/module_schichten.svg){width=100%}

| Datei | Verantwortung | wichtigste Namen |
|---|---|---|
| `urdf_gui.py` | Oberfläche, Ablaufsteuerung, alle Fenster | `UrdfViewer`, `MODUL_STAENDE`, `pruefe_stand()`, `main()` |
| `einstellungen.py` | Pfade, Takte, Grenzen des Recorders | `HIER`, `URDF_PATH`, `BACKUP_DIR`, `BAHN_DIR`, `BAHN_VIEWER`, `TF_RATE_HZ`, `RECORD_*` |
| `stil.py` | Farbpalette, Maße der Baumansicht | `BG`, `ACCENT`, `COLOR_*`, `TREE_*` |
| `matrix.py` | 4×4-Matrizen als Listen (ohne NumPy) | `multiply`, `invert`, `from_axis_angle`, `to_quaternion` |
| `konvention.py` | Drehkonventionen ZYX, ZYZ, ZXZ (intrinsisch) | `from_abc_xyz`, `to_xyz_abc`, `from_rpy_xyz`, `to_xyz_rpy`, `ist_singulaer` |
| `anzeige.py` | gewählte Anzeigekonvention, Singleton | `Anzeigekonvention`, `ANZEIGE` |
| `urdf_modell.py` | URDF lesen, ändern, prüfen, speichern | `parse`, `validate_root`, `append_limb`, `insert_limb`, `remove_limb`, `save_urdf` |
| `kinematik.py` | Forward Kinematics, Layout des Gelenkbaums | `forward_kinematics`, `root_links`, `leaf_links`, `tree_layout` |
| `ros_fassung.py` | ROS-Distribution und MoveIt-Form erkennen | `aktuell`, `erkennen`, `Fassung`, `STIL_HUMBLE`, `STIL_JAZZY`, `paket_vorhanden` |
| `moveit_konfig.py` | Konfiguration, SRDF, Parameterdatei (Humble- oder Jazzy-Form), `move_group`-Prozess | `MoveItConfig`, `MoveItProcess`, `build_srdf`, `srdf_alle_paare_frei` |
| `bahn.py` | Zustände, Interpolation, Abtaster, Recorder | `TrajectoryPlayer`, `PathRecorder`, `hermite`, `STATE_*` |
| `totg_prozess.py` | Rechner als kurzer Kindprozess | `TotgProzess` |
| `bahn_uebergabe.py` | Bahnen an ROS 2 (seit 2.5): Punkte lesen und prüfen, Nachrichten bauen, eigener Knoten für die Kommandozeile | `aus_folge`, `aus_antwort`, `aus_csv`, `joint_trajectory`, `display_trajectory`, `follow_goal`, `Uebergabe` |
| `ros_bruecke.py` | rclpy-Node, TF, Service-Aufrufe, seit Stand 3 Weitergabe an ROS 2 | `RosBridge` |
| `sequenz.py` | Punktliste, Modalzustand, Prüfung, Nutzlast | `lies_liste`, `Folge`, `Punkt`, `Befund`, `loese_achsziel` |
| `totg_folge.py` | TOTG-Auftrag, Antwort, Eckwerte, CSV-Kopf | `anfrage`, `antwort_lesen`, `abschnitte`, `eckwerte` |
| `intrinsic_folge.py` | Intrinsic-Auftrag, Antwort, CSV-Kopf | `anfrage`, `antwort_lesen`, `pruefe_parameter` |
| `totg_rechner.py` | TOTG über `moveit_py` (Kindprozess); unter Humble über `totg_nachbau` | `rechne`, `rechne_nachbau`, `totg_quelle`, `params_fuer_moveitpy`, `verketten` |
| `totg_nachbau.py` | TOTG nach MoveIt 2.12.4 in Python, ohne ROS und NumPy | `Modell`, `zeitparametrieren`, `kopplungs_hinweis`, `VORLAGE` |
| `intrinsic_lin_rechner.py` | LIN/PTP nach Intrinsic Core mit MoveIt-IK (Kindprozess) | `rechne`, `MoveItKinematik`, `ik_kette`, `tcp_pruefung` |
| `intrinsic_lin_auftrag.py` | Joint Limits aus der Parameterdatei; Hilfsskript TOTG→LIN-Auftrag | `parameter_lesen`, `grenzen_lesen` |
| `copp_folge.py` | COPP-Auftrag, Grenzen samt Ruck, Antwort, CSV-Kopf | `anfrage`, `antwort_lesen`, `grenzen_aus_parametern`, `zusatzzeilen`, `herkunft_ergaenzen` |
| `copp_rechner.py` | COPP-Kindprozess: Wrapper-Auftrag bauen, `copp_wrapper` rufen | `wrapper_auftrag`, `wrapper_rufen`, `rechne`, `pruefen` |
| `copp_wrapper/` (Rust) | Pfad mit C3-Bögen, TOPP3/COPP3 aus der Crate `copp` 0.2.2, Zeitgesetz, Grenzprüfung | `bahn::Bahn`, `zeitgesetz::Zeitgesetz`, `planung::planen`, `auftrag::lesen` |
| `copp_bahn.py` | Kommandozeile: COPP planen, CSV schreiben, an ROS 2 geben | `auftrag_ergaenzen`, `csv_schreiben`, `herkunft_bauen`, `an_ros` |
| `bahn_viewer3.py` | 3D-Bahnansicht, eigenständig | `BahnViewer`, `Track`, `Camera` |

Abhängigkeiten laufen nur in eine Richtung: Die Basismodule bilden eine Kette
`einstellungen → stil → matrix → anzeige → urdf_modell → kinematik →
ros_fassung → moveit_konfig → bahn → totg_prozess → bahn_uebergabe →
ros_bruecke`, in der jedes Modul nur
Vorgänger und die reinen Rechenmodule importiert. `urdf_gui.py` importiert alles,
importiert wird es von niemandem (die Tests lesen es als Text, siehe
Abschnitt 8).

### 3.3 Leitlinien im Code

Diese Regeln ziehen sich durch alle Module. Wer sie bricht, bekommt Fehler, die
schwer zu finden sind.

**Ein Thread fasst ROS an.** Der GUI-Thread baut keine ROS-Nachrichten und
wartet nie auf eine Antwort. Er legt Aufträge als reine Python-Daten
(`dict` aus Zahlen und Zeichenketten) in `RosBridge._jobs` ab; der
Executor-Thread baut daraus die Nachricht und legt die Antwort, wieder als
reine Daten, in `RosBridge.results` ab. Abgeholt wird im Fußzeilentakt
(`_tick`, 50 ms). Einzige Ausnahme ist `set_positions()`, das unter einem Lock
die Sollwerte übergibt.

**Jede Antwort trägt einen Tag.** `_job_open()` vergibt die Auftragsnummer `tag`,
`_job_mine()` lässt nur die erwartete Antwort durch, `_job_drop()` verwirft
alles Ausstehende. So kann eine verspätete Antwort eines abgebrochenen
Auftrags nie als neue gelten.

**MoveIt-Rechnungen mit eigenem Node laufen im Kindprozess.** `moveit_py`
bringt eine eigene rclcpp-Laufzeit mit. Deshalb laufen TOTG und die
Intrinsic-IK in `totg_rechner.py` bzw. `intrinsic_lin_rechner.py`, nie im
GUI-Prozess.

**TOTG kommt aus MoveIt.** Ausnahme ist Humble: `moveit_py` 2.5.10 bindet kein
TOTG, und es gibt dort keinen anderen Weg von Python zu MoveIt. Nur dann
rechnet `totg_nachbau.py`, ein Zeile für Zeile übertragener Nachbau von
MoveIt 2.12.4, abgeglichen an Bahnen von MoveIt selbst
(`test_totg_nachbau_csv.py`). Die Antwort sagt in `totg_quelle`, welcher Weg
es war.

**Eine Kinematik für die Planung.** Die Inverse Kinematics (IK) kommt
ausschließlich aus MoveIt (`/compute_ik` bzw. `moveit_py` mit derselben
Parameterdatei wie `move_group`). Die GUI rechnet die Forward Kinematics (FK)
für Anzeige, TF und Aufzeichnung selbst aus der URDF
(`kinematik.forward_kinematics`); die Rechner nutzen für ihre FK wieder MoveIt.

**Nichts wird still korrigiert.** Begrenzte Werte werden gelb gefärbt und
gemeldet, verworfene Stützpunkte gezählt, Abweichungen stehen im Bericht und als
`#`-Zeile in der CSV.

**Takte planen sich im `finally` neu.** `_tick` und `_record_tick` fangen jede
Exception, melden sie und bestellen den nächsten Durchlauf im `finally`. Eine
Exception kostet so einen Takt, nie den Takt. Dasselbe gilt im Executor-Thread
über `RosBridge._guard()`.

**Eine Stelle je Zuständigkeit.** Zustand nur über `_set_state()`, Sperren nur
über `_update_locks()`, Achswerte hinaus nur über `_push_positions()`,
Modelländerungen nur über `_commit()`, Fahrten nur über `_start_playing()`.

**Radius 0 heißt Genauhalt** – in allen drei Verfahren.

### 3.4 State Machine

![Zustände der Ablaufsteuerung (`bahn.STATE_*`)](bilder/zustaende.svg){width=100%}

Die Zustände stehen als Zeichenketten in `bahn.py` (`BEREIT`, `IK`, `PLANEN`,
`FOLGE IK`, `FOLGE`, `FAHREN`, `BREMSEN`, `FEHLER`). `UrdfViewer._set_state()`
ist der einzige Weg, den Zustand zu wechseln; es setzt `lock_reason` für alle
Zustände in `STATES_BUSY` und ruft `_update_locks()`, die einzige Stelle, an
der Bedienelemente aktiviert oder gesperrt werden. Daneben gibt es zwei
weitere Sperrgründe: STOP (`self.stopped`, sperrt Sollwerte) und den Hochlauf
von `move_group` (`lock_reason = "Neustart move_group"`).

`_brake(why)` ist die einzige Bremse. Je nach Zustand verwirft sie eine laufende
IK, Planung, IK-Kette oder Kindprozess-Rechnung oder leitet beim Fahren die
Bremsrampe ein (`TrajectoryPlayer.brake()`, Zeitrate in `BRAKE_TIME_S` = 0,4 s
linear auf null). Sie stoppt zugleich das Joggen und lässt den Halte-Taster
fallen.

### 3.5 Takte und Timer

| Takt | Ort | Periode | Aufgabe |
|---|---|---|---|
| `_tick` | GUI-Thread (`after`) | `FOOTER_TICK_MS` = 50 ms | Fußzeile, Ergebnisse von `RosBridge` abholen, Kindprozesse abfragen (`_totg_poll`, `_intrinsic_poll`), Watchdogs für `move_group` und TF |
| `_motion_tick` | GUI-Thread | `IPO_TICK_MS` = 20 ms | einen Interpolationsschritt fahren |
| `_record_tick` | GUI-Thread | `RECORD_TICK_MS` = 40 ms (25 Hz) | Bahnpunkt anbieten |
| `_jogj_step` | GUI-Thread | `JOG_TICK_MS` = 50 ms | Achs-Dauerjoggen |
| `_hold_watch` | GUI-Thread | `HOLD_WATCH_MS` = 100 ms | Watchdog am Halte-Taster |
| TF-Timer | Executor | 1/`TF_RATE_HZ` = 33 ms | `/tf` und `/joint_states` senden |
| Auftrags-Timer | Executor | 1/`JOB_RATE_HZ` = 50 ms | einen Auftrag stellen, Timeouts prüfen |
| Probe | Executor | 1 s | eigenen `move_group` und seine Services im Graphen suchen |

Die Bahnzeit des `TrajectoryPlayer` entsteht aus der Summe der Takte
(`ticks × dt`), nicht aus der Wall-Clock-Zeit. Dadurch ist dieselbe Bahn
reproduzierbar; die Abweichung zur Wall-Clock-Zeit wird am Ende jeder Fahrt
gemeldet (Meldung „Wanduhr“).

## 4 Module im Einzelnen

Die folgenden Abschnitte nennen die öffentliche Schnittstelle jedes Moduls, also
das, was andere Module aufrufen. Private Helfer (`_…`) sind weggelassen.

### 4.1 `einstellungen`, `stil`

Reine Konstanten. `einstellungen.py` enthält die Pfade, die TF-Rate,
Recorder-Schwellen und Slider-Spannen; `stil.py` Farben und die Maße der
Baumansicht. Vollständige Liste in Anhang A.

Seit Stand 2 stehen in `einstellungen.py` keine absoluten Pfade mehr. `HIER`
ist der Ordner des Moduls; `URDF_PATH` (`bmKinematic.urdf`), `BACKUP_DIR`
(`URDF_Speicher/`) und `BAHN_DIR` (`TCP_Fahrten/`) hängen daran und lassen
sich über `URDF_GUI_URDF`, `URDF_GUI_SICHERUNG` und `URDF_GUI_BAHNEN`
umlenken (eine leere Variable zählt als nicht gesetzt, `~` wird aufgelöst).
`BAHN_VIEWER` nennt die Bahnansicht, auf die die GUI nach einem Export
verweist.

### 4.2 `matrix`, `konvention`, `anzeige`

`matrix.py` arbeitet mit 4×4-Matrizen als Liste von Zeilen, bewusst ohne NumPy
(feste Summationsreihenfolge, reproduzierbar): `identity()`, `multiply(a, b)`,
`from_rpy_xyz(rpy, xyz)`, `from_axis_angle(axis, angle)` (Rodrigues),
`from_translation(xyz)`, `invert(m)` (orthonormaler Sonderfall),
`to_xyz_rpy(m)`, `to_quaternion(m)` (Shepperd, Rückgabe `x, y, z, w`).

`konvention.py` hält die drei Drehkonventionen für die Winkel A, B, C. Alle sind
intrinsisch: `R = R_a1(A) · R_a2(B) · R_a3(C)`.

| Konvention | Achsen A, B, C | Bereich B | entartet bei B = |
|---|---|---|---|
| `ZYX` (Standard, Kardan, = URDF-rpy) | Z, Y, X | −90° … 90° | ±90° |
| `ZYZ` (Euler) | Z, Y, Z | 0° … 180° | 0°, 180° |
| `ZXZ` (Euler) | Z, X, Z | 0° … 180° | 0°, 180° |

Schnittstelle: `pruefe(name)`, `from_abc_xyz(abc, xyz, konvention)`,
`to_xyz_abc(m, konvention)`, `from_rpy_xyz` / `to_xyz_rpy` (Brücke zur URDF,
immer ZYX mit `(roll, pitch, yaw) = (C, B, A)`), `singularitaetsabstand`,
`ist_singulaer`, `kennung` / `lies_kennung` (Kopfzeile `drehkonvention=…`),
`spaltennamen(praefix, konvention)` (z. B. `a_z_deg, b_y_deg, c_x_deg`).

`anzeige.ANZEIGE` ist das einzige Exemplar von `Anzeigekonvention`. Wer etwas
anzeigt, ruft `zerlege(matrix)`; wer eine Eingabe weiterreicht, ruft
`baue(abc, xyz)`. `setzen(name)` schaltet um und ruft alle mit `melden()`
eingetragenen Callbacks; `sperren(grund)` / `freigeben()` verhindern das
Umschalten (genutzt während einer Aufzeichnung). In die URDF wird immer ZYX
geschrieben – die Einstellung betrifft nur Anzeige und Eingabefelder.

### 4.3 `urdf_modell`

Arbeitet auf einem `xml.etree.ElementTree`-Baum (`xml_root`), der in der GUI
die einzige Wahrheit über das Modell ist.

| Funktion | Zweck |
|---|---|
| `parse(path)` → `(root, name, links, joints, xml)` | Datei lesen; `links`/`joints` sind Listen von `dict` (siehe unten) |
| `parse_root(root)` → `(name, links, joints)` | dasselbe aus einem Baum |
| `serialize(root)` | eingerückter XML-Text |
| `validate_root(root)` → `[Fehlertext]` | Namen, Typen, Eltern, genau ein Root-Link, Kreise, Grenzen, Achsen, Kopplungen |
| `append_limb(root, link, joint, jtype, parent, xyz, rpy, axis, lower, upper)` | Glied an einen Link anhängen |
| `insert_limb(root, link, joint, jtype, below, xyz, rpy, axis, lower, upper, keep_pose)` | Glied vor dem Gelenk `below` einfügen |
| `insert_above_root(root, link, joint, xyz, rpy)` | neuen Basisframe über den Root-Link setzen |
| `remove_limb(root, joint, keep_pose)` | Glied herausnehmen, Nachfolger rücken auf |
| `remove_branch(root, link_names)` | Teilbaum löschen |
| `rename_link`, `rename_joint` | umbenennen mit allen Verweisen (auch `<mimic>`) |
| `set_axis`, `set_limit`, `set_mimic`, `clear_mimic`, `set_visual` | Einzelattribute setzen |
| `coupling_problem(joints, name, source)` | Kopplung prüfen (keine Ketten, keine festen Gelenke) |
| `apply_couplings(joints, positions)` | Werte gekoppelter Gelenke eintragen (`faktor · führung + versatz`, begrenzt) |
| `slider_range`, `slider_step`, `snap`, `value_digits`, `limit_digits` | Slider und Anzeigegenauigkeit |
| `save_urdf(path, xml)` → Sicherungspfad | atomar schreiben; vorhandene Datei vorher mit Zeitstempel nach `BACKUP_DIR` kopieren |
| `backup_dir_for(path)`, `bahn_dir_for(path)`, `timestamped_name(path)` | Ablageorte |

Ein Gelenk-`dict` enthält `name, type, parent, child, xyz, rpy, origin (4×4),
quat, axis (normiert), lower, upper, effort, velocity, has_limit, mimic`
(`None` oder `{"joint", "multiplier", "offset"}`). Ein Link-`dict` enthält
`name, mass, com, has_inertial, visual`. `<origin>` wird mit 10 Stellen
geschrieben (`ORIGIN_DIGITS`), damit Umrechnungen beim Einfügen und Herausnehmen
nicht als Lagefehler akkumulieren.

### 4.4 `kinematik`

`forward_kinematics(links, joints, positions)` → `{link: 4×4}` relativ zur
ersten Root-Link; nicht erreichbare Teilbäume fehlen im Ergebnis.
`local_transform(joint, value)` gibt Eltern→Kind bei Gelenkwert zurück (auch
von `RosBridge` für `/tf` benutzt). `root_links`, `leaf_links` (TCP-Kandidaten)
und `tree_layout` (Zwei-Pass-Layout für die Baumansicht) ergänzen das Modul.

### 4.5 `moveit_konfig`

**`MoveItConfig`** hält alle Werte für `move_group`, getrennt nach Wirkung:

| Attribut | Inhalt | wirkt |
|---|---|---|
| `plan`, `planner_id` | Felder aus `PLAN_FIELDS` (Overrides in %, Planungszeit, Versuche, Achs-Zieltoleranz in Grad, Überschleifradius) und Fahrart | je Auftrag, sofort |
| `limits` | `{gelenk: {velocity, acceleration, deceleration, jerk}}`, `None` = Grenze aus | nach Neustart |
| `cartesian` | `max_trans_vel`, `max_trans_acc`, `max_trans_dec`, `max_rot_vel` | nach Neustart |
| `planner` | `sampling_time` (nur mit gepatchtem Pilz) | nach Neustart |
| `solver`, `kinematics`, `kdl`, `kdl_position_only` | IK-Solver und Parameter | nach Neustart |
| `group`, `tip` | Planning Group (`manipulator`), Tip-Link (leer = einziger Leaf-Link) | nach Neustart |
| `use_ruckig`, `check_collisions`, `allow_execution` | Adapter der Pipeline | nach Neustart |

Wichtige Methoden: `sync_joints(joints)` (Grenzen an das Modell anpassen,
fehlende aus der URDF ableiten: a = 2·v, Jerk = 10·a), `params_yaml(urdf, srdf)`
(vollständige Parameterdatei, Abschnitt 5.3), `startup_signature()` (Text aller
neustartpflichtigen Werte; ändert er sich, ist `move_group` „veraltet“).

**`build_srdf(name, links, joints, group, tip)`** erzeugt die SRDF neu aus dem
Modell: eine Planning Group als Kette Root-Link→Tip, ein `group_state` „null“, und
`disable_collisions` für jedes benachbarte Linkpaar.

**`MoveItProcess`** startet und beendet `move_group`. `start(config, urdf, srdf)`
schreibt `move_group.yaml`, `robot.urdf`, `robot.srdf` in einen neuen Ordner
`/tmp/urdf_gui_moveit_*`, sucht das Binary über `AMENT_PREFIX_PATH`
(Rückfall: `ros2 run`) und startet mit `--params-file` und eindeutigem
Node-Namen. Ausgabe nach `move_group.log`. `stop()` signalisiert die ganze
Prozessgruppe (SIGINT 3 s → SIGTERM 3 s → SIGKILL 2 s). `state()` liefert
`aus | startet | laeuft | beendet | fehler`; `strays()` / `kill_strays()` finden
bzw. beenden fremde `move_group` über `/proc`; `sweep_workdirs()` räumt alte
Arbeitsordner (beim GUI-Start alles älter als 1 h).

### 4.6 `bahn`

- **Zustände** `STATE_*`, `STATES_BUSY`; Zielräume `SPACE_JOINT`, `SPACE_CART`.
- **`moveit_error_text(code)`** übersetzt `MoveItErrorCodes` in einen Satz mit
  Hinweis (Tabelle in Teil II, Abschnitt 11.1).
- **`hermite(p0, v0, p1, v1, span, s)`** – kubische Hermite-Interpolation; nutzt
  die von Pilz/TOTG gelieferten Geschwindigkeiten, damit die Geschwindigkeit an
  den Stützpunkten stetig bleibt.
- **`TrajectoryPlayer(points, dt=IPO_DT)`** mit `points = [(t, {name: pos},
  {name: vel}), …]`: `step()` → Sollwerte nach einem Takt, `sample(t)`,
  `brake()`, Eigenschaften `done`, `stopped`, `progress`, `wall_drift(elapsed)`.
- **`bahn_startabweichung(punkte, stand)`** → `(achse, betrag, fehlende_achsen)`
  – vergleicht den ersten Stützpunkt mit dem Achsstand (Prüfung vor jeder
  Folgenfahrt mit `FOLGE_START_TOL` = 1e-4 rad).
- **`PathRecorder`** – Ringpuffer (max. 20 000 Punkte) für die TCP-Bahn.
  `start(joint_names, frame_names, chain, couplings, robot_name,
  joint_tolerances, drehkonvention)`, `sample(xyz, abc, values, frames, now)`
  (filtert Stillstand nach Weg, Drehung und Achsänderung), `stop()`, `clear()`,
  `reset()`, `header()`, `write_csv(path, zusatz=())`.

### 4.7 `ros_bruecke.RosBridge`

| Methode | Thread | Zweck |
|---|---|---|
| `start()` → `None` oder Meldung | GUI | rclpy initialisieren, Node `urdf_gui_tf`, Publisher, Timer, Executor-Thread starten; importiert ROS erst hier |
| `shutdown()` | GUI | Thread beenden, Node zerstören |
| `set_model(joints, urdf_xml)` | GUI | `robot_description` senden, Liste der TF-Gelenke setzen, einmal sofort senden |
| `set_positions(positions)` | GUI | Sollwerte übergeben (Lock) |
| `request_plan(payload)`, `request_ik(payload)`, `request_sequence(payload)` | GUI | Auftrag ablegen (siehe 5.2) |
| `request_uebergabe(payload)` | GUI | seit Stand 3: geplante Folge an ROS 2 (siehe 5.12); Antworten als `("uebergabe", {"weg", "ok", "text"})` |
| `reset_moveit(node_name)` | GUI | nach Start/Stopp von `move_group`: Clients verwerfen, erwarteten Node-Namen setzen |
| `take_results()` → `[(art, wert)]` | GUI | Ergebnisse in einem Zug abholen |
| `running`, `thread_alive()`, `moveit_ready`, `sequence_ready`, `last_publish`, `cycle_ms`, `enabled` | GUI (lesend) | Zustand für Anzeige und Sperren |

Pro Zeitpunkt ist höchstens **ein** Service-Aufruf offen (`_pending`); er endet
spätestens nach dem mitgegebenen Timeout (`timeout`) mit einer Fehlermeldung.

### 4.8 `totg_prozess.TotgProzess`

Generischer Starter für einen Rechner-Kindprozess; die GUI hält drei Exemplare
(`self.totg` mit `totg_rechner.py`, `self.intrinsic` mit
`intrinsic_lin_rechner.py`, seit 2.5 `self.copp` mit `copp_rechner.py`).

| Methode | Zweck |
|---|---|
| `TotgProzess(rechner=TOTG_RECHNER)` | Pfad zum Rechnerskript |
| `starten(auftrag, tag, frist)` → `None` oder Meldung | Ordner `/tmp/urdf_gui_totg_*` anlegen, `auftrag.json` schreiben, Prozess starten (eigene Session, Ausgabe nach `totg.log`) |
| `abfragen()` | `None` solange er läuft; sonst `{"tag", "text", "dauer"}` oder `{"tag", "error"}` (auch bei Timeout) |
| `protokoll(lines)` | letzte Zeilen von `totg.log` |
| `abbrechen()` | Prozessgruppe beenden (SIGTERM, dann SIGKILL), Ordner bleibt |
| `aufraeumen()` | beenden und Ordner löschen |
| `laeuft` | läuft ein Prozess? |

### 4.9 `sequenz`

Liest und prüft Punktlisten; keine Oberfläche, kein ROS.

- `lies_liste(text)` → `(punkte, befunde)`; `lies_zeile(text)` → `Punkt`
  (Format in Abschnitt 5.8).
- `Punkt(xyz, abc, achsen, name, fahrart, tempo, beschleunigung, radius,
  hilfspunkt, achsziel)`; `ergaenze_lage(xyz, abc)` nur bei Achszielen.
- `Folge(punkte, modal)`: `aufloesen()` → Tupel von `Schritt` mit `herkunft` je
  Feld (`zeile`, `modal`, `achsziel`); `pruefe(schritte, kugeln_pruefen)` →
  Tupel von `Befund`; `fehler()`, `tragfaehig()`; `nutzlast(gruppe, start,
  toleranz, planungszeit, versuche, tag, kugeln_pruefen)` → Auftrag für
  `/plan_sequence_path` (Abschnitt 5.2); jeder Punkt muss dafür Achswerte
  tragen, eine Lage ohne Achswerte ist ein `ValueError`; `bericht()`,
  `spielraum()`, `endzustand()`.
- `Befund(stufe, text, stelle, paar)` mit den Stufen `fehler` (hält an),
  `warnung`, `hinweis`.
- `loese_achsziel(punkt, gelenke, index)` ordnet die Werte einer J-Zeile den
  Gelenken zu und prüft Anzahl und Grenzen (ohne Begrenzung).
- `bereinige_zeitreihe(punkte)` entfernt Stützpunkte ohne wachsende Zeit
  (bekanntes Verhalten beim Überschleifen in MoveIt), `pruefe_bahn(punkte)`
  liefert Befunde zur Antwort.

### 4.10 `totg_folge`

- `pruefe_parameter(path_tolerance, resample_dt)`.
- `anfrage(nutzlast, gelenke, drehend, params_datei, path_tolerance,
  resample_dt, min_angle_change)` → `(auftrag, befunde)`; baut aus der Nutzlast
  eine Polylinie im Joint Space, zerlegt sie an Genauhalten (Radius 0) und
  Umkehrpunkten (`abschnitte`, `ist_umkehr` – gleiche Regel wie `Path::create`
  in MoveIt), meldet verworfene Punkte (`doppelte_punkte`) und lehnt
  wechselnde Overrides ab.
- `auftrag_text(auftrag)`, `antwort_lesen(text, gelenke)` → Ergebnis in
  derselben Form wie `RosBridge._read_sequence` plus Block `totg`.
- `endabweichung(punkte, auftrag)`, `eckwerte(zeiten, orte, ecken)` (kleinster
  Abstand der TCP-Bahn zu jeder Ecke und Geschwindigkeit dort),
  `zusatzzeilen(herkunft)` (Kommentarzeilen für die CSV).

### 4.11 `intrinsic_folge`

- `wrapper_pfad()` – `$INTRINSIC_WRAPPER` oder `WRAPPER_STANDARD`.
- `pruefe_parameter(rundung_rot, resample_dt, ueberschleifen_rad,
  gelenk_abtastung_rad, tcp_v_max, tcp_a_max)`; `bahngrenze_lesen(roh)`
  (leer → `None`).
- `anfrage(nutzlast, gelenke, params_datei, tip, rundung_rot, resample_dt,
  wrapper, grenzen_lesen, ueberschleifen_rad, gelenk_abtastung_rad, tcp_v_max,
  tcp_a_max)` → `(auftrag, befunde)`. Regeln: nur LIN und PTP; ein Override für
  die ganze Bahn; zwischen zwei LIN-Zeilen ein einziger Radius > 0 für die ganze
  Kurve; Abschnittsgrenzen an Genauhalt, Umkehr und Wechsel der Fahrart; ein
  Wechsel mit Radius > 0 wird im Joint Space überschliffen (`verschleifen`).
  Joint Limits kommen über `intrinsic_lin_auftrag.grenzen_lesen` aus der
  Parameterdatei von `move_group` (Beschleunigungsgrenze ist Pflicht).
- `antwort_lesen(text, gelenke)` – Grundgerüst über
  `totg_folge.antwort_lesen`, dazu Block `intrinsic` mit Kennwerten.
- `zusatzzeilen(herkunft)` – TOTG-Zeilen plus Intrinsic-Schlüssel
  (`ZUSATZ_SCHLUESSEL`).

### 4.12 Rechner-Kindprozesse

**`totg_rechner.py`** liest den Auftrag, schreibt die Parameterdatei für
MoveItPy um (`params_fuer_moveitpy`: `planning_pipelines` als
`pipeline_names`, eigener Name für den Planning Scene Monitor), startet `MoveItPy`, ruft
je Abschnitt `apply_totg_time_parameterization` und hängt die Abschnitte an
(`verketten`).

**`intrinsic_lin_rechner.py`** bildet den LIN-Planner von Intrinsic Core nach,
mit IK aus MoveIt. Je LIN-Abschnitt:

1. FK der Wegpunkte → Posen des Tip-Links (MoveIt),
2. Wrapper `lin_kurve`: verrundete kartesische Kurve, gleichmäßig abgetastet,
3. IK-Kette an allen Kurvenposen, Startwert jeweils die vorige Lösung,
4. Wrapper `lin_neuabtastung` (Resampling): Kurvenparameter, gleichabständig im Joint Space,
5. IK-Kette an den dichten Posen; behalten werden die vom Wrapper genannten
   Indizes.

PTP-Abschnitte gehen ohne IK als Gelenkpfad weiter. Danach (optional
`toppra_proben` + TCP-Ableitungen per MoveIt-FK für `tcp_v_max`/`tcp_a_max`)
rechnet der Wrapper im Modus `toppra` die Time Parameterization über alle
Teilpfade. Prüfungen nach Intrinsic (`MAX_IK_SPRUNG_RAD` = π/4,
`START_TOLERANZ_RAD`, `ZIEL_TOLERANZ_RAD`) und eine eigene (FK der IK-Lösung
muss die Pose auf 1 mm / 0,01 rad treffen) führen zum Abbruch, nie zur
Korrektur. Mit `ast_folgen` (Standard an) wird eine LIN-Kette, die die Zielpose
auf einem anderen IK-Ast erreicht, fortgesetzt und im Bericht gemeldet.

Beide Rechner schreiben die Antwort atomar (Zwischendatei + `os.replace`) und
beenden sich mit `os._exit`, weil MoveItPy beim normalen Ende hängen kann.

**`intrinsic_lin_auftrag.py`** liefert `parameter_lesen(pfad)`,
`grenzen_lesen(params, gelenke)` (Positionsgrenzen aus der URDF, v/a aus
`robot_description_planning.joint_limits`; `continuous` → ±1e9) und
`tip_aus_srdf`. Als Skript macht es aus einem TOTG-Auftrag einen LIN-Auftrag
(`--wrapper`, `--tip`, `--rundung-t`, `--rundung-r`).

### 4.13 `urdf_gui.UrdfViewer`

Die Klasse erbt von `tk.Tk` und ist nach Themen gegliedert (Abschnitte durch
Kommentarbalken getrennt):

| Bereich | Einstieg | Inhalt |
|---|---|---|
| Aufbau Hauptfenster | `_build_ui`, `_build_head`, `_build_body`, `_build_foot` | Karten, Tabellen, Reiter |
| Meldungen, STOP | `_log`, `_toggle_stop` | Meldungsfenster (max. 600 Zeilen), STOP/FREI |
| Fahrfenster | `_open_drive`, `_build_drive_*`, `_drive_param_commit` | Zielfelder, Fahrparameter, Auftragstasten |
| Sperren, Zustand | `_lock`, `_update_locks`, `_set_state`, `_job_*` | siehe 3.3/3.4 |
| Einzelauftrag | `_drive_plan`, `_plan_joint_goal`, `_on_plan_result`, `_ik_request`, `_on_ik_result` | Planen über Pilz, IK über `/compute_ik` |
| Joggen | `_jog_press/_jog_step/_on_jog_result`, `_jogj_*` | kartesisch über IK, Achse direkt |
| Fahren | `_drive_start`, `_start_playing`, `_motion_tick`, `_finish_playing`, `_brake` | Abtasten im 20-ms-Takt |
| Halte-Taster | `_hold_press`, `_hold_release`, `_hold_watch`, `_hold_launch` | planen und fahren, solange gedrückt |
| `move_group` | `_moveit_start`, `_moveit_stop`, `_moveit_watch`, `_moveit_stale` | Kindprozess und Watchdog |
| Parameterfenster | `_open_params`, `_build_param_*`, `_params_apply`, `_params_restart` | sechs Reiter |
| Laden/Speichern | `_load`, `_save`, `_save_as`, `_discard` | Datei und Sicherung |
| Verlauf | `_commit`, `_undo`, `_push_history` | einzige Änderungsstelle, 25 Schritte zurück |
| Sollwerte | `_apply`, `_on_slider`, `_push_positions` | direkt stellen ohne MoveIt |
| Recorder | `_toggle_record`, `_record_tick`, `_export_record` | Aufzeichnung und CSV |
| Punktfolge | `_open_sequence`, `_seq_read`, `_seq_plan`, `_seq_ik_next`, `_seq_send`, `_totg_send`, `_intrinsic_send`, `_on_sequence_result`, `_seq_drive`, `_seq_export` | siehe 6.6 |
| Kinematik-Anzeige | `_tcp_link`, `_tcp_pose`, `_pose_text`, `_update_kinematics` | TCP-Zeile, Frametabelle |
| Editor | `_open_editor`, `_build_tree_panel`, `_draw_tree`, `_edit_apply`, `_open_add/insert/remove/frame_window`, `_build_visual_tab` | Bearbeiten-Fenster |
| Takt | `_tick`, `_tick_rumpf`, `_on_close` | Fußzeile, Ergebnisse, Aufräumen |

Der aktive TCP (`_tcp_link`) ist `moveit_config.tip`, falls gesetzt und
vorhanden, sonst der einzige Leaf-Link außer dem Root-Link; bei mehreren
Leaf-Links ohne Wahl gibt es keinen TCP (Anzeige und Recorder melden das).

### 4.14 `bahn_viewer3`

Eigenständige Tk-Anwendung `BahnViewer` ohne ROS und ohne URDF. `Track.load(path)`
liest eine CSV (alte Spalten `roll/pitch/yaw` und neue `a_*/b_*/c_*`), bestimmt
die Drehkonvention aus `#drehkonvention` und den Spaltennamen und bricht bei
Widerspruch ab. Gezeichnet wird mit eigener orthographischer Projektion
(`Camera`) auf einer Tk-Canvas, ohne OpenGL. Mehrere Bahnen lassen sich
gleichzeitig laden; die aktive gibt den Takt vor, die Marker der anderen laufen
zur gleichen Zeit seit Bahnbeginn mit. `--pruefen datei.csv …` liest nur ein und
berichtet.

### 4.15 Humble und Jazzy: `ros_fassung`, `totg_nachbau`

**Erkennen.** `ros_fassung.aktuell()` liest einmal je Prozess die Umgebung:
`ROS_DISTRO` (sonst `/opt/ros/<name>` in `AMENT_PREFIX_PATH`) für die Anzeige,
die Fassung von `moveit_core` aus dem ersten Präfix, das es führt, für die
Form der Parameterdatei. Vor MoveIt 2.9 gilt `STIL_HUMBLE`, ab 2.9
`STIL_JAZZY` (geprüft an den Quellen 2.7.4, 2.8.0, 2.9.0, 2.10.0); ohne
`moveit_core` entscheidet die Distribution, ohne beides die Jazzy-Form wie
bisher. Kein Import von ROS oder MoveIt, deshalb auch im GUI-Prozess erlaubt.
`urdf_gui.FASSUNG` hält das Ergebnis; die Fußzeile zeigt `FASSUNG.text()`, das
Protokoll beim Start `FASSUNG.beschreibung()`.

**Was die Form ändert.** `MoveItConfig.params_yaml(urdf, srdf, stil=None)`
schreibt die Pipeline über `_pipeline_jazzy()` (unverändert, zeichengleich
zum Stand vor 2.4) oder `_pipeline_humble()`; `limits_yaml(…, verzoegerung)`
lässt unter Humble die Pilz-Verzögerung weg (Pilz 2.5 deklariert sie selbst
und scheitert an einem schon deklarierten Parameter); `srdf_wirksam()` gibt
unter Humble bei abgeschalteter Kollisionsprüfung alle Linkpaare frei, weil
`PlanningPipeline::configure` dort `checkSolutionPaths(true)` fest setzt.
`hinweise_fassung()` liefert die Sätze, die `_moveit_start` danach ins
Protokoll schreibt (Verzögerung, Kollisionsprüfung, TRAC-IK ohne Paket).

**TOTG.** `totg_rechner.totg_quelle()` nimmt MoveIt, wann immer
`RobotTrajectory.apply_totg_time_parameterization` existiert; sonst in der
Humble-Form `rechne_nachbau()`, sonst ist es ein Fehler mit Paketname.
`totg_nachbau` ist Path/Trajectory aus
`time_optimal_trajectory_generation.cpp` (2.12.4) Zeile für Zeile, dazu was
`computeTimeStamps` aus dem RobotModel liest: Variablen der Gruppe aus der
SRDF-Kette in Tiefensuchreihenfolge, Grenzen wie `RobotModelLoader`
(URDF, dann `robot_description_planning.joint_limits`), `unwind` für
Endlosgelenke, Zeitstempel wie `Duration::from_seconds`. Eigenheiten der
Vorlage bleiben erhalten, weil sie das Ergebnis prägen (Abschnitt 9,
Punkt 6). Gerundet wird anders als mit Eigen; die Bahnen stimmen auf etwa
1e‑7 rad, nicht bitgenau.

**Was gleich bleibt.** Kinematik und IK kommen unter beiden aus MoveIt;
`moveit_py` 2.5.10 hat `get_pose`, `set_from_ik`, `get_jacobian` und
`joint_positions` mit demselben Verhalten bei gekoppelten Gelenken. Die
Nachrichten an `move_group` (`GetMotionPlan`, `GetMotionSequence`,
`GetPositionIK`) sind in beiden Fassungen gleich.

### 4.16 COPP: `copp_folge`, `copp_rechner`, `copp_wrapper` (seit 2.5)

**`copp_folge`** (rein, kein Tk/ROS/NumPy) folgt dem Muster aus 7.2.
`anfrage(nutzlast, gelenke, drehend, params_datei, loeser, path_tolerance,
resample_dt, stuetzabstand, energie, ruckvariation, min_angle_change,
wrapper, grenzen_lesen)` ruft zuerst `totg_folge.anfrage`: dieselben
Prüfungen (ein Override, Achsziele vollständig), dieselbe Zerlegung
(Genauhalt, Umkehr nach `ist_umkehr`) und dieselben Befunde, nur mit „COPP“
statt „TOTG“ (`_umbenannt`). Der Auftrag ist ein TOTG-Auftrag mit den Feldern
für COPP dazu (5.11). Die Grenzen liest `grenzen_aus_parametern` aus dem
ros__parameters-Block: Positionen aus der URDF (continuous ±1e9), v, a und
**Ruck** aus `robot_description_planning.joint_limits`; ein fehlender Ruck ist
ein Fehler. `grenzen_lesen` ist für Tests austauschbar. `antwort_lesen` liest
das Gerüst mit `totg_folge.antwort_lesen` und hängt den Block `copp` an.
`herkunft_ergaenzen` und `zusatzzeilen` sind gemeinsam für GUI und
`copp_bahn.py`, damit beide dieselben CSV-Zeilen schreiben.

**`copp_rechner`** filtert je Abschnitt die zu dichten Punkte mit
`totg_folge.behaltene_punkte` (Abschnittsgrenzen bleiben immer), lässt
Abschnitte ohne Bewegung aus (in `teilbahnen` mit 0, namentlich in
`ohne_bewegung`), baut den Wrapper-Auftrag (`ueberschleifen_rad` = 0 an den
Grenzen, `path_tolerance` innen), ruft den Wrapper in einem Unterordner
`copp_lauf_*` und bildet die Antwort auf die Abschnitte der Oberfläche ab. Ein
TOTG-Auftrag ohne `verfahren` wird abgelehnt (den wandelt `copp_bahn.py`).

**`copp_wrapper`** (Rust, eigener Code um die Crate `copp` 0.2.2):

- `bahn.rs` – Pfad eines Abschnitts: Geraden, an jedem inneren Punkt ein
  Bézier-Bogen 7. Grades mit den Kontrollpunkten B_k = P − (3−k)·r/3·d₁
  (k = 0…3) und B_k = P + (k−4)·r/3·d₂ (k = 4…7), Parameterlänge 7r/3. Damit
  stimmen an beiden Enden dq/ds = d, d²q/ds² = 0 und d³q/ds³ = 0 mit der
  Geraden überein (C3); die vierte Ableitung springt. Die Abweichung der
  Bogenmitte ist 38/384 · r · |d₂ − d₁| = `path_tolerance`; r höchstens die
  halbe kürzere Nachbarstrecke (wie die Mittelpunkte bei TOTGs
  `CircularPathSegment`), dann Hinweis. Umkehr (|d₁ + d₂| < 1e‑6) und
  zusammenfallende Punkte (< 1e‑9) sind Fehler.
- `planung.rs` – Startgitter: gleichabständig (Länge/`abstand_rad` + 1, in
  [51, 2001]) und je Bogen mindestens `je_bogen` = 16 Intervalle (im Bogen
  ändern sich q″ und q‴). `loesen()`: `Robot::with_q` mit q, q′, q″, q‴,
  Grenzen für v, a, Ruck; TOPP2-RA als Start und `amax_substitute`; bis zu
  `iterationen` Lösungen TOPP3-SOCP/-LP bzw. COPP3-SOCP, jede um das a der
  vorigen linearisiert (`build_with_linearization`), Abbruch bei relativer
  Änderung < 1e‑4. Scheitert eine spätere Iteration (Löser oder
  Zeitgesetz), gilt die vorige.
- **Adaptive Verfeinerung** [EIGEN]: Der Löser hält die Grenzen nur an den
  Stützstellen; innerhalb eines Intervalls ändert sich der Ruck um etwa
  3·κ·Δs (κ Krümmung). Gemessen an einer ISO-Bahn mit 113 Punkten: Ruck bis
  10,9-fach zwischen den Stützstellen, an ihnen 1,0. Deshalb wird nach jeder
  Lösung jedes Intervall an acht Stellen geprüft (`PRUEF_ANTEILE`, der letzte
  ist der linke Grenzwert an der nächsten Stützstelle, `zustand_im`), jedes
  Intervall über `ziel_rel` (0,5 %) im Verhältnis Überschreitung/Ziel geteilt
  (2 … `TEILUNG_MAX` = 16, die schlimmsten zuerst, bis `max_stuetzstellen`)
  und neu gelöst, höchstens `runden` = 5 mal. Ab Runde 1 beginnt die
  SCP-Folge beim Profil der vorigen Runde (Warmstart, höchstens 2
  Iterationen). Es gilt die Runde mit der kleinsten Überschreitung. Ergebnis
  an ISO und 4006: Ruck an allen Abtastpunkten ≤ 1,005-fach; Rechenzeit
  13–35 s statt 1–3 s für Abschnitte mit über 100 Ecken.
- **Robustheit**: Liegt eine Runde irgendwo über dem 100-Fachen einer Grenze
  (`PLAUSIBEL_MAX`), gilt sie als gescheitert. Verlangt ein Profil zwischen
  zwei Stützstellen ṡ² < 0 (Scheitel der Parabel a(x) unter null, gesehen bei
  TOPP3-LP nahe den Halten), hebt `force_positive_a` der Crate es an (mit
  Hinweis) und das Zeitgesetz wird erneut geprüft.
- Abschnitte parallel (rayon), Verkettung wie `totg_rechner.verketten`.
- `zeitgesetz.rs` – s(t) aus dem Profil (a = ṡ², b = s̈) in geschlossener
  Form: im Intervall ist b linear in s, also s̈ = bᵢ + c₂x eine lineare
  Differentialgleichung mit x(τ) = √aᵢ·sinh(ωτ)/ω + bᵢ·2sinh²(ωτ/2)/ω²
  (ω² = c₂; sin/cos für c₂ < 0; Reihe für |c₂τ²| < 1e‑6); die Intervalldauer
  per Newton auf x(τ) = Δs, mit Klammer und Bisektion bei Überlauf; am
  Intervallende muss ṡ² dem Modellwert entsprechen (relativ 1e‑6), sonst
  „numerisch instabil“. Grund: `t_to_s_topp3`/`s_to_t_topp3` der Crate
  löschen bei kleinem c₂ aus (gemessen bis 1,8e‑4 s Zeitfehler bei
  TOPP3-LP, Dauer um 1e‑4 s daneben). Stillstand an den Rändern wie in der
  Crate: s = s₀ + C·τ³.
- Ausgabe im Takt `resample_dt` plus Endpunkt; q̇ = q′ṡ, q̈ = q″ṡ² + q′s̈,
  q⃛ = q‴ṡ³ + 3q″ṡs̈ + q′s⃛ mit s⃛ = c₂ṡ.
- Grenzprüfung an den Stützstellen und an der Abtastung (Toleranz 1e‑9,
  Hinweis ab 1e‑6), Positionsprüfung, Kennwerte (Energie, Momentvariation,
  Zielwert).
- `main.rs` – Aufruf, `--pruefen` mit Selbsttest, Fehler als
  `{"ok": false}`, Panik abgefangen, Antwort atomar.

Die Rust-Tests (`cargo test --release`, 16) prüfen C3-Stetigkeit an jeder
Stückgrenze, die Abweichung des Bogens, das Zeitgesetz gegen
`s_to_t_topp3` (1e‑8), gegen Differenzenquotienten und auf ṡ² < 0, alle drei
Löser auf Grenzen, Endpunkte und Stillstand, und dass die Verfeinerung den
Ruck zwischen den Stützstellen an scharfen Ecken unter 1 % bringt.

### 4.17 `bahn_uebergabe`, `copp_bahn` (seit 2.5)

**`bahn_uebergabe`** hat zwei Teile. Der reine Teil (ohne ROS) liest Punkte
aus der Folge der Oberfläche (`aus_folge`), aus einer Antwort der Rechner
(`aus_antwort`) oder aus einer Bahn-CSV (`aus_csv`: Gelenke zwischen den
TCP-Winkeln und dem ersten Frame, erkannt über die `#kette`-Zeilen; Mimic aus
`#kopplung` weggelassen; Grad → rad; Geschwindigkeit aus zentralen
Differenzen), prüft sie (`pruefe_punkte`) und wertet zwischen ihnen aus
(`zwischenwert`, kubisch nach Hermite). Der ROS-Teil importiert erst in den
Funktionen: `joint_trajectory`, `display_trajectory`, `follow_goal`,
`aktion_ergebnis_text`, `qos_dauerhaft`, und die Klasse `Uebergabe` – ein
kurzer eigener Knoten für die Kommandozeile mit `thema`, `anzeige`,
`aktion` (wartet auf das Ergebnis) und `abspielen` (Echtzeit über
`/joint_states`, Mimic aus den Kopplungen).

**`copp_bahn`** (Kommandozeile): `auftrag_ergaenzen` macht aus einem TOTG-,
COPP- oder Hand-Auftrag einen COPP-Auftrag (Grenzen aus der Parameterdatei,
Abschnitte notfalls mit `totg_folge.abschnitte`), gerechnet wird mit
`copp_rechner.rechne`. `csv_schreiben` bildet `UrdfViewer._seq_export` nach
(gleiche Spalten, Frame-Reihenfolge wie `_frame_order`, TCP zuletzt,
`PathRecorder` ohne Filter und so groß wie die Bahn), `herkunft_bauen`
entspricht `_seq_herkunft_bauen` samt Eckwerten. Die TCP-Wahl folgt
`_tcp_link`: Option, sonst Tip der Gruppe aus dem SRDF, sonst das einzige
Blatt.

## 5 Schnittstellen

### 5.1 ROS 2

| Richtung | Name | Typ | Einzelheiten |
|---|---|---|---|
| Publisher | `/tf` | `tf2_msgs/TFMessage` (`TransformBroadcaster`) | alle Gelenke mit Eltern und Kind, **auch feste** (bewusst nicht `/tf_static`), 30 Hz, gemeinsamer Zeitstempel |
| Publisher | `robot_description` | `std_msgs/String` | QoS: depth 1, reliable, transient local; bei jedem Modellwechsel |
| Publisher | `/joint_states` | `sensor_msgs/JointState` | alle beweglichen Gelenke inkl. gekoppelter, nur `position`, im TF-Takt |
| Client | `/plan_kinematic_path` | `moveit_msgs/GetMotionPlan` | Einzelauftrag, Pipeline `pilz_industrial_motion_planner`, Achsziele als `JointConstraint` |
| Client | `/compute_ik` | `moveit_msgs/GetPositionIK` | Lage im Frame des Root-Links, Startwert = Achsstand bzw. Vorgänger, `avoid_collisions` = Kollisionsprüfung |
| Client | `/plan_sequence_path` | `moveit_msgs/GetMotionSequence` | Punktfolge (Pilz), Capability `MoveGroupSequenceService` |

Node-Namen: GUI `urdf_gui_tf`, `move_group` als
`move_group_gui<PID>_<laufende Nummer>`, Rechner `urdf_gui_totg_<PID>` bzw.
`urdf_gui_intrinsic_lin_<PID>`. Die Probe hält `moveit_ready` für wahr, wenn die
eigene Node im Graphen steht und `/plan_kinematic_path` sowie `/compute_ik`
angeboten werden; `sequence_ready` zusätzlich bei `/plan_sequence_path`.

### 5.2 GUI ↔ `RosBridge`

Alle Nutzlasten sind `dict` aus Zahlen, Zeichenketten, Tupeln und `dict`. Winkel
in rad, Längen in m, Overrides als Faktor 0…1.

**`request_plan`**

```python
{"group": "manipulator", "planner_id": "PTP" | "LIN" | "CIRC",
 "start": {gelenk: wert}, "goal": {gelenk: wert},
 "tolerance": rad, "velocity_scaling": 0..1, "acceleration_scaling": 0..1,
 "planning_time": s, "attempts": n,
 "timeout": planning_time * attempts + PLAN_TIMEOUT_MARGIN_S, "tag": n}
```

**`request_ik`**

```python
{"group": ..., "tip": link, "frame": wurzel_link,
 "position": (x, y, z), "orientation": (qx, qy, qz, qw),
 "seed": {gelenk: wert}, "avoid_collisions": bool,
 "solver_timeout": s, "timeout": solver_timeout * attempts + 5.0, "tag": n}
```

**`request_sequence`** (gebaut von `sequenz.Folge.nutzlast`)

```python
{"group": ..., "timeout": s, "tag": n,
 "items": [{"group", "planner_id", "tolerance", "velocity_scaling",
            "acceleration_scaling", "planning_time", "attempts",
            "blend_radius", "name",
            "goal": {gelenk: wert},          # Achsziel, Pflicht
            "start": {gelenk: wert}},        # nur im ersten Posten
           ...]}
```

Ein Posten ohne `goal` wird von `RosBridge` nicht gestellt, sondern sofort als
`{"tag", "error": "Posten ohne Achsziel: …"}` zurückgemeldet.

**Antworten** aus `take_results()`:

| Art | Wert |
|---|---|
| `"plan"` | `{"tag", "code", "points": [(t, {pos}, {vel})], "planning_time"}` oder `{"tag", "error"}` |
| `"ik"` | `{"tag", "code", "values": {gelenk: wert}}` oder `{"tag", "error"}` |
| `"sequence"` | `{"tag", "code", "points", "teilbahnen": [n je Teilbahn], "planning_time"}` oder `{"tag", "error"}` |
| `"moveit"` | `bool` – eigener `move_group` bereit |
| `"sequence_ready"` | `bool` – `/plan_sequence_path` vorhanden |
| `"moveit_nodes"` | Liste, wenn mehr als ein `move_group` im Graphen steht |
| `"ros_error"` | Text einer abgefangenen Exception im Executor |

`code` ist ein `MoveItErrorCodes`-Wert (1 = Erfolg). Teilbahnen einer Pilz-Folge
werden in `_read_sequence` zu einer Zeitreihe verkettet; der doppelte
Übergangspunkt fällt dabei weg.

### 5.3 `move_group`: Parameterdatei und SRDF

`MoveItConfig.params_yaml()` erzeugt (gekürzt):

```yaml
/**:
  ros__parameters:
    robot_description: |-
      <robot …>              # URDF unverändert
    robot_description_semantic: |-
      <robot …>              # SRDF aus build_srdf
    robot_description_kinematics:
      manipulator:
        kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
        kinematics_solver_timeout: 0.05
        kinematics_solver_search_resolution: 0.005
        max_solver_iterations: 500          # nur bei KDL, Ganzzahl!
        epsilon: 1.0e-05
        orientation_vs_position: 1.0
        position_only_ik: false
    robot_description_planning:
      joint_limits:
        joint1: {has_velocity_limits: true, max_velocity: 1.0, …,
                 has_deceleration_limits: true, max_deceleration: -2.0}
      cartesian_limits: {max_trans_vel: 1.0, max_trans_acc: 2.25,
                         max_trans_dec: -5.0, max_rot_vel: 1.57}
    planning_pipelines: ["pilz_industrial_motion_planner"]
    default_planning_pipeline: pilz_industrial_motion_planner
    pilz_industrial_motion_planner:
      planning_plugins: [pilz_industrial_motion_planner/CommandPlanner]
      request_adapters: [ResolveConstraintFrames, ValidateWorkspaceBounds,
                         CheckStartStateBounds, CheckStartStateCollision*]
      response_adapters: [AddRuckigTrajectorySmoothing*, ValidateSolution*,
                          DisplayMotionPath]
      sampling_time: 0.1
    capabilities: "…MoveGroupSequenceAction …MoveGroupSequenceService"
    allow_trajectory_execution: false
    moveit_manage_controllers: false
    publish_planning_scene: true  # usw.
```

`*` = abhängig von „Ruckig“ bzw. „Kollisionsprüfung“. Zahlen werden über
`yaml_scalar` immer so geschrieben, dass rclcpp sie als `double` liest (`2.0`
statt `2`, `1.0e-05` statt `1e-05`); eine Ganzzahl an einer double-Stelle beendet
`move_group`. Dieselbe Datei lesen TOTG- und Intrinsic-Rechner (über
`params_fuer_moveitpy` umgeschrieben).

In der Humble-Form (MoveIt vor 2.9, Abschnitt 4.15) unterscheidet sich nur der
Pipeline-Block, und die Zeilen `has_deceleration_limits`/`max_deceleration`
fehlen:

```yaml
    pilz_industrial_motion_planner:
      planning_plugin: pilz_industrial_motion_planner/CommandPlanner
      request_adapters: "default_planner_request_adapters/AddRuckigTrajectorySmoothing*
        default_planner_request_adapters/ResolveConstraintFrames
        default_planner_request_adapters/FixWorkspaceBounds
        default_planner_request_adapters/FixStartStateBounds"   # ein Text, eine Zeile
      start_state_max_bounds_error: 0.0   # FixStartStateBounds rückt nichts zurecht
      sampling_time: 0.1
```

`FixStartStateCollision` bleibt weg: Es würde einen Start in Kollision durch
einen gewürfelten Nachbarzustand ersetzen und den echten davorsetzen.
Geprüft und angezeigt wird jede Bahn unter Humble ohnehin
(`PlanningPipeline::configure`).

Die SRDF hat genau eine Planning Group (`manipulator`) als Kette Root-Link →
Tip, einen Group State „null“ und `disable_collisions` für benachbarte Links.

### 5.4 Kindprozess-Protokoll

```text
python3 <rechner>.py AUFTRAG.json ANTWORT.json   # rechnen
python3 <rechner>.py --pruefen [WRAPPER]         # nur Umgebung prüfen
```

- Arbeitsordner `/tmp/urdf_gui_totg_*` (Präfix für beide Rechner), darin
  `auftrag.json`, `antwort.json`, `totg.log` (stdout+stderr).
- Die Antwort ist JSON mit `"ok": true|false`; bei Fehler `"fehler": "<Typ>:
  <Text>"`. Sie wird atomar geschrieben, eine halbe Datei kann die GUI nicht
  lesen.
- Timeout: `totg_folge.FRIST_S` = 90 s bzw. `intrinsic_folge.FRIST_S` = 300 s;
  danach beendet `TotgProzess` die Prozessgruppe.
- Der Ordner des letzten Auftrags bleibt bis zum nächsten Auftrag liegen
  (Fehlersuche), beim Schließen der GUI wird er gelöscht.

### 5.5 TOTG: Auftrag und Antwort

```js
// auftrag.json (totg_folge.anfrage)
{"stand": 2, "params_datei": "/tmp/urdf_gui_moveit_x/move_group.yaml",
 "gruppe": "manipulator", "gelenke": ["joint1", …],
 "start": {"joint1": 0.0, …},           // inkl. gekoppelter Gelenke
 "namen": ["Start", "P1", …],
 "wegpunkte": [[q1, q2, …], …],          // Start + je Posten ein Achsziel
 "abschnitte": [[0, 3], [3, 7]],         // Indizes in wegpunkte
 "umkehr": [3],
 "velocity_scaling": 1.0, "acceleration_scaling": 1.0,
 "path_tolerance": 0.1, "resample_dt": 0.01, "min_angle_change": 0.001}

// antwort.json (totg_rechner.rechne)
{"ok": true, "gelenke": [...], "punkte": [[t, [pos…], [vel…]], …],
 "dauer_s": 4.08, "teilbahnen": [n, …], "eingang": 8,
 "rechenzeit_s": 0.02, "start_s": 3.1,
 "moveit_version": "2.12.4", "moveit_pfad": "…",
 "totg_quelle": "MoveIt (moveit_py)"}
// unter Humble: "totg_quelle": "Nachbau (totg_nachbau.py)",
//   "moveit_version": "2.12.4 nachgebaut (Python), geladen 2.5.10",
//   "totg_nachbau_stand": 1
```

### 5.6 Intrinsic: Auftrag und Antwort

Der Auftrag (Stand 6) enthält zusätzlich zu den TOTG-Feldern `wrapper`, `tip`,
`fahrarten` (je Abschnitt `LIN`/`PTP`), `verschleifen` (Wegpunkt-Indizes ohne
Halt), `ast_folgen`, `ueberschleifen_rad`, `gelenk_abtastung_rad`,
`rundung_translation_m`, `rundung_rotation_rad`, `grenzen`
(`min_position`, `max_position`, `max_velocity`, `max_acceleration` je Gelenk),
optional `tcp_v_max`, `tcp_a_max` und – von der GUI ergänzt – `ik_timeout_s`.
Weitere optionale Felder liest der Rechner mit Standardwert:
`ik_toleranz_m`, `ik_toleranz_rad`, `abtastung_translation_m`,
`abtastung_rotation_rad`, `roh_ausgeben`.

Die Antwort ist die Antwort des Wrappers im Modus `toppra` (Grundgerüst wie bei
TOTG: `ok`, `gelenke`, `punkte`, `teilbahnen`, `rechenzeit_s` …), ergänzt vom
Rechner um `rechner`, `lin_stand`, `fahrarten`, `verschliffen`, `ast_folgen`,
`ast_gewechselt`, `lin` (Kennwerte je Abschnitt: Posenzahlen, größter IK-Sprung,
Posenfehler, Ziel-/Startabweichung, Hinweise), `lin_vorgaben`, `herkunft`,
`ik_aufrufe`, `ik_rechenzeit_s`, `start_s`, `moveit_version`, `moveit_pfad`,
`hinweise` und – mit Bahngrenzen – `tcp_pruefung` (gemessene Höchstwerte von
Tip-Geschwindigkeit und -Beschleunigung, Faktor zur Vorgabe, eingehalten ja/nein).
`intrinsic_folge.antwort_lesen` bündelt das im Block `intrinsic`.

### 5.7 Intrinsic-Wrapper

```text
intrinsic_toppra_wrapper AUFTRAG.json ANTWORT.json
intrinsic_toppra_wrapper --pruefen          # gibt u. a. "Stand N," aus
```

| Modus (`"modus"`) | Eingabe | Ausgabe |
|---|---|---|
| `lin_kurve` | `posen` ([x,y,z,qx,qy,qz,qw]), `rundung_translation_m`, `rundung_rotation_rad`, `abtastung_translation_m`, `abtastung_rotation_rad` | `posen` (abgetastete Kurve), `kurvenparameter`, `kurve`, `hinweise` |
| `lin_neuabtastung` | wie oben + `kurvenparameter`, `gelenkpfad`, `gelenk_abtastung_rad` | `posen` (dicht), `behalten_indizes`, `gelenk_abtastschritt_rad` |
| `toppra_proben` | wie `toppra` | `teilpfade` mit `q`, `qp`, `qpp`, `pruefsumme` je Probe |
| `toppra` | `gelenke`, `teilpfade`, `namen`, `ueberschleifen_rad`, Overrides, `resample_dt`, `grenzen`, optional `tcp_x/tcp_xp/tcp_xpp/tcp_pruefsummen`, `tcp_v_max`, `tcp_a_max`, `roh_ausgeben` | `punkte`, `beschleunigungen`, `abschnitte`, `grenzpruefung`, optional `roh`, `hinweise` |

Jede Antwort trägt `"ok"`; bei `false` steht der Grund in `"fehler"`. Die Dateien
liegen in einem Unterordner `lin_*` des Rechner-Arbeitsordners
(`a<n>_lin_kurve_auftrag.json` usw.). Mindeststand des Wrappers: 3.

Die Quellen (`BUILD`, `intrinsic_toppra_wrapper.cc`, `json_klein.h`), ein
Beispielauftrag für den Modus `toppra` (`beispiel_auftrag_wrapper.json`) und
das fertig gebaute Programm (`bin/intrinsic_toppra_wrapper`) liegen im Projekt
unter `intrinsic_toppra_wrapper/`. Die Installation nutzt das fertige Programm
über `INTRINSIC_WRAPPER` (Teil II, Abschnitt 2.5). Bazel baut den Wrapper nur
im Baum von Intrinsic Core; dorthin werden die Quellen vor jedem Bau kopiert,
das Ergebnis kommt zurück nach `bin/` (Teil II, Anhang B). Maßgeblich ist die
Fassung im Projekt. Das Programm braucht zur Laufzeit nur die
Standardbibliotheken von Ubuntu 24.04 und einen Prozessor mit AVX2.

### 5.8 Dateiformat Punktliste

```text
zeile      := kommentar | lage | achsziel
kommentar  := "#" beliebig            (auch am Zeilenende; Leerzeilen erlaubt)
lage       := X Y Z A B C { feld }     X,Y,Z in m; A,B,C in Grad, Anzeigekonvention
achsziel   := ("J"|"j") wert { wert } { feld_j }
               ein Wert je beweglicher, nicht gekoppelter Achse (Grad bzw. m)
feld       := "fahrart=" (PTP|LIN|CIRC) | "tempo=" % | "beschleunigung=" %
            | "radius=" m | "name=" text
feld_j     := "tempo=" % | "beschleunigung=" % | "name=" text
```

Felder sind modal: ein gesetzter Wert gilt für alle folgenden Zeilen, bis er
neu gesetzt wird. Den Anfangszustand liefert in der GUI das Parameterfenster
(Fahrart, beide Overrides, Überschleifradius), nicht `sequenz.MODAL_START`.
Achsziele fahren immer PTP mit Radius 0 und lassen den Modalzustand von Fahrart
und Radius unberührt.

### 5.9 Dateiformat Bahn-CSV

Trennzeichen `;`, Dezimalpunkt. Vor dem Spaltenkopf stehen Kommentarzeilen
`#schlüssel;wert…`, die der Viewer liest oder überliest:

```text
#roboter;my_robot
#erzeugt;2026-10-05 13:23:09
#rate_hz;25
#drehkonvention;ZYX
#tcp;tcp11
#verfahren;Intrinsic            ← nur geplante Bahnen (zusatzzeilen)
#override_v;100.0               …  #dauer_s, #resample_dt, #teilbahnen, #verworfen,
#punkt;N00007;PTP;0.1               #endabweichung, #moveit_version, #punkt, …
#ecke_spalten;name;abstand_mm;v_mm_s;zeit_s
#ecke;N00008;33.0036;570.239;1.7532
#kette;link1;base_link;joint1   ← je Gelenk: Kind, Eltern, Gelenk
#kopplung;joint7;joint6;-1;0    ← Gelenk, Führung, Faktor, Versatz
t_s;x_m;y_m;z_m;a_z_deg;b_y_deg;c_x_deg;joint1_deg;…;base_link_x_m;…;tcp11_c_x_deg
```

Spalten: Zeit, TCP-Lage (m) und -Winkel (Grad, Konvention aus der Kennung, Achse
im Namen), je beweglichem Gelenk ein Wert (`_deg` bzw. `_m`), danach je Frame
sechs Spalten; der TCP-Frame steht zuletzt. Aufzeichnungen heißen
`bahn_<JJJJMMTT_hhmmss>.csv`, geplante Bahnen `plan_<verfahren>_<…>.csv`.

### 5.10 Dateien und Ablageorte

| Ort | Inhalt | angelegt von |
|---|---|---|
| `BACKUP_DIR` (`URDF_Speicher/`, `$URDF_GUI_SICHERUNG`) | Sicherung der überschriebenen URDF mit Zeitstempel | `save_urdf` |
| `BAHN_DIR` (`TCP_Fahrten/`, `$URDF_GUI_BAHNEN`) | Vorschlagsordner für CSV-Export | `bahn_dir_for` |
| `archiv/` | frühere Fassungen, alte Tests, frühere Arbeitsdateien des LIN-Rechners | – |
| `/tmp/urdf_gui_moveit_*` | `move_group.yaml`, `robot.urdf`, `robot.srdf`, `move_group.log` | `MoveItProcess.start` |
| `/tmp/urdf_gui_totg_*` | `auftrag.json`, `antwort.json`, `totg.log`, `*_params.yaml`, `lin_*/`, `copp_lauf_*/` | `TotgProzess.starten` und Rechner |
| `TCP_Fahrten/plan_copp_<loeser>_<zeit>.csv` | Bahnen aus `copp_bahn.py planen` | `copp_bahn.csv_schreiben` |

### 5.11 COPP: Auftrag, Antwort, Wrapper

**Auftrag an `copp_rechner.py`** (`AUFTRAG_STAND` 1) – der TOTG-Auftrag aus
5.5 (`params_datei`, `gruppe`, `gelenke`, `start`, `namen`, `wegpunkte`,
`abschnitte`, `umkehr`, Overrides, `path_tolerance`, `resample_dt`,
`min_angle_change`) und dazu:

| Feld | Inhalt |
|---|---|
| `stand`, `verfahren` | 1, `"COPP"` (`totg_stand` behält den Stand des TOTG-Teils) |
| `loeser` | `topp3_socp`, `topp3_lp` oder `copp3_socp` |
| `jerk_scaling` | = `acceleration_scaling` |
| `stuetzabstand_rad`, `stuetzstellen_min`, `stuetzstellen_max`, `iterationen` | Stützstellen und Lösungen je Abschnitt |
| `ziele` | `{"zeit": 1, "energie": w, "ruckvariation": w}` (nur COPP3) |
| `grenzen`, `grenzen_hinweise` | `min_position`, `max_position`, `max_velocity`, `max_acceleration`, `max_jerk` je Gelenk |
| `wrapper` | Pfad zum `copp_wrapper` |

**Antwort** – die des Wrappers (unten) und dazu `teilbahnen` je Abschnitt der
Oberfläche (0 = ohne Bewegung), `teilbahnen_wrapper`, `ohne_bewegung`,
`verworfen_punkte`, `eingang`, `start_s` (0), `rechner`, `rechner_stand`,
`wrapper_pfad`, `wrapper_rechenzeit_s`, `rechenzeit_s`,
`arbeitsordner_wrapper`. `copp_folge.antwort_lesen` liefert
`{code, points, teilbahnen, planning_time, copp: {…}}`.

**Wrapper** (`copp_wrapper AUFTRAG.json ANTWORT.json`, `--pruefen`):

| Feld (Auftrag) | Bedeutung |
|---|---|
| `stand`, `loeser`, `gelenke`, `wegpunkte`, `namen` | wie oben; `namen` optional |
| `abschnitte` | `[[von, bis], …]`, lückenlos (bis = nächstes von); optional ein Abschnitt |
| `ueberschleifen_rad` | Zahl oder je Punkt; innen > 0 |
| `grenzen` | `max_velocity`, `max_acceleration`, `max_jerk` (> 0), optional Positionen |
| `velocity_scaling`, `acceleration_scaling`, `jerk_scaling` | je (0, 1] |
| `resample_dt` | [1e‑4, 1] s |
| `stuetzstellen` | `{abstand_rad, min, max}`, Standard 0.005, 51, 2001 |
| `iterationen`, `abbruch_rel` | 1…10 (3), 1e‑4 |
| `stuetzstellen.je_bogen` | Intervalle je Bogen im Startgitter (16) |
| `verfeinerung` | `{runden, ziel_rel, max_stuetzstellen}`, Standard 5, 0.005, 20001; `runden` 0 schaltet ab |
| `ziele`, `clarabel`, `roh_ausgeben` | COPP3-Gewichte; `{max_iter, zeitgrenze_s}`; Profile je Abschnitt ausgeben |

| Feld (Antwort) | Inhalt |
|---|---|
| `ok`, `rechner`, `stand`, `copp_version`, `loeser`, `loeser_anzeige` | Kopf |
| `gelenke`, `punkte` `[[t, [q], [v]], …]`, `beschleunigungen`, `rucke`, `dauer_s`, `teilbahnen`, `eingang` | Bahn, wie totg_rechner; a und Ruck parallel zu `punkte` |
| `abschnitte` | je Abschnitt `laenge_rad`, `stuetzstellen`, `dauer_s`, `stillstand`, `iterationen` (Dauer, Rechenzeit, Änderung), `verfeinerung` (je Runde Stützstellen, Dauer, größte Überschreitung, Rechenzeit), `ueberschreitung_zwischen_stuetzstellen`, `ecken` (Toleranz, Abweichung, Länge, Knick, gekappt), Grenzprüfung, optional `roh` (s, a, b, t) |
| `grenzpruefung`, `grenzpruefung_stuetzstellen` | `v/a/j_faktor_max`, je Achse, Zahl der Verletzungen, `eingehalten` |
| `position_verletzungen`, `kennwerte`, `vorgaben`, `fest`, `hinweise`, `rechenzeit_s` | Rest |

Fehler: `{"ok": false, "fehler": …}` und Exit 1; falscher Aufruf Exit 2.
`--pruefen` druckt `copp_wrapper Stand 1, copp 0.2.2`, die Dauer eines
Selbsttests je Löser und `ok`. Beispielauftrag:
`copp_wrapper/beispiel_auftrag_copp.json`.

### 5.12 An ROS 2

| Weg | Nachricht | Name (Standard) | QoS |
|---|---|---|---|
| Thema | `trajectory_msgs/JointTrajectory` | `/urdf_gui/geplante_bahn` | RELIABLE, TRANSIENT_LOCAL, Tiefe 1 |
| Aktion | `control_msgs/action/FollowJointTrajectory` | `/joint_trajectory_controller/follow_joint_trajectory` | Aktion; `goal_time_tolerance` 0.5 s |
| Anzeige | `moveit_msgs/DisplayTrajectory` + `std_msgs/String` (SRDF) | `/display_planned_path`, `/robot_description_semantic` | wie Thema |
| Gelenke (nur `copp_bahn.py`) | `sensor_msgs/JointState` | `/joint_states` | Tiefe 10, 50 Hz |

Gesendet werden die aktiven Gelenke ohne Mimic, `time_from_start` relativ zum
Bahnbeginn, Kopfstempel null („sofort“). `DisplayTrajectory.trajectory_start`
trägt alle beweglichen Gelenke samt Mimic (Stand beim Planen), `model_id` den
Robotername. In der GUI legt `_uebergabe_senden` nur Zahlen ab; der
Executor-Thread baut die Nachrichten (`_send_uebergabe`), Publisher bleiben je
Thema stehen. Ein Aktionsziel wartet in `_aktion_wartend`, bis der Server
entdeckt ist (höchstens `AKTION_SUCHEN_S` = 5 s, geprüft im Auftragstakt);
Annahme und Ergebnis kommen über Future-Callbacks durch `_guard`.
`_send_uebergabe` wirft nie: eine Ausnahme dort ließe `_on_jobs` eine offene
Planungsanfrage (`_pending`) verwerfen.

## 6 Abläufe

### 6.1 Programmstart

1. Import: `totg_folge.STAND ≥ 2`, `intrinsic_folge.STAND == 1`,
   `copp_folge.STAND == 1`, danach `pruefe_stand()` für die zwölf Basismodule –
   bei Abweichung Abbruch mit Liste.
2. `UrdfViewer.__init__`: Zustand anlegen, Schriften und Stil setzen, Fenster
   bauen, Callback für die Drehkonvention eintragen.
3. Alte Arbeitsordner (> 1 h) entfernen, fremde `move_group` melden.
4. `RosBridge.start()` – ohne ROS nur Warnung.
5. `_load(urdf_path)` – Modell lesen, prüfen (Hinweisdialog bei Problemen),
   Tabellen und Slider bauen, `robot_description` senden.
6. Takte `_tick` und `_record_tick` starten.

`move_group` wird **nicht** automatisch gestartet; das geschieht über
„Neu starten“ im Parameterfenster (6.3).

### 6.2 Modelländerung

Jede Änderung am Modell läuft durch `_commit(beschreibung, mutate)`:

1. Abbruch, wenn gesperrt (`_model_locked`).
2. Tiefe Kopie von `xml_root`, `mutate(kopie)` (Funktionen aus `urdf_modell`).
3. `validate_root(kopie)` – bei Fehlern Dialog, nichts wird übernommen.
4. Alten Stand in den Verlauf (max. `MAX_HISTORY` = 25), Kopie übernehmen,
   `_rebuild_from_root()` (Tabellen, Slider, TF, Baum).
5. `_moveit_stale()` – laufender `move_group` gilt als veraltet; Planen ist
   gesperrt, bis neu gestartet wird.

Gespeichert wird erst mit „Speichern“ (atomar, mit Sicherung).

### 6.3 `move_group` starten

„Neu starten“ → `_params_restart()` → `_params_apply()` (Felder lesen, prüfen,
`MoveItConfig` ersetzen) → `_moveit_start()`:
SRDF bauen, `ros.reset_moveit("")`, sperren („Neustart move_group“),
`MoveItProcess.start()`, `ros.reset_moveit(knotenname)`. Ab dann wartet
`_moveit_watch()` im `_tick` bis `moveit_ready` (Freigabe), bis der Prozess
stirbt (letzte Logzeilen ins Meldungsfenster) oder bis `MOVEIT_WAIT_S` = 25 s
vergangen sind.

### 6.4 Einzelauftrag: planen und fahren

1. „Planen“ (`_drive_plan`): Prüfungen (nicht beschäftigt, kein STOP,
   `moveit_ready`, nicht veraltet).
2. Kartesisch: `_ik_request()` → Zustand IK → `/compute_ik` → `_on_ik_result`
   schreibt die Lösung in die Achszielfelder und ruft `_plan_joint_goal()`.
3. `_plan_joint_goal()`: Zielfelder lesen und auf URDF-Grenzen begrenzen,
   Auftrag mit Startzustand = aktueller Stand → Zustand PLANEN →
   `request_plan`.
4. `_on_plan_result`: bei Erfolg `TrajectoryPlayer` als `plan_hold` halten
   (Zustand BEREIT) – oder, falls der Halte-Taster noch gedrückt ist, sofort
   fahren (`_hold_launch`).
5. „Fahrt starten“ (`_drive_start`): Achsstand muss exakt dem beim Planen
   entsprechen (sonst Plan verwerfen), dann `_start_playing()` → Zustand FAHREN
   → `_motion_tick` alle 20 ms → `_push_positions()` → `/tf`.
6. Ende: „Ziel erreicht“ oder nach Bremsrampe „angehalten“; Meldung mit
   Bahnzeit, Wall-Clock-Zeit („Wanduhr“) und Abweichung.

Jede Änderung eines Sollwerts, der Fahrparameter oder des Zielraums verwirft
den gehaltenen Plan (`_drop_plan`).

### 6.5 Joggen

- **Kartesisch** (Fahrfenster, Zielraum „Kartesisch“): ein Klick verschiebt die
  geführte Sollpose um `JOG_STEP_M`/`JOG_STEP_DEG`; nach `JOG_HOLD_DELAY_MS`
  wird daraus eine Dauerfahrt mit `JOG_VEL_*`. Jeder Schritt ist eine
  `/compute_ik`-Anfrage; der nächste Schritt folgt erst auf die Antwort. Die
  Achsen werden direkt gestellt, ohne Plan. `_jog_report` zeigt die
  Verstärkung (Achsweg je Bahnweg) und die Auslastung der schnellsten Achse
  (Warnung ab 75 %, Rückfall unter 65 %).
- **Achse** (Zielraum „Achsraum“): stellt die Achse direkt im 50-ms-Takt, ohne
  `move_group`; hält am URDF-Anschlag an.

### 6.6 Punktfolge

![Ablauf einer Punktfolge](bilder/ablauf_punktfolge.svg){width=100%}

1. `_seq_read()`: Liste lesen, Achsziele auflösen (`loese_achsziel`, Lage per
   FK), Folge auflösen und prüfen. Bei Pilz/TOTG sind überlappende
   Überschleifkugeln ein Fehler, bei Intrinsic und COPP ein Hinweis.
2. `_seq_plan()`: Vorprüfungen je Verfahren (`sequence_ready`,
   `_seq_totg_bereit`, `_seq_intrinsic_bereit`, `_seq_copp_bereit`), Warnung bei
   Pilz mit Ruckig und Radius > 0, dann Zustand FOLGE IK.
3. `_seq_ik_next()`/`_on_seq_ik_result()`: je kartesischem Punkt eine
   IK-Anfrage mit der Lösung des Vorgängers als Startwert; Achsziele werden ohne
   Anfrage übernommen. Achssprünge über `SEQ_JUMP_DEG` = 90° werden gelb gemeldet.
4. `_seq_send()`: `Folge.nutzlast()` mit Achszielen, dann je Verfahren
   `ros.request_sequence`, `_totg_send`, `_intrinsic_send` oder `_copp_send` →
   Zustand FOLGE; die Kindprozesse fragt der Fußzeilentakt ab (`_totg_poll`,
   `_copp_poll`, `_intrinsic_poll`).
5. `_on_sequence_result()`: Zeitreihe bereinigen, Bericht schreiben,
   Herkunft für die CSV bauen (`_seq_herkunft_bauen`: Verfahren, Parameter,
   Eckwerte), `TrajectoryPlayer` als `seq_hold` halten.
6. „Folge fahren“ (`_seq_drive`): zwei Prüfungen – Achsstand gleich dem beim
   Planen, und erster Stützpunkt innerhalb `FOLGE_START_TOL` – dann
   `_start_playing()`.
7. „An ROS 2...“ (`_uebergabe_fenster`, `_uebergabe_senden`): `seq_points` als
   Zahlen an `RosBridge.request_uebergabe`; Antworten über `_tick` an
   `_on_uebergabe_result` (Protokoll und Bericht).

### 6.7 Aufzeichnen und Exportieren

„Aufzeichnen“ startet den `PathRecorder` mit dem aktuellen Achs- und Framesatz
und sperrt die Drehkonvention. `_record_tick` rechnet alle 40 ms die FK, nimmt
TCP-Lage, Achswerte und alle Frames und bietet sie an; Stillstand wird
gefiltert. Ein Modellwechsel, ein anderer aktiver TCP oder ein geänderter
Achssatz verwerfen die Aufzeichnung. „Export…“ schreibt `write_csv`.
„Bahn als CSV…“ im Folgenfenster schreibt dagegen die *geplante* Bahn: ein
eigener Recorder ohne Filter tastet jeden Stützpunkt ab, dazu kommen die
Zusatzzeilen des Verfahrens. Seit 2.5 ist sein Puffer so groß wie die Folge
(vorher `RECORD_MAX_POINTS`: über 20 000 Punkten fehlte still der Anfang).

## 7 Erweitern und Ändern

### 7.1 Konstanten ändern

- Immer im Modul ändern, das die Konstante definiert. `urdf_gui.py` hält nur
  eine Kopie der Bindung (`from bahn import IPO_TICK_MS`); eine Änderung dort
  wirkt in den anderen Modulen nicht.
- Wer ein Basismodul ändert, erhöht dort `STAND` und trägt den neuen Wert in
  `MODUL_STAENDE` in `urdf_gui.py` ein. So bleibt jede Messreihe einer
  Kombination von Dateien zuordenbar.
- Einige Grenzen spiegeln Vorgaben von MoveIt, Pilz-Patch oder Intrinsic Core
  (in Kommentaren „gespiegelt“/`[NACHGEBILDET]`). Bei Abweichung gilt das
  Original.

### 7.2 Ein weiteres Folgeverfahren anbinden

Das Muster von TOTG und Intrinsic lässt sich wiederholen:

1. **Reines Modul** `<name>_folge.py` (kein Tk/ROS): `pruefe_parameter(…)`,
   `anfrage(nutzlast, …) → (auftrag, befunde)`, `antwort_lesen(text, gelenke)`
   im Format von `totg_folge.antwort_lesen`, `zusatzzeilen(herkunft)`,
   `STAND`, `FRIST_S`, Konstante `VERFAHREN_<NAME>`.
2. **Rechner** `<name>_rechner.py` mit `AUFTRAG.json ANTWORT.json` und
   `--pruefen`, atomare Antwort, `os._exit`.
3. **GUI**: zweites `TotgProzess(rechner=…)` anlegen; Eintrag in der
   Verfahrensauswahl (`_seq_build_verfahren`) mit eigenen Feldern und deren
   Zuordnung in `seq_totg_widgets`; `_seq_<name>_bereit()` (Vorprüfung vor der
   IK-Kette), `_<name>_send(payload)`, `_<name>_poll()` (in `_tick_rumpf`
   eintragen); Abbruch in `_brake`, Aufräumen in `_on_close`; Bericht in
   `_on_sequence_result`; Zusatzzeilen in `_seq_export`.
4. **Tests** nach dem Vorbild von `test_intrinsic_folge.py` (Stub für Grenzen
   und Wrapper) und `test_gui_intrinsic.py` (GUI-Methoden aus dem Quelltext
   herauslösen).

COPP (2.5) ist nach diesem Muster angebunden; anders als Intrinsic braucht
sein Rechner kein MoveItPy, deshalb läuft `test_gui_copp.py` mit dem echten
Rechner und Wrapper. Wer die Quelltext-Anker älterer Tests nicht brechen will
(`test_gui_intrinsic.Verdrahtung`), fügt neue Zeilen neben, nicht zwischen
die geprüften Zeilen ein.

### 7.3 Regeln für Threads, Takte und Fehler

- Kein ROS-Aufruf und kein blockierendes Warten im GUI-Thread.
- Neue Takte nach dem Muster `try: … except: melden finally: after(…)`.
- Neue Callbacks im Executor immer über `_guard(name, funktion)`.
- Neue Aufträge an `RosBridge` immer mit `tag` aus `_job_open()` und Prüfung mit
  `_job_mine()`; jede Anfrage braucht einen Timeout (`timeout`).
- Bedienelemente nur in `_update_locks()` aktivieren oder sperren.
- Bei jeder neuen Art, den Achsstand zu ändern, über `_push_positions()`
  gehen – sonst verfallen gehaltene Pläne nicht und die Anzeige im Fahrfenster
  bleibt stehen.

## 8 Tests

Alle aktuellen Tests laufen ohne ROS, ohne Tk und ohne Bildschirm
(`unittest`):

```bash
python3 test_fassung_2_3.py            # 20 Tests: Aufräumarbeiten 2.3 (s. unten)
python3 test_fassung_2_4.py            # 11 Tests: Humble/Jazzy in GUI und totg_rechner
python3 test_ros_fassung.py            # 15 Tests: Erkennung, Humble-Form der Parameterdatei
python3 test_totg_nachbau.py           # 24 Tests: TOTG-Nachbau gegen Handrechnung
python3 test_totg_nachbau_csv.py       #  2 Tests: TOTG-Nachbau gegen 6 Bahnen von MoveIt 2.12.4
python3 test_intrinsic_folge.py        # 33 Tests: Auftrag Intrinsic (Stub-Wrapper)
python3 test_intrinsic_lin_rechner.py  # 35 Tests: Ablauf des Rechners, Stub-Wrapper
python3 test_gui_intrinsic.py          # 10 Tests: GUI-Methoden, aus urdf_gui.py herausgelöst
python3 test_moveit_konfig_kdl.py      #  6 Tests: KDL-Parameter in der Parameterdatei
python3 test_sequenz_kugeln.py         #  4 Tests: kugeln_pruefen
python3 test_copp_folge.py             # 17 Tests: COPP-Auftrag, Ruckgrenzen, Antwort, CSV
python3 test_copp_rechner.py           #  9 Tests: Wrapper-Auftrag, Fehlerwege, echter Wrapper
python3 test_gui_copp.py               # 11 Tests: GUI-Methoden, echte Kette bis zum Bericht
python3 test_copp_bahn.py              #  8 Tests: Kommandozeile, CSV gegen bahn_viewer3
python3 test_bahn_uebergabe.py         # 10 Tests: Punkte, CSV lesen, ROS-Nachrichten
python3 test_fassung_2_5.py            #  9 Tests: Stände, Verdrahtung, Dateien von 2.5
python3 mutation_intrinsic_folge.py    # Mutationsproben gegen test_intrinsic_folge.py

source /opt/ros/humble/setup.bash
python3 test_ros_uebergabe.py          #  2 Tests: echte Knoten (RosBridge und copp_bahn.py)
(cd copp_wrapper && cargo test --release)   # 16 Tests (Rust)
```

`test_ros_uebergabe.py` startet eine Gegenstelle (Aktionsserver und
Abonnenten) in einem eigenen Prozess, in einer eigenen `ROS_DOMAIN_ID` und nur
auf localhost; ohne rclpy wird es übersprungen. Die Tests mit dem echten
Wrapper werden übersprungen, wenn `copp_wrapper/bin/copp_wrapper` fehlt.
In 2.5 nachgezogen: `test_fassung_2_3.py` erwartet `ros_bruecke` Stand 3 und
zwölf Einträge in `MODUL_STAENDE` – wie 2.4 es mit elf tat.

Stand der Dokumentation zu Fassung 2.3: alle 108 Tests grün. Die 52 Tests
von Fassung 2.4 brauchen weder ROS noch Tk; drei davon lesen YAML und werden
ohne PyYAML übersprungen. `test_gui_intrinsic.py` liest
`urdf_gui.py` als Quelltext (`ast`) und hängt einzelne Methoden an ein
Stub-Objekt – die GUI selbst lässt sich ohne Tk/ROS nicht starten.
`test_fassung_2_3.py` prüft `Folge.nutzlast` (nur Achsziele),
`RosBridge._send_sequence` mit Mocks für `moveit_msgs`, `PLAN_FIELDS`,
die Pfade und Umgebungsvariablen in `einstellungen.py`, `MODUL_STAENDE` gegen
die Module und die Karte BEWEGUNG (als Quelltext). Ältere Tests (u. a.
`test_sequenz.py`, `test_totg_folge.py`, `test_konvention.py`) liegen in
`archiv/Alte_Tests/` und gehören zu früheren Fassungen.

Von den Mutationsproben melden zwei „PROBE KAPUTT“: sie suchen eine Zeile in
`intrinsic_folge.pruefe_parameter`, die seit dem Umbau auf eine Schleife nicht
mehr so dasteht. Die übrigen 36 werden erkannt.

## 9 Bekannte Einschränkungen und offene Punkte

Beim Durchsehen des Codes aufgefallen; keine davon verhindert den normalen
Betrieb. Was davon die Bedienung betrifft und wie es weitergehen kann, steht in
Teil II, Abschnitt 13.

1. **CIRC in der Punktliste nicht nutzbar.** `sequenz._lies_felder` kennt kein
   Feld für den Hilfspunkt; eine Zeile mit `fahrart=CIRC` scheitert deshalb immer
   an der Prüfung („CIRC braucht einen Hilfspunkt“). Im Fahrfenster lehnt Pilz
   CIRC mangels Zwischenpunkt ebenfalls ab.
2. **Reiter „Kartesisch“, Taste „Go“** prüft und protokolliert nur; sie bewegt
   nichts (Weg über „Ins Fahrfenster“).
3. **`sequenz.MODAL_START`** (PTP, 10 %, 10 %, 0 m) gilt nur, wenn `Folge` ohne
   `modal` gebaut wird. In der GUI kommt der Anfangszustand aus dem
   Parameterfenster (Standard 100 %).
4. **Intrinsic-Variante:** kein Jerk-Limit, keine Kollisionsprüfung, ein
   Verrundungsradius für die ganze Kurve, keine Grenze für Drehgeschwindigkeit
   des Tips.
5. **Zwei Mutationsproben veraltet** (siehe Abschnitt 8).
6. **TOTG mit gekoppelten Gelenken (MoveIt 2.12.4).** `computeTimeStamps`
   liest Grenzen nur für die aktiven Gelenke, `doTimeParameterizationCalculations`
   legt die Bahn aber durch alle Variablen der Gruppe, die gekoppelten
   eingeschlossen; `Trajectory` prüft dann die ersten n Dimensionen gegen die
   n Grenzen. Bei `bmKinematic` (joint6 an joint5 gekoppelt, vor joint7) trägt
   joint6 die Grenzen von joint7, und joint7 ist unbegrenzt. In den TOTG-Bahnen
   unter `TCP_Fahrten/` war joint7 nie die schnellste Achse (höchstens
   0,81 rad/s bei 1 rad/s Grenze); bei Bahnen, in denen joint7 führt, kann es
   seine Grenze überschreiten. Der Nachbau rechnet bewusst genauso, damit
   Humble und Jazzy dieselben Bahnen liefern, und schreibt den Fall in
   `totg.log`. MoveIt 2.5.10 (Humble) rechnete anders: alle Variablen mit
   eigenen Grenzen.
7. **Unter Humble:** Pilz liest keine eigene Verzögerungsgrenze; die
   Kollisionsprüfung der fertigen Bahn ist fest eingebaut und lässt einen
   Start durch, der allein in Kollision liegt; TRAC-IK gibt es nicht als
   Paket. Die Software sagt es jeweils im Protokoll (Abschnitt 4.15). Der
   Humble-Weg ist ohne ROS getestet (Parameterdatei, Erkennung, Nachbau gegen
   MoveIt-Bahnen), aber nicht auf einem Humble-Rechner mit move_group
   durchgefahren.
8. **COPP-Variante:** Pfad im Gelenkraum wie TOTG, keine Kollisionsprüfung,
   keine kartesischen Grenzen, Punktmasse statt Dynamik (ThermalEnergy und
   TotalVariationTorque wirken auf die normierte Achsbeschleunigung). Die
   Grenzen gelten an den Stützstellen; dazwischen nach der Verfeinerung
   ≤ 0,5 % darüber, sonst gemeldet. Der Ruck folgt dem Beschleunigungs-
   Override. TOPP3-LP kann nahe den Halten unbrauchbare Profile liefern; sie
   werden abgelehnt.
9. **An ROS 2:** gegen einen echten Controller nicht erprobt (getestet mit
   einem Aktionsserver in `test_ros_uebergabe.py`).

### 9.1 Behoben in Fassung 2.3

| Punkt | Änderung | Module (Stand) |
|---|---|---|
| Lage-Zweig der Nutzlast passte nicht zu `RosBridge` | `Folge.nutzlast` lehnt eine Lage ohne Achswerte ab (`tcp`-Parameter entfällt); `_send_sequence` nimmt nur Achsziele und meldet einen Posten ohne `goal` als Fehler | `sequenz`, `ros_bruecke` (2) |
| Karte BEWEGUNG zeigte andere Werte als wirksam | Abgleich direkt nach dem Fensteraufbau, Vorgaben aus `CARTESIAN_FIELDS`, Jerk entfernt, Überschrift „(Neustart noetig)“; die Verzögerung folgt weiter der Beschleunigung, jetzt mit Meldung | `urdf_gui` |
| `bahn_viewer4.py` in der Exportmeldung | `BAHN_VIEWER = "bahn_viewer3.py"` in `einstellungen`, Meldung mit vollem Pfad | `einstellungen`, `totg_prozess` (2) |
| Veralteter Kopfkommentar | Abschnitt 2.2 berichtigt, Abschnitt 2.3 ergänzt | `urdf_gui` |
| Felder ohne Wirkung im Reiter „Fahrt“ | `goal_position_tol`, `max_step`, `jump_threshold` entfernt; `goal_orientation_tol` heißt „Zieltoleranz Achsen“ | `moveit_konfig` (2) |
| Absolute Pfade | Pfade relativ zum Modulordner, Umgebungsvariablen; Beschreibungen der Launch-Argumente | `einstellungen` (2), `display_launch4.py` |
| Aufräumbedarf | `.gitignore`; `Zone.Identifier`, `--wrapper` gelöscht; `__pycache__` aus dem Index; Archiv und alte Arbeitsdateien nach `archiv/` | – |

### 9.2 Neu in Fassung 2.4

| Punkt | Änderung | Module (Stand) |
|---|---|---|
| Nur unter Jazzy lauffähig | Distribution und MoveIt-Form werden erkannt und in der Fußzeile angezeigt | `ros_fassung` (1), `urdf_gui` |
| Parameterdatei nur in Jazzy-Form | Humble-Form (MoveIt 2.5) dazu; Jazzy-Form zeichengleich | `moveit_konfig` (3) |
| TOTG unter Humble nicht verfügbar (`moveit_py` 2.5.10 ohne TOTG) | Nachbau von MoveIt 2.12.4, abgeglichen an sechs MoveIt-Bahnen | `totg_nachbau` (1), `totg_rechner` |
| Pilz-Patch nur für 2.12.4 | zweiter Regelsatz für Pilz 2.5.x, gewählt nach `package.xml` | `patch_pilz_sampling_time_1.py` |
| Hinweis auf `ros-jazzy-moveit-py` fest im Text | Paketname aus der erkannten Distribution | `totg_rechner`, `intrinsic_lin_rechner` |

### 9.3 Neu in Fassung 2.5

| Punkt | Änderung | Module (Stand) |
|---|---|---|
| Kein Verfahren mit Ruckgrenze | COPP mit TOPP3-SOCP, TOPP3-LP und COPP3-SOCP aus der Crate `copp` 0.2.2 | `copp_folge` (1), `copp_rechner` (1), `copp_wrapper` (1), `urdf_gui` |
| Geplante Bahnen blieben in der Oberfläche | „An ROS 2“: JointTrajectory, FollowJointTrajectory, DisplayTrajectory | `bahn_uebergabe` (1), `ros_bruecke` (3), `display2.rviz` |
| COPP nur mit Oberfläche | `copp_bahn.py`: planen, CSV, an ROS 2, Abspielen über `/joint_states` | `copp_bahn.py` |
| CSV-Export kappte lange Folgen still | Recorder so groß wie die Folge | `urdf_gui` |
| Wrapper-Pfad nur für Intrinsic im Launch | Argument `copp_wrapper` → `COPP_WRAPPER` | `display_launch4.py` |

## Anhang A · Konfigurationsreferenz {.unnumbered}

Konstanten, die man beim Einrichten oder Experimentieren anfasst. Geändert wird
immer im genannten Modul (siehe 7.1).

| Modul | Konstante | Standard | Bedeutung |
|---|---|---|---|
| `einstellungen` | `URDF_PATH` | `bmKinematic.urdf` neben dem Modul (`$URDF_GUI_URDF`) | URDF ohne Startargument |
| | `BACKUP_DIR` | `URDF_Speicher/` neben dem Modul (`$URDF_GUI_SICHERUNG`) | Sicherungen (absolut oder relativ zur URDF) |
| | `BAHN_DIR` | `TCP_Fahrten/` neben dem Modul (`$URDF_GUI_BAHNEN`) | Vorschlagsordner CSV |
| | `BAHN_VIEWER` | `bahn_viewer3.py` | Bahnansicht, die nach dem Export genannt wird |
| | `TF_RATE_HZ` | 30 | TF-Takt |
| | `FOOTER_TICK_MS` | 50 | Fußzeilentakt |
| | `MAX_LOG_LINES`, `MAX_HISTORY` | 600, 25 | Meldungszeilen, Rückgängig-Tiefe |
| | `SLIDER_REFRESH_MS`, `SLIDER_STEPS` | 60, 1000 | Tabellen-Neubau beim Ziehen, Slider-Stufen |
| | `FREE_ROTATION_DEG`, `FREE_TRAVEL_M` | 180, 1.0 | Slider-Spanne ohne URDF-Anschlag |
| | `RECORD_RATE_HZ` | 25 | Takt des Recorders |
| | `RECORD_MIN_DIST_M`, `RECORD_MIN_ANGLE_DEG`, `RECORD_MIN_JOINT_DEG` | 0.0005, 0.5, 0.5 | Stillstandsfilter |
| | `RECORD_MAX_POINTS` | 20000 | Puffergröße (≈ 13 min) |
| `bahn` | `IPO_TICK_MS` | 20 | Interpolationstakt |
| | `BRAKE_TIME_S` | 0.40 | Bremsrampe |
| | `HOLD_WATCH_MS` | 100 | Watchdog Halte-Taster |
| | `JOB_RATE_HZ`, `SPIN_ERROR_LIMIT`, `TF_STALL_MS` | 20, 20, 1000 | Executor, Fehlergrenze, TF-Watchdog |
| | `IK_TIMEOUT_MARGIN_S` | 5.0 | Zuschlag auf den IK-Timeout |
| | `JOG_STEP_M`, `JOG_STEP_DEG` | 0.01, 0.1 | Jog-Schritt je Klick |
| | `JOG_VEL_M_S`, `JOG_VEL_DEG_S` | 0.02, 0.2 | Jog-Geschwindigkeit beim Halten |
| | `JOG_HOLD_DELAY_MS`, `JOG_MAX_DT_S`, `JOG_TICK_MS` | 300, 0.25, 50 | Jog-Zeiten |
| | `JOG_WARN_SHARE`, `JOG_CLEAR_SHARE` | 0.75, 0.65 | Hysterese Achsauslastung |
| | `FOLGE_START_TOL` | 1e-4 rad | Startprüfung Folge |
| `moveit_konfig` | `MOVEIT_GROUP` | `manipulator` | Planning Group |
| | `MOVEIT_WAIT_S`, `PLAN_TIMEOUT_MARGIN_S` | 25, 10 | Hochlauf, Zuschlag auf den Planungs-Timeout |
| | `ACC_FROM_VEL`, `JERK_FROM_ACC`, `DEFAULT_JOINT_VELOCITY` | 2, 10, 1.0 | Ableitung fehlender Joint Limits |
| | `PLAN_FIELDS` | 100 %, 100 %, 5 s, 1, 0.1°, 0 m | je Auftrag (Teil II, Abschnitt 5.1) |
| | `CARTESIAN_FIELDS` | 1.0 m/s, 2.25, −5.0 m/s², 1.57 rad/s | Cartesian Limits (Pilz) |
| | `PLANNER_FIELDS` | `sampling_time` 0.1 s (1e-4 … 1) | nur mit Pilz-Patch |
| | `KINEMATICS_FIELDS`, `KDL_FIELDS` | 0.05 s, 0.005 rad; 500, 1e-5, 1.0 | IK-Solver |
| `sequenz` | `ACHSZIEL_KENNUNG`, `FRIST_ZUSCHLAG_S`, `ORT_GLEICH_M` | `J`, 5 s, 1e-9 m | Punktliste |
| `totg_folge` | `PATH_TOLERANCE_STANDARD`, `RESAMPLE_DT_STANDARD`, `MIN_ANGLE_CHANGE` | 0.1, 0.01 s, 0.001 | TOTG |
| | `FRIST_S`, `UMKEHR_TOLERANZ` | 90 s, 1e-5 | Timeout, Umkehrerkennung |
| `intrinsic_folge` | `WRAPPER_STANDARD` | `~/intrinsic-core/bazel-bin/…` | Wrapper ohne Umgebungsvariable |
| | `AST_FOLGEN`, `UEBERSCHLEIFEN_RAD` | `True`, 0.2 | IK-Ast folgen, Überschleifen im Joint Space |
| | `RUNDUNG_ROT_STANDARD`, `RUNDUNG_TRANS_OHNE_RADIUS` | 0.1 rad, 0.001 m | Verrundung |
| | `GELENK_ABTASTUNG_STANDARD` | 0.05 rad | Resampling im Joint Space |
| | `TCP_V_MIN/MAX`, `TCP_A_MIN/MAX` | 1e-4…10 m/s, 1e-3…100 m/s² | Eingabegrenzen v_bahn, a_bahn |
| | `FRIST_S` | 300 s | Timeout des Rechners |
| `intrinsic_lin_rechner` | `IK_TOLERANZ_M`, `IK_TOLERANZ_RAD` | 1e-3, 1e-2 | FK-Prüfung der IK |
| | `MAX_IK_SPRUNG_RAD`, `START_TOLERANZ_RAD`, `ZIEL_TOLERANZ_RAD` | π/4, 1e-3, 1e-3 | Prüfungen nach Intrinsic |
| | `STANDARD` | 0.002 m, 0.005 rad, 0.05 rad, 0.2 rad | Abtastung/Überschleifen wie Intrinsic |
| `copp_folge` | `WRAPPER_STANDARD` | `copp_wrapper/bin/copp_wrapper` | Wrapper ohne `COPP_WRAPPER` |
| | `LOESER_STANDARD`, `ITERATIONEN` | TOPP3-SOCP, 3 | Löser, Lösungen je Abschnitt |
| | `STUETZABSTAND_STANDARD` (`_MIN`, `_MAX`) | 0.005 rad (1e-4, 0.5) | Abstand der Stützstellen |
| | `STUETZSTELLEN_MIN`, `STUETZSTELLEN_MAX` | 51, 2001 | Stützstellen je Abschnitt |
| | `ENERGIE_STANDARD`, `RUCKVARIATION_STANDARD`, `GEWICHT_MAX` | 0.1, 0, 1000 | COPP3-Gewichte |
| | `FRIST_S` | 300 s | Timeout des Rechners |
| `copp_rechner` | `WRAPPER_FRIST_S` | 600 s | Timeout des Wrappers bei Aufruf von Hand |
| `bahn_uebergabe` | `THEMA_STANDARD`, `AKTION_STANDARD`, `ANZEIGE_THEMA` | `/urdf_gui/geplante_bahn`, `/joint_trajectory_controller/follow_joint_trajectory`, `/display_planned_path` | An ROS 2 |
| | `ABSPIEL_HZ`, `AKTION_WARTEN_S`, `AKTION_ZUSCHLAG_S` | 50, 5 s, 30 s | Kommandozeile |
| `ros_bruecke` | `AKTION_SUCHEN_S` | 5 s | GUI: Suche nach dem Aktionsserver |
| `copp_wrapper` (Rust) | `PRUEF_TOLERANZ`, `HINWEIS_SCHWELLE` | 1e-9, 1e-6 | Grenzprüfung |
| | `STILLSTAND_MAX`, `A_LIN_UNTERGRENZE` | 1, 1e-10 | wie die Crate |
| | `PRUEF_ANTEILE`, `TEILUNG_MAX`, `ITERATIONEN_VERFEINERT`, `PLAUSIBEL_MAX` | 8, 16, 2, 100 | adaptive Verfeinerung |
| `anzeige` | `ENTARTUNG_WARNUNG_DEG` | 1.0 | Warnung Winkelsingularität |
| `konvention` | `STANDARD` | `ZYX` | voreingestellte Drehkonvention |
| `bahn_viewer3` | `FAST_MAX_POINTS`, `POINT_BUDGET`, `SPEED_BUCKETS` | 1500, 4000, 24 | Zeichenaufwand |
