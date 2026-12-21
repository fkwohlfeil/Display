# URDF-GUI für Bahnplanung

Projekt auf GitHub: <https://github.com/fkwohlfeil/Display>

> **GUI 2.6:** Fenster „Echter Roboter“ (Roboter-IP, `ur_robot_driver`,
> ros2_control-Controller, vier Stufen bis zur Fahrt, STOPP, Soll/Ist-CSV),
> Fenster „Sensoren...“ mit CSV-Aufzeichnung und ein ROS-2-Knoten für das
> Tinkerforge IMU Brick 2.0. Die Dokumentation ist dafür noch nicht
> nachgezogen; Inbetriebnahme, Sicherungen und Testergebnisse stehen in
> [docs/Notizen_ros_control_Anbindung.md](docs/Notizen_ros_control_Anbindung.md).
> Ohne Roboter ausprobieren: `python3 roboter_gegenstelle.py`.

Tkinter-Oberfläche für ROS 2 (Humble und Jazzy) und MoveIt: URDF laden und
bearbeiten, Achsen vorgeben, Vorwärtskinematik rechnen, TF senden, Punktfolgen
planen, abfahren und als CSV aufzeichnen.

Für Punktfolgen stehen vier Verfahren nebeneinander, damit man sie vergleichen kann:

| Verfahren | Rechnung | Ort |
|---|---|---|
| **Pilz** | `MotionSequenceRequest` an move_group (mit Überschleifen) | `ros_bruecke.py` |
| **TOTG** | MoveIt `TimeOptimalTrajectoryGeneration` über moveit_py; unter Humble der Nachbau `totg_nachbau.py` (siehe [Humble und Jazzy](#humble-und-jazzy)) | Kindprozess `totg_rechner.py` |
| **Intrinsic** | kartesisch linear (LIN) mit Kurve und TOPP-RA aus Intrinsic Core, IK/FK aus MoveIt | Kindprozess `intrinsic_lin_rechner.py` |
| **COPP** | TOPP3-SOCP, TOPP3-LP oder COPP3-SOCP aus der Crate [copp 0.2.2](https://docs.rs/crate/copp/0.2.2) (Rust): mit **Ruckgrenze** je Achse, Gelenkraum wie TOTG, Ecken mit C3-stetigem Bogen | Kindprozess `copp_rechner.py` → `copp_wrapper` |

Jede geplante Folge lässt sich als CSV speichern und **an ROS 2 weitergeben**:
als `trajectory_msgs/JointTrajectory`, als `FollowJointTrajectory`-Ziel an einen
Controller und als `moveit_msgs/DisplayTrajectory` an RViz (Taste
„An ROS 2...“ im Folgenfenster); über `/joint_states` fährt „Folge fahren“.
Ohne Oberfläche plant [copp_bahn.py](copp_bahn.py) einen Auftrag mit COPP,
schreibt die CSV und gibt die Bahn auf denselben Wegen weiter – auch durch
Abspielen über `/joint_states`.

Aufgezeichnete Bahnen sieht man sich mit dem eigenständigen `bahn_viewer3.py`
an. Er braucht weder ROS noch die URDF.

## Voraussetzungen

- ROS 2 **Humble** (Ubuntu 22.04) oder **Jazzy** (Ubuntu 24.04) mit MoveIt,
  `moveit_py` und RViz2:
  `sudo apt install ros-humble-moveit-py` bzw. `sudo apt install ros-jazzy-moveit-py`.
  Welche Distribution läuft, erkennt die GUI selbst und zeigt sie in der
  Fußzeile an (siehe [Humble und Jazzy](#humble-und-jazzy))
- Python 3.10 (Humble) bzw. 3.12 (Jazzy) mit `tkinter` und `PyYAML`
- Für Intrinsic: der `intrinsic_toppra_wrapper`. Er liegt fertig gebaut in
  [intrinsic_toppra_wrapper/bin/](intrinsic_toppra_wrapper/bin/) und wird über
  `INTRINSIC_WRAPPER` eingebunden (`docs/Bedienerdokumentation.md`, Abschnitt 2.5).
  Braucht einen Prozessor mit AVX2 und glibc ab 2.29 – also Ubuntu 22.04 oder
  24.04. Selbst bauen mit Bazel nur nach Änderungen am Wrapper (ebenda, Anhang B)
- Für COPP: der `copp_wrapper` (Rust, Crate `copp` 0.2.2). Er liegt fertig
  gebaut in [copp_wrapper/bin/](copp_wrapper/bin/) und wird über
  `COPP_WRAPPER` umgelenkt. Braucht glibc ab 2.34 (Ubuntu 22.04 und 24.04),
  kein moveit_py. Die Ruckgrenzen kommen aus der Parameterdatei von
  move_group (Achsgrenzen, Feld `jerk`). Selbst bauen mit `cargo` nur nach
  Änderungen am Wrapper (`docs/Bedienerdokumentation.md`, Anhang C)
- Optional für die einstellbare Pilz-Abtastzeit: MoveIt-Overlay mit
  [patch_pilz_sampling_time_1.py](patch_pilz_sampling_time_1.py) (Abschnitt 2.4 ebenda);
  der Patch kennt Pilz 2.12.4 (Jazzy) und 2.5.x (Humble)

URDF (`bmKinematic.urdf`), Sicherungen (`URDF_Speicher/`) und Aufzeichnungen
(`TCP_Fahrten/`) liegen standardmäßig neben den Skripten. Umlenken lassen sie
sich über Umgebungsvariablen (siehe unten), ohne
[einstellungen.py](einstellungen.py) zu ändern. Alle weiteren Stellschrauben
stehen unter [Einstellbare Werte](#einstellbare-werte).

## Herunterladen

Direkt in Ubuntu/WSL klonen, nicht unter Windows (sonst entstehen
`Zone.Identifier`-Dateien und der Wrapper verliert sein Ausführrecht):

```bash
cd ~
git clone https://github.com/fkwohlfeil/Display.git     # legt ~/Display an
cd ~/Display && git pull                                 # später aktualisieren
```

Ohne Git geht es über das Archiv (dann kein `git pull`). Der Ordner heißt
darin `Display-main` und wird umbenannt:

```bash
cd ~
curl -L https://github.com/fkwohlfeil/Display/archive/refs/heads/main.tar.gz | tar xz
mv Display-main Display
```

Weitere Wege (ZIP im Browser, nur ein Ordner) stehen in
`docs/Bedienerdokumentation.md`, Abschnitt 2.3.

## Starten

```bash
source /opt/ros/humble/setup.bash                    # bzw. /opt/ros/jazzy/setup.bash
cd ~/Display

ros2 launch display_launch4.py                       # GUI + RViz2
ros2 launch display_launch4.py urdf:=/pfad/robot.urdf
ros2 launch display_launch4.py rviz:=false           # nur die GUI
ros2 launch display_launch4.py software_gl:=false    # native GPU; nicht unter WSL
ros2 launch display_launch4.py intrinsic_wrapper:=/pfad/zum/intrinsic_toppra_wrapper
ros2 launch display_launch4.py copp_wrapper:=/pfad/zum/copp_wrapper
```

Das Launch-Skript wird nicht als Package installiert. Es liegt neben der GUI
und löst alle Pfade relativ zu sich selbst auf. Die Wrapper reicht es als
Umgebungsvariablen `INTRINSIC_WRAPPER` und `COPP_WRAPPER` an die GUI weiter.
Wird das GUI-Fenster geschlossen, fährt das ganze Launch herunter.

COPP ohne Oberfläche, mit dem Auftrag, den die GUI für jede TOTG- oder
COPP-Folge unter `/tmp/urdf_gui_totg_*/auftrag.json` ablegt:

```bash
python3 copp_bahn.py --pruefen                          # Wrapper, Rechner, ROS
python3 copp_bahn.py planen /tmp/urdf_gui_totg_XXXX/auftrag.json --loeser COPP3-SOCP --w-energie 0.3
python3 copp_bahn.py planen AUFTRAG.json --ros thema,anzeige    # danach an ROS 2
python3 copp_bahn.py senden TCP_Fahrten/plan_copp_....csv --ros aktion \
        --aktion /joint_trajectory_controller/follow_joint_trajectory
python3 copp_bahn.py senden TCP_Fahrten/plan_totg_....csv --ros gelenke --tempo 0.5
```

`planen` schreibt nach `TCP_Fahrten/plan_copp_<loeser>_<zeit>.csv` (oder
`--csv`), im Format des Exports der GUI. Wege für `--ros`: `thema`
(JointTrajectory), `aktion` (FollowJointTrajectory), `anzeige`
(DisplayTrajectory) und `gelenke` (Abspielen über `/joint_states`, nicht neben
laufender GUI). Für `--ros` vorher `setup.bash` sourcen.

Den Bahn-Viewer startet man ohne ROS:

```bash
python3 bahn_viewer3.py TCP_Fahrten/bahn_20260915_084009.csv
python3 bahn_viewer3.py --pruefen TCP_Fahrten/*.csv   # nur einlesen, kein Fenster
```

## Humble und Jazzy

Die GUI läuft unter beiden Distributionen. Welche gerade läuft, erkennt
[ros_fassung.py](ros_fassung.py) beim Start aus der Umgebung, die
`setup.bash` hinterlässt. Die Fußzeile zeigt sie an (`ROS 2 Humble` bzw.
`ROS 2 Jazzy`), das Protokoll nennt sie samt MoveIt-Fassung. Zu wählen gibt es
nichts: Was sich ändert, folgt aus dem geladenen MoveIt (moveit_core vor 2.9:
Humble-Form, ab 2.9: Jazzy-Form).

| | Jazzy (MoveIt 2.12) | Humble (MoveIt 2.5) |
|---|---|---|
| Parameterdatei von move_group | `planning_plugins` (Liste), `request_adapters` und `response_adapters` als Listen | `planning_plugin` (Text), `request_adapters` als ein Text, Adapter `default_planner_request_adapters/…`; die Jazzy-Form ist zeichengleich geblieben |
| TOTG | MoveIt über moveit_py | moveit_py 2.5.10 kennt kein TOTG; es rechnet [totg_nachbau.py](totg_nachbau.py), ein Nachbau von MoveIt 2.12.4 in Python |
| Intrinsic (IK/FK) | moveit_py | moveit_py, unverändert |
| COPP | `copp_wrapper` (Rust), kein moveit_py | gleich |
| An ROS 2 | JointTrajectory, FollowJointTrajectory, DisplayTrajectory | gleich |
| Pilz-Verzögerung (`dec`) | wirkt | wird von Pilz 2.5 nicht gelesen; gebremst wird mit der Beschleunigungsgrenze (Hinweis im Protokoll) |
| „Bahn auf Kollisionen prüfen“ aus | beide Adapter entfallen | move_group prüft fest; „aus“ gibt alle Linkpaare in der SRDF frei |

Der TOTG-Nachbau ist an den TOTG-Bahnen in `TCP_Fahrten/` abgeglichen, die
MoveIt 2.12.4 selbst gerechnet hat: sechs Bahnen, Genauhalt und verschliffen,
stimmen Punkt für Punkt auf etwa 1e‑5 Grad und 1e‑4 s
([test_totg_nachbau_csv.py](test_totg_nachbau_csv.py)). Bericht und CSV nennen
unter `moveit_version`, womit gerechnet wurde, z. B.
`2.12.4 nachgebaut (Python), geladen 2.5.10`.

## Einstellbare Werte

Die Werte sind nach Ort geordnet. Zuerst kommen die, die sich ohne
Codeänderung setzen lassen.

> **Bevor du eine Konstante änderst:**
> - Ändere sie in dem Modul, das sie definiert. `urdf_gui.py` hält nur eine
>   Kopie der Bindung, eine Änderung dort wirkt nicht in den anderen Modulen.
> - In den Basismodulen (`einstellungen`, `bahn`, `moveit_konfig` …) gehört zu
>   einer Änderung auch ein neuer `STAND` im Modul und in `MODUL_STAENDE` in
>   `urdf_gui.py`. Sonst lässt sich eine Messreihe nicht mehr eindeutig einer
>   Fassung zuordnen.
> - Einige Grenzen spiegeln Vorgaben von MoveIt, Pilz-Patch oder Intrinsic
>   Core. Sie sind unten mit *(gespiegelt)* markiert. Bei Abweichung gilt das
>   Original, die Kopie dient nur der früheren Rückmeldung.

### 1. Beim Start

**Launch-Argumente** (`display_launch4.py`)

| Argument | Standard | Bedeutung |
|---|---|---|
| `urdf` | `bmKinematic.urdf` neben dem Skript | geladenes Robotermodell |
| `rviz` | `true` | RViz2 mitstarten |
| `rviz_config` | `display2.rviz` | RViz-Konfiguration |
| `software_gl` | `true` | setzt `LIBGL_ALWAYS_SOFTWARE=1`; unter WSL nötig, auf nativer GPU `false` |
| `intrinsic_wrapper` | `$INTRINSIC_WRAPPER` oder `~/intrinsic-core/bazel-bin/intrinsic_toppra_wrapper/intrinsic_toppra_wrapper` | Pfad zum gebauten Wrapper |
| `copp_wrapper` | `$COPP_WRAPPER` oder `copp_wrapper/bin/copp_wrapper` neben dem Skript | Pfad zum gebauten COPP-Wrapper |

**Umgebungsvariablen**

| Variable | Wirkung |
|---|---|
| `INTRINSIC_WRAPPER` | Pfad zum Wrapper. Hat Vorrang vor `WRAPPER_STANDARD` in `intrinsic_folge.py` |
| `COPP_WRAPPER` | Pfad zum COPP-Wrapper. Hat Vorrang vor `WRAPPER_STANDARD` in `copp_folge.py` |
| `LIBGL_ALWAYS_SOFTWARE` | Software-Rendering für RViz (setzt das Launch über `software_gl`) |
| `URDF_GUI_URDF` | URDF, wenn beim Start keine angegeben ist (Standard `bmKinematic.urdf` neben den Skripten) |
| `URDF_GUI_SICHERUNG` | Ablage für Sicherungen der URDF (Standard `URDF_Speicher/`) |
| `URDF_GUI_BAHNEN` | Ablage für CSV-Bahnen (Standard `TCP_Fahrten/`) |

**Aufruf ohne Launch:** `python3 urdf_gui.py [URDF]`. Ohne Argument gilt
`URDF_PATH` aus `einstellungen.py`.

### 2. In der Oberfläche

Diese Werte setzt man in der GUI. Die Tabellen nennen die Voreinstellung,
die im Code steht.

**Fenster „Bewegungsparameter“, Planung je Auftrag** (`moveit_konfig.PLAN_FIELDS`, ohne Neustart von move_group)

| Feld | Einheit | Standard |
|---|---|---|
| `velocity_scaling`: Override Geschwindigkeit | % | 100 |
| `acceleration_scaling`: Override Beschleunigung | % | 100 |
| `planning_time`: Planungszeit | s | 5.0 |
| `planning_attempts`: Versuche | – | 1 |
| `goal_orientation_tol`: Zieltoleranz Achsen | deg | 0.1 |
| `blend_radius`: Überschleifradius (Anfangswert der Punktliste) | m | 0.0 |

Die beiden Overrides stehen zusätzlich im Fenster „Fahren“. Seit 2.3 fehlen
`goal_position_tol`, `max_step` und `jump_threshold`: sie gingen in keinen
Auftrag ein.

**Hauptfenster, Karte „BEWEGUNG“**: Bahngeschwindigkeit und
Bahnbeschleunigung, dieselben Werte wie `max_trans_vel` und `max_trans_acc`
unten (Neustart nötig). Die Bahnverzögerung folgt beim Übernehmen der
Beschleunigung; das Meldungsfenster sagt es.

**Fenster „Bewegungsparameter“, Einrichtung** (diese Werte gehen in die MoveIt-Parameterdatei)

| Gruppe | Feld | Einheit | Standard |
|---|---|---|---|
| Achsgrenzen je Gelenk (`LIMIT_FIELDS`) | `velocity`, `acceleration`, `deceleration`, `jerk` | rad/s … rad/s³ | leer = Grenze aus |
| Kartesisch, Pilz (`CARTESIAN_FIELDS`) | `max_trans_vel` | m/s | 1.000 |
| | `max_trans_acc` | m/s² | 2.250 |
| | `max_trans_dec` | m/s² | −5.000 |
| | `max_rot_vel` | rad/s | 1.570 |
| Planer, Pilz (`PLANNER_FIELDS`) | `sampling_time` (wirkt nur mit `patch_pilz_sampling_time_1.py`) | s | 0.100 (gültig 1e‑4 … 1.0, *gespiegelt*) |
| Kinematik (`KINEMATICS_FIELDS`) | Solver: KDL, TRAC‑IK oder LMA | – | KDL |
| | `kinematics_solver_timeout` | s | 0.050 |
| | `kinematics_solver_search_resolution` | rad | 0.005 |
| nur KDL (`KDL_FIELDS`) | `max_solver_iterations` (Ganzzahl!) | – | 500 |
| | `epsilon` | – | 1e‑5 |
| | `orientation_vs_position` | – | 1.0 |
| | `position_only_ik` | – | aus |

Fehlen Beschleunigung oder Ruck in der URDF, leitet `moveit_konfig.py` sie ab:
Beschleunigung = `ACC_FROM_VEL` (2.0) × Geschwindigkeit, Ruck =
`JERK_FROM_ACC` (10.0) × Beschleunigung. Fehlt auch die Geschwindigkeit,
gilt `DEFAULT_JOINT_VELOCITY` (1.0 rad/s bzw. m/s).

**Fenster „Punktfolge“, Felder je Verfahren**

| Feld | Einheit | Verfahren | Standard | Gültig |
|---|---|---|---|---|
| `path_tolerance` | rad | TOTG, COPP | 0.1 | > 0 … 10 |
| `resample_dt` | s | TOTG, Intrinsic, COPP | 0.01 | 1e‑4 … 1.0 |
| `rundung_rot` | rad | Intrinsic | 0.1 | 1e‑6 … π |
| `gelenk_abtastung` | rad | Intrinsic | 0.05 | 1e‑4 … 1.0 |
| `ueberschleifen` | rad | Intrinsic | 0.2 | 1e‑5 … π |
| `v_bahn` (TCP-Geschwindigkeit) | m/s | Intrinsic | leer = keine Grenze | 1e‑4 … 10 |
| `a_bahn` (TCP-Beschleunigung) | m/s² | Intrinsic | leer = keine Grenze | 1e‑3 … 100 |
| `COPP Loeser` | – | COPP | TOPP3-SOCP | TOPP3-SOCP, TOPP3-LP, COPP3-SOCP |
| `stuetzabstand` | rad | COPP | 0.005 | 1e‑4 … 0.5 (je Abschnitt 51 … 2001 Stützstellen) |
| `w_energie` | – | COPP3-SOCP | 0.1 | 0 … 1000 |
| `w_ruckvar` | – | COPP3-SOCP | 0 | 0 … 1000 |

Bei COPP ist `path_tolerance` wie bei TOTG die größte Abweichung des
Überschleifbogens vom Achsziel im Gelenkraum. Die Ruckgrenzen kommen aus
dem Feld `jerk` der Achsgrenzen (Parameterdatei, Standard 10 × Beschleunigung)
und werden wie die Beschleunigung mit dem Override skaliert. COPP3 wägt
Fahrzeit (Gewicht 1) gegen `w_energie` · Energie (Integral der quadrierten,
mit der Beschleunigungsgrenze normierten Achsbeschleunigung) und
`w_ruckvar` · Momentvariation ab; 0 und 0 heißt zeitoptimal.

**Fenster „An ROS 2“** (Taste im Folgenfenster, für jede geplante Folge)

| Weg | Standard | Bedeutung |
|---|---|---|
| JointTrajectory auf Thema | an, `/urdf_gui/geplante_bahn` | RELIABLE, TRANSIENT_LOCAL, Tiefe 1 |
| FollowJointTrajectory an Aktion | aus, `/joint_trajectory_controller/follow_joint_trajectory` | Ziel an einen Controller; Ergebnis im Bericht |
| DisplayTrajectory für RViz | an, `/display_planned_path` | Anzeige „Trajectory“ in RViz (in `display2.rviz` vorhanden, zum Einschalten) |

Der translatorische Verrundungsradius für Intrinsic ist der `radius` der
Punktliste. Für die ganze Kurve gilt ein einziger Wert über null.

**Punktliste: modale Felder** (`sequenz.MODAL_START`). Diese Werte gelten, bis
eine Zeile sie überschreibt.

| Feld | Standard |
|---|---|
| `fahrart` | PTP (Pilz: PTP, LIN, CIRC; Intrinsic: LIN, PTP) |
| `tempo` | 10 % |
| `beschleunigung` | 10 % |
| `radius` | 0.0 m (Genauhalt) |

Achsziele beginnen mit `J`. Für sie gilt fest PTP mit Radius 0.

### 3. Im Code

#### `einstellungen.py`: Einrichtung

| Konstante | Standard | Bedeutung |
|---|---|---|
| `URDF_PATH` | `bmKinematic.urdf` neben dem Modul, oder `$URDF_GUI_URDF` | URDF, wenn beim Start keine angegeben ist |
| `BACKUP_DIR` | `URDF_Speicher/` neben dem Modul, oder `$URDF_GUI_SICHERUNG` | Ablage bearbeiteter URDF-Stände (absolut oder relativ zur URDF) |
| `BAHN_DIR` | `TCP_Fahrten/` neben dem Modul, oder `$URDF_GUI_BAHNEN` | Ziel der CSV-Aufzeichnungen |
| `BAHN_VIEWER` | `bahn_viewer3.py` | Bahnansicht, die die GUI nach einem Export nennt |
| `TF_RATE_HZ` | 30.0 | Takt der TF-Ausgabe |
| `FOOTER_TICK_MS` | 50 | Aktualisierung der Fußzeile |
| `MAX_LOG_LINES` | 600 | Zeilen im Meldungsfenster |
| `MAX_HISTORY` | 25 | Tiefe von Rückgängig |
| `SLIDER_REFRESH_MS` | 60 | Tabellen-Neubau beim Ziehen am Schieber (TF bekommt den Wert sofort) |
| `FREE_ROTATION_DEG` | 180.0 | Schieberspanne ohne URDF-Anschlag, Drehachse |
| `FREE_TRAVEL_M` | 1.0 | Schieberspanne ohne URDF-Anschlag, Schubachse |
| `SLIDER_STEPS` | 1000 | angestrebte Stufen je Schieber |
| `RECORD_RATE_HZ` | 25.0 | Takt des Bahnrekorders (`RECORD_TICK_MS` folgt daraus) |
| `RECORD_MIN_DIST_M` | 0.0005 | Mindestweg des TCP für einen neuen Punkt |
| `RECORD_MIN_ANGLE_DEG` | 0.5 | Mindestdrehung des TCP für einen neuen Punkt |
| `RECORD_MIN_JOINT_DEG` | 0.5 | Mindeständerung einer Achse für einen neuen Punkt |
| `RECORD_MAX_POINTS` | 20000 | Obergrenze im Speicher (≈ 13 min bei 25 Hz) |

#### `bahn.py`: Fahren, Bremsen, Joggen

| Konstante | Standard | Bedeutung |
|---|---|---|
| `IPO_TICK_MS` | 20 | Interpolationstakt der GUI (`IPO_DT` folgt daraus) |
| `BRAKE_TIME_S` | 0.40 | Rampe von voller Rate auf null beim Anhalten |
| `HOLD_WATCH_MS` | 100 | Wachhund am Halte-Taster |
| `JOB_RATE_HZ` | 20.0 | Executor-Thread prüft auf neue Aufträge |
| `SPIN_ERROR_LIMIT` | 20 | Ausnahmen im ROS-Takt, bevor er aufgibt |
| `TF_STALL_MS` | 1000.0 | Alter der letzten TF-Ausgabe, ab dem gewarnt wird |
| `IK_TIMEOUT_MARGIN_S` | 5.0 | Zuschlag auf die Zeitgrenze des IK-Solvers |
| `JOG_STEP_M` / `JOG_STEP_DEG` | 0.01 m / 0.1° | Schritt je Klick beim kartesischen Joggen |
| `JOG_VEL_M_S` / `JOG_VEL_DEG_S` | 0.02 m/s / 0.2 °/s | Geschwindigkeit beim Halten |
| `JOG_HOLD_DELAY_MS` | 300 | ab hier wird aus dem Klick ein Halten |
| `JOG_MAX_DT_S` | 0.25 | größter Zeitschritt beim Joggen |
| `JOG_TICK_MS` | 50 | Takt der Achs-Dauerfahrt |
| `JOG_WARN_SHARE` / `JOG_CLEAR_SHARE` | 0.75 / 0.65 | Hysterese der Warnung zur Achsauslastung |
| `FOLGE_START_TOL` | 1e‑4 rad | größte Abweichung zum ersten Stützpunkt, bei der eine Folge noch gefahren wird |

#### `moveit_konfig.py`: move_group

| Konstante | Standard | Bedeutung |
|---|---|---|
| `MOVEIT_GROUP` | `manipulator` | Planungsgruppe in der erzeugten SRDF |
| `MOVEIT_WAIT_S` | 25.0 | Wartezeit auf move_group, danach „keine Antwort“ |
| `PLAN_TIMEOUT_MARGIN_S` | 10.0 | Zuschlag auf die Planungszeit |
| `ACC_FROM_VEL`, `JERK_FROM_ACC`, `DEFAULT_JOINT_VELOCITY` | 2.0, 10.0, 1.0 | Ableitung fehlender Achsgrenzen (siehe oben) |
| `SAMPLING_TIME_MIN` / `_MAX` | 1e‑4 / 1.0 s | Grenzen der Pilz-Abtastzeit *(gespiegelt)* |

Die Voreinstellungen der Felder aus Abschnitt 2 stehen ebenfalls hier, als
4. Spalte von `PLAN_FIELDS`, `CARTESIAN_FIELDS`, `PLANNER_FIELDS`,
`KINEMATICS_FIELDS` und `KDL_FIELDS`.

#### `sequenz.py`: Punktfolge (Pilz)

| Konstante | Standard | Bedeutung |
|---|---|---|
| `MODAL_START` | PTP, 10 %, 10 %, 0 m | Voreinstellung der modalen Felder |
| `ACHSZIEL_KENNUNG` | `J` | Kennung eines Achsziels am Zeilenanfang |
| `FRIST_ZUSCHLAG_S` | 5.0 | Zuschlag auf die Summe der Planungszeiten |
| `ORT_GLEICH_M` | 1e‑9 | ab hier gelten zwei Punkte als derselbe Ort |

#### `totg_folge.py`: TOTG

| Konstante | Standard | Bedeutung |
|---|---|---|
| `PATH_TOLERANCE_STANDARD` | 0.1 | Voreinstellung `path_tolerance` (wie MoveIt) |
| `RESAMPLE_DT_STANDARD` | 0.01 s | Voreinstellung `resample_dt` (MoveIt: 0.1) |
| `MIN_ANGLE_CHANGE` | 0.001 | Punkte mit kleinerer Änderung werden verworfen (wie MoveIt) |
| `PATH_TOLERANCE_MAX` | 10.0 | Eingabegrenze |
| `RESAMPLE_DT_MIN` / `_MAX` | 1e‑4 / 1.0 s | Eingabegrenzen |
| `FRIST_S` | 90.0 | Zeitlimit für `totg_rechner.py` |
| `UMKEHR_TOLERANZ` | 1e‑5 | ab hier gilt eine Ecke als Umkehr *(gespiegelt aus `Path::create`)* |

#### `intrinsic_folge.py`: Intrinsic, Seite der GUI

| Konstante | Standard | Bedeutung |
|---|---|---|
| `WRAPPER_STANDARD` | `~/intrinsic-core/bazel-bin/…/intrinsic_toppra_wrapper` | Wrapper, wenn `INTRINSIC_WRAPPER` nicht gesetzt ist |
| `AST_FOLGEN` | `True` | LIN-Kette endet auf anderem IK-Ast: weiterfahren statt abbrechen |
| `UEBERSCHLEIFEN_RAD` | 0.2 | Überschleifen im Gelenkraum (wie Intrinsic) |
| `RUNDUNG_ROT_STANDARD` | 0.1 rad | Voreinstellung `rundung_rot` |
| `RUNDUNG_TRANS_OHNE_RADIUS` | 0.001 m | translatorische Verrundung, wenn kein Radius > 0 in der Liste steht |
| `RUNDUNG_ROT_MIN` / `_MAX` | 1e‑6 / π | Eingabegrenzen |
| `GELENK_ABTASTUNG_STANDARD` | 0.05 rad | Voreinstellung `gelenk_abtastung` |
| `GELENK_ABTASTUNG_MIN` / `_MAX` | 1e‑4 / 1.0 | Eingabegrenzen |
| `UEBERSCHLEIFEN_MIN` / `_MAX` | 1e‑5 / π | Eingabegrenzen *(Minimum gespiegelt aus Intrinsic)* |
| `TCP_V_MIN` / `TCP_V_MAX` | 1e‑4 / 10 m/s | Eingabegrenzen `v_bahn` |
| `TCP_A_MIN` / `TCP_A_MAX` | 1e‑3 / 100 m/s² | Eingabegrenzen `a_bahn` |
| `FRIST_S` | 300.0 | Zeitlimit für `intrinsic_lin_rechner.py` |

#### `intrinsic_lin_rechner.py`: Intrinsic, Rechnung

| Konstante | Standard | Bedeutung |
|---|---|---|
| `STANDARD["abtastung_translation_m"]` | 0.002 | Abtastung der kartesischen Kurve, Lage *(wie Intrinsic)* |
| `STANDARD["abtastung_rotation_rad"]` | 0.005 | Abtastung der kartesischen Kurve, Drehung *(wie Intrinsic)* |
| `STANDARD["gelenk_abtastung_rad"]` | 0.05 | Neuabtastung im Gelenkraum *(wie Intrinsic)* |
| `STANDARD["ueberschleifen_rad"]` | 0.2 | Überschleifen bei TOPP-RA *(wie Intrinsic)* |
| `IK_TOLERANZ_M` / `IK_TOLERANZ_RAD` | 1e‑3 m / 1e‑2 rad | größte FK-Abweichung einer IK-Lösung von der Kurvenpose. Auch im Auftrag als `ik_toleranz_m` / `ik_toleranz_rad` setzbar |
| `MAX_IK_SPRUNG_RAD` | π/4 | größter Achssprung zwischen zwei IK-Lösungen *(gespiegelt)* |
| `START_TOLERANZ_RAD` | 1e‑3 | erste IK-Lösung gegen Startstellung *(gespiegelt)* |
| `ZIEL_TOLERANZ_RAD` | 1e‑3 | letzte IK-Lösung gegen Zielwegpunkt *(gespiegelt)* |
| `TCP_PRUEF_TOLERANZ` | 1e‑3 (relativ) | Überschreitung der TCP-Grenzen, ab der die Antwort einen Hinweis trägt |
| `FK_DIFFERENZ_RAD` | 1e‑4 | Schritt der zentralen Differenzen für die TCP-Ableitungen |
| `SINGULAER_RELATIV` | 1e‑6 | Schwelle für Singulärwerte (nur für Fehlermeldungen) |

#### `copp_folge.py`, `copp_rechner.py`: COPP

| Ort | Konstante | Standard | Bedeutung |
|---|---|---|---|
| `copp_folge.py` | `WRAPPER_STANDARD` | `copp_wrapper/bin/copp_wrapper` | Wrapper, wenn `COPP_WRAPPER` nicht gesetzt ist |
| `copp_folge.py` | `LOESER_STANDARD` | TOPP3-SOCP | Voreinstellung des Lösers |
| `copp_folge.py` | `STUETZABSTAND_STANDARD` | 0.005 rad | Voreinstellung `stuetzabstand` (Grenzen `_MIN`/`_MAX` 1e‑4 / 0.5) |
| `copp_folge.py` | `STUETZSTELLEN_MIN` / `_MAX` | 51 / 2001 | Stützstellen je Abschnitt |
| `copp_folge.py` | `ITERATIONEN` | 3 | Lösungen je Abschnitt, jede um die vorige linearisiert |
| `copp_folge.py` | `ENERGIE_STANDARD` / `RUCKVARIATION_STANDARD` | 0.1 / 0 | Voreinstellung der COPP3-Gewichte (`GEWICHT_MAX` 1000) |
| `copp_folge.py` | `FRIST_S` | 300.0 | Zeitlimit für `copp_rechner.py` |
| `copp_rechner.py` | `WRAPPER_FRIST_S` | 600.0 | Zeitlimit für den Wrapper bei Aufruf von Hand |
| `copp_wrapper/src/planung.rs` | `PRUEF_TOLERANZ` / `HINWEIS_SCHWELLE` | 1e‑9 / 1e‑6 (relativ) | Grenzprüfung: Verletzung zählen / Hinweis schreiben |
| `copp_wrapper/src/planung.rs` | `PRUEF_ANTEILE`, `TEILUNG_MAX`, `PLAUSIBEL_MAX` | 8 Punkte je Intervall, 16, 100 | Prüfung zwischen den Stützstellen, Teilung je Runde, Grenze für ein unbrauchbares Profil |
| Wrapper-Auftrag | `verfeinerung` `{runden, ziel_rel, max_stuetzstellen}` | 5, 0.005, 20001 | adaptive Verfeinerung (`copp_bahn.py --runden`, `--ziel-rel`) |
| Wrapper-Auftrag | `stuetzstellen.je_bogen` | 16 | Intervalle je Überschleifbogen im Startgitter |
| `copp_wrapper/src/bahn.rs` | `UMKEHR_SCHWELLE`, `MIN_STRECKE` | 1e‑6, 1e‑9 | Umkehr bzw. zusammenfallende Wegpunkte (Fehler) |

#### `bahn_uebergabe.py`, `ros_bruecke.py`: An ROS 2

| Ort | Konstante | Standard | Bedeutung |
|---|---|---|---|
| `bahn_uebergabe.py` | `THEMA_STANDARD` | `/urdf_gui/geplante_bahn` | Thema der JointTrajectory |
| `bahn_uebergabe.py` | `AKTION_STANDARD` | `/joint_trajectory_controller/follow_joint_trajectory` | FollowJointTrajectory-Aktion |
| `bahn_uebergabe.py` | `ANZEIGE_THEMA` / `SRDF_THEMA` | `/display_planned_path` / `/robot_description_semantic` | DisplayTrajectory und das SRDF dazu |
| `bahn_uebergabe.py` | `ABSPIEL_HZ` | 50 | Takt beim Abspielen über `/joint_states` (`copp_bahn.py`) |
| `bahn_uebergabe.py` | `AKTION_WARTEN_S` / `AKTION_ZUSCHLAG_S` | 5 / 30 s | `copp_bahn.py`: Suche nach dem Server / Wartezeit über die Bahndauer |
| `ros_bruecke.py` | `AKTION_SUCHEN_S` | 5 s | GUI: so lange wird der Aktionsserver gesucht |

#### `anzeige.py`, `stil.py`, `bahn_viewer3.py`: Darstellung

| Ort | Konstante | Standard | Bedeutung |
|---|---|---|---|
| `anzeige.py` | `ENTARTUNG_WARNUNG_DEG` | 1.0 | Abstand zur Winkelsingularität, ab dem die TCP-Zeile warnt |
| `konvention.py` | `STANDARD` | `ZYX` | voreingestellte Drehkonvention (ZYX, ZYZ, ZXZ) |
| `stil.py` | `BG`, `SURFACE`, `TEXT`, `ACCENT`, `COLOR_*`, `TINT_*`, `BG_*` … | – | Farbpalette der GUI |
| `stil.py` | `TREE_NODE_W`, `TREE_NODE_H`, `TREE_GAP_X`, `TREE_GAP_Y`, `TREE_MARGIN`, `TREE_GRAB` | 128, 24, 22, 36, 18, 12 px | Maße der Baumansicht |
| `bahn_viewer3.py` | `FAST_MAX_POINTS` | 1500 | Punkte beim Ziehen (vereinfachte Darstellung) |
| `bahn_viewer3.py` | `POINT_BUDGET` | 4000 | höchstens gezeichnete Punkte |
| `bahn_viewer3.py` | `SPEED_BUCKETS` | 24 | Farbstufen der Geschwindigkeitseinfärbung |
| `bahn_viewer3.py` | `VIEWS` | Iso, XY, XZ, YZ | Ansichten (Azimut, Elevation in Grad) |
| `bahn_viewer3.py` | Farben (`PATH`, `MARKER`, `TRACK_COLORS`, `ROOM_COLORS` …) | – | Farbpalette des Viewers |

Nicht aufgeführt sind Konstanten, die nur intern wirken: Zustandsnamen,
Feldlisten, Präfixe der Arbeitsordner und `STAND`-Nummern.

## Aufbau

```
display_launch4.py
 ├─ RViz2 (display2.rviz)
 └─ urdf_gui.py ── Oberfläche (UrdfViewer)
      │  Fenster: Fahren · Bewegungsparameter · Punktfolge · URDF bearbeiten · Frames und Werkzeuge
      │
      ├─ Basismodule (Abhängigkeit nur nach vorn, kein Zyklus)
      │    einstellungen → stil → matrix → anzeige → urdf_modell → kinematik
      │    → ros_fassung → moveit_konfig → bahn → totg_prozess → bahn_uebergabe
      │    → ros_bruecke
      │
      ├─ Reine Rechnung (kein Tk, kein ROS, kein NumPy)
      │    konvention, sequenz, totg_folge, intrinsic_folge, copp_folge, totg_nachbau
      │
      └─ Kindprozesse (je Auftrag einer, JSON rein und raus, gestartet über TotgProzess)
           totg_rechner.py
           intrinsic_lin_rechner.py ──> intrinsic_toppra_wrapper (Intrinsic Core)
           copp_rechner.py ──> copp_wrapper (Rust, Crate copp 0.2.2)

copp_bahn.py ── eigenständig: COPP planen, CSV schreiben, an ROS 2 geben
bahn_viewer3.py ── eigenständig, liest nur CSV
```

### Module

| Datei | Inhalt |
|---|---|
| `urdf_gui.py` | Hauptprogramm (Stand 2.5: Humble und Jazzy, mit Intrinsic und COPP, An ROS 2) |
| `einstellungen.py` | Pfade, Takte, Grenzen des Bahnrekorders |
| `stil.py` | Farben, Maße der Baumansicht |
| `matrix.py` | 4×4-Matrizen als Listen |
| `anzeige.py` | Anzeigekonvention, Singleton `ANZEIGE` |
| `konvention.py` | Drehkonventionen ZYX, ZYZ, ZXZ für A, B, C (intrinsisch) |
| `urdf_modell.py` | URDF lesen, ändern, prüfen, speichern |
| `kinematik.py` | Vorwärtskinematik, Layout des Gelenkbaums |
| `ros_fassung.py` | ROS-Distribution und MoveIt-Form erkennen (Humble/Jazzy) |
| `moveit_konfig.py` | MoveIt-Konfiguration, SRDF-Bau, move_group als Kindprozess; Parameterdatei in Humble- oder Jazzy-Form |
| `bahn.py` | Zustände, Hermite-Interpolation, `TrajectoryPlayer`, `PathRecorder` |
| `totg_prozess.py` | `TotgProzess`: Rechner als kurzer Kindprozess |
| `bahn_uebergabe.py` | Bahnen an ROS 2: JointTrajectory, FollowJointTrajectory, DisplayTrajectory, Abspielen über `/joint_states`; CSV und Antworten lesen |
| `ros_bruecke.py` | `RosBridge`: rclpy, TF, Pilz-Aufrufe, seit Stand 3 Weitergabe an ROS 2 (importiert ROS erst in `start()`) |
| `sequenz.py` | Punktliste lesen, Folge prüfen, Nutzlast für `/plan_sequence_path` |
| `totg_folge.py` | Auftrag/Antwort für TOTG, Abschnitte, Eckwerte |
| `intrinsic_folge.py` | Auftrag/Antwort für Intrinsic (LIN und PTP) |
| `totg_rechner.py` | TOTG aus MoveIt, unter Humble über `totg_nachbau.py` (`AUFTRAG.json ANTWORT.json` oder `--pruefen`) |
| `totg_nachbau.py` | TOTG nach MoveIt 2.12.4 in Python, für Humble; kein ROS, kein NumPy |
| `intrinsic_lin_rechner.py` | LIN nach Intrinsic Core mit MoveIt-IK (`AUFTRAG.json ANTWORT.json` oder `--pruefen`) |
| `intrinsic_lin_auftrag.py` | Hilfsskript: macht aus einem TOTG-Auftrag der GUI einen LIN-Auftrag |
| `copp_folge.py` | Auftrag/Antwort für COPP, Achsgrenzen samt Ruck, CSV-Zeilen |
| `copp_rechner.py` | COPP-Kindprozess: Wrapper-Auftrag bauen, `copp_wrapper` rufen (`AUFTRAG.json ANTWORT.json` oder `--pruefen`) |
| `copp_wrapper/` | Rust-Wrapper um die Crate `copp` 0.2.2: Pfad mit C3-Bögen, TOPP3/COPP3, Zeitgesetz, Grenzprüfung; fertig in `bin/` |
| `copp_bahn.py` | Kommandozeile: COPP planen, CSV schreiben, an ROS 2 geben (`planen`, `senden`, `--pruefen`) |

### Modulstände

Jedes Basismodul trägt eine Konstante `STAND`. `urdf_gui.py` prüft beim Start
gegen `MODUL_STAENDE` und bricht ab, wenn etwas nicht zusammenpasst. So lässt
sich jede Messreihe genau einer Kombination von Dateien zuordnen. Wer ein
Basismodul ändert, erhöht dort `STAND` und trägt den neuen Wert in
`MODUL_STAENDE` ein.

### Grundsätze

- Vorwärts- und Rückwärtskinematik kommen nur aus MoveIt, mit derselben
  Parameterdatei wie move_group. Es gibt keine zweite Implementierung.
- TOTG kommt aus MoveIt. Nur unter Humble, wo moveit_py es nicht anbietet,
  rechnet der Nachbau `totg_nachbau.py` – abgeglichen an Bahnen von MoveIt
  selbst und in Bericht und CSV als solcher benannt.
- Radius 0 heißt in allen vier Verfahren Genauhalt.
- MoveIt-Rechnungen mit eigenem rclcpp-Knoten laufen in einem Kindprozess,
  nie im Prozess der Oberfläche.
- Nichts wird stillschweigend korrigiert. Abweichungen stehen in der Antwort,
  im Bericht und in der CSV.

## Datenfluss

```mermaid
flowchart LR
    %% ---------- Dateien ----------
    subgraph Dateien["Dateien"]
        URDF[("URDF<br/>bmKinematic.urdf")]
        BACKUP[("URDF_Speicher/<br/>Sicherungen")]
        LISTE[/"Punktliste<br/>(Eingabe Fenster Punktfolge)"/]
        CSV[("TCP_Fahrten/<br/>bahn_*.csv · plan_*.csv")]
    end

    %% ---------- GUI-Prozess ----------
    subgraph GUI["urdf_gui.py (ein Prozess)"]
        MODELL["urdf_modell<br/>lesen · ändern · prüfen"]
        KIN["kinematik + matrix<br/>Vorwärtskinematik"]
        ANZ["anzeige + konvention<br/>TCP-Lage, A/B/C"]
        KONF["moveit_konfig<br/>SRDF + Parameterdatei"]
        SEQ["sequenz<br/>Liste lesen · Folge prüfen"]
        TF["totg_folge<br/>Auftrag / Antwort"]
        IF["intrinsic_folge<br/>Auftrag / Antwort"]
        CF["copp_folge<br/>Auftrag / Antwort"]
        UE["bahn_uebergabe<br/>An ROS 2"]
        PROZ["totg_prozess<br/>Kindprozess starten"]
        PLAYER["bahn.TrajectoryPlayer<br/>Interpolation 20 ms"]
        REC["bahn.PathRecorder<br/>25 Hz"]
        BR["ros_bruecke<br/>RosBridge (rclpy)"]
    end

    %% ---------- Kindprozesse ----------
    subgraph Kind["Kindprozesse (je Auftrag, /tmp/urdf_gui_totg_*)"]
        TR["totg_rechner.py<br/>moveit_py · TOTG<br/>(Humble: totg_nachbau)"]
        LR["intrinsic_lin_rechner.py<br/>moveit_py · IK/FK"]
        WR["intrinsic_toppra_wrapper<br/>Intrinsic Core (C++)<br/>Kurve · Abtastung · TOPP-RA"]
        CR["copp_rechner.py<br/>ohne moveit_py"]
        CW["copp_wrapper<br/>Crate copp (Rust)<br/>C3-Pfad · TOPP3/COPP3"]
    end

    %% ---------- ROS ----------
    subgraph ROS["ROS 2"]
        MG["move_group<br/>(Kindprozess der GUI)<br/>Pilz · IK"]
        RVIZ["RViz2"]
        CTRL["Controller<br/>(FollowJointTrajectory)"]
    end

    VIEW["bahn_viewer3.py<br/>3D-Ansicht"]

    %% URDF
    URDF -->|XML| MODELL
    MODELL -->|bearbeitete Stände| BACKUP
    MODELL -->|Gelenkbaum| KIN
    KIN -->|4x4-Posen| ANZ
    MODELL -->|URDF-Text| KONF
    KONF -->|"params.yaml (URDF, SRDF,<br/>Grenzen, kinematics)"| MG

    %% Anzeige
    KIN -->|Frames| BR
    BR -->|"/tf · robot_description<br/>· joint_states"| RVIZ

    %% Einzelziel / IK
    BR <-->|"/compute_ik<br/>/plan_kinematic_path"| MG

    %% Punktfolge
    LISTE --> SEQ
    SEQ -->|"Nutzlast"| BR
    BR <-->|"/plan_sequence_path<br/>(Pilz)"| MG
    SEQ -->|Nutzlast| TF
    SEQ -->|Nutzlast| IF
    SEQ -->|Nutzlast| CF
    CF -->|auftrag.json| PROZ
    PROZ -->|startet| CR
    CR <-->|"wrapper_auftrag.json /<br/>wrapper_antwort.json"| CW
    CR -->|antwort.json| CF
    CF -->|Trajektorie| PLAYER
    CF -.->|geplante Bahn| CSV
    UE -->|"Bahn (Zahlen)"| BR
    BR -->|"JointTrajectory · DisplayTrajectory"| RVIZ
    BR <-->|FollowJointTrajectory| CTRL
    TF -->|auftrag.json| PROZ
    IF -->|auftrag.json| PROZ
    PROZ -->|startet| TR
    PROZ -->|startet| LR
    KONF -.->|dieselbe params.yaml| TR
    KONF -.->|dieselbe params.yaml| LR
    LR <-->|"*_auftrag.json / *_antwort.json<br/>lin_kurve · lin_neuabtastung<br/>toppra_proben · toppra"| WR
    TR -->|antwort.json| TF
    LR -->|antwort.json| IF

    %% Fahren und Aufzeichnen
    BR -->|"Trajektorie (Pilz)"| PLAYER
    TF -->|Trajektorie| PLAYER
    IF -->|Trajektorie| PLAYER
    PLAYER -->|Achswerte je Takt| KIN
    ANZ -->|TCP-Lage| REC
    REC -->|CSV mit #-Metadaten| CSV
    TF -.->|geplante Bahn| CSV
    IF -.->|geplante Bahn| CSV
    CSV --> VIEW
```

So liest man das Diagramm:

- **Durchgezogener Pfeil:** Daten fließen zur Laufzeit.
- **Gestrichelter Pfeil:** dieselbe Datei wird mitbenutzt oder zusätzlich geschrieben.
- **Doppelpfeil:** Anfrage und Antwort, bei ROS-Diensten oder beim JSON-Austausch mit dem Wrapper.

Die GUI ist die einzige Quelle für `/tf` und `robot_description`. Feste
Gelenke gehen bewusst auch über `/tf`, nicht über `/tf_static`. Die
Kindprozesse lesen dieselbe Parameterdatei wie move_group. Dadurch rechnen
alle vier Verfahren mit derselben URDF, SRDF und denselben Achsgrenzen.

## Ablauf einer Punktfolge

1. Im Fenster **Punktfolge** die Liste eingeben. `sequenz.lies_liste` liest
   sie, `sequenz.Folge` prüft sie.
2. Das Verfahren wählen:
   - **Pilz**: `RosBridge` schickt die Folge an move_group.
   - **TOTG**: `totg_folge.anfrage` → `totg_rechner.py` → `totg_folge.antwort_lesen`.
   - **Intrinsic**: `intrinsic_folge.anfrage` → `intrinsic_lin_rechner.py` →
     `intrinsic_folge.antwort_lesen`. Der Rechner ruft den Wrapper in den
     Modi `lin_kurve`, `lin_neuabtastung`, `toppra_proben` und `toppra` auf.
   - **COPP**: `copp_folge.anfrage` → `copp_rechner.py` → `copp_wrapper` →
     `copp_folge.antwort_lesen`. Zerlegung wie bei TOTG; die Grenzen samt
     Ruck stehen im Auftrag.
3. Abfahren mit `TrajectoryPlayer`. `PathRecorder` schreibt die Bahn mit
   25 Hz nach `TCP_Fahrten/`. „Bahn als CSV...“ schreibt die geplante Folge,
   „An ROS 2...“ gibt sie als JointTrajectory, FollowJointTrajectory oder
   DisplayTrajectory weiter.
4. Auswerten mit `bahn_viewer3.py`.

Grenzen der Intrinsic-Variante: kein Ruck-Limit, keine Kollisionsprüfung,
nur ein Verrundungsradius für die ganze Kurve, keine CIRC-Bewegung.
Optional lassen sich TCP-Grenzen setzen (`tcp_v_max`, `tcp_a_max`).
Einzelheiten stehen im Kopfkommentar von `intrinsic_lin_rechner.py`.

Grenzen der COPP-Variante: keine Kollisionsprüfung, keine kartesischen
Grenzen, Pfad im Gelenkraum (LIN und CIRC wirken nicht), Punktmasse statt
Dynamik. Der Löser hält die Achsgrenzen samt Ruck an seinen Stützstellen.
Der Wrapper prüft danach jedes Intervall auch dazwischen und teilt es, wo
eine Grenze um mehr als 0,5 % überschritten ist; das wiederholt er bis zu
fünfmal (adaptive Verfeinerung). Was bleibt, steht mit Achse und Prozentsatz
im Bericht und in der CSV, korrigiert wird nichts. TOPP3-LP ist nahe den
Halten numerisch empfindlich; ein unbrauchbares Profil wird abgelehnt, nicht
abgefahren. TOPP3-SOCP ist die Voreinstellung. Einzelheiten
stehen im Kopfkommentar von `copp_wrapper/src/main.rs` und in
`docs/Entwicklerdokumentation.md`.

## Daten

| Ordner/Datei | Inhalt |
|---|---|
| `TCP_Fahrten/bahn_*.csv` | aufgezeichnete Fahrten |
| `TCP_Fahrten/plan_*.csv` | geplante Bahnen. Bei `plan_intrinsic_*` sind die Parameter im Namen kodiert, z. B. `r` Radius, `v` Override, `ga`, `ue`. `plan_copp_*` kommen aus COPP (GUI oder `copp_bahn.py`) |
| `bmKinematic.urdf` | Robotermodell |
| `intrinsic_toppra_wrapper/` | Wrapper: fertiges Programm in `bin/`, Quellen (`BUILD`, `.cc`, `json_klein.h`) und ein Beispielauftrag; gebaut wird nur bei Änderungen, im Baum von Intrinsic Core |
| `copp_wrapper/` | COPP-Wrapper: fertiges Programm in `bin/`, Quellen (`Cargo.toml`, `Cargo.lock`, `src/*.rs`) und ein Beispielauftrag (`beispiel_auftrag_copp.json`); gebaut wird nur bei Änderungen, mit `cargo` |
| `patch_pilz_sampling_time_1.py` | Patch für Pilz 2.12.4 (Jazzy) und 2.5.x (Humble): Abtastzeit als ROS-Parameter (`--pruefen`, `--zurueck`) |
| `URDF_Speicher/` | automatische Sicherungen bearbeiteter URDF-Stände |
| `Übergabe/Bahnen/` | Punktliste (`bahn_punktliste.txt`) und ausgewählte Intrinsic-Bahnen (`plan_intrinsic_*.csv`) zur Übergabe |
| `archiv/lin_arbeitsdateien/` | frühere Arbeitsdateien des LIN-Rechners (neue im Projektordner ignoriert `.gitignore`) |

Die CSV-Dateien beginnen mit Metadatenzeilen im Format `#schluessel;wert`,
zum Beispiel:

```
#roboter;my_robot
#rate_hz;25
#drehkonvention;ZYX
#tcp;tcp11
#verfahren;Intrinsic
#override_v;100.0
#dauer_s;12.80
```

## Tests

Alle Tests laufen ohne ROS, ohne Tk und ohne Bildschirm – bis auf
`test_ros_uebergabe.py`, das echte ROS-2-Knoten in einer eigenen
`ROS_DOMAIN_ID` startet und ohne gesourctes ROS übersprungen wird:

```bash
python3 test_fassung_2_3.py
python3 test_fassung_2_4.py           # Humble/Jazzy: Erkennung, Fußzeile, Wahl des TOTG-Wegs
python3 test_ros_fassung.py           # Erkennung und Humble-Form der Parameterdatei
python3 test_totg_nachbau.py          # TOTG-Nachbau gegen Handrechnung
python3 test_totg_nachbau_csv.py      # TOTG-Nachbau gegen Bahnen von MoveIt 2.12.4
python3 test_intrinsic_folge.py
python3 test_intrinsic_lin_rechner.py
python3 test_gui_intrinsic.py
python3 test_moveit_konfig_kdl.py
python3 test_sequenz_kugeln.py
python3 test_copp_folge.py            # COPP: Auftrag, Grenzen samt Ruck, Antwort, CSV-Zeilen
python3 test_copp_rechner.py          # COPP-Rechner, mit dem gebauten Wrapper (alle drei Löser)
python3 test_gui_copp.py              # COPP und An ROS 2 in der GUI, echte Kette bis zum Bericht
python3 test_copp_bahn.py             # Kommandozeile, CSV gegen bahn_viewer3 --pruefen
python3 test_bahn_uebergabe.py        # Punkte, CSV lesen, ROS-Nachrichten
python3 test_fassung_2_5.py           # Stände und Verdrahtung von 2.5
source /opt/ros/humble/setup.bash && python3 test_ros_uebergabe.py   # echte Knoten
(cd copp_wrapper && cargo test --release)   # Rust: Bahn C3, Zeitgesetz, Löser, Verfeinerung

python3 mutation_intrinsic_folge.py   # Mutationsproben: prüft, ob die Tests stark genug sind
```

## Archiv

Seit 2.3 liegt alles, was nicht zum laufenden Stand gehört, unter `archiv/`.
Die Dateien dort sind nicht mehr lauffähig gegen die aktuellen Module (andere
`STAND`-Werte, andere Importpfade) und dienen nur zum Nachlesen:

- `archiv/Gui Versionen/`, `archiv/Display_launch/`: frühere GUI- und Launch-Fassungen
- `archiv/Bahnviewer/`: `bahn_viewer1.py`, `bahn_viewer2.py`
- `archiv/Alte_Tests/`: Tests früherer Fassungen
- `archiv/Math/`: Jacobi, Bahngeometrie, Mathe-Sonden
- `archiv/gui.py`: Stand 2.1 ohne Intrinsic, abgelöst durch `urdf_gui.py`
- `archiv/display.launch2.py`, `archiv/display_launch3.py`: abgelöst durch `display_launch4.py`
- `archiv/lin_arbeitsdateien/`: Aufträge und Antworten früherer Handläufe des LIN-Rechners

Im Projektordner geblieben ist `patch_lin_rechner_mimic_3.py`, der einmalige
Patch des LIN-Rechners auf Stand 3 (Mimic-Gelenke).
