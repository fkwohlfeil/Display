# Notizen zum Branch `ros_control_Anbindung`

Stand 21.12.2026 · GUI 2.6 · liegt neben `main` (2.5)

Dieser Branch führt einen echten UR-Roboter über ROS 2 und liest am Flansch
Sensoren mit. Er besteht aus drei Teilen:

1. **Fenster „Echter Roboter“**: Roboter-IP eintragen, verbinden (auf Wunsch
   startet die GUI den `ur_robot_driver` selbst), ros2_control-Controller
   ansehen und umschalten, eine Bahn in vier Stufen prüfen, in RViz zeigen,
   bestätigen und fahren; STOPP und Soll/Ist-Aufzeichnung. Die Sperrlogik
   (was wann frei ist) steht in `roboter_freigabe.py`, die Verbindung in
   `roboter_verbindung.py`.
2. **Fenster „Sensoren...“**: liest die IMU am Flansch und `/joint_states`, zeigt
   die Werte an und zeichnet sie als CSV auf.
3. **`imu_brick_knoten.py`**: ROS-2-Knoten für das Tinkerforge IMU Brick 2.0 mit
   Bosch BNO055.

README, Bediener- und Entwicklerdokumentation sowie die PDF sind für 2.6
**noch nicht nachgezogen**. Bis dahin gelten diese Notizen.

## Dateien

| Datei | Was |
|---|---|
| `urdf_gui.py` (2.6) | Fenster „Echter Roboter“ (Abzeichen „Betriebsart“ im Kopf) und „Sensoren...“ |
| `roboter_freigabe.py` (Stand 2) | Sperrlogik des Roboterfensters, ohne Tk: Modus, Verbinden, die vier Stufen, STOPP |
| `roboter_verbindung.py` (Stand 1) | IP-Adressen, `TreiberProzess`, `Aufbau`, `RoboterLeitung` (Ist-Stand, controller_manager, Fahrt), Prüfungen, `SollIst`; ohne Tk, ROS erst in den Funktionen |
| `roboter_gegenstelle.py` | spielt den UR-Treiber (Aktion, `/joint_states`, controller_manager) – zum Ausprobieren ohne Roboter und für die Tests |
| `sensoren.py` (Stand 1) | Absprache zwischen GUI und Knoten: Themen, Umrechnung, `SensorLeser`, CSV-`Aufzeichnung` |
| `imu_brick_knoten.py` (Stand 1) | ROS-2-Knoten für das IMU Brick 2.0, mit `--simulieren` auch ohne Hardware |
| `imu_testsender.py` | sendet beliebige IMU-Nachrichten zum Ausprobieren |
| `test_roboter_freigabe.py`, `test_roboter_verbindung.py`, `test_gui_roboter.py` | 26, 78 und 34 Tests zum Roboterfenster |
| `test_sensoren.py`, `test_imu_brick.py` | 26 und 22 Tests |

## Echten Roboter führen

### Einmal einrichten

```bash
sudo apt install ros-$ROS_DISTRO-ur-robot-driver      # Paket ur_robot_driver samt ur_controllers
```

- **Am Teach Pendant** das URCap *External Control* installieren, als
  Host-IP die Adresse dieses Rechners eintragen (die „Eigene IP“ der GUI),
  Port 50002, und ein Programm mit dem Knoten *External Control* anlegen.
  Ohne laufendes Programm (Play) nimmt der Roboter keine Befehle an.
- **Netz**: Rechner und Roboter müssen sich erreichen, und zwar in beide
  Richtungen – der Roboter ruft den Treiber über die „Eigene IP“ zurück.
  **Unter WSL2** reicht das Standardnetz nicht: die Adresse in WSL ist
  für den Roboter nicht erreichbar. In `%UserProfile%\.wslconfig`
  `networkingMode=mirrored` setzen (Windows 11), `wsl --shutdown`, und die
  Roboter-IP muss vom Windows-Rechner aus erreichbar sein.
- ROS-Umgebung wie für die GUI gesourct (`source /opt/ros/<distro>/setup.bash`).

### Im Fenster

„Betriebsart“ im Kopf der GUI öffnet das Fenster. Beim Wechsel auf *Echter
Roboter* **hält die GUI ihre TF-Ausgabe und ihr `/joint_states` an** und sperrt
die Sollwertfelder und Schieberegler: zwei Sender auf `/joint_states` (GUI und
Treiber) verfälschten den Ist-Stand, den die Prüfung vor dem Fahren liest.
Beim Zurückwechseln läuft die Ausgabe wieder, wie sie vorher stand. Der Weg
*Aktion* im Fenster „An ROS 2...“ ist in dieser Betriebsart zu.

| Feld | Bedeutung |
|---|---|
| Roboter-IP | IPv4-Adresse der UR-Steuerung (keine Rechnernamen). Vorgabe leer; `URDF_GUI_ROBOTER_IP` setzt sie |
| Eigene IP | Adresse dieses Rechners, unter der der Roboter den Treiber zurückruft (`reverse_ip`). Leer: die Adresse, über die dieser Rechner den Roboter erreicht. `URDF_GUI_EIGENE_IP` |
| Robotertyp | `ur_type` des Treibers (ur3 … ur30), Vorgabe ur5e |
| Treiber von der GUI starten | an: `ros2 launch ur_robot_driver ur_control.launch.py ur_type:=… robot_ip:=… reverse_ip:=… launch_rviz:=false initial_joint_controller:=<Controller der Aktion>` als Kindprozess; aus: der Treiber läuft schon (Terminal, Launchfile, `roboter_gegenstelle.py`) |
| Aktion | `FollowJointTrajectory`-Aktion des Controllers; Vorgabe der skalierte Controller des UR-Treibers (hält die Bahn auch bei Speed-Slider unter 100 % zeitrichtig) |
| Ist-Werte | Thema mit dem Ist-Stand, Vorgabe `/joint_states` |
| Controller-Manager | Vorgabe `/controller_manager` |

**Verbinden** läuft im Hintergrund und blockiert die Oberfläche nicht:

1. Adressen prüfen (Schreibweise; „Eigene IP“ notfalls aus dem Weg zum Roboter).
2. Roboter anklopfen (TCP auf 30002 bzw. 29999, nur Verbindung auf und zu). Mit
   Treiber ist ein Roboter, der nicht antwortet, ein Fehler; ohne nur ein Hinweis.
3. Nur mit Treiber: Zustand der Steuerung lesen (Dashboard-Server, nur
   `robotmode` und `safetymode`). `POWER_OFF`, Schutzhalt usw. stehen im
   Protokoll als Warnung.
4. Knoten starten, `DisplayTrajectory` auf Sendefähigkeit prüfen (eigener
   Prozess, siehe unten).
5. Nur mit Treiber: **läuft schon ein Treiber** (die Aktion gibt es bereits)?
   Dann Abbruch – zwei Treiber am selben Roboter stören sich. Sonst
   Treiber starten und das Paket vorher suchen (fehlt es: Meldung mit dem
   `apt install`-Befehl).
6. Warten (bis 90 s), bis die Aktion antwortet, Ist-Werte kommen und der
   Controller der Aktion im controller_manager da ist. Beendet sich der
   Treiber dabei, steht seine letzte Ausgabe in der Meldung, das Protokoll
   liegt in einem Arbeitsordner (Pfad im Meldungsfenster).

Ist der Controller der Aktion nur `inactive`, wird trotzdem verbunden – sonst
käme man nie zum Umschalten – und die GUI warnt. Fahren geht erst, wenn er
`active` ist.

**Controller (ros2_control).** Die Karte zeigt alle Controller des
controller_manager mit Typ und Zustand; der der Aktion ist mit ◀ markiert.
„Controller der Aktion aktivieren“ ruft `switch_controller` (strikt) und
schaltet dabei die anderen aktiven Bewegungs-Controller ab (Typ enthält
Trajectory, Forward, Velocity, Position, Effort, Admittance, Impedance,
Passthrough, Freedrive); Broadcaster bleiben. Nur im Stand, nur nach einer
Rückfrage. Die Feldnamen der Anfrage (`activate_*` ab Jazzy, `start_*` unter
Humble) erkennt der Code selbst.

**Die vier Stufen** – jede gibt erst die nächste frei:

| Stufe | Was geschieht |
|---|---|
| 1 Startzustand prüfen | Bahn lesen (zuletzt geplante Folge oder CSV), frische Ist-Werte (≤ 0,5 s) gegen den ersten Bahnpunkt je Achse (Starttoleranz, **höchstens 0,1 rad**), Bahn gegen Positions- und Geschwindigkeitsgrenzen der URDF, Controller `active`, nur ein Sender auf `/joint_states`. **Die Bahn wird hier eingefroren**: was gezeigt und bestätigt wird, ist, was fährt |
| 2 Vorschau in RViz | `DisplayTrajectory` auf `/display_planned_path`, Startzustand der Ist-Stand. Zählt erst, wenn jemand sie abonniert hat (RViz, Anzeige *Trajectory*) |
| 3 Bestätigen | Rückfrage: Arbeitsraum frei, Not-Halt in Reichweite, Speed-Slider niedrig |
| 4 Fahren | `RoboterLeitung.fahren` prüft **noch einmal gegen frische Ist-Werte** und sendet das Ziel. Scheitert das, beginnt alles von vorn. Das Hauptfenster ist währenddessen gesperrt |

Ein geänderter Auftrag (andere Bahn, andere Toleranz, andere CSV), STOPP, das
Fahrtende und Trennen setzen die Stufen 1 bis 3 zurück.

**STOPP** bricht das Ziel ab (`cancel`); der Roboter bremst im Controller. Auch
**STOP im Hauptfenster** tut das, und solange er gedrückt ist, ist Fahren
gesperrt. Das Fenster lässt sich während der Fahrt nicht schließen. Beim
Beenden der GUI wird ein offenes Ziel abgebrochen und ein von der GUI
gestarteter Treiber beendet (erst SIGINT, dann SIGTERM, dann SIGKILL an die
ganze Prozessgruppe). **Die eigentliche Sicherung bleibt der Not-Halt am Teach
Pendant.**

**Verbindung verloren.** Ein Roboter, der 3 s lang keine Ist-Werte sendet, ein
Treiber, der sich beendet, oder eine Aktion, die 3 s fehlt, gilt als weg – auch
mitten in der Fahrt: Ziel abbrechen, Knoten und Treiber beenden, alle Stufen
zurück, der Grund steht im Kopf des Fensters.

**Soll/Ist.** Mit dem Haken wird das Feedback der Aktion (`desired`, `actual`,
`error`) je Achse aufgezeichnet (bis 100 000 Zeilen). „Export...“ schreibt
`TCP_Fahrten/sollist_<Zeit>.csv` im Format der übrigen Exporte (Semikolon,
`#schlüssel;wert`, Einheit im Spaltennamen: `<gelenk>_soll_deg`, `_ist_`,
`_fehler_`; Schubachsen in mm).

**Gelenknamen.** Das Modell in der GUI und der Roboter müssen dieselben
Gelenknamen haben (UR: `shoulder_pan_joint` …). Melden beide verschiedene,
steht der Name des Roboters zusätzlich in der Ist-Tabelle (*nicht im Modell*)
und Stufe 1 lehnt mit einer Meldung ab.

### Ohne Roboter ausprobieren

```bash
python3 roboter_gegenstelle.py                         # UR-Namen, Aktion des skalierten Controllers
python3 roboter_gegenstelle.py --gelenke Q1,joint2,joint3,joint4,joint5,joint7   # Namen von bmKinematic.urdf
python3 roboter_gegenstelle.py --tempo 0.5 --inaktiv scaled_joint_trajectory_controller
```

In der GUI *Treiber von der GUI starten* abschalten, Roboter-IP leer lassen,
verbinden. Die Gegenstelle bewegt nur Zahlen; sie gehört nicht neben einen
echten Roboter in dieselbe `ROS_DOMAIN_ID`.

### Tests

```bash
source /opt/ros/jazzy/setup.bash
python3 test_roboter_freigabe.py
python3 test_roboter_verbindung.py            # Teil 2 braucht ROS
xvfb-run -a python3 test_gui_roboter.py       # echte GUI, echte Knoten, Gegenstelle
```

`test_gui_roboter.py` startet die ganze Oberfläche gegen die Gegenstelle,
auch mit der Gegenstelle als Treiber, den die GUI selbst als Kindprozess
startet und beendet.

## IMU Brick 2.0 in Betrieb nehmen

Einmalig. Den Brick Daemon installiert jemand mit Admin-Rechten; das stammt aus
der Installationsanleitung von Tinkerforge:

```bash
sudo apt-get install libusb-1.0-0 libgpiod2 procps
wget --backups=1 https://download.tinkerforge.com/tools/brickd/linux/brickd_linux_latest_amd64.deb
sudo dpkg -i brickd_linux_latest_amd64.deb      # startet danach von selbst, auch nach Neustart
pip3 install --user tinkerforge                 # Python-Bindings, ohne Admin
```

Ob `brickd` läuft, zeigt `systemctl status brickd`. Sein Protokoll steht in
`/var/log/brickd.log`.

Knoten starten:

```bash
python3 imu_brick_knoten.py                              # erstes IMU Brick an brickd
python3 imu_brick_knoten.py --fusion ohne_magnetometer   # empfohlen am Flansch
python3 imu_brick_knoten.py --simulieren                 # ohne Hardware
```

| Option | Bedeutung |
|---|---|
| `--uid` | bestimmtes Brick wählen (sonst das erste gefundene) |
| `--fusion` | `unveraendert` (Vorgabe), `an`, `ohne_magnetometer`, `ohne_schnellkalibrierung`, `aus` |
| `--hz` | Datenrate, Vorgabe 100 Hz (so schnell rechnet der BNO055 seine Fusion) |
| `--frame` | `frame_id`, Vorgabe `imu_link` |
| `--host`, `--port` | `brickd` auf einem anderen Rechner, Vorgabe `localhost:4223` |
| `--ros-args ...` | übliche ROS-Argumente, etwa `-r __ns:=/flansch` |

| Thema | Typ | Inhalt |
|---|---|---|
| `imu/data` | `sensor_msgs/Imu` | Lage (Quaternion), Drehrate in rad/s, Beschleunigung mit Schwere (REP 145) |
| `imu/mag` | `sensor_msgs/MagneticField` | Magnetfeld in Tesla; still bei `ohne_magnetometer` |
| `imu/temperature` | `sensor_msgs/Temperature` | Temperatur im BNO055 |
| `imu/linear_acceleration` | `geometry_msgs/Vector3Stamped` | Beschleunigung ohne Schwere; nur mit Fusion |
| `imu/gravity` | `geometry_msgs/Vector3Stamped` | Schwerevektor; nur mit Fusion |
| `imu/status` | `diagnostic_msgs/DiagnosticStatus` | 1 Hz: Verbindung, Fusion, Kalibrierung 0–3, Firmware |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | dasselbe, für `rqt_robot_monitor` |

Alle Werte eines Abtastschritts tragen denselben Zeitstempel. Fehlt `brickd`,
wird das Brick abgezogen oder kommen keine Daten, läuft der Knoten weiter. Er
versucht es jede Sekunde neu, und in `imu/status` steht, woran es liegt.

## Sensorfenster und Aufzeichnung

„Sensoren...“ im Kopf der GUI öffnet das Fenster. Es abonniert `/imu/data` und
leitet daraus die übrigen IMU-Themen ab, dazu `/joint_states`. Beide Themen lassen
sich einstellen.

„Aufzeichnen“ schreibt jede Nachricht mit voller Rate in den Ordner
`Sensor_Aufzeichnungen/` neben der GUI. Der Ordner lässt sich im Fenster oder
über `URDF_GUI_SENSOREN` ändern. Es entstehen zwei Dateien:

- `sensoren_<Zeit>_imu.csv`: eine Zeile je IMU-Nachricht, die Zusatzwerte mit
  demselben Zeitstempel in derselben Zeile.
- `sensoren_<Zeit>_achsen.csv`: die Ist-Stellung der Achsen.

Das Format ist dasselbe wie in `TCP_Fahrten`: Semikolon als Trenner,
Kopfzeilen `#schlüssel;wert`, die Einheit im Spaltennamen.

## Was getestet ist

**Automatisch:** Alle 287 Tests in 20 Dateien laufen durch, unter Ubuntu 22.04 mit
ROS 2 Humble. Die ROS-Tests laufen in einer eigenen `ROS_DOMAIN_ID` und nur auf
localhost, damit sie eine laufende Robotersitzung nicht stören.

**Roboterfenster** am 21.12.2026 unter Ubuntu 24.04 mit ROS 2 Jazzy, gegen
`roboter_gegenstelle.py` (nicht gegen einen Roboter):

- `test_roboter_freigabe.py` (26), `test_roboter_verbindung.py` (78, einer
  davon wegen der defekten `moveit_msgs`, siehe unten, übersprungen) und
  `test_gui_roboter.py` (34) laufen durch. Letzterer startet die echte
  Oberfläche unter `xvfb-run` und prüft Betriebsart (TF aus, Schieber
  gesperrt), Verbinden (auch mit der Gegenstelle als Treiber, den die GUI
  selbst startet und beendet), die vier Stufen mit allen Ablehnungsgründen,
  Fahren, Ergebnis, Export, STOPP im Fenster und im Hauptfenster,
  Verbindungsverlust mitten in der Fahrt, einen inaktiven Controller und das
  Beenden des Treibers.
- Die übrigen Tests laufen wie vorher. Zwei Ausnahmen gehören nicht zu diesem
  Stand: `test_ros_uebergabe.py` stürzt wegen der `moveit_msgs` ab (siehe
  unten), und `test_fassung_2_5.py` meldet, dass `copp_wrapper/bin/copp_wrapper`
  nicht ausführbar ist (`chmod +x`).

**Am echten IMU Brick 2.0** am 11.12.2026 (UID 6EjZnu, Hardware 2.0.0,
Firmware 2.0.15, `brickd` 2.4.9, `tinkerforge` 2.1.32), per USB am Rechner,
noch nicht am Flansch:

- Alle Datenthemen kommen mit 100 Hz. Der größte Abstand zweier Zeitstempel
  war 10,6 ms, und alle CSV-Zeilen sind vollständig.
- In Ruhe misst das Brick eine Drehrate von etwa 0,15 °/s, einen Schwerevektor
  von 9,80 m/s², ein Magnetfeld von rund 43 µT und 26–27 °C.
- **Die Konventionen stimmen.** Bewegt bei bis zu 22° Neigung bildet die Lage
  den Schwerevektor im Mittel auf 0,1° genau auf „oben“ ab (höchstens 0,8°).
  Mit der falschen Drehrichtung wären es 14° gewesen. Die Drehrate passt auf
  allen drei Achsen zur Lageänderung im Sensorsystem (Korrelation 0,99).
- Alle drei Fusionsarten, `an`, `ohne_magnetometer` und `aus`, verhalten sich
  richtig.
- Das Sensorfenster zeigt die echten Werte. Während der Aufzeichnung sind die
  Eingaben gesperrt. Ohne Knoten wird alles grau und als „veraltet“ markiert.
- Bei SIGTERM und Strg+C endet der Knoten sauber und setzt den Datenstrom des
  Bricks auf 0.

Der Hardwaretest hat zwei Fehler gefunden, die in `13f48ec` behoben sind:
- In der Fusion ohne Magnetometer kam ein Magnetfeld von null.
- Eine Ausnahme beim Senden konnte den Rückruf-Thread von Tinkerforge und damit
  den ganzen Datenstrom beenden.

## Offen und gut zu wissen

- **Beschleunigungssensor kalibrieren.** Er stand auf Kalibrierung 0. In Ruhe
  misst er deshalb 9,50–9,65 statt 9,81 m/s², und die „Beschleunigung ohne
  Schwere“ zeigt im Stillstand etwa 0,2 m/s². Lage und Schwerevektor sind davon
  nicht betroffen.
  - Abhilfe: Das Brick nacheinander in etwa sechs Lagen je ein paar Sekunden
    ruhig hinlegen, jede Achse einmal nach oben und einmal nach unten, bis die
    Kalibrierung auf 3 steht.
  - Danach die Kalibrierung im Brick speichern (`save_calibration()` der
    Bindings).
- **Magnetometer am Flansch.** Motoren, Bremsen und Stahl stören das Feld.
  Schon am Arbeitsplatz war der waagerechte Anteil nur 1–5 µT statt der
  üblichen rund 20 µT. Ob die Umgebung stört oder die Selbstkalibrierung des
  Magnetometers den Anteil verschluckt hat, ist offen. Deshalb am Flansch mit
  `--fusion ohne_magnetometer` arbeiten. Die Lage ist dann relativ zum
  Einschalten.
- **Frame `imu_link` fehlt in der URDF.** Er gehört als fester Frame unter
  `tool0` hinein, mit dem Einbauversatz des Bricks.
- **`brickd` ist im Netz erreichbar.** Er lauscht auf allen Netzschnittstellen
  (`listen.address = 0.0.0.0` in `/etc/brickd.conf`). Wer das nicht will, setzt
  dort `127.0.0.1` und führt `sudo systemctl restart brickd` aus.
- **Noch nicht am echten Brick geprüft:** USB abziehen und wieder einstecken
  während des Betriebs. Gegen die Simulation ist das getestet.
- **Fenster „Echter Roboter“ ist noch an keinem echten Roboter und an keinem
  URSim gelaufen.** Alles, was oben steht, ist gegen `roboter_gegenstelle.py`
  geprüft. Am ersten echten Lauf nachsehen:
  - Heißen Aktion und Controller wie in der installierten Treiberfassung
    (`scaled_joint_trajectory_controller`, `joint_state_broadcaster`)?
  - Kennt `ur_control.launch.py` der installierten Fassung die Argumente
    `reverse_ip` und `initial_joint_controller`? (Ältere Humble-Binärpakete
    kennen `reverse_ip` womöglich nicht.)
  - Antwortet der Dashboard-Server auf `robotmode` und `safetymode` so, wie
    `dashboard_text` es erwartet (`Robotmode: RUNNING`)? Die GUI liest ihn nur
    einmal vor dem Treiberstart. Sie schaltet den Roboter weder ein noch löst
    sie Bremsen noch startet sie das Programm *External Control* – das bleibt
    am Teach Pendant.
  - Stimmt `goal_time_tolerance` (1 s, `GOAL_ZEIT_TOLERANZ_S`) bei niedrigem
    Speed-Slider? Ein Abbruch durch den Controller steht als Ergebnis im
    Protokoll.
  - Bremsweg nach STOPP: die GUI bricht das Ziel ab; wie schnell der Roboter
    steht, entscheidet der Controller.
- **Bahngrenzen kommen nur aus der URDF** (Position und Geschwindigkeit je
  Gelenk), nicht aus der Parameterdatei von MoveIt. Eine URDF mit Standardwerten
  für `velocity` prüft entsprechend wenig.
- **`robot_description`.** Die GUI sendet ihr Modell weiter auf `robot_description`
  (TRANSIENT_LOCAL), auch im Modus Echter Roboter. Der Treiber sendet es auch;
  wer zuletzt kam, gilt in RViz. Das Modell in der GUI sollte zum Roboter passen.
- **Trennen kann bis zu 8 s dauern**, wenn der Treiber nicht gleich auf SIGINT
  hört (SIGINT 3 s, SIGTERM 3 s, SIGKILL 2 s). Die Oberfläche steht in der Zeit.
- **Auf dieser WSL-Installation lässt sich keine `DisplayTrajectory` senden.**
  `ros-jazzy-moveit-msgs` (2.6.0, Juni 2026) passt nicht zu `ros-jazzy-fastcdr`
  (2.2.5, Januar 2026): das erste Senden beendet den Prozess mit
  `symbol lookup error ... Cdr::serialize`. Betroffen sind auch
  `test_ros_uebergabe.py` und das Fenster „An ROS 2...“ (Weg *RViz*). Die Stufe 2
  des Roboterfensters prüft das beim Verbinden in einem Kindprozess und meldet
  es, statt abzustürzen – sie lässt sich dann aber nicht abschließen. Abhilfe:
  `sudo apt update && sudo apt upgrade`. Den echten Vorschauweg konnte ich
  deshalb hier nicht durchspielen; die Tests zeigen ihn, sobald die Pakete
  passen (sonst übersprungen bzw. mit eingespeister Antwort).
