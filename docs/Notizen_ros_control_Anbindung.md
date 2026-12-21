# Notizen zum Branch `ros_control_Anbindung`

Stand 11.12.2026 · GUI 2.6 (Entwurf) · liegt neben `main` (2.5), noch nicht gemergt

Dieser Branch bereitet vor, einen echten UR5e über ROS 2 zu führen und am
Flansch Sensoren mitzulesen. Er besteht aus drei Teilen:

1. **Fenster „Echter Roboter“**: nur ein Bedienentwurf. Die Tasten haben noch
   keine Funktion. Es arbeitet allein die Sperrlogik: Was gerade nicht erlaubt
   ist, wird ausgegraut.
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
| `roboter_freigabe.py` (Stand 1) | Sperrlogik des Roboterfensters, ohne Tk |
| `sensoren.py` (Stand 1) | Absprache zwischen GUI und Knoten: Themen, Umrechnung, `SensorLeser`, CSV-`Aufzeichnung` |
| `imu_brick_knoten.py` (Stand 1) | ROS-2-Knoten für das IMU Brick 2.0, mit `--simulieren` auch ohne Hardware |
| `imu_testsender.py` | sendet beliebige IMU-Nachrichten zum Ausprobieren |
| `test_roboter_freigabe.py`, `test_sensoren.py`, `test_imu_brick.py` | 13, 26 und 22 Tests |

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
- **Fenster „Echter Roboter“:** Es ist bisher nur eine Attrappe. Verbindung,
  Prüfen, Vorschau und Fahren sind noch nicht umgesetzt.
