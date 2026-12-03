# Teil II · Bedienerdokumentation {#teil-bediener .teil .unnumbered}

::: teilkopf
Für alle, die mit der Oberfläche Bahnen planen, abfahren, aufzeichnen und
vergleichen. Programmierkenntnisse sind nicht nötig; vorausgesetzt werden
Grundbegriffe der Robotik wie Achse, TCP, PTP- und LIN-Bewegung; Abkürzungen
und Fachbegriffe erklärt das Verzeichnis vor Teil I. Die Beschriftungen der
Oberfläche sind ohne Umlaute geschrieben (z. B. „Uebernehmen“); diese Anleitung
zitiert sie genau so, wie sie auf dem Bildschirm stehen.
:::

## 1 Überblick

Die Oberfläche bewegt ein **virtuelles** Robotermodell. Sie stellt die
Achswerte selbst, rechnet daraus die Lage aller Links und schickt sie an
RViz2, das den Roboter zeichnet. Ein echter Roboter wird nicht angesteuert.

Was man damit tun kann:

- ein Robotermodell (URDF) laden, ansehen und bearbeiten,
- Achsen direkt stellen oder joggen,
- Einzelbewegungen planen und abfahren (PTP, LIN),
- Punktfolgen mit vier Verfahren planen und vergleichen (Pilz, TOTG, Intrinsic,
  COPP – das einzige mit Ruckgrenze je Achse),
- geplante Folgen an ROS 2 weitergeben: als JointTrajectory, an einen
  Controller (FollowJointTrajectory) oder an RViz (DisplayTrajectory),
- COPP auch ohne Oberfläche planen, als CSV speichern und weitergeben
  (`copp_bahn.py`, Abschnitt 7.6),
- die Bahn des TCP (Tool Center Point) aufzeichnen und als CSV speichern,
- Bahnen im Programm **Bahnansicht** in 3D ansehen und vergleichen.

| Fenster | geöffnet über | Zweck |
|---|---|---|
| Hauptfenster „URDF Viewer“ | Programmstart | Modellübersicht, Achsen stellen, Aufzeichnen |
| „Bewegungsparameter“ | „Parameter...“ | Planungswerte, Grenzen, `move_group` starten |
| „Fahren“ | „Fahren...“ | Ziel vorgeben, planen, fahren, joggen |
| „Punktfolge“ | „Punktfolge...“ | Punktlisten prüfen, planen, fahren, exportieren |
| „URDF bearbeiten“ | „Bearbeiten...“ | Modell ändern, speichern |
| „Bahnansicht“ | eigenes Programm `bahn_viewer3.py` | CSV-Bahnen in 3D ansehen |

## 2 Installation

Die Schritte bauen einen Rechner so auf, wie die Software getestet ist. Auf
einem fertig eingerichteten Rechner geht es direkt mit Abschnitt 3 weiter.

| Baustein | getesteter Stand | gebraucht für |
|---|---|---|
| Windows 11 mit WSL2 | Windows 11 Pro 23H2 | nur unter Windows; ein nativ installiertes Ubuntu geht ebenso |
| Windows 10 mit WSL2 | nicht getestet; mindestens 22H2, Build 19045.2311 | statt Windows 11; Schritte wie dort, Ergänzungen in Abschnitt 2.2 |
| Ubuntu | 24.04 LTS „Noble“ | alles |
| ROS 2 | Jazzy (`ros-jazzy-desktop`) | Oberfläche mit ROS, RViz2 |
| MoveIt 2 mit Pilz | 2.12.4 | Planen, IK, Punktfolgen |
| `moveit_py` | 2.12.4 | Verfahren TOTG und Intrinsic |
| Python | 3.12 mit `tkinter`, PyYAML, NumPy, Pillow | Oberfläche, Rechner, Bildexport der Bahnansicht |
| ROS 2 Humble auf Ubuntu 22.04 | unterstützt, Unterschiede in Abschnitt 2.8; nicht am Robotermodell durchgemessen | statt Jazzy |
| Intrinsic-Wrapper | Stand 3, gebaut gegen Intrinsic Core `20260922.0` | Verfahren Intrinsic; liegt fertig im Projekt |
| Intrinsic Core, Bazel 8.8.0 | – | nur zum Selbstbau des Wrappers (Anhang B) |

Rechner: x86-64 mit AVX2 (Intel ab Haswell) und 16 GB Arbeitsspeicher. Freier
Platz: für ROS 2, MoveIt und Projekt reichen etwa 10 GB; wer den Wrapper selbst
baut (Anhang B), braucht rund 30 GB, davon 19 GB allein für den Bazel-Cache.

Jeder Installationsschritt ist in bis zu drei Teile gegliedert:

::: anwenden
Was zu tun ist: Befehle eingeben, Einstellungen setzen.
:::

::: pruefen
Woran man erkennt, dass der Schritt geklappt hat. Erst weitermachen, wenn die
Prüfung stimmt.
:::

::: fehler
Was zu tun ist, wenn die Prüfung nicht stimmt oder eine Meldung erscheint.
:::

Befehle lassen sich aus der PDF kopieren. Mehrzeilige Blöcke laufen nach dem
Einfügen Zeile für Zeile; die letzte Zeile wartet je nach Terminal noch auf
Enter.

### 2.1 Ubuntu 24.04 unter Windows (WSL2)

Entfällt bei einem nativ installierten Ubuntu 24.04. Die Schritte gelten für
Windows 11 und Windows 10 gleichermaßen; was unter Windows 10 zusätzlich zu
beachten ist, steht in Abschnitt 2.2. Ab Abschnitt 2.3 wird nur noch in Ubuntu
gearbeitet.

Damit `wsl --install` nicht mittendrin abbricht, werden die Windows-Features
und die WSL-Version vorher von Hand eingerichtet (Schritte 2 und 3). Wo beides
schon stimmt, ist das nur eine Kontrolle.

#### Schritt 1: Voraussetzungen prüfen

::: pruefen
| Prüfung | wo | Soll |
|---|---|---|
| Version und Build | Windows-Taste + R, `winver` | Windows 11 (getestet: 23H2) oder Windows 10 22H2 ab Build 19045.2311 |
| Updates | Einstellungen → Windows Update (Windows 10: Einstellungen → Update und Sicherheit → Windows Update) | alle installiert |
| Systemtyp | Einstellungen → System → Info | 64-Bit-Betriebssystem, x64-basierter Prozessor |
| Virtualisierung der CPU | Task-Manager oder `systeminfo`, siehe unten | eingeschaltet |

**Virtualisierung der CPU.** WSL 2 lässt Ubuntu in einer virtuellen Maschine
laufen; dafür muss der Prozessor seine Virtualisierung (Intel VT-x bzw. AMD-V)
freigeben. Zwei Wege, beide ohne Administratorrechte:

1. Task-Manager mit Strg + Umschalt + Esc öffnen (Windows 10: unten auf
   „Mehr Details“), dann „Leistung“ → „CPU“. Rechts unter dem Diagramm muss
   „Virtualisierung: Aktiviert“ stehen.
2. In einer PowerShell den Abschnitt „Hyper-V“ der Systeminformationen
   anzeigen (dauert einige Sekunden):

   ```powershell
   systeminfo | Select-String "Hyper-V" -Context 0,4
   ```

   | Ausgabe (in Klammern: englisches Windows) | Bedeutung |
   |---|---|
   | „Virtualisierung in Firmware aktiviert: Ja“ („Virtualization Enabled In Firmware: Yes“) | in Ordnung |
   | „Es wurde ein Hypervisor erkannt“ („A hypervisor has been detected“) | in Ordnung: Ein Hypervisor läuft schon (z. B. WSL 2 oder Hyper-V), die Virtualisierung ist also an |
   | „Virtualisierung in Firmware aktiviert: Nein“ („… No“) | ausgeschaltet, siehe Fehlerfall |

Nicht auf `Get-CimInstance Win32_Processor` und dessen Feld
`VirtualizationFirmwareEnabled` verlassen: Sobald ein Hypervisor läuft, zeigt
es `False`, obwohl die Virtualisierung an ist.
:::

::: fehler
- **Virtualisierung ausgeschaltet:** im BIOS/UEFI einschalten. Die Einstellung
  heißt Intel VT-x, „Intel Virtualization Technology“ bzw. AMD-V oder „SVM
  Mode“ und steht je nach Hersteller unter „CPU“, „Advanced“ oder „Security“.
  Ins UEFI kommt man aus Windows über Einstellungen → System → Wiederherstellung
  → „Erweiterter Start“ → „Jetzt neu starten“, dann Problembehandlung →
  Erweiterte Optionen → UEFI-Firmwareeinstellungen (Windows 10: Einstellungen →
  Update und Sicherheit → Wiederherstellung). Auf Firmenrechnern ist das
  BIOS/UEFI oft gesperrt; dann die IT fragen.
- **Älteres Windows 10:** zuerst aktualisieren (Abschnitt 2.2).
:::

#### Schritt 2: Windows-Features einschalten

WSL 2 braucht zwei optionale Features von Windows: das Subsystem selbst und
die VM-Plattform, die virtuelle Maschine, in der Ubuntu läuft. `wsl --install`
schaltet sie normalerweise selbst ein, bricht mit einer alten WSL-Version aber
womöglich schon vorher ab (Schritt 3). Darum hier von Hand.

::: anwenden
Windows-Taste + R, `optionalfeatures` eingeben. Im Fenster „Windows-Features
aktivieren oder deaktivieren“ diese beiden Einträge anhaken:

- „Windows-Subsystem für Linux“
- „VM-Plattform“ (englisch „Virtual Machine Platform“)

Mit OK bestätigen und Windows neu starten. Dasselbe geht in einer PowerShell
mit Administratorrechten, danach ebenfalls neu starten:

```powershell
dism.exe /online /enable-feature /featurename:Microsoft-Windows-Subsystem-Linux /all /norestart
dism.exe /online /enable-feature /featurename:VirtualMachinePlatform /all /norestart
```
:::

::: pruefen
Nach dem Neustart in einer PowerShell mit Administratorrechten; der eine Befehl
zeigt beide Features, und beide müssen `State : Enabled` haben:

```powershell
Get-WindowsOptionalFeature -Online | ? FeatureName -match 'Subsystem-Linux|MachinePlatform'
```

Erwartet (Reihenfolge kann wechseln):

```text
FeatureName : Microsoft-Windows-Subsystem-Linux
State       : Enabled

FeatureName : VirtualMachinePlatform
State       : Enabled
```
:::

::: fehler
- **`State : EnablePending`:** Windows wurde noch nicht neu gestartet. Neu
  starten und erneut prüfen.
- **`State : Disabled` oder ein Feature fehlt:** Anwenden wiederholen.
- **„Für den angeforderten Vorgang sind erhöhte Rechte erforderlich“:** Die
  PowerShell läuft ohne Administratorrechte. Windows-Taste, „PowerShell“
  eingeben, Rechtsklick → „Als Administrator ausführen“.
:::

Die „VM-Plattform“ ist nicht VirtualBox. VirtualBox oder Hyper-V werden für
WSL nicht gebraucht. Ein schon installiertes VirtualBox läuft neben WSL 2
weiter, kann aber langsamer werden, weil es dann den Hypervisor von Windows
mitbenutzt.

#### Schritt 3: WSL aktualisieren

Ubuntu 24.04 bietet WSL nur noch in seinem neuen Paketformat an, und das liest
WSL erst ab Version 2.4.4. Ältere WSL-Versionen kennen den Namen
`Ubuntu-24.04` deshalb nicht und melden
`Ungültiger Verteilungsname: 'Ubuntu-24.04'`. Das betrifft unter Windows 10
immer die eingebaute Version, unter Windows 11 ein WSL, das lange nicht
aktualisiert wurde.

::: anwenden
In einer PowerShell mit Administratorrechten:

```powershell
wsl --update                       # aktuelle WSL-Version aus dem Microsoft Store, mit WSLg
```
:::

::: pruefen
```powershell
wsl --version                      # "WSL-Version: 2.4.4.0" oder höher
```
:::

::: fehler
- **Microsoft Store gesperrt** (z. B. auf Firmenrechnern):
  `wsl --update --web-download`.
- **`wsl` kennt `--update` oder `--version` nicht, oder die Version bleibt
  unter 2.4.4:** das Installationspaket `wsl.<version>.x64.msi` unter
  „Assets“ der neuesten Version auf
  [github.com/microsoft/WSL/releases](https://github.com/microsoft/WSL/releases)
  laden und mit Doppelklick installieren. Danach erneut prüfen.
:::

#### Schritt 4: Ubuntu installieren

::: anwenden
In derselben PowerShell:

```powershell
wsl --list --online                # Ubuntu-24.04 muss in der Liste stehen
wsl --install -d Ubuntu-24.04
```

Fordert `wsl` dazu auf, Windows neu starten und `wsl --install -d Ubuntu-24.04`
wiederholen. Nicht auf `wsl --install -d Ubuntu` ausweichen: Dieser Name
liefert die jeweils aktuelle Ubuntu-LTS, nicht unbedingt 24.04. ROS 2 Jazzy
braucht genau Ubuntu 24.04.
:::

::: pruefen
In PowerShell (ohne Administratorrechte):

```powershell
wsl -l -v            # Ubuntu-24.04 mit VERSION 2
```
:::

::: fehler
- **`VERSION 1`:** mit `wsl --set-version Ubuntu-24.04 2` umstellen;
  Linux-Fenster gibt es nur mit WSL 2.
- **Fehler `0x80370102`** (virtuelle Maschine startet nicht): Es fehlt die
  Virtualisierung im BIOS/UEFI (Schritt 1) oder die „VM-Plattform“
  (Schritt 2).
- **Installation bleibt bei 0,0 % stehen:**
  `wsl --install --web-download -d Ubuntu-24.04`.
:::

#### Schritt 5: Ubuntu einrichten und Anzeige prüfen

::: anwenden
„Ubuntu 24.04“ aus dem Startmenü öffnen; beim ersten Start fragt Ubuntu nach
Benutzername und Passwort. Dann das System aktualisieren und Tk installieren:

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y python3-tk
```
:::

::: pruefen
```bash
echo $DISPLAY $WAYLAND_DISPLAY     # erwartet: ":0 wayland-0"
python3 -m tkinter                 # ein kleines Testfenster erscheint unter Windows
```
:::

::: fehler
- **`DISPLAY` und `WAYLAND_DISPLAY` leer oder kein Fenster:** in PowerShell
  `wsl --update` und `wsl --shutdown` ausführen und Ubuntu neu öffnen. Ein
  eigener X-Server unter Windows (z. B. VcXsrv) wäre ein Ausweg, ist aber nicht
  getestet und hier nicht beschrieben.
:::

- RViz2 braucht unter WSL Software-Rendering. Das Launch-Skript setzt es selbst
  (`software_gl:=true`, Standard); ein eigener Grafiktreiber für WSL ist nicht
  nötig.
- Im Windows-Explorer sind die Linux-Dateien unter
  `\\wsl$\Ubuntu-24.04\home\<benutzer>\Display` erreichbar; dieser Pfad gilt
  unter Windows 10 und 11. Neuere Versionen zeigen dieselben Dateien auch
  unter `\\wsl.localhost\Ubuntu-24.04\…`.

### 2.2 Ergänzungen für Windows 10

Die Schritte aus Abschnitt 2.1 gelten unverändert; dazu kommt Folgendes.

::: hinweis
**Unter Windows 10 nicht getestet.** Die Schritte folgen den Vorgaben von
Microsoft für WSL2 und WSLg. Windows 10 bekommt seit dem 14. Oktober 2025
Sicherheitsupdates nur noch über das ESU-Programm; für einen neu eingerichteten
Rechner ist Windows 11 die bessere Wahl.
:::

- **Mindestens 22H2 mit allen Updates.** Ohne WSLg zeigt Windows die Fenster
  der Oberfläche und von RViz2 nicht an. WSLg gibt es unter Windows 10 nur mit
  der WSL-Version aus dem Microsoft Store (Schritt 3), und Microsoft verlangt
  dafür mindestens Build 19044 mit dem Update KB5020030 (November 2022). 22H2
  ist die letzte Version von Windows 10 und erfüllt das mit allen Updates
  sicher.
- **Älteren Build zuerst aktualisieren:** Einstellungen → Update und
  Sicherheit → Windows Update, bis `winver` Version 22H2, Build 19045.2311
  oder höher zeigt.
- **Schritte 2 und 3 nicht überspringen.** Die in Windows 10 eingebaute
  WSL-Version ist für Ubuntu 24.04 immer zu alt, und `wsl --install` bricht
  damit womöglich ab, bevor es die Features einschaltet.

### 2.3 Projekt herunterladen

Das Projekt liegt öffentlich auf GitHub unter
<https://github.com/fkwohlfeil/Display>. Am besten wird es direkt in Ubuntu
nach `~/Display` geklont. So bleibt es ein Git-Repository und lässt sich
später mit `git pull` aktualisieren. Der Ort ist frei wählbar: Modell,
Sicherungen und Bahnen liegen standardmäßig neben den Skripten, und das
Launch-Skript findet alles relativ zu sich selbst (Abschnitt 12).

::: anwenden
```bash
sudo apt install -y git
cd ~
git clone https://github.com/fkwohlfeil/Display.git     # legt ~/Display an
```

**Ohne Git (Archiv).** Wer nur die Dateien braucht, lädt das Archiv des
Zweigs `main`. Das ist dann kein Git-Repository; `git status` und `git pull`
gehen darin nicht. Im Browser geht es auch über **Code → Download ZIP**.

```bash
cd ~
curl -L https://github.com/fkwohlfeil/Display/archive/refs/heads/main.tar.gz | tar xz
mv Display-main Display
```

**Nur einen Ordner**, z. B. die Übergabebahnen; dazu kommen die Dateien der
obersten Ebene:

```bash
git clone --filter=blob:none --sparse https://github.com/fkwohlfeil/Display.git
cd Display && git sparse-checkout set Übergabe/Bahnen
```

Nicht unter Windows klonen oder entpacken und dann nach WSL kopieren: Dabei
entstehen `*Zone.Identifier`-Dateien, und der Wrapper verliert sein
Ausführrecht.
:::

::: pruefen
```bash
cd ~/Display
git status                                # "nothing to commit, working tree clean"
ls -l intrinsic_toppra_wrapper/bin/       # Wrapper mit "x": -rwxr-xr-x
```

Beim Archiv entfällt `git status`.
:::

::: fehler
- **`cd ~/Display` scheitert nach ZIP oder Archiv:** Der entpackte Ordner
  heißt `Display-main` und muss in `Display` umbenannt werden, sonst passen
  die Befehle mit `~/Display` nicht.
- **Wrapper ohne „x“:** `chmod +x`, siehe Abschnitt 2.5.
:::

Später aktualisieren: `cd ~/Display && git pull`.

### 2.4 ROS 2 Jazzy und MoveIt 2

Nach der offiziellen Anleitung „Ubuntu (deb packages)“ für Jazzy auf
docs.ros.org, ergänzt um MoveIt und die Python-Pakete der Oberfläche; bei
Abweichungen gilt die offizielle Anleitung. Lange Befehle sind mit `\` am
Zeilenende umbrochen, damit sie sich unverändert aus der PDF kopieren lassen.

**Paketquelle von ROS 2 eintragen**

::: anwenden
```bash
# UTF-8-Locale und Paketquelle "universe"
sudo apt update && sudo apt install -y locales software-properties-common curl
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
locale                                  # LANG=en_US.UTF-8
sudo add-apt-repository -y universe

# Paketquelle von ROS 2 eintragen
API=https://api.github.com/repos/ros-infrastructure/ros-apt-source
QUELLE=https://github.com/ros-infrastructure/ros-apt-source
V=$(curl -s $API/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
U=$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})
echo "$V $U"                            # Versionsnummer und "noble"; nie leer
curl -L -o /tmp/ros2-apt-source.deb \
    "$QUELLE/releases/download/$V/ros2-apt-source_$V.${U}_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```
:::

::: pruefen
- `echo "$V $U"` im Block oben zeigt eine Versionsnummer und `noble`.
- Unter Ubuntu 24.04 müssen die Paketquellen `noble-updates` und
  `noble-backports` eingetragen sein, sonst scheitert die Installation an
  Abhängigkeiten:

  ```bash
  grep Suites /etc/apt/sources.list.d/ubuntu.sources
  # erste Zeile muss lauten: Suites: noble noble-updates noble-backports
  ```
:::

::: fehler
- **Keine Versionsnummer:** Die Abfrage bei GitHub ist gescheitert; nicht
  weitermachen, sondern `curl -s $API/releases/latest` allein aufrufen und die
  Meldung lesen. Steht dort „SSL certificate problem: self-signed certificate
  in certificate chain“, bricht ein Proxy im Firmennetz die Verschlüsselung
  auf. Dann dessen Stammzertifikat (von der IT) in Ubuntu eintragen und den
  Block wiederholen:

  ```bash
  sudo cp <zertifikat>.crt /usr/local/share/ca-certificates/
  sudo update-ca-certificates
  ```
- **In `Suites` fehlt etwas:** die Zeile in der Datei so ergänzen und danach
  aktualisieren:

  ```bash
  sudo nano /etc/apt/sources.list.d/ubuntu.sources
  sudo apt clean && sudo apt update && sudo apt full-upgrade -y
  ```
:::

**ROS 2, MoveIt 2 und Python-Pakete installieren**

::: anwenden
```bash
# ROS 2, MoveIt 2 (mit Pilz und KDL) und moveit_py
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-moveit ros-jazzy-moveit-py

# optional: TRAC-IK als weiterer IK-Solver (Reiter "Kinematik")
sudo apt install -y ros-jazzy-trac-ik-kinematics-plugin

# Python-Pakete der Oberfläche
sudo apt install -y python3-tk python3-yaml python3-numpy python3-pil

# ROS in jedem neuen Terminal laden
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```
:::

::: pruefen
Kurztest von ROS 2 wie in der offiziellen Anleitung, in zwei Terminals; im
zweiten erscheinen die Nachrichten des ersten („I heard: …“), Ende mit Strg+C:

```bash
ros2 run demo_nodes_cpp talker          # Terminal 1
ros2 run demo_nodes_py listener         # Terminal 2
```
:::

::: fehler
- **`ros2: command not found`:** Die ROS-Umgebung ist nicht geladen. Ein neues
  Terminal öffnen oder `source /opt/ros/jazzy/setup.bash`.
- **apt meldet nicht erfüllbare Abhängigkeiten:** `Suites` prüfen (oben).
:::

Auf dem Entwicklungsrechner liegt über den apt-Paketen zusätzlich ein
Quellcode-Build von MoveIt 2.12.4 in `~/ws_moveit` (Overlay); `moveit_py` und
der gepatchte Pilz-Planner kommen von dort. Die apt-Pakete haben dieselbe
Version.

**Optional: Pilz mit einstellbarer Abtastzeit.** Das Feld „Abtastzeit“
(Abschnitt 5.3) wirkt nur mit einem gepatchten Pilz-Planner; sonst rechnet Pilz
fest mit 0,1 s. Dafür wird nur das Pilz-Paket aus dem Quellcode gebaut, in
einem eigenen Workspace über den apt-Paketen. Das Skript
`patch_pilz_sampling_time_1.py` liegt im Projektordner (Abschnitt 2.3).

::: anwenden
```bash
mkdir -p ~/ws_moveit/src && cd ~/ws_moveit/src
git clone -b jazzy --filter=blob:none --sparse \
    https://github.com/moveit/moveit2.git moveit2_src
cd moveit2_src && git sparse-checkout set moveit_planners/pilz_industrial_motion_planner
python3 ~/Display/patch_pilz_sampling_time_1.py \
    ~/ws_moveit/src/moveit2_src/moveit_planners/pilz_industrial_motion_planner
cd ~/ws_moveit
colcon build --packages-select pilz_industrial_motion_planner \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "source ~/ws_moveit/install/setup.bash" >> ~/.bashrc
```
:::

::: pruefen
Ob der Patch geladen ist, zeigt das Log von `move_group`
(`/tmp/urdf_gui_moveit_*/move_group.log`) mit der Zeile „PILZ-PATCH aktiv“.
Das Skript ist gegen Pilz 2.12.4 geprüft; mit `--pruefen` stellt es fest, ob
der Patch angewendet ist, mit `--zurueck` entfernt es ihn.
:::

### 2.5 Wrapper einrichten (Intrinsic, COPP)

Zwei Verfahren rechnen in einem eigenen kleinen Programm, einem *Wrapper*:
Intrinsic im `intrinsic_toppra_wrapper` (C++), COPP im `copp_wrapper` (Rust).
Beide liegen fertig gebaut im Projekt; eingerichtet wird nur, was man nutzt.

#### Intrinsic-Wrapper

Nur für das Verfahren Intrinsic. Der `intrinsic_toppra_wrapper` ist ein
kleines eigenes Programm, das Bahnkurven und TOPP-RA aus Intrinsic Core
aufruft. Er liegt fertig gebaut im Projekt unter
`intrinsic_toppra_wrapper/bin/`; Intrinsic Core und Bazel sind dafür **nicht**
nötig.

Voraussetzungen: Ubuntu 24.04 und ein x86-64-Prozessor mit AVX2, also Intel ab
Haswell von 2013 oder ein AMD mit AVX2; für diese Generation baut Intrinsic
Core. Prüfen mit `grep -m1 -o avx2 /proc/cpuinfo`, die Ausgabe muss `avx2`
lauten.

::: anwenden
Liegt das Projekt nicht unter `~/Display`, die erste Zeile anpassen.

```bash
W=~/Display/intrinsic_toppra_wrapper/bin/intrinsic_toppra_wrapper
chmod +x $W                             # Ausführrecht sicherstellen

# Pfad für Oberfläche und Launch dauerhaft festlegen
echo "export INTRINSIC_WRAPPER=$W" >> ~/.bashrc
source ~/.bashrc
```
:::

::: pruefen
```bash
echo $INTRINSIC_WRAPPER                 # zeigt den vollen Pfad
ls -l $INTRINSIC_WRAPPER                # -rwxr-xr-x … rund 5 MB
$INTRINSIC_WRAPPER --pruefen
```

Erwartete Ausgabe von `--pruefen`:

```text
intrinsic_toppra_wrapper Stand 3, intrinsic-core 20260922.0
ok
```

Zusätzlich ein Testauftrag ohne Oberfläche; die Antwort in
`/tmp/antwort.json` muss `"ok": true` enthalten:

```bash
cd ~/Display/intrinsic_toppra_wrapper
$INTRINSIC_WRAPPER beispiel_auftrag_wrapper.json /tmp/antwort.json
```
:::

::: fehler
- **„Ungültiger Maschinenbefehl“ bzw. „Illegal instruction“:** Dem Prozessor
  fehlt AVX2; der Wrapper läuft auf diesem Rechner nicht.
- **„No such file or directory“:** Das Projekt liegt nicht unter `~/Display`.
  Die erste Zeile unter Anwenden anpassen und die Zeile mit
  `INTRINSIC_WRAPPER` in `~/.bashrc` berichtigen (`nano ~/.bashrc`).
- **„Permission denied“:** Das Ausführrecht fehlt; `chmod +x $INTRINSIC_WRAPPER`.
:::

Ohne `INTRINSIC_WRAPPER` sucht die Oberfläche den Wrapper unter
`~/intrinsic-core/bazel-bin/…`, also dort, wo ihn nur ein Selbstbau ablegt.
Für einen einzelnen Start geht auch `intrinsic_wrapper:=…` (Abschnitt 3).

::: hinweis
**Selbst bauen ist nur nötig,** wenn jemand `intrinsic_toppra_wrapper.cc`
ändert oder auf ein anderes Release von Intrinsic Core wechselt. Dafür braucht
es Intrinsic Core, Bazel und rund 19 GB Platz; die Schritte stehen in
**Anhang B** am Ende dieses Teils.
:::

#### COPP-Wrapper

Nur für das Verfahren COPP und für `copp_bahn.py`. Der `copp_wrapper` ruft die
Löser TOPP3-SOCP, TOPP3-LP und COPP3-SOCP aus der Rust-Bibliothek (Crate)
[copp 0.2.2](https://docs.rs/crate/copp/0.2.2) auf. Er liegt fertig gebaut
unter `copp_wrapper/bin/`; Rust ist dafür **nicht** nötig, `moveit_py` auch
nicht.

Voraussetzungen: x86-64 mit Ubuntu 22.04 oder 24.04 (glibc ab 2.34). Einen
besonderen Prozessor braucht er nicht, er ist für x86-64 allgemein gebaut.

::: anwenden
Ohne weitere Angabe findet die Oberfläche den Wrapper selbst neben ihren
Programmdateien. Nötig ist nur das Ausführrecht:

```bash
chmod +x ~/Display/copp_wrapper/bin/copp_wrapper
```

Ein anderer Ort, etwa nach einem eigenen Bau, geht über die
Umgebungsvariable `COPP_WRAPPER` (dauerhaft in `~/.bashrc`) oder für einen
Start über `copp_wrapper:=…` (Abschnitt 3).
:::

::: pruefen
```bash
cd ~/Display
copp_wrapper/bin/copp_wrapper --pruefen
python3 copp_rechner.py --pruefen
```

Erwartete Ausgabe von `copp_wrapper --pruefen` (der Selbsttest rechnet mit
allen drei Lösern eine kleine Bahn):

```text
copp_wrapper Stand 1, copp 0.2.2
Selbsttest topp3_socp 2.824 s, topp3_lp 2.824 s, copp3_socp 2.826 s
ok
```

`copp_rechner.py --pruefen` nennt dazu `PyYAML ok` und endet ebenfalls mit
`ok`. Ein Testauftrag ohne Oberfläche; die Antwort muss `"ok": true`
enthalten:

```bash
copp_wrapper/bin/copp_wrapper copp_wrapper/beispiel_auftrag_copp.json /tmp/antwort.json
```
:::

::: fehler
- **„Permission denied“:** Das Ausführrecht fehlt; `chmod +x` wie oben.
- **„version `GLIBC_2.34' not found“:** Ubuntu älter als 22.04; der Wrapper
  muss dort selbst gebaut werden (Anhang C).
- **„Wrapper hat Stand 0, noetig ist 1“:** Ein fremdes Programm steht unter
  dem Pfad; `echo $COPP_WRAPPER` prüfen.
:::

::: hinweis
**Selbst bauen ist nur nötig,** wenn jemand die Quellen unter
`copp_wrapper/src/` ändert oder eine andere Fassung der Crate einsetzen will.
Dafür braucht es Rust (`cargo`) und eine Internetverbindung zu crates.io; die
Schritte stehen in **Anhang C** am Ende dieses Teils.
:::

### 2.6 Installation prüfen

::: pruefen
```bash
cd ~/Display
python3 test_fassung_2_3.py                  # Tests ohne ROS, am Ende "OK"
python3 test_fassung_2_4.py                  # ebenso (Humble und Jazzy)
python3 totg_rechner.py --pruefen            # Distribution, TOTG-Weg, "moveit_core 2.12.4 <pfad>", "ok"
python3 intrinsic_lin_rechner.py --pruefen   # "moveit_core … <pfad>" und "ok"
$INTRINSIC_WRAPPER --pruefen                 # "Stand 3, …" und "ok"
python3 test_fassung_2_5.py                  # COPP und An ROS 2, am Ende "OK"
python3 copp_rechner.py --pruefen            # "copp_wrapper Stand 1, copp 0.2.2" und "ok"
ros2 launch display_launch4.py               # Oberfläche und RViz2
```

- Der Pfad hinter `moveit_core` zeigt, welches MoveIt geladen wird:
  `/opt/ros/jazzy/…` (apt) oder `~/ws_moveit/install/…` (Overlay).
- In der Oberfläche **Parameter...** → **Neu starten**; nach einigen Sekunden
  steht in der Fußzeile `move_group  bereit`. Dann im Fenster „Punktfolge“ das
  Beispiel nacheinander mit Pilz, TOTG, Intrinsic und COPP planen.
:::

::: fehler
- **„double free or corruption“ nach dem „ok“:** entsteht beim Beenden von
  MoveItPy; das Ergebnis der Prüfung gilt trotzdem.
- **Eine Prüfung meldet einen Fehler statt „ok“:** bei `totg_rechner.py` und
  `intrinsic_lin_rechner.py` Abschnitt 2.4 (MoveIt, `moveit_py`) wiederholen,
  beim Wrapper Abschnitt 2.5.
- **Weitere Meldungen der Oberfläche:** Abschnitt 11.
:::

### 2.7 Ordnerstruktur

Auf dem Rechner:

```text
~/                                       Home-Verzeichnis in Ubuntu
├── Display/                             dieses Projekt (Ort frei wählbar)
├── ws_moveit/                           optional: Overlay mit gepatchtem Pilz
│   └── src/  build/  install/
│
│   nur beim Selbstbau des Wrappers (Anhang B):
├── intrinsic-core/                      Intrinsic Core 20260922.0
│   ├── intrinsic_toppra_wrapper/        Kopie der Wrapper-Quellen aus Display/
│   └── bazel-bin/intrinsic_toppra_wrapper/
│       └── intrinsic_toppra_wrapper     frisch gebautes Programm
└── .cache/bazel/                        Bazel-Cache (rund 19 GB)

│   nur beim Selbstbau des COPP-Wrappers (Anhang C):
├── .rustup/  .cargo/                    Rust und der Cache von crates.io

/opt/ros/jazzy/                          ROS 2 Jazzy und MoveIt 2 (apt)
/opt/ros/humble/                         statt dessen unter Humble (Abschnitt 2.8)
/tmp/urdf_gui_moveit_*/                  Arbeitsordner von move_group (zur Laufzeit)
/tmp/urdf_gui_totg_*/                    Arbeitsordner der Rechner (zur Laufzeit)
```

Im Projektordner:

```text
Display/
├── urdf_gui.py                      Oberfläche (Hauptprogramm)
├── display_launch4.py               Launch: Oberfläche und RViz2
├── display2.rviz                    RViz-Konfiguration
├── bmKinematic.urdf                 Standardmodell
├── bahn_viewer3.py                  Bahnansicht, eigenständig
├── einstellungen.py  stil.py  matrix.py  anzeige.py  urdf_modell.py
│   kinematik.py  ros_fassung.py  moveit_konfig.py  bahn.py
│   totg_prozess.py  bahn_uebergabe.py  ros_bruecke.py
│                                    Basismodule
├── konvention.py  sequenz.py  totg_folge.py  intrinsic_folge.py
│   copp_folge.py  totg_nachbau.py   Rechenmodule ohne Tk und ROS
├── totg_rechner.py  intrinsic_lin_rechner.py  copp_rechner.py
│                                    Rechner, laufen als Kindprozesse
├── copp_bahn.py                     COPP ohne Oberfläche (Abschnitt 7.6)
├── intrinsic_lin_auftrag.py         Joint Limits lesen; Hilfsskript
├── test_*.py  mutation_intrinsic_folge.py
│                                    Tests
├── intrinsic_toppra_wrapper/        Intrinsic-Wrapper: Quellen und bin/ (Abschnitt 2.5)
├── copp_wrapper/                    COPP-Wrapper: Quellen (Rust) und bin/ (Abschnitt 2.5)
├── patch_pilz_sampling_time_1.py    Patch für Pilz: einstellbare Abtastzeit
├── patch_lin_rechner_mimic_3.py     früherer Patch des LIN-Rechners
├── README.md  .gitignore  .gitattributes
├── docs/                            diese Dokumentation (Markdown, Bilder, PDF)
├── TCP_Fahrten/                     Bahnen als CSV (bahn_*, plan_*)
├── URDF_Speicher/                   Sicherungen der URDF
├── Übergabe/Bahnen/                 Punktliste und geplante Intrinsic-Bahnen zur Übergabe
└── archiv/                          frühere Fassungen, nur zum Nachlesen
```

Welche Datei wozu dient, beschreibt Teil I, Abschnitt 3.2; die Ablageorte zur
Laufzeit stehen in Abschnitt 12.

### 2.8 Unter ROS 2 Humble (Ubuntu 22.04)

Die Software läuft auch unter ROS 2 Humble. Welche Distribution geladen ist,
erkennt sie beim Start selbst; die Fußzeile zeigt `ROS 2 Humble` bzw.
`ROS 2 Jazzy`, das Protokoll nennt dazu die MoveIt-Fassung. Einzustellen gibt
es nichts. Die Abschnitte 2.1 bis 2.7 gelten mit diesen Abweichungen:

| Stelle | unter Humble |
|---|---|
| 2.1 Ubuntu unter WSL | `Ubuntu-22.04` statt `Ubuntu-24.04` (`wsl --install -d Ubuntu-22.04`); Humble braucht genau Ubuntu 22.04 |
| 2.4 Paketquelle | wie dort; `echo "$V $U"` zeigt `jammy` statt `noble`, in `Suites` entsprechend `jammy jammy-updates jammy-backports` |
| 2.4 Pakete | `ros-humble-…` statt `ros-jazzy-…`, siehe unten; TRAC-IK gibt es für Humble nicht als Paket |
| 2.4 Pilz-Patch | `git clone -b humble …`; das Skript erkennt Pilz 2.5.x selbst und wählt die passenden Anker |
| 2.5 Wrapper | unverändert; der fertige Wrapper braucht glibc ab 2.29, Ubuntu 22.04 hat 2.35 |
| Python | 3.10 statt 3.12 |

::: anwenden
```bash
# ROS 2, MoveIt 2 (mit Pilz und KDL) und moveit_py
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-moveit ros-humble-moveit-py

# Python-Pakete der Oberfläche
sudo apt install -y python3-tk python3-yaml python3-numpy python3-pil

# ROS in jedem neuen Terminal laden
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```
:::

::: pruefen
```bash
cd ~/Display
python3 ros_fassung.py               # "ROS 2 Humble (aus ROS_DISTRO), moveit_core 2.5.x: … Humble-Form"
python3 totg_rechner.py --pruefen    # "TOTG: Nachbau (totg_nachbau.py) …" und "ok"
python3 intrinsic_lin_rechner.py --pruefen   # "moveit_core 2.5.x <pfad>" und "ok"
```
:::

::: fehler
- **`intrinsic_lin_rechner.py --pruefen` meldet `moveit.planning` fehlt:**
  `sudo apt install ros-humble-moveit-py`. TOTG braucht es unter Humble nicht,
  Intrinsic schon (Kinematik).
- **Fußzeile zeigt `ROS 2 unbekannt`:** Die Oberfläche wurde ohne geladene
  ROS-Umgebung gestartet; `source /opt/ros/humble/setup.bash` und neu starten.
:::

Was sich in der Bedienung unterscheidet:

- **TOTG** rechnet unter Humble nicht MoveIt selbst, sondern der Nachbau
  `totg_nachbau.py`: derselbe Algorithmus wie MoveIt 2.12.4, in Python. Der
  Grund ist, dass `moveit_py` unter Humble (2.5.10) kein TOTG anbietet. Der
  Nachbau ist an den TOTG-Bahnen im Ordner `TCP_Fahrten/` abgeglichen, die
  MoveIt unter Jazzy gerechnet hat; er trifft sie auf etwa 1e‑5 Grad. In
  Bericht und CSV steht unter `moveit_version` zum Beispiel
  `2.12.4 nachgebaut (Python), geladen 2.5.10`.
- **Verzögerung (`dec`, Abschnitt 5.2)** liest Pilz unter Humble nicht;
  gebremst wird mit der Beschleunigungsgrenze. Steht ein anderer Wert im
  Feld, sagt das Protokoll beim Start von move_group, für welche Achsen.
- **„Bahn auf Kollisionen prüfen“ (Abschnitt 5.5):** Unter Humble prüft
  move_group jede fertige Bahn fest. „Aus“ gibt deshalb in der SRDF alle
  Linkpaare frei. Ein Start, der als einziger Punkt in Kollision liegt, wird
  unter Humble nicht abgelehnt.
- **TRAC-IK (Abschnitt 5.4)** steht unter Humble nur nach einem Quellbau zur
  Verfügung; ohne ihn meldet das Protokoll das beim Start von move_group.
  KDL und LMA sind in `ros-humble-moveit` enthalten.
- **COPP und „An ROS 2“** laufen unter Humble unverändert. Der `copp_wrapper`
  wurde unter Ubuntu 22.04 gebaut und getestet.

## 3 Starten und Beenden

In einem Terminal mit ROS-Umgebung:

```bash
source /opt/ros/jazzy/setup.bash        # unter Humble: /opt/ros/humble/setup.bash
cd ~/Display
ros2 launch display_launch4.py
```

Es öffnen sich das Hauptfenster und nach etwa 1,5 s RViz2. Die Fußzeile nennt
die geladene Distribution (`ROS 2 Jazzy` oder `ROS 2 Humble`). Varianten:

| Aufruf | Wirkung |
|---|---|
| `ros2 launch display_launch4.py urdf:=/pfad/robot.urdf` | anderes Modell laden |
| `… rviz:=false` | ohne RViz2 |
| `… software_gl:=false` | RViz mit Grafikkarte (unter WSL nicht verwenden) |
| `… intrinsic_wrapper:=/pfad/zum/intrinsic_toppra_wrapper` | anderer Ort des Intrinsic-Wrappers |
| `… copp_wrapper:=/pfad/zum/copp_wrapper` | anderer Ort des COPP-Wrappers (Standard: `copp_wrapper/bin/` im Projekt) |
| `python3 urdf_gui.py [URDF]` | nur die Oberfläche, ohne Launch (ohne Angabe: `bmKinematic.urdf`) |

**Beenden:** das Hauptfenster schließen. Gibt es ungespeicherte Änderungen am
Modell, fragt das Programm nach. Mit dem Hauptfenster enden auch RViz2,
`move_group` und alle Rechenprozesse.

### 3.1 Erste Schritte

1. Programm starten. Im Kopf steht der Robotername, darunter die Zahl der Links
   und Gelenke. Hinweise zur URDF erscheinen gelb im Meldungsfenster.
2. **Parameter...** öffnen und **Neu starten** drücken. Damit startet
   `move_group`, der Planner von MoveIt. Warten, bis in der Fußzeile
   `move_group  bereit` steht (einige Sekunden).
3. **Fahren...** öffnen, Zielwerte eintragen, **Planen**, dann
   **Fahrt starten**.
4. Wer die Bahn aufheben will, drückt vorher im Hauptfenster unter BAHN auf
   **Aufzeichnen** und danach **Export...**.
5. Die CSV mit `python3 bahn_viewer3.py <datei>` ansehen.

::: hinweis
Ohne gestarteten `move_group` lässt sich nur direkt stellen (Slider, Achsfelder,
Achs-Joggen). Planen, kartesisches Joggen und Punktfolgen brauchen ihn.
:::

## 4 Hauptfenster

![Hauptfenster (schematisch)](bilder/hauptfenster.svg){width=100%}

1. **STOP** – sperrt sofort alle Sollwerte. Eine laufende Fahrt wird über die
   Bremsrampe (0,4 s) angehalten, eine laufende Planung verworfen. Die Taste
   heißt danach **FREI** (grün); ein Druck darauf hebt STOP wieder auf.
   Die Anzeige in RViz läuft weiter.
2. **Robotername und Kennzahlen** – Zahl der Links und Gelenke, davon
   beweglich, und der Root-Link (in der Oberfläche „Wurzel“).
3. **Meldungsfenster** – alle Ereignisse mit Uhrzeit: schwarz Information,
   grün Erfolg, gelb Warnung, rot Fehler. Es hält die letzten 600 Zeilen.
4. **Tasten** – „Laden...“ (andere URDF), „Bearbeiten...“, „Fahren...“,
   „Punktfolge...“, „Parameter...“, „Speichern“ (nur aktiv bei ungespeicherten
   Änderungen; der Fenstertitel trägt dann ein `*`), „Speichern unter...“ und
   der Haken **TF senden**. Ohne Haken sendet die Oberfläche keine Lagen mehr;
   RViz verliert die Frames nach etwa 10 s.
5. **Reiter „Gelenke“ und „Links“** – Tabelle aller Gelenke mit Typ, aktuellem
   Wert (rad/m und grad/mm), Grenzen und Kette (Eltern > Kind); bzw. aller Links
   mit Masse, Schwerpunkt, Form und Farbe.
6. **FRAMES** – Lage jedes Links gegenüber dem Root-Link: X, Y, Z in m und die
   Winkel A, B, C in Grad in der gewählten Drehkonvention. Die Zeile des TCP ist
   grün hinterlegt, rot hinterlegt sind Links ohne Verbindung zum Root-Link.
   „Aufklappen“/„Einklappen“ öffnet bzw. schließt alle Zweige, „Ausblenden“
   klappt die ganze Karte weg (ein schmaler Streifen „FRAMES“ holt sie zurück).
7. **TCP-Zeile** – Lage des aktiven TCP, mit Bezug, Herkunft
   („gewaehlt“ oder „abgeleitet“) und Drehkonvention. Gelb heißt: B steht
   weniger als 1° neben einer Stellung, in der A und C nicht mehr eindeutig sind
   (Winkelsingularität der Darstellung, nicht des Roboters). Gibt es mehrere
   Endeffektoren und ist keiner gewählt, steht hier „Mehrere Endeffektoren,
   keiner gewaehlt“.
8. **Sollwerte, Reiter „Joint“ und „Kartesisch“** – siehe 4.1 und 4.2.
9. **BEWEGUNG (Neustart noetig)** – Bahngeschwindigkeit und
   Bahnbeschleunigung für LIN und CIRC. Die Felder zeigen von Anfang an die
   wirksamen Werte, dieselben wie im Parameterfenster unter „Kartesisch“.
   „Uebernehmen“ schreibt sie in die Parameter; sie wirken nach „Neu starten“
   von `move_group`. Die Bahnverzögerung wird dabei auf denselben Betrag
   gesetzt – das Meldungsfenster sagt es.
10. **BAHN** – Aufzeichnung der TCP-Bahn, siehe 4.4.
11. **Fußzeile** – Sitzungsdauer, geladene Datei, Zustand der Ablaufsteuerung
    (z. B. `BEREIT`, `PLANEN`, `FAHREN`), Zustand von `move_group`, Alter der
    letzten TF-Ausgabe und gemessener TF-Takt.

### 4.1 Achsen direkt stellen (Reiter „Joint“)

Je bewegliche Achse gibt es ein Zahlenfeld (Grad bei Drehachsen, Meter bei
Schubachsen), den Bereich aus der URDF und einen Slider.

- **Slider ziehen** – die Achse folgt sofort, RViz zeigt es unmittelbar.
  Pfeiltasten auf einem Slider gehen um genau eine Stufe. Das Mausrad
  verstellt bewusst nichts.
- **Wert eintippen** – übernommen wird mit Return, beim Verlassen des Feldes
  oder mit **Go**. Werte jenseits der URDF-Grenze werden auf die Grenze
  gesetzt.
- **Nullstellung** – alle Achsen auf 0.
- Gekoppelte Achsen (`<mimic>` in der URDF) haben keinen Slider; dort steht
  die Rechenvorschrift, z. B. `gekoppelt: -1 * joint6`.

Farben der Eingabefelder (gilt in allen Fenstern):

| Farbe | Bedeutung |
|---|---|
| weiß | Wert übernommen |
| gelb | auf die Grenze begrenzt (bzw. bei Overrides auf 100 %) |
| rot | nicht lesbar oder unzulässig, nichts übernommen |

Direkt gestellte Werte brauchen keinen `move_group` und keinen Plan. Sie
verwerfen aber einen gehaltenen Plan (der Startpunkt stimmt nicht mehr).

### 4.2 Reiter „Kartesisch“

Sechs Felder für eine Ziellage im Basissystem: X, Y, Z in m, A, B, C in Grad.

- **TCP uebernehmen** – trägt die aktuelle TCP-Lage ein.
- **Go** – prüft nur, ob die Eingabe lesbar ist, und schreibt sie ins
  Meldungsfenster. Es bewegt sich nichts.
- **Ins Fahrfenster** – öffnet das Fahrfenster im Zielraum „Kartesisch (IK)“
  mit diesen Werten. Dort wird geplant und gefahren.

### 4.3 Drehkonvention

Die Winkel A, B, C werden je nach Einstellung (Parameterfenster, Reiter
„Anzeige“) nach ZYX, ZYZ oder ZXZ gebildet. A ist immer die erste, C die
letzte Drehung. Standard ist ZYX (wie URDF und viele Industriesteuerungen:
A = Gieren um Z, B = Nicken um Y, C = Rollen um X). Die Einstellung wirkt sofort
auf alle Anzeigen und Eingabefelder, aber nicht auf die URDF: die
Bearbeiten-Fenster rechnen immer in ZYX (beschriftet „rpy … ZYX“).

### 4.4 Bahn aufzeichnen (Karte BAHN)

- **Aufzeichnen** startet die Aufzeichnung mit 25 Hz; die Taste heißt dann
  **Anhalten** (rot). Erneutes Aufzeichnen setzt eine angehaltene Aufnahme fort.
  Aufgezeichnet wird jede Bewegung – Slider, Joggen, Fahrten.
- Ein Punkt wird nur abgelegt, wenn sich etwas bewegt hat (0,5 mm Weg, 0,5°
  Drehung oder 0,5° bzw. 0,5 mm an einer Achse).
- **Verwerfen** löscht die Punkte (eine laufende Aufzeichnung sammelt weiter).
- **Export...** speichert eine CSV, vorgeschlagen in `TCP_Fahrten/` als
  `bahn_<Datum>_<Uhrzeit>.csv`.
- Die Zeile darunter zeigt Punkte, Dauer und gefahrenen Weg; „(Puffer voll)“
  heißt, dass vorne die ältesten Punkte herausfallen (ab 20 000 Punkten,
  etwa 13 Minuten).

Während einer Aufzeichnung lässt sich die Drehkonvention nicht umschalten. Ein
Modellwechsel oder ein anderer aktiver TCP verwirft die Aufzeichnung.

## 5 Fenster „Bewegungsparameter“

Geöffnet über **Parameter...**. Hier wird `move_group` gestartet und
konfiguriert. Die Werte zerfallen in zwei Gruppen:

- **Reiter „Fahrt“** – wirkt beim nächsten Auftrag, ohne Neustart.
- **alle anderen MoveIt-Reiter** (Überschrift „Neustart noetig“) – wirken erst,
  wenn `move_group` neu gestartet wird.
- **Reiter „Anzeige“** – wirkt sofort und betrifft nur die Darstellung.

| Taste | Wirkung |
|---|---|
| **Uebernehmen** | Werte prüfen und übernehmen. Läuft `move_group` und hat sich ein neustartpflichtiger Wert geändert, gilt er danach als „veraltet“. |
| **Neu starten** | Übernehmen und `move_group` mit dem aktuellen Modell neu starten. Die Oberfläche ist gesperrt, bis er antwortet (höchstens 25 s). |
| **Stoppen** | `move_group` beenden. |
| **Fremde beenden** | `move_group`-Prozesse beenden, die nicht von dieser Oberfläche stammen (nach Rückfrage). |

Die Statuszeile im Fuß zeigt denselben Text wie die Fußzeile des
Hauptfensters:

| Anzeige | Bedeutung |
|---|---|
| `move_group  aus` | nicht gestartet – Planen ist nicht möglich |
| `move_group  startet, wartet auf Antwort` | Hochlauf |
| `move_group  bereit, seit N s` | betriebsbereit |
| `move_group  keine Antwort, seit N s` | Prozess läuft, Services fehlen |
| `move_group  laeuft, aber veraltet` | Modell oder Parameter geändert – **Neu starten** |
| `move_group  beendet` / `fehler` | Prozess ist weg; die letzten Zeilen seiner Ausgabe stehen im Meldungsfenster |

### 5.1 Reiter „Fahrt“ (pro Auftrag)

| Feld | Einheit | Standard | Wirkung |
|---|---|---|---|
| Fahrart | – | PTP | PTP, LIN oder CIRC für das Fahrfenster; Anfangswert der Punktliste |
| Override Geschwindigkeit | % | 100 | Skalierung der Achs- bzw. Bahngeschwindigkeit (0 ist nicht erlaubt – MoveIt läse daraus 100 %) |
| Override Beschleunigung | % | 100 | Skalierung der Beschleunigung |
| Planungszeit | s | 5.0 | Zeit je Planungsversuch |
| Versuche | – | 1 | Planungsversuche; auch Faktor für den IK-Timeout |
| Zieltoleranz Achsen | deg | 0.1 | wie genau jede Achse ihr Ziel erreichen muss |
| Ueberschleifradius | m | 0.0 | Anfangswert `radius` der Punktliste |

Fahrart und die beiden Overrides stehen zusätzlich im Fahrfenster; beide
Fenster zeigen immer denselben wirksamen Wert.

### 5.2 Reiter „Achsgrenzen“ (Joint Limits, Neustart nötig)

Je bewegliche Achse vier Felder: Geschwindigkeit `v`, Beschleunigung `a`,
Verzögerung `dec` (negativ einzutragen) und Jerk `jerk`. **Ein leeres Feld
schaltet die Grenze aus.** „Aus URDF fuellen“ setzt die Werte zurück:
Geschwindigkeit aus der URDF, Beschleunigung = 2 × Geschwindigkeit,
Jerk = 10 × Beschleunigung. Pilz rechnet mit der strengsten Achse für alle;
TOTG und Intrinsic brauchen eine Beschleunigungsgrenze je Achse.

### 5.3 Reiter „Kartesisch“ (Neustart nötig)

| Feld | Einheit | Standard |
|---|---|---|
| Bahngeschwindigkeit | m/s | 1.000 |
| Bahnbeschleunigung | m/s² | 2.250 |
| Bahnverzoegerung | m/s² | −5.000 |
| Drehgeschwindigkeit | rad/s | 1.570 |
| Abtastzeit | s | 0.100 |

Diese Cartesian Limits gelten für LIN und CIRC mit Pilz. Die Abtastzeit wirkt nur mit
einem gepatchten Pilz-Planner (Abschnitt 2.4, sonst fest 0,1 s); halbieren verdoppelt etwa die
Planungszeit einer LIN-Bahn.

### 5.4 Reiter „Kinematik“ (Neustart nötig)

| Feld | Standard | Hinweis |
|---|---|---|
| Solver | KDL | KDL, TRAC-IK oder LMA |
| Zeitgrenze je Aufruf | 0.050 s | bei LIN mal Zahl der Stützpunkte – häufigste Ursache für lange Planungszeiten |
| Suchschrittweite | 0.005 rad | |
| Planungsgruppe (Planning Group) | `manipulator` | muss zur erzeugten SRDF passen |
| Tip-Link | leer | TCP für IK und Planung; leer = einziger Leaf-Link des Modells |
| KDL: Iterationen je Versuch / Konvergenzschwelle / Gewicht Drehung : Lage | 500 / 1e-5 / 1.0 | nur mit KDL |
| Nur Lage (`position_only_ik`) | aus | für LIN falsch – die Drehung wird dann nicht eingehalten |

### 5.5 Reiter „Pipeline“ (Neustart nötig)

| Haken | Standard | Bedeutung |
|---|---|---|
| Ruckig-Glaettung anhaengen | an | begrenzt den Jerk der Pilz-Bahn. **Für Punktfolgen mit Radius > 0 ausschalten** – beides zusammen scheitert in der Regel (Fehler 99999). |
| Bahn auf Kollisionen pruefen | an | prüft Start und Bahn auf Kollisionen der Links untereinander (ausgenommen die Paare der ACM in der SRDF). Grobe Ersatzkörper melden dabei Treffer, die es mechanisch nicht gibt; aus heißt „nicht geprüft“. |
| Ausfuehrung durch move_group zulassen | aus | nur einschalten, wenn ros2_control läuft. Die Oberfläche fährt selbst. |

### 5.6 Reiter „Anzeige“

Auswahl der Drehkonvention ZYX, ZYZ oder ZXZ (siehe 4.3), mit einer Tabelle der
Drehachsen und der Stellungen, an denen die Darstellung entartet (ZYX bei
B = ±90°, ZYZ/ZXZ bei B = 0° und 180°).

## 6 Fenster „Fahren“

![Fenster „Fahren“ (schematisch)](bilder/fahrfenster.svg){width=68%}

Das Fahrfenster trennt drei Handlungen: **Ziel setzen** (es bewegt sich nichts),
**Planen** (move_group rechnet, das Ergebnis wird gehalten) und
**Fahrt starten** (die gehaltene Bahn wird abgefahren).

1. **TCP-LAGE, GERECHNET** – die aktuelle Lage des TCP, auch während der Fahrt
   laufend aktualisiert. Das ist der Ist-Stand, kein Zielfeld.
2. **ZIELRAUM** – „Achsraum“ (Zielwerte je Achse) oder „Kartesisch (IK)“
   (Ziellage X … C). Beide Feldsätze bleiben erhalten; das Umschalten
   verwirft nur einen gehaltenen Plan.
3. **Zielzeile** – Zielwert, Einheit, Jogtasten **−**/**+** und der Bereich aus
   der URDF. Return in einem Zielfeld startet „Planen“.
4. **Ist-Werte** / **Nullstellung** übernehmen den aktuellen Stand bzw. Null als
   Ziel (im kartesischen Zielraum: **TCP uebernehmen**).
5. **FAHRPARAMETER** – Fahrart und die beiden Overrides (siehe 6.4).
6. **AUFTRAG** – Zustand und Plan: „kein Plan“, „Plan bereit N Punkte, T s“,
   „wird gefahren“.
7. **Planen** (blau), **Fahrt starten** (grün, nur mit gehaltenem Plan),
   **Bremsen** (rot).
8. **FAHREN (HALTEN)** – der Halte-Taster (siehe 6.3).

### 6.1 Planen und fahren

1. Zielraum wählen und Ziel eintragen.
2. **Planen**. Im Achsraum geht der Auftrag direkt an den Planner; im
   kartesischen Zielraum wird zuerst die Inverse Kinematics (IK) gerechnet (Zustand
   `IK`), die Lösung erscheint danach als Achsziel, und es wird automatisch
   weitergeplant (Zustand `PLANEN`).
3. War die Planung erfolgreich, steht „Plan bereit …“ da. Im Meldungsfenster
   stehen Planungszeit, Zahl der Stützpunkte und Bahndauer.
4. **Fahrt starten**. Die Bahn wird im 20-ms-Takt abgefahren; Sollwertfelder,
   Modell und Parameter sind währenddessen gesperrt.
5. **Bremsen** (oder STOP) führt die Bahn über 0,4 s auf Stillstand – auf der
   Bahn, ohne Sprung.

Nach der Fahrt meldet das Programm Takte, Bahnzeit, Wall-Clock-Zeit (in der Meldung
„Wanduhr“) und deren Abweichung.

### 6.2 Wann ein Plan verfällt

Ein gehaltener Plan gilt nur für den Achsstand, aus dem er gerechnet wurde. Er
wird verworfen (gelbe Meldung „Plan verworfen: …“), sobald

- eine Achse gestellt oder gejoggt wird,
- Fahrart oder ein Override geändert wird,
- der Zielraum umgeschaltet wird,
- ein anderes Modell geladen oder das Modell geändert wird.

Dann einfach erneut **Planen**.

### 6.3 Halte-Taster „FAHREN (HALTEN)“

Der Halte-Taster verbindet Planen und Fahren in einem Griff:

- **Drücken und halten** – es wird geplant und, sobald die Bahn da ist,
  sofort gefahren.
- **Loslassen** – bremst (0,4 s). Erst danach nimmt der Taster wieder an.
- Rutscht der Zeiger von der Taste, verliert das Fahrfenster den Fokus oder
  wird es geschlossen, wird ebenfalls gebremst. Ein Watchdog prüft das alle
  100 ms.
- Die Bahn endet an ihrem Ziel; weiteres Halten fährt nicht weiter. Für den
  nächsten Auftrag loslassen und neu drücken.

### 6.4 Fahrparameter

**Fahrart** (PTP, LIN, CIRC) gilt mit der Auswahl. Die **Overrides** gelten,
sobald die Eingabe fertig ist – mit Return oder beim Verlassen des Feldes;
Escape holt den wirksamen Wert zurück. Die Zeile darunter zeigt den
wirksamen Stand, z. B. `wirksam  PTP   v 100 %   a 100 %`, und meldet
„Eingabe offen“, solange ein Feld abweicht. Werte über 100 % werden auf 100 %
begrenzt, 0 oder negative Werte abgelehnt. CIRC braucht einen Zwischenpunkt,
den das Fahrfenster nicht kennt – für Fahrten aus diesem Fenster PTP oder LIN
nehmen.

### 6.5 Joggen

| | Achsraum | Kartesisch (IK) |
|---|---|---|
| Klick | 0,1° bzw. 10 mm | 10 mm bzw. 0,1° |
| Halten (ab 0,3 s) | 0,2 °/s bzw. 0,02 m/s | 0,02 m/s bzw. 0,2 °/s |
| braucht `move_group` | nein | ja (jeder Schritt eine IK-Anfrage) |
| Grenze | hält am URDF-Anschlag an | stoppt, wenn keine IK-Lösung gefunden wird |

Beim kartesischen Joggen zeigt eine Zeile unter den Feldern die
**Verstärkung** (wie viel Achsweg ein Millimeter Bahn kostet) und die
Auslastung der schnellsten Achse. Gelb ab 75 % der Achsgrenze heißt
Singularitätsnähe; rot über 100 % heißt, dass eine Gerade durch diese Stellung
von Pilz abgelehnt würde.

## 7 Fenster „Punktfolge“

![Fenster „Punktfolge“ (schematisch)](bilder/punktfolge_fenster.svg){width=100%}

1. **Statuszeile** – z. B. „5 Punkte, geprueft“, „Pilz: 412 Punkte, 4.08 s,
   1 Teilbahn(en) fahrbereit“ oder der Grund eines Fehlers.
2. **PUNKTLISTE** – Eingabefeld, beim ersten Öffnen mit einem Beispiel.
3. **BERICHT** – Ergebnis von Prüfung, IK-Kette und Planung.
4. **Verfahren** – Pilz, TOTG, Intrinsic oder COPP, dazu die Felder des
   Verfahrens (nicht zutreffende Felder sind grau). Die Felder von COPP stehen
   in einer zweiten Zeile darunter.
5. **Tasten** – „Pruefen“, „Lage anfuegen“, „Folge planen“, „Folge fahren“,
   „Bahn als CSV...“, „An ROS 2...“, „Schliessen“.

### 7.1 Punktliste schreiben

Eine Zeile je Punkt. Leerzeilen und alles hinter `#` werden ignoriert.

**Lage-Zeile:** `X Y Z A B C`, danach benannte Felder.

```text
0.50 0.00 0.80   0 90 0   fahrart=LIN tempo=80 radius=0.05 name=Anfahrt
```

X, Y, Z in Metern im Basissystem, A, B, C in Grad in der eingestellten
Drehkonvention.

| Feld | Werte | Bedeutung |
|---|---|---|
| `fahrart=` | `PTP`, `LIN` (`CIRC` siehe unten) | Bewegungsart zu diesem Punkt |
| `tempo=` | 0 < x ≤ 100 | Geschwindigkeits-Override in % |
| `beschleunigung=` | 0 < x ≤ 100 | Beschleunigungs-Override in % |
| `radius=` | ≥ 0 m | Überschleifradius an diesem Punkt; 0 = Genauhalt |
| `name=` | Text ohne Leerzeichen | Name im Bericht (sonst P1, P2, …) |

**Die Felder sind modal:** ein gesetzter Wert gilt für alle folgenden Zeilen,
bis er neu gesetzt wird – wie `F1000` im G-Code. Den Anfangszustand liefert
das Parameterfenster (Fahrart, Overrides, Überschleifradius). Der Bericht
zeigt geerbte Werte in runden Klammern.

**Achsziel-Zeile (J):** `J` und je bewegliche Achse ein Wert (Grad, bei
Schubachsen Meter), in der Reihenfolge des Fahrfensters, gekoppelte Achsen
ausgenommen.

```text
J 0 0 0 0 0 0 0   tempo=50 name=Null
```

Ein Achsziel fährt immer PTP ohne Überschleifen; `fahrart=` und `radius=` sind
dort nicht erlaubt, `tempo=`, `beschleunigung=` und `name=` schon. Achsziele
eignen sich als wiederholbarer Startpunkt, weil eine Lage bei sieben Achsen
mehrdeutig ist. Werte außerhalb der URDF-Grenzen sind ein Fehler (sie werden
nicht begrenzt).

Regeln, die „Pruefen“ meldet:

- Der **letzte Punkt braucht `radius=0`**.
- Bei Pilz und TOTG dürfen sich die **Überschleifkugeln** zweier Nachbarpunkte
  nicht überlappen: Radius(i) + Radius(i+1) < Abstand. Der Bericht zeigt je Paar
  Abstand, belegten und freien Platz. Bei Intrinsic und COPP ist das nur ein
  Hinweis.
- `CIRC` ist in der Punktliste derzeit nicht nutzbar: es gibt kein Feld für den
  nötigen Hilfspunkt, die Prüfung meldet deshalb immer einen Fehler.

**Lage anfuegen** hängt die aktuelle TCP-Lage als neue Zeile mit `radius=0` an
(„Teachen“: Roboter hinstellen, Lage übernehmen).

### 7.2 Verfahren wählen

| | Pilz | TOTG | Intrinsic | COPP |
|---|---|---|---|---|
| Rechnung | `move_group`, Service `/plan_sequence_path` | MoveIt-TOTG im Hilfsprozess `totg_rechner.py` | Intrinsic Core (Kurve, TOPP-RA) mit MoveIt-IK im Hilfsprozess | Crate `copp` (TOPP3/COPP3) im `copp_wrapper`, Hilfsprozess `copp_rechner.py` |
| Fahrarten | PTP, LIN | Gerade im Joint Space; LIN wirkt nicht (Warnung) | LIN und PTP | wie TOTG: Gerade im Joint Space |
| Radius 0 | Genauhalt | Genauhalt | Genauhalt | Genauhalt |
| Radius > 0 | Überschleifkugel mit diesem Radius | verschleifen mit `path_tolerance`, der Wert wird nicht gelesen | zwischen LIN-Zeilen: Eckenverrundung mit **einem** Radius für alle; sonst Überschleifen im Joint Space | überschleifen mit `path_tolerance` (C3-stetiger Bogen), der Wert wird nicht gelesen |
| Ruck (Jerk) | nicht begrenzt | nicht begrenzt | nicht begrenzt | **begrenzt** je Achse (`jerk` aus Abschnitt 5.2) |
| Tempo/Beschleunigung | je Punkt | ein Wert für die ganze Folge | ein Wert für die ganze Folge | ein Wert für die ganze Folge; der Ruck folgt der Beschleunigung |
| Voraussetzung | Ruckig aus bei Radius > 0 | `move_group` aus dem Parameterfenster gestartet und nicht veraltet | wie TOTG, zusätzlich Wrapper und Tip-Link | wie TOTG, zusätzlich Wrapper (Abschnitt 2.5) |
| Rechenzeit | Sekundenbruchteile | einige Sekunden (MoveIt startet) | länger; Timeout 5 min | Zehntelsekunden bis einige 10 s je Abschnitt (viele Ecken); Timeout 5 min |

Felder in der Verfahrenszeile:

| Feld | Einheit | Standard | gilt für | Bedeutung |
|---|---|---|---|---|
| `path_tolerance` | rad | 0.1 | TOTG, COPP | Verschleifen an den Ecken im Joint Space (> 0 … 10): größte Abweichung vom Punkt |
| `resample_dt` | s | 0.01 | TOTG, Intrinsic, COPP | Abstand der ausgegebenen Stützpunkte (1e-4 … 1) |
| `rundung_rot` | rad | 0.1 | Intrinsic | Verrundung der Drehung an den Ecken |
| `gelenk_abtastung` | rad | 0.05 | Intrinsic | Abstand der Stützpunkte im Joint Space; zu grob → kurze Ecken verschwinden |
| `ueberschleifen` | rad | 0.2 | Intrinsic | Überschleifen im Joint Space (Standard wie Intrinsic) |
| `v_bahn` | m/s | leer | Intrinsic | Obergrenze der TCP-Geschwindigkeit (leer = keine), mal Override |
| `a_bahn` | m/s² | leer | Intrinsic | Obergrenze der TCP-Beschleunigung (leer = keine), mal Override |
| `COPP Loeser` | – | TOPP3-SOCP | COPP | TOPP3-SOCP, TOPP3-LP oder COPP3-SOCP (siehe unten) |
| `stuetzabstand` | rad | 0.005 | COPP | Abstand der Stützstellen, an denen der Löser die Grenzen hält (1e-4 … 0.5); kleiner = genauer, aber langsamer |
| `w_energie` | – | 0.1 | COPP3-SOCP | Gewicht der Energie gegen die Fahrzeit (0 … 1000) |
| `w_ruckvar` | – | 0 | COPP3-SOCP | Gewicht der Momentvariation gegen die Fahrzeit (0 … 1000) |

**Die drei Löser von COPP:**

- **TOPP3-SOCP** – zeitoptimal unter Geschwindigkeits-, Beschleunigungs- und
  Ruckgrenzen. Die Voreinstellung.
- **TOPP3-LP** – dasselbe Ziel mit einer linearen Näherung; meist etwas
  schneller gerechnet, bei sehr engen Ruckgrenzen kann die Bahn etwas
  langsamer ausfallen.
- **COPP3-SOCP** – wägt die Fahrzeit gegen Energie (`w_energie`) und
  Momentvariation (`w_ruckvar`) ab. Mit größerem `w_energie` wird die Bahn
  sanfter und länger. „Moment“ heißt hier Achsbeschleunigung, normiert mit
  ihrer Grenze; ein Robotermodell mit Massen gibt es nicht. Mit 0 und 0
  rechnet COPP3 zeitoptimal wie TOPP3.

Der Löser hält die Grenzen an seinen **Stützstellen**. Danach prüft COPP
jedes Intervall auch dazwischen; liegt eine Grenze dort um mehr als 0,5 %
darüber, wird das Intervall geteilt und neu gerechnet, höchstens fünfmal
(„Verfeinerungsrunden“ im Bericht). Bei langen Abschnitten mit vielen engen
Ecken kostet das Rechenzeit; ein Rest steht im Bericht. **TOPP3-LP** ist
nahe den Halten numerisch empfindlich: Ein unbrauchbares Profil lehnt COPP
ab („… lieferte ein unbrauchbares Profil …“ oder „numerisch instabil“);
dann TOPP3-SOCP wählen.

Die Ruckgrenzen stehen im Fenster „Bewegungsparameter“, Reiter
„Achsgrenzen“, Spalte `jerk` (Abschnitt 5.2; Standard 10 × Beschleunigung)
und gelten erst nach **Neu starten** von `move_group`. Eine leere Spalte
`jerk` ist für COPP ein Fehler. Gefahren wird, wie bei TOTG, auf Geraden im
Joint Space; an verschliffenen Punkten liegt ein Bogen, der stetig in Lage,
Richtung, Krümmung und deren Änderung anschließt – nur so bleibt der Ruck
begrenzt.

Umschalten des Verfahrens verwirft die Fahrbereitschaft einer geplanten Folge,
nicht deren Ergebnis; die CSV lässt sich weiter schreiben.

### 7.3 Prüfen, planen, fahren

1. **Pruefen** – liest die Liste und prüft Format, Grenzen und Radien, ohne
   `move_group`. Alle Fehler erscheinen auf einmal im Bericht.
2. **Folge planen** – prüft erneut und löst dann jeden Lagepunkt über die
   Inverse Kinematics (IK) auf, jeweils mit der Lösung des Vorgängers als Startwert
   (Zustand `FOLGE IK`). Je Punkt erscheinen im Bericht die Achswerte und der
   größte Achsschritt; über 90° wird die Zeile gelb (Wechsel des
   IK-Asts). Danach rechnet das gewählte Verfahren (Zustand
   `FOLGE`).
3. Im Bericht stehen danach Planungszeit, Zahl der Teilbahnen, Stützpunkte,
   Bahndauer und je Zwischenpunkt die **Ecken**: kleinster Abstand der geplanten
   TCP-Bahn zum Punkt (mm), Geschwindigkeit dort (mm/s) und Zeitpunkt. Am Ende
   steht „Fahrbereit“.
4. **Folge fahren** – fährt die Folge wie eine Einzelfahrt ab. Das geht nur aus
   genau dem Achsstand, in dem geplant wurde; wer dieselbe Folge zweimal fahren
   will, plant sie zweimal.
5. **Bahn als CSV...** – schreibt die *geplante* Bahn (alle Stützpunkte,
   ungefiltert) mit Verfahren, Parametern und Eckwerten im Dateikopf, als
   `plan_<verfahren>_<Datum>_<Uhrzeit>.csv`. Seit 2.5 auch lange Folgen
   vollständig (vorher fehlte über 20 000 Punkten still der Anfang).
6. **An ROS 2...** – gibt die geplante Folge an ROS 2 weiter (Abschnitt 7.5).

Bremsen oder STOP während der IK-Kette oder der Rechnung bricht die Planung ab.

### 7.4 Bericht lesen

| Darstellung | Bedeutung |
|---|---|
| `(10%)` | Wert aus dem Modalzustand geerbt, nicht in der Zeile gesetzt |
| `[PTP]`, `[0 m]` | vom Achsziel festgelegt |
| gelbe IK-Zeile | Achssprung über 90° zwischen zwei Punkten |
| „1 Teilbahn(en)“ bei Pilz | alle Übergänge verschmolzen, kein Zwischenhalt |
| „N Teilbahnen“ bei Pilz | an N − 1 Übergängen wird angehalten |
| „Abschnitt(e)“ bei TOTG/Intrinsic | Stücke zwischen Genauhalten und Umkehrpunkten |
| „Ecken … Abstand … v …“ | gemessene Bahnabweichung und Geschwindigkeit an jedem Zwischenpunkt |
| „COPP TOPP3-SOCP (copp 0.2.2, Wrapper Stand 1) …“ | Löser, Abschnitte, Punkte und Stützstellen je Abschnitt, Zahl der Lösungen und der Verfeinerungsrunden |
| „Achsgrenzen an den Stuetzstellen: v bis …, a bis …, Ruck bis … (eingehalten)“ | höchste Auslastung der Grenzen dort, wo der Löser sie hält; 1.0000 = Grenze erreicht |
| „abgetastet … (bis 0.191 % darueber, zwischen den Stuetzstellen)“ | zwischen den Stützstellen knapp über der Grenze; kleinerer `stuetzabstand` verringert das |
| „COPP: Ueberschleifen an P1: Abweichung 0.0136 statt 0.0500 rad …“ | der Bogen passte nicht ganz zwischen die Nachbarpunkte und wurde kleiner |
| „Kennwerte: Energie …, Momentvariation …, Zielwert …“ | Maßzahlen der Bahn zum Vergleich der Löser |

### 7.5 An ROS 2 weitergeben

Die Taste **An ROS 2...** öffnet ein kleines Fenster. Es gibt die zuletzt
geplante Folge weiter – gleich, mit welchem Verfahren sie geplant wurde. Die
Wege lassen sich einzeln an- und abwählen:

| Weg | Standard | Was passiert |
|---|---|---|
| JointTrajectory auf Thema | an, `/urdf_gui/geplante_bahn` | die Bahn als `trajectory_msgs/JointTrajectory` (Achsen, Zeiten, Lagen, Geschwindigkeiten); wer sich später anmeldet, bekommt die letzte Bahn noch |
| FollowJointTrajectory an Aktion | aus, `/joint_trajectory_controller/follow_joint_trajectory` | die Bahn als Ziel an einen Controller (ros2_control); der Bericht meldet Annahme und Ergebnis (`SUCCESSFUL` oder den Fehler) |
| DisplayTrajectory für RViz | an, `/display_planned_path` | RViz zeigt die Bahn mit der Anzeige „Trajectory“ als Animation mit Spur |

Gesendet werden die beweglichen Achsen ohne gekoppelte (Mimic-)Achsen. Über
`/joint_states` – also für die Anzeige in RViz wie beim Fahren – fährt
weiterhin **Folge fahren**.

::: anwenden
In RViz die Anzeige **Trajectory** im Bereich „Displays“ anhaken (sie steht
in `display2.rviz`, ist aber aus, damit RViz schneller startet). Dann im
Folgenfenster **An ROS 2...** → **Senden**.
:::

::: fehler
- **„Aktionsserver … antwortet nicht (5 s). Laeuft der Controller?“:** Unter
  dem Namen läuft kein Controller; Namen prüfen mit `ros2 action list`.
- **„… Ziel abgelehnt“ oder `INVALID_JOINTS`:** Der Controller kennt andere
  Achsen als die Bahn.
- **„DisplayTrajectory … 0 Abonnent(en)“:** RViz läuft nicht oder die Anzeige
  „Trajectory“ ist aus.
- **„ROS 2 laeuft nicht“:** Die Oberfläche wurde ohne ROS-Umgebung gestartet.
:::

### 7.6 Ohne Oberfläche: `copp_bahn.py`

`copp_bahn.py` plant mit COPP ohne Oberfläche, schreibt die CSV und gibt die
Bahn an ROS 2 weiter. Als Eingabe dient der Auftrag, den die Oberfläche für
jede TOTG- und COPP-Folge unter `/tmp/urdf_gui_totg_*/auftrag.json` ablegt; er
bleibt liegen, bis der nächste Auftrag beginnt oder die Oberfläche endet.
Darin stehen Achsziele, Abschnitte, Overrides und die Parameterdatei mit den
Grenzen.

::: anwenden
```bash
cd ~/Display
python3 copp_bahn.py --pruefen
A=$(ls -td /tmp/urdf_gui_totg_*/auftrag.json | head -1)   # jüngster Auftrag

python3 copp_bahn.py planen $A                              # TOPP3-SOCP, CSV nach TCP_Fahrten/
python3 copp_bahn.py planen $A --loeser COPP3-SOCP --w-energie 0.3
python3 copp_bahn.py planen $A --loeser TOPP3-LP --path-tolerance 0.02 --override-v 50
```

Mit `source /opt/ros/<distro>/setup.bash` geht die Bahn danach gleich weiter:

```bash
python3 copp_bahn.py planen $A --ros thema,anzeige
python3 copp_bahn.py senden TCP_Fahrten/plan_copp_topp3_socp_….csv --ros aktion \
    --aktion /joint_trajectory_controller/follow_joint_trajectory
python3 copp_bahn.py senden TCP_Fahrten/plan_totg_….csv --ros gelenke --tempo 0.5
```
:::

| Option | Bedeutung |
|---|---|
| `--loeser`, `--path-tolerance`, `--resample-dt`, `--stuetzabstand`, `--w-energie`, `--w-ruckvar`, `--iterationen` | wie die Felder im Folgenfenster |
| `--runden N`, `--ziel-rel X` | Verfeinerung zwischen den Stützstellen: höchstens N Runden (Standard 5, 0 = aus), erlaubte Überschreitung X (Standard 0.005) |
| `--override-v`, `--override-a` | Overrides in Prozent, statt der Werte im Auftrag |
| `--csv DATEI`, `--keine-csv` | Ziel der CSV (Standard `TCP_Fahrten/plan_copp_<loeser>_<zeit>.csv`) |
| `--antwort DATEI` | die vollständige Antwort des Rechners als JSON ablegen (auch mit Beschleunigung und Ruck je Punkt) |
| `--tcp LINK`, `--urdf DATEI`, `--drehkonvention` | für die CSV; sonst Tip der Gruppe und URDF aus der Parameterdatei, ZYX |
| `--ros WEGE` | `thema`, `aktion`, `anzeige`, `gelenke`, durch Komma getrennt |
| `--thema`, `--aktion`, `--tempo` | Name des Themas, der Aktion; Zeitfaktor beim Abspielen |

`senden` nimmt jede CSV der Oberfläche, auch von Pilz, TOTG und Intrinsic,
oder eine mit `--antwort` abgelegte Antwort. Der Weg `gelenke` spielt die
Bahn in Echtzeit über `/joint_states` ab; das darf nicht neben der laufenden
Oberfläche geschehen, die selbst `/joint_states` sendet. Ohne Oberfläche
braucht RViz dafür einen `robot_state_publisher`, der aus `/joint_states` die
Frames rechnet:

```bash
ros2 run robot_state_publisher robot_state_publisher \
    --ros-args -p robot_description:="$(cat bmKinematic.urdf)"
```

Die CSV von `copp_bahn.py` hat dasselbe Format wie der Export der Oberfläche
und lässt sich in der Bahnansicht neben anderen Bahnen öffnen (Abschnitt 9).

## 8 Fenster „URDF bearbeiten“

![Fenster „URDF bearbeiten“ (schematisch)](bilder/editor_fenster.svg){width=100%}

1. **STRUKTUR** – der Gelenkbaum: Kästen sind Links, Linien Gelenke
   (gestrichelt = fest). Ein Klick wählt ein Gelenk (ein Klick auf einen Kasten
   wählt das Gelenk, das zu ihm führt). Der Teilbaum darunter wird blau getönt –
   genau das, was „Gelenk und Teilbaum loeschen“ entfernen würde.
2. **Schaltflächen im Baum** – steht der Zeiger über einem Kasten, erscheinen
   „Anhaengen“ und „Aussehen“; über einer Linie „Einfuegen“ und
   „Herausnehmen“.
3. **Gelenk** und **Typ** – Auswahl des Gelenks und Typ (revolute, continuous,
   prismatic, fixed). Der Typ schaltet nur die Felder um; geschrieben wird mit
   „Uebernehmen“.
4. **Gelenkfelder** – NAME mit eigener Taste „Umbenennen“; LAENGE (Ursprung
   X, Y, Z in m); WINKEL (Roll, Pitch, Yaw in Grad, immer ZYX); ACHSE;
   AUSLENKUNG (min/max in Grad bzw. m); KOPPLUNG („folgt“, Faktor, Versatz,
   Taste „Kopplung setzen“ – wird als `<mimic>` in die URDF geschrieben).
   „Feld zuruecksetzen“ lädt die Werte des Gelenks neu.
5. **STRUKTUR-Tasten** – „Glied anhaengen...“, „Glied einfuegen...“, „Glied
   herausnehmen...“, „Aussehen...“, „Frames und Werkzeuge...“, „Gelenk und
   Teilbaum loeschen“, „Rueckgaengig“ (bis 25 Schritte).
6. **Datei** – „Speichern“, „Speichern unter...“, „Datei neu laden“ (verwirft
   ungespeicherte Änderungen). Darunter der Sicherungsordner.
7. **Reiter „Koerper“** – Aussehen eines Links (siehe 8.2).

### 8.1 Was bei jeder Änderung passiert

- Jede Änderung wird vor dem Übernehmen geprüft (Namen, ein Root-Link, keine
  Kreise, gültige Grenzen und Achsen, Kopplungen). Ist etwas ungültig, erscheint
  ein Dialog und das Modell bleibt unverändert.
- Übernommene Änderungen sind sofort in RViz sichtbar, aber **noch nicht
  gespeichert** (Fenstertitel mit `*`).
- Ein laufender `move_group` gilt danach als **veraltet**: vor dem nächsten
  Planen im Parameterfenster **Neu starten**.
- **Speichern** überschreibt die Datei; die vorherige Fassung wird mit
  Zeitstempel in `URDF_Speicher/` gesichert. **Speichern unter...** legt eine
  neue Datei an, an der danach weitergearbeitet wird.
- Während einer Fahrt oder Planung sind alle Modelländerungen gesperrt.

### 8.2 Unterfenster

| Fenster | Felder | Hinweis |
|---|---|---|
| **Glied anhaengen** | neuer Link, „haengt an“, Gelenkname, Typ, Länge (Standard Z = 0,1 m), Winkel, Achse (0 0 1), Auslenkung (−180 … 180) | neuer Link ohne Masse und Geometrie |
| **Glied einfuegen** | wie oben, Vorgabe überall 0; Haken „Lage von … und allem dahinter beibehalten“ | setzt ein Glied vor das gewählte Gelenk; zeigt die Kette vorher/nachher |
| **Glied herausnehmen** | Haken „Lage der nachfolgenden Glieder beibehalten“ | nachfolgende Gelenke wandern eine Stufe hoch; bei beweglichem Gelenk fällt ein Freiheitsgrad weg |
| **Frames und Werkzeuge** | Rolle „Werkzeug (TCP)“ oder „Bezug (Basis)“, Framename, Gelenkname, „haengt an“, Länge, Winkel; **AKTIVER TCP** mit „Setzen“; Liste der festen Frames | ein Werkzeug wird als festes Gelenk unten an die Kette gehängt, ein Bezug als neuer Root-Link darüber. Der aktive TCP gilt für Anzeige und Aufzeichnung sofort, für die Planung nach Neustart von `move_group`; eine laufende Aufzeichnung wird verworfen. |
| **Reiter „Koerper“** | Link, Form (box, cylinder, sphere, mesh), Name, Größe, Ursprung (mit „Z = halbe Hoehe“), Winkel, Farbe („Waehlen...“), Deckung; Haken „Kollisionskoerper mitziehen“ | ändert `<visual>` (und wahlweise `<collision>`) |

## 9 Bahnansicht (`bahn_viewer3.py`)

![Bahnansicht (schematisch)](bilder/bahnviewer.svg){width=100%}

Die Bahnansicht ist ein eigenes Programm. Sie braucht kein ROS und keine URDF
und läuft auch neben der Oberfläche oder auf einem anderen Rechner.

```bash
python3 bahn_viewer3.py                                   # leer starten
python3 bahn_viewer3.py TCP_Fahrten/bahn_20261005_101500.csv
python3 bahn_viewer3.py plan_pilz_….csv plan_totg_….csv   # vergleichen
python3 bahn_viewer3.py --pruefen TCP_Fahrten/*.csv       # nur einlesen
```

1. **Werkzeugleiste** – „CSV laden...“ (ersetzt), „Hinzufuegen...“ (weitere
   Bahn), „Neu laden“, „Ansicht“ (Iso, XY Draufsicht, XZ vorne, YZ seitlich),
   „Einpassen“, „Raeume...“, „Bild speichern...“ (JPEG/PNG mit Pillow, sonst
   PostScript), „Toolbox“ (Fenster ein-/ausblenden).
2. **BAHNEN** – je geladene Bahn: Farbfeld (Klick wählt die Farbe),
   Sichtbarkeit, Auswahl der aktiven Bahn, Entfernen (×) und Kennwerte
   (Punkte, Dauer, Weg, Höchstgeschwindigkeit).
3. **DARSTELLUNG** – Bahnlinie und -dicke, Punkte, Dreibeine (jeder n-te Punkt),
   Modell (alle Frames entlang der Kette, wenn die CSV sie enthält), Dreibein je
   Frame, Modell aller Bahnen, Modell als Schatten, **Einfaerbung** (einfarbig,
   Geschwindigkeit, Zeit, Höhe Z – über alle sichtbaren Bahnen gleich skaliert),
   Bahnnamen, Bodengitter, Räume.
4. **ABLAUF** – „Start“/„Pause“, „Anfang“, Tempo (0,25× … 10×), „zeitlicher
   Ablauf“, „nur bis Marker zeichnen“ und der Slider für den Marker. Die
   Marker der anderen Bahnen laufen zur gleichen Zeit seit Bahnbeginn mit –
   so lassen sich zwei Verfahren direkt vergleichen.
5. **Schieben / Drehen, − / +** – Modus der linken Maustaste und Zoom.
6. **3D-Szene** – roter Marker = aktuelle Stelle der aktiven Bahn.
7. **Fußzeile** – Kennwerte der aktiven Bahn und Werte am Marker (Zeit, Lage,
   Winkel).

| Bedienung | Wirkung |
|---|---|
| linke Maustaste ziehen | drehen oder schieben (je nach Modus) |
| rechte/mittlere Maustaste ziehen | immer schieben |
| Mausrad | zoomen am Zeiger |
| Leertaste | Ablauf starten/anhalten |
| ← / → | Marker einen Punkt zurück/vor |
| F | einpassen |

**Räume** sind Quader (X/Y/Z min/max), etwa Arbeitsraum oder Hindernisse:
„Hinzufuegen“, „Aendern“, „Loeschen“, „Sichtbar“, „Aus Bahn“ (Quader um die
aktive Bahn), Laden/Speichern als JSON; Doppelklick schaltet die Sichtbarkeit.

## 10 Sperren und Sicherheit im Programm

- **STOP** sperrt alle Sollwerte und bremst; „FREI“ hebt das auf.
- Während `IK`, `PLANEN`, `FOLGE IK`, `FOLGE`, `FAHREN` und `BREMSEN` sind
  Modell, Parameter, Sollwerte und Zielfelder gesperrt; die Fußzeile zeigt den
  Zustand. Gesperrte Tasten sind grau.
- Angehalten wird immer über eine Rampe von 0,4 s auf der Bahn, nie durch einen
  Sprung.
- Gefahren wird eine Bahn nur aus dem Achsstand, für den sie gerechnet wurde.
- Planen braucht einen eigenen, bereiten und nicht veralteten `move_group`.

## 11 Meldungen und Fehlerbehebung

| Meldung (Auszug) | Ursache | Abhilfe |
|---|---|---|
| „move_group antwortet nicht. Im Parameterfenster starten …“ | `move_group` nicht gestartet | Parameter... → **Neu starten** |
| „move_group liest ein anderes Modell als dieses. Erst neu starten.“ / Fußzeile „laeuft, aber veraltet“ | Modell, TCP oder neustartpflichtige Parameter geändert | **Neu starten** |
| „move_group meldet sich seit 25 s nicht …“ | Hochlauf gescheitert (Planning Group passt nicht zur SRDF, `/joint_states` fehlt …) | letzte Zeilen von `move_group` im Meldungsfenster lesen |
| „N move_group laufen bereits (PID …)“ | Reste eines früheren Programmlaufs bieten dieselben Services an | **Fremde beenden** |
| „Keine IK-Loesung …“ + „Gefragt war …“ | Lage außerhalb des Arbeitsraums, Drehung nicht erreichbar, oder Zeitgrenze zu knapp | Lage prüfen; Kinematik → Zeitgrenze erhöhen |
| „Kein eindeutiger Endeffektor“ / „Mehrere Endeffektoren, keiner gewaehlt“ | Modell hat mehrere Leaf-Links (Endeffektoren) | Frames und Werkzeuge → **AKTIVER TCP** setzen (oder Kinematik → Tip-Link), dann Neu starten |
| „Plan verworfen: …“ / „Achsstand hat sich seit dem Planen geaendert“ | nach dem Planen bewegt oder Parameter geändert | neu planen |
| „/plan_sequence_path fehlt …“ | `move_group` ohne die Parameter dieser Oberfläche gestartet | aus dem Parameterfenster neu starten |
| Warnung „Ruckig-Glaettung ist eingeschaltet und es stehen Radien ueber null …“ | Ruckig und Überschleifen vertragen sich nicht | Pipeline → Ruckig aus, Neu starten |
| „… Ueberschleifkugeln ueberlappen …“ | Radien zu groß für den Punktabstand | Radien verkleinern (Bericht zeigt den freien Platz) |
| „letzter Punkt traegt Radius …“ | letzte Zeile mit Radius > 0 | `radius=0` in die letzte Zeile |
| „TOTG kennt einen Override fuer die ganze Bahn …“ (ebenso Intrinsic) | `tempo`/`beschleunigung` wechseln in der Liste | nur einmal am Anfang setzen |
| „Intrinsic verrundet die ganze Kurve mit einem Wert …“ | verschiedene Radien > 0 zwischen LIN-Zeilen | einen gemeinsamen Radius verwenden |
| „TOTG/Intrinsic braucht die Parameterdatei des laufenden move_group …“ | `move_group` fehlt oder ist veraltet | Neu starten |
| „Intrinsic-Wrapper nicht ausfuehrbar …“ | `INTRINSIC_WRAPPER` nicht gesetzt, Pfad falsch oder Ausführrecht fehlt | Abschnitt 2.5: Pfad setzen, `chmod +x`; für einen Start auch `intrinsic_wrapper:=…` |
| „copp_wrapper nicht ausfuehrbar …“ | Ausführrecht fehlt oder `COPP_WRAPPER` zeigt ins Leere | Abschnitt 2.5: `chmod +x copp_wrapper/bin/copp_wrapper`; `echo $COPP_WRAPPER` |
| „Achsgrenzen nicht lesbar: Gelenk … ohne Ruckgrenze …“ | Spalte `jerk` der Achsgrenzen leer | Bewegungsparameter → Achsgrenzen → `jerk` eintragen, Neu starten |
| „COPP: … fand keine Loesung …“ | Grenzen und Bahn vertragen sich nicht, oder der Löser kam nicht zum Ende | `stuetzabstand` vergrößern, anderen Löser versuchen; Ausgabe des Rechners steht darunter |
| „… lieferte ein unbrauchbares Profil …“ / „Zeitgesetz … numerisch instabil“ / „(ds/dt)^2 < 0“ | meist TOPP3-LP nahe einem Halt | TOPP3-SOCP oder COPP3-SOCP wählen |
| „zwischen den Stuetzstellen bis … % ueber einer Grenze“ | Rest nach der Verfeinerung | kleineren `stuetzabstand`; mit `copp_bahn.py` auch `--runden` erhöhen |
| „Wegpunkt … liegt innerhalb eines Abschnitts, hat aber kein Ueberschleifen“ | Abschnitte passen nicht zu den Radien (nur bei Aufträgen von Hand) | Radius 0 nur an Abschnittsgrenzen |
| „An ROS 2: Aktionsserver … antwortet nicht …“ | kein Controller unter diesem Namen | Abschnitt 7.5 |
| „Halte-Taster nimmt nicht an: es wird noch gebremst …“ | Bremsrampe läuft | kurz warten, neu drücken |
| „Drehkonvention nicht umgeschaltet: eine Aufzeichnung laeuft“ | Aufzeichnung aktiv | Aufzeichnung anhalten |
| „Keine TF-Ausgabe seit … s“ | TF angehalten oder ROS-Takt gestört | Haken „TF senden“ prüfen; sonst Programm neu starten |
| Fehlercode −10 „Startzustand in Kollision“ | grobe Ersatzkörper berühren sich | Pipeline → Kollisionsprüfung aus (bewusst), Neu starten |

### 11.1 Fehlercodes von MoveIt

| Code | Text in der Oberfläche | typische Ursache |
|---|---|---|
| 1 | Erfolg | – |
| 0 | Keine Antwort | Auftrag kam bei keinem Planner an (Pipeline, Pilz installiert?) |
| 99999 | Fehlgeschlagen | Sammelfehler eines Planners; Grund nur in der Ausgabe von `move_group` (wird automatisch angezeigt) |
| −2 | Planung fehlgeschlagen | Ziel erreichbar? Achsgrenzen zu eng? |
| −7 | Zeitgrenze überschritten | Planungszeit erhöhen |
| −10 | Startzustand in Kollision | SRDF-Paare / Kollisionsprüfung |
| −12 | Ziel in Kollision | – |
| −14 | Zielbedingungen verletzt | Zieltoleranz prüfen |
| −15 | Gruppenname ungültig | Planning Group passt nicht zur SRDF |
| −16 | Zielbedingungen ungültig | Gelenknamen passen nicht zur Gruppe |
| −17 / −23 | Roboterzustand ungültig / veraltet | `/joint_states` fehlt oder zu langsam |
| −31 | Keine IK-Lösung | Lage außerhalb des Arbeitsraums |

## 12 Dateien und Ablageorte

Den Aufbau des Projektordners zeigt Abschnitt 2.7.

| Ort | Inhalt |
|---|---|
| `bmKinematic.urdf` | Standardmodell des Launch-Skripts |
| `URDF_Speicher/` | automatische Sicherungen überschriebener URDF-Stände |
| `TCP_Fahrten/bahn_*.csv` | aufgezeichnete Fahrten |
| `TCP_Fahrten/plan_*.csv` | geplante Bahnen aus dem Folgenfenster; `plan_copp_*` auch aus `copp_bahn.py` |
| `Übergabe/Bahnen/` | Punktliste (`bahn_punktliste.txt`) und ausgewählte Intrinsic-Bahnen (`plan_intrinsic_*.csv`) zur Übergabe |
| `/tmp/urdf_gui_moveit_*/move_group.log` | Ausgabe von `move_group` (für die Fehlersuche) |
| `/tmp/urdf_gui_totg_*/totg.log` | Ausgabe des letzten TOTG-/Intrinsic-/COPP-Rechners |
| `/tmp/urdf_gui_totg_*/copp_lauf_*/` | Auftrag und Antwort des `copp_wrapper` (`wrapper_auftrag.json`, `wrapper_antwort.json`) |
| `archiv/` | frühere Programmfassungen; für den Betrieb nicht nötig |

Wer Modell, Sicherungen oder Bahnen woanders haben möchte, setzt vor dem Start
eine Umgebungsvariable, z. B. `export URDF_GUI_BAHNEN=~/messungen`:

| Variable | Standard |
|---|---|
| `URDF_GUI_URDF` | `bmKinematic.urdf` neben den Programmdateien |
| `URDF_GUI_SICHERUNG` | `URDF_Speicher/` |
| `URDF_GUI_BAHNEN` | `TCP_Fahrten/` |

## 13 Fehlende Funktionen und Ausblick

### 13.1 Was die Software heute nicht kann

| Bereich | Einschränkung | Ausweg |
|---|---|---|
| Roboter | Gefahren wird nur virtuell in RViz2. Eine geplante Folge lässt sich seit 2.5 als FollowJointTrajectory an einen Controller (ros2_control) geben (Abschnitt 7.5); an einem echten Roboter ist das nicht erprobt. | – |
| Fahrart CIRC | In der Punktliste fehlt ein Feld für den Hilfspunkt, im Fahrfenster ein Zwischenpunkt; CIRC scheitert deshalb immer. | Kreisbogen aus LIN-Punkten mit Überschleifen annähern |
| Reiter „Kartesisch“ | „Go“ prüft nur die Eingabe und bewegt nichts. | „Ins Fahrfenster“ |
| Punktliste | kein Laden und Speichern als Datei; beim Schließen des Fensters ist die Liste weg, beim nächsten Öffnen steht wieder das Beispiel. | Text über die Zwischenablage in eine Textdatei sichern |
| Umgebung | Hindernisse (Tisch, Maschine, Zaun) kennt die Planung nicht; geprüft wird nur der Roboter gegen sich selbst. Die „Räume“ der Bahnansicht dienen nur der Darstellung. | Bahn in der Bahnansicht mit Räumen vergleichen |
| Modell | eine Planning Group (`manipulator`) als Kette; die SRDF wird immer neu erzeugt, eine eigene SRDF lässt sich nicht laden. | – |
| TOTG | LIN wirkt nicht (Gerade im Joint Space), ein Override für die ganze Folge, der Radius der Punktliste wird nicht gelesen. | Pilz oder Intrinsic für kartesische Bahnen |
| Intrinsic | kein Jerk-Limit, keine Kollisionsprüfung, ein Verrundungsradius für alle LIN-Ecken, keine Grenze für die Drehgeschwindigkeit des TCP | Jerk mit COPP, Kollision mit Pilz gegenprüfen |
| COPP | Gerade im Joint Space (LIN wirkt nicht), keine Kollisionsprüfung, keine Grenzen am TCP, Punktmasse statt Dynamik; zwischen den Stützstellen kann eine Grenze knapp überschritten werden (gemeldet) | kleinerer `stuetzabstand`; für kartesische Bahnen Pilz oder Intrinsic |

### 13.2 Ausblick

Die folgende Einteilung ist ein Vorschlag aus der Durchsicht des Codes
(Oktober 2026), keine Zusage. Jede Stufe bekäme eigene Tests ohne ROS, nach
dem Vorbild der vorhandenen.

2.4 und 2.5 brachten statt dessen Humble/Jazzy bzw. COPP und „An ROS 2“; die
Vorschläge rücken entsprechend nach.

| Fassung (Vorschlag) | Inhalt | Aufwand |
|---|---|---|
| 2.6 | CIRC in der Punktliste mit einem Feld `hilf=X,Y,Z` für den Hilfspunkt; im Fahrfenster nur noch PTP und LIN; Taste „Go“ streichen, „Ins Fahrfenster“ wird die Haupttaste; Punktlisten laden und speichern | klein bis mittel |
| 2.7 | Intrinsic messen: fertige Bahn auf Kollision prüfen und das Ergebnis in Bericht und CSV schreiben; Jerk je Achse ausrechnen und gegen die Joint Limits melden; Verrundung je Ecke statt eines Radius für alle | mittel |
| 3.0 | Intrinsic begrenzen: Grenze für die Drehgeschwindigkeit des TCP (Änderung im Wrapper, neuer Wrapper- und Auftragsstand); Variante „Intrinsic + Ruckig“ mit Jerk-Glättung | hoch |
| offen | Ansteuerung eines echten Roboters über ros2_control; Hindernisse in der Planning Scene; einheitliche Namen im Code (Teil I, Abschnitt 1.2) | – |

## Anhang B · Wrapper selbst bauen (Bazel) {#anhang-wrapper-bauen .unnumbered .anhang}

Zusatz zu Abschnitt 2.5. Für die normale Installation nicht nötig, denn das
Projekt enthält den Wrapper fertig gebaut. Selbst bauen muss man nur, wenn
`intrinsic_toppra_wrapper.cc` geändert wird oder ein anderes Release von
Intrinsic Core zum Einsatz kommen soll. Dafür genügt ein Rechner; das Ergebnis
kommt ins Projekt und wird von dort wie in Abschnitt 2.5 verteilt.

Gebraucht wird nicht die Laufzeitumgebung von Intrinsic Core (k3s, `inctl`,
OMTS aus deren Getting-Started-Anleitung), sondern nur ein Teil der
Bibliotheken für Bahnkurven und TOPP-RA. Bazel baut daraus ein einzelnes
Programm.

::: hinweis
**Platz vorher prüfen:** Der erste Bau lädt einen eigenen Compiler (LLVM) und
alle Fremdbibliotheken und belegt in `~/.cache/bazel` rund 19 GB; dazu kommt
Intrinsic Core selbst. Unter WSL liegt das alles auf dem Windows-Laufwerk C:.
Vor dem Bau dort mindestens 30 GB frei haben. Läuft das Laufwerk währenddessen
voll, kann Ubuntu Fehler wie „Read-only file system“ oder „Input/output error“
melden. Dann nichts weiter bauen, in PowerShell Ubuntu beenden, auf C: Platz
schaffen und Ubuntu neu öffnen:

```powershell
wsl --shutdown
```
:::

::: anwenden
```bash
# Intrinsic Core in genau diesem Release
sudo apt install -y git curl
cd ~
git clone --branch 20260922.0 https://github.com/intrinsic-ai/intrinsic-core.git
ls ~/intrinsic-core/MODULE.bazel        # muss da sein, sonst hier aufhören

# Bazelisk als "bazel"; holt die Bazel-Version aus .bazelversion (8.8.0)
curl -L -o /tmp/bazelisk \
    https://github.com/bazelbuild/bazelisk/releases/latest/download/bazelisk-linux-amd64
sudo install -m 755 /tmp/bazelisk /usr/local/bin/bazel

# Quellen des Wrappers aus dem Projekt in den Baum von Intrinsic Core legen
Q=~/Display/intrinsic_toppra_wrapper
ls $Q                                   # BUILD  intrinsic_toppra_wrapper.cc  json_klein.h ...
mkdir -p ~/intrinsic-core/intrinsic_toppra_wrapper
cp $Q/BUILD $Q/intrinsic_toppra_wrapper.cc $Q/json_klein.h \
    ~/intrinsic-core/intrinsic_toppra_wrapper/

# bauen; --jobs=4 begrenzt den Speicherbedarf (bei 8 GB RAM: --jobs=2)
cd ~/intrinsic-core
bazel --version                         # muss "bazel 8.8.0" zeigen
bazel build --jobs=4 //intrinsic_toppra_wrapper:intrinsic_toppra_wrapper
```
:::

::: pruefen
```bash
bazel-bin/intrinsic_toppra_wrapper/intrinsic_toppra_wrapper --pruefen
```

Die Prüfung muss dieselbe Ausgabe zeigen wie in Abschnitt 2.5, nach einer
Änderung am Wrapper gegebenenfalls mit neuem Stand.
:::

::: anwenden
Erst nach erfolgreicher Prüfung ins Projekt übernehmen; von dort nutzen ihn
Oberfläche und andere Rechner:

```bash
install -m 755 bazel-bin/intrinsic_toppra_wrapper/intrinsic_toppra_wrapper \
    ~/Display/intrinsic_toppra_wrapper/bin/
```
:::

::: fehler
- **`ls $Q` meldet „No such file or directory“:** Der Projektordner liegt
  nicht unter `~/Display` oder ist älter als der Commit `4ba3eb0` (Oktober
  2026), mit dem die Quellen ins Repository kamen. Groß- und Kleinschreibung
  zählt: die Datei heißt `BUILD`, nicht `Build`.
- **`ls ~/intrinsic-core/MODULE.bazel` scheitert oder `bazel build` meldet
  „only supported from within a workspace“:** Intrinsic Core fehlt, der
  `git clone` ist gescheitert oder wurde übersprungen. Steht in
  `~/intrinsic-core` nur der Ordner `intrinsic_toppra_wrapper`, den Ordner
  beiseitelegen und den Block ab `git clone` wiederholen; in einen nicht
  leeren Ordner klont git nicht:

  ```bash
  mv ~/intrinsic-core ~/intrinsic-core.leer
  ```

- **`bazel --version` zeigt nicht 8.8.0, oder `bazel build` verlangt eine
  Datei `WORKSPACE`:** Es läuft eine alte Bazel statt Bazelisk, meist das
  Ubuntu-Paket `bazel-bootstrap` (Version 4.2.3, kennt `MODULE.bazel` nicht).
  Entfernen, dann die Bazelisk-Zeilen oben wiederholen:

  ```bash
  sudo apt remove -y bazel-bootstrap
  hash -r
  type -a bazel                         # erste Zeile: /usr/local/bin/bazel
  ```
:::

**Hinweise:**

- Den Wrapper nur im Projekt ändern (`~/Display/intrinsic_toppra_wrapper/`),
  dann wie oben kopieren, bauen und übernehmen. Die Kopie in Intrinsic Core
  ist nur die Bauvorlage. Die Oberfläche verlangt mindestens Wrapper-Stand 3.
- Beim Committen mit dem Windows-git geht das Ausführrecht verloren, wenn es
  nicht eigens gesetzt wird; mit dem git in Ubuntu bleibt es erhalten:

  ```bash
  git update-index --chmod=+x intrinsic_toppra_wrapper/bin/intrinsic_toppra_wrapper
  ```
- Der gebaute Wrapper verlangt einen Prozessor mit AVX2 (Intel ab Haswell),
  weil Intrinsic Core in seiner `.bazelrc` für diese Generation baut.
- Die Anleitung von Intrinsic Core setzt für die vollständige Laufzeitumgebung
  Ubuntu 26.04 voraus. Der Wrapper allein baut und läuft unter Ubuntu 24.04
  (getestet).
- Intrinsic Core (Apache 2.0) bleibt unverändert; der Wrapper ist eigener Code
  und nutzt dessen Bibliotheken nur als Abhängigkeiten.

## Anhang C · COPP-Wrapper selbst bauen (Rust) {#anhang-copp-bauen .unnumbered .anhang}

Zusatz zu Abschnitt 2.5. Für die normale Installation nicht nötig, denn das
Projekt enthält den `copp_wrapper` fertig gebaut. Selbst bauen muss man nur,
wenn jemand die Quellen unter `copp_wrapper/src/` ändert oder eine andere
Fassung der Crate `copp` einsetzen will. Das Ergebnis kommt ins Projekt und
wird von dort wie in Abschnitt 2.5 genutzt.

Gebraucht werden Rust ab 1.88 und Zugang zu crates.io; welche Fassungen der
Abhängigkeiten genommen werden, legt `copp_wrapper/Cargo.lock` fest, die Crate
`copp` selbst ist in `Cargo.toml` auf genau 0.2.2 festgelegt. Platzbedarf rund
1,5 GB (Rust und Bauordner). Gebaut und geprüft wurde mit Rust 1.100.1 unter
Ubuntu 22.04.

::: anwenden
```bash
# Rust installieren (einmal; legt ~/.rustup und ~/.cargo an)
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y
source "$HOME/.cargo/env"

# bauen und testen
cd ~/Display/copp_wrapper
cargo build --release
cargo test --release
```
:::

::: pruefen
```bash
target/release/copp_wrapper --pruefen
```

Die Prüfung muss dieselbe Ausgabe zeigen wie in Abschnitt 2.5, nach einer
Änderung am Auftragsformat mit neuem Stand. `cargo test` endet mit
`test result: ok. 16 passed`.
:::

::: anwenden
Erst nach erfolgreicher Prüfung ins Projekt übernehmen:

```bash
install -m 755 target/release/copp_wrapper bin/copp_wrapper
```
:::

::: fehler
- **„rustc 1.xx is not supported by the following package: copp“:** Rust ist
  älter als 1.88; `rustup update stable`.
- **„failed to get `copp` as a dependency“ oder ähnliche Netzfehler:** Kein
  Zugang zu crates.io; Proxy oder Netz prüfen.
- **`cargo: command not found`:** `source "$HOME/.cargo/env"` fehlt (oder
  ein neues Terminal öffnen).
:::

**Hinweise:**

- Ändert sich das Auftragsformat, `STAND` in `copp_wrapper/src/auftrag.rs` und
  `WRAPPER_STAND` in `copp_rechner.py` gemeinsam erhöhen.
- Der Bauordner `copp_wrapper/target/` steht in `.gitignore`. Das Programm in
  `bin/` wird mit seinem Ausführrecht eingecheckt; mit dem Windows-git:
  `git update-index --chmod=+x copp_wrapper/bin/copp_wrapper`.
- Gebaut wird für x86-64 allgemein, nicht für den Prozessor des Bau-Rechners
  (kein `target-cpu=native`). So läuft das Programm auf jedem Rechner mit
  Ubuntu 22.04 oder 24.04.
- Die Crate `copp` (MIT) bleibt unverändert; der Wrapper ist eigener Code und
  ruft sie nur auf. Wer die Rechnung im Detail nachlesen will: Teil I,
  Abschnitt 5.11.
