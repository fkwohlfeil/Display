"""roboter_verbindung -- die Verbindung zu einem echten Roboter.

Seit 2.6. Das Fenster 'Echter Roboter' bekommt hier seine Wirkung. Kein
Tkinter; rclpy und die Nachrichtentypen werden erst in den Funktionen
importiert, das Modul laedt auch ohne gesourctes Environment. Die reinen
Teile (IP-Adressen, Befehlszeile des Treibers, Pruefung gegen den Ist-Stand,
Soll-Ist-CSV) laufen ohne ROS und sind so auch ohne ROS pruefbar.

Der Weg zum Roboter:

    GUI --(DDS)--> ros2_control --(ur_robot_driver)--(TCP)--> UR-Steuerung

    IP-Adressen   Roboter-IP: die Steuerung. Eigene IP (reverse_ip): die
                  Adresse dieses Rechners, unter der die Steuerung den
                  Treiber zurueckruft. Leer = die Adresse, ueber die dieser
                  Rechner den Roboter erreicht.
    Treiber       ur_robot_driver, auf Wunsch als Kindprozess der GUI
                  (TreiberProzess): ros2 launch ur_robot_driver
                  ur_control.launch.py robot_ip:=... Laeuft er schon
                  woanders, wird er nur benutzt.
    ros2_control  controller_manager: Liste der Controller, Umschalten
                  (umschalt_plan). FollowJointTrajectory-Aktion des
                  Controllers: die Bahn wird dort gefahren. /joint_states
                  (joint_state_broadcaster): der einzige Ist-Stand.

Drei Teile mit ROS:

    RoboterLeitung   ein Knoten (urdf_gui_roboter) mit eigenem Executor-
                     Thread, wie sensoren.SensorLeser. Der GUI-Thread legt
                     Auftraege ab (fahren, stoppen, vorschau, umschalten) und
                     holt Ergebnisse aus ereignisse; er fasst ROS nicht an.
    Aufbau           die Verbindung herstellen, im Hintergrund: Adressen
                     pruefen, Roboter anpingen, Treiber starten, warten, bis
                     Aktion, Ist-Werte und Controller da sind.
    TreiberProzess   der Kindprozess, nach dem Muster von MoveItProcess.

Sicherheit. Gefahren wird nur, was die Pruefung vor dem Start besteht --
und die laeuft in RoboterLeitung.fahren noch einmal, gegen frische
Ist-Werte, gleich ob die Oberflaeche sie schon gemacht hat. Die eigentliche
Sicherung bleibt der Not-Halt am Teach Pendant.

Der Leser nutzt den ROS-Kontext, den RosBridge.start anlegt (rclpy.init), und
legt selbst keinen an. Er muss vor RosBridge.shutdown gestoppt werden.
"""

import collections
import ipaddress
import math
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import traceback
from datetime import datetime

import bahn_uebergabe

# Muss zu MODUL_STAENDE in urdf_gui.py passen.
STAND = 1

# ur_type des ur_robot_driver.
UR_TYPEN = ("ur3", "ur3e", "ur5", "ur5e", "ur7e", "ur10", "ur10e", "ur12e",
            "ur15", "ur16e", "ur18", "ur20", "ur30")
UR_TYP_STANDARD = "ur5e"

TREIBER_PAKET = "ur_robot_driver"
TREIBER_LAUNCH = "ur_control.launch.py"
CONTROLLER_MANAGER = "/controller_manager"
AKTION_STANDARD = "/scaled_joint_trajectory_controller/follow_joint_trajectory"
IST_STANDARD = "/joint_states"

KNOTEN = "urdf_gui_roboter"
EIGENER_KNOTEN = "urdf_gui_tf"            # Knoten der RosBridge, sendet TF und /joint_states

# Ports einer UR-Steuerung. Zum Anklopfen reicht einer: Primary/Secondary
# (30002) und Dashboard-Server (29999) sind immer da, wenn die Steuerung laeuft.
PORT_DASHBOARD = 29999
PRUEF_PORTS = (30002, PORT_DASHBOARD)

IST_VERALTET_S = 0.5            # aelter: der Ist-Stand gilt nicht
VERLOREN_S = 3.0                # so lange darf der Roboter schweigen
AUFBAU_FRIST_S = 90.0           # so lange wartet der Aufbau auf den Treiber
ENTDECKUNG_S = 4.0              # vor dem Treiberstart: laeuft schon einer? (Entdeckung braucht Zeit)
LISTE_GNADE_S = 5.0             # ohne Controllerliste weiter, sobald alles andere da ist
ZIEL_ANTWORT_S = 10.0           # so lange darf der Controller ein Ziel offen lassen
GOAL_ZEIT_TOLERANZ_S = 1.0      # goal_time_tolerance der Aktion
TOLERANZ_MAX_RAD = 0.1          # groesste zulaessige Starttoleranz je Achse
SOLLIST_MAX = 100000            # Zeilen der Soll-Ist-Aufzeichnung; danach Schluss
WORKDIR_PREFIX = "urdf_gui_ur_treiber_"

# Typen von Controllern, die Achsen befehlen. Beim Umschalten verlieren sie
# ihre Befehlsschnittstellen; Broadcaster und Statuscontroller bleiben.
BEWEGUNG_MARKEN = ("Trajectory", "Forward", "Velocity", "Position",
                   "Effort", "Admittance", "Impedance", "Passthrough",
                   "Freedrive")

# Nur lesen: mehr fragt die GUI am Dashboard-Server nie.
DASHBOARD_LESEN = ("robotmode", "safetymode")


class RoboterFehler(RuntimeError):
    pass


# ============================================================================
# IP-Adressen und Erreichbarkeit (ohne ROS)
# ============================================================================

def ip_pruefen(text, name="IP-Adresse"):
    """Eine IPv4-Adresse aus der Eingabe, in Normalform. Wirft RoboterFehler.

    Gelesen wird nur die Schreibweise mit vier Zahlen; Rechnernamen nimmt
    die GUI nicht -- eine Adresse, die der Treiber und der Roboter gleich
    verstehen muessen, soll nicht von einem Namensdienst abhaengen.
    """
    roh = str(text or "").strip()
    if not roh:
        raise RoboterFehler(f"{name}: leer")
    try:
        adresse = ipaddress.IPv4Address(roh)
    except ValueError:
        raise RoboterFehler(
            f"{name}: '{roh}' ist keine IPv4-Adresse (vier Zahlen von 0 bis "
            f"255, mit Punkten, etwa 192.168.1.102)") from None
    if (adresse.is_unspecified or adresse.is_multicast
            or adresse == ipaddress.IPv4Address("255.255.255.255")):
        raise RoboterFehler(f"{name}: {adresse} ist keine Adresse eines "
                            f"Geraets")
    return str(adresse)


def lokale_ip_zu(ziel):
    """Die eigene Adresse, ueber die dieser Rechner 'ziel' erreicht, oder None.

    Ein UDP-Socket wird nur verbunden, nicht benutzt: es geht kein Paket
    hinaus, das Betriebssystem sagt nur, welche Schnittstelle es nehmen
    wuerde.
    """
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((ziel, 9))
            adresse = s.getsockname()[0]
    except OSError:
        return None
    return adresse if adresse and adresse != "0.0.0.0" else None


def erreichbar(ip, ports=PRUEF_PORTS, frist_s=2.0):
    """Antwortet einer der Ports? Liefert (ok, text). Nur anklopfen: die
    Verbindung wird sofort wieder geschlossen."""
    fehler = []
    for port in ports:
        try:
            with socket.create_connection((ip, port), timeout=frist_s):
                return True, f"{ip}:{port} antwortet"
        except OSError as exc:
            fehler.append(f"{ip}:{port} {exc.strerror or exc}")
    return False, "; ".join(fehler)


class _Zeilenleser:
    """Zeilen von einem Socket, mit Frist."""

    def __init__(self, sock):
        self._sock = sock
        self._puffer = b""

    def zeile(self):
        while b"\n" not in self._puffer:
            if len(self._puffer) > 4096:
                raise RoboterFehler("Antwort ohne Zeilenende")
            stueck = self._sock.recv(1024)
            if not stueck:
                raise RoboterFehler("Gegenstelle hat die Verbindung "
                                    "geschlossen")
            self._puffer += stueck
        zeile, _, self._puffer = self._puffer.partition(b"\n")
        return zeile.decode("utf-8", errors="replace").strip()


def dashboard_lesen(ip, port=PORT_DASHBOARD, frist_s=2.0):
    """Betriebs- und Sicherheitsmodus vom Dashboard-Server der Steuerung.

    Nur Befehle aus DASHBOARD_LESEN. Liefert {"robotmode": "RUNNING",
    "safetymode": "NORMAL"}; wirft RoboterFehler. Die Verbindung ist kurz
    und wird geschlossen.
    """
    antworten = {}
    try:
        with socket.create_connection((ip, port), timeout=frist_s) as sock:
            sock.settimeout(frist_s)
            leser = _Zeilenleser(sock)
            leser.zeile()                                  # Begruessung
            for befehl in DASHBOARD_LESEN:
                sock.sendall((befehl + "\n").encode("ascii"))
                antwort = leser.zeile()
                _schluessel, trenner, wert = antwort.partition(":")
                antworten[befehl] = (wert if trenner else antwort).strip()
    except (OSError, RoboterFehler) as exc:
        raise RoboterFehler(f"Dashboard {ip}:{port}: {exc}") from None
    return antworten


def dashboard_text(antworten):
    """Aus dashboard_lesen: (Stufe, Text) mit Stufe "ok" oder "warn"."""
    modus = antworten.get("robotmode", "?")
    sicher = antworten.get("safetymode", "?")
    kopf = f"Roboter {modus}, Sicherheit {sicher}"
    if sicher not in ("NORMAL", "REDUCED"):
        return "warn", (f"{kopf} -- Schutzhalt, Not-Halt oder Fehler an der "
                        f"Steuerung beheben")
    hinweise = {
        "RUNNING": None,
        "POWER_OFF": "ausgeschaltet: am Teach Pendant einschalten und "
                     "Bremsen loesen",
        "IDLE": "Bremsen sind zu: am Teach Pendant Bremsen loesen",
        "POWER_ON": "Bremsen sind zu: am Teach Pendant Bremsen loesen",
        "BOOTING": "faehrt noch hoch",
        "BACKDRIVE": "Freedrive/Backdrive aktiv",
    }
    hinweis = hinweise.get(modus, "nicht fahrbereit")
    if modus == "RUNNING":
        return "ok", kopf
    return "warn", f"{kopf} -- {hinweis}"


# ============================================================================
# Treiber (Kindprozess)
# ============================================================================

_VORSCHAU_GEPRUEFT = None


def vorschau_pruefen(frist_s=30.0):
    """Laesst sich DisplayTrajectory in dieser ROS-Installation senden?

    Liefert (ok, text). Gefragt wird in einem eigenen Prozess: eine
    moveit_msgs-Bibliothek, die gegen eine andere Fast-CDR gebaut ist als
    die installierte, beendet beim ersten Senden den ganzen Prozess mit
    'symbol lookup error' -- ohne Ausnahme, die sich fangen liesse. Die GUI
    soll an dieser Stelle nicht mit dem Roboter in der Hand abstuerzen,
    sondern sagen, was zu tun ist. Das Ergebnis wird gemerkt.
    """
    global _VORSCHAU_GEPRUEFT
    if _VORSCHAU_GEPRUEFT is not None:
        return _VORSCHAU_GEPRUEFT
    code = ("from moveit_msgs.msg import DisplayTrajectory\n"
            "from rclpy.serialization import serialize_message\n"
            "serialize_message(DisplayTrajectory())\n")
    try:
        lauf = subprocess.run([sys.executable, "-c", code],
                              capture_output=True, text=True,
                              timeout=frist_s, env=dict(os.environ))
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, f"moveit_msgs nicht pruefbar ({exc})"
    if lauf.returncode == 0:
        _VORSCHAU_GEPRUEFT = (True, "")
    else:
        fehler = (lauf.stderr or "").strip()
        zeilen = [z for z in fehler.split("\n") if z]
        letzte = zeilen[-1] if zeilen else f"Code {lauf.returncode}"
        if "symbol lookup error" in fehler:
            hinweis = ("Die Pakete passen nicht zusammen (gegen eine andere "
                       "Fast-CDR gebaut): sudo apt update && sudo apt "
                       "upgrade, dann die GUI neu starten.")
        else:
            hinweis = ("moveit_msgs und rclpy muessen sich importieren "
                       "lassen (setup.bash sourcen).")
        _VORSCHAU_GEPRUEFT = (False, f"DisplayTrajectory laesst sich nicht "
                                     f"senden ({letzte}). {hinweis}")
    return _VORSCHAU_GEPRUEFT


def controller_aus_aktion(aktion):
    """'/scaled_joint_trajectory_controller/follow_joint_trajectory' ->
    'scaled_joint_trajectory_controller'. Der Controller ist der Teil vor
    dem Namen der Aktion."""
    teile = [t for t in str(aktion or "").split("/") if t]
    return teile[-2] if len(teile) >= 2 else ""


def treiber_befehl(roboter_ip, ur_typ, eigene_ip="", controller=""):
    """Befehlszeile fuer den UR-Treiber, ohne RViz (das startet, wer will)."""
    befehl = ["ros2", "launch", TREIBER_PAKET, TREIBER_LAUNCH,
              f"ur_type:={ur_typ}", f"robot_ip:={roboter_ip}",
              "launch_rviz:=false"]
    if eigene_ip:
        befehl.append(f"reverse_ip:={eigene_ip}")
    if controller:
        befehl.append(f"initial_joint_controller:={controller}")
    return befehl


class TreiberProzess:
    """Der Treiber als Kindprozess der GUI.

    Nach dem Muster von moveit_konfig.MoveItProcess: eigene Sitzung und
    Prozessgruppe, damit das Beenden den ganzen Baum von 'ros2 launch' trifft
    (SIGINT zuerst, daran haengt der geordnete Shutdown der Knoten, dann
    SIGTERM, zuletzt SIGKILL). Die Ausgabe geht in eine Datei, damit ein
    Fehlstart aufzuklaeren ist.
    """

    def __init__(self):
        self.process = None
        self.pgid = None
        self.workdir = None
        self.logfile = None
        self.command = []
        self.started_at = None
        self.last_error = ""

    @property
    def alive(self):
        return self.process is not None and self.process.poll() is None

    def returncode(self):
        return None if self.process is None else self.process.poll()

    def uptime(self):
        if not self.alive or self.started_at is None:
            return None
        return time.monotonic() - self.started_at

    def start(self, befehl, umgebung=None):
        """Starten. None oder eine Fehlermeldung. Ein laufender Treiber wird
        vorher beendet."""
        self.stop(aufraeumen=True)
        try:
            self.workdir = tempfile.mkdtemp(prefix=WORKDIR_PREFIX)
            self.logfile = os.path.join(self.workdir, "treiber.log")
            handle = open(self.logfile, "wb")
        except OSError as exc:
            self.last_error = f"Protokolldatei nicht schreibbar: {exc}"
            return self.last_error
        self.command = list(befehl)
        try:
            self.process = subprocess.Popen(
                self.command, stdin=subprocess.DEVNULL, stdout=handle,
                stderr=subprocess.STDOUT, start_new_session=True,
                env=umgebung)
        except (OSError, ValueError) as exc:
            self.process = None
            self.last_error = (f"{self.command[0]} nicht startbar: {exc}"
                               + (" (setup.bash sourcen?)"
                                  if isinstance(exc, FileNotFoundError)
                                  else ""))
            return self.last_error
        finally:
            handle.close()
        try:
            self.pgid = os.getpgid(self.process.pid)
        except OSError:
            self.pgid = self.process.pid
        self.started_at = time.monotonic()
        self.last_error = ""
        return None

    def log_tail(self, lines=12, window=65536):
        """Die letzten Zeilen der Ausgabe; gelesen wird nur das Ende."""
        if not self.logfile or not os.path.isfile(self.logfile):
            return []
        try:
            size = os.path.getsize(self.logfile)
            with open(self.logfile, "rb") as handle:
                start = max(0, size - window)
                handle.seek(start)
                raw = handle.read().decode("utf-8", errors="replace")
        except OSError:
            return []
        parts = raw.split("\n")
        if parts and parts[-1] == "":
            parts.pop()
        if start > 0 and parts:
            parts = parts[1:]
        return [line.rstrip() for line in parts[-lines:] if line.strip()]

    def _signal_group(self, sig):
        if self.pgid is None:
            return
        try:
            os.killpg(self.pgid, sig)
        except OSError:
            if self.process is not None:
                try:
                    self.process.send_signal(sig)
                except OSError:
                    pass

    def _group_alive(self):
        if self.pgid is None:
            return False
        if self.process is not None:
            self.process.poll()                    # Zombie einsammeln
        try:
            os.killpg(self.pgid, 0)
        except OSError:
            return False
        return True

    def stop(self, aufraeumen=False):
        """Beenden: erst freundlich, dann bestimmt. aufraeumen=True loescht
        den Arbeitsordner samt Protokoll."""
        for name, grace in (("SIGINT", 3.0), ("SIGTERM", 3.0),
                            ("SIGKILL", 2.0)):
            if not self._group_alive():
                break
            sig = getattr(signal, name, None)
            if sig is None:                        # kein POSIX
                break
            self._signal_group(sig)
            ende = time.monotonic() + grace
            while time.monotonic() < ende and self._group_alive():
                time.sleep(0.05)
        if self._group_alive():
            self.last_error = (f"Treiber liess sich nicht beenden "
                               f"(Prozessgruppe {self.pgid})")
        if self.process is not None:
            try:
                self.process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                pass
        self.process = None
        self.pgid = None
        self.started_at = None
        if aufraeumen and self.workdir and os.path.isdir(self.workdir):
            shutil.rmtree(self.workdir, ignore_errors=True)
            self.workdir = None
            self.logfile = None


# ============================================================================
# Pruefungen gegen den Ist-Stand (ohne ROS)
# ============================================================================

def toleranz_lesen(text):
    """Starttoleranz in rad aus dem Eingabefeld. Wirft RoboterFehler."""
    roh = str(text or "").strip().replace(",", ".")
    try:
        wert = float(roh)
    except ValueError:
        raise RoboterFehler(f"Starttoleranz '{text}' ist keine Zahl") from None
    if not math.isfinite(wert) or wert <= 0:
        raise RoboterFehler("Starttoleranz muss groesser als null sein")
    if wert > TOLERANZ_MAX_RAD:
        raise RoboterFehler(
            f"Starttoleranz {wert:g} rad ist zu gross (hoechstens "
            f"{TOLERANZ_MAX_RAD:g} rad = {math.degrees(TOLERANZ_MAX_RAD):.1f} "
            f"deg je Achse): wer weiter vom Start steht, faehrt zuerst dorthin")
    return wert


def start_pruefen(gelenke, ist, punkte, toleranz_rad):
    """Ist-Stand gegen den ersten Bahnpunkt.

    ist: {gelenk: Lage}. Liefert (ok, zeilen, text) mit zeilen = [(gelenk,
    ist, start, abweichung)] in rad bzw. m. Fehlt ein Gelenk der Bahn im
    Ist-Stand, ist ok False und zeilen leer -- die Namen passen dann nicht
    zusammen, und das ist ein anderer Fehler als eine zu grosse Abweichung.
    """
    fehlt = [g for g in gelenke if g not in ist]
    if fehlt:
        return False, [], (f"Der Roboter meldet keine Lage fuer "
                           f"{', '.join(fehlt)}. Gelenknamen im Modell und im "
                           f"Roboter passen nicht zusammen (Ist-Werte: "
                           f"{', '.join(sorted(ist)) or 'keine'}).")
    start = punkte[0][1]
    zeilen = [(g, ist[g], s, ist[g] - s) for g, s in zip(gelenke, start)]
    schlimmste = max(zeilen, key=lambda z: abs(z[3]))
    if abs(schlimmste[3]) > toleranz_rad:
        return False, zeilen, (
            f"Start nicht erreicht: {schlimmste[0]} weicht um "
            f"{math.degrees(abs(schlimmste[3])):.2f} deg vom ersten Bahnpunkt "
            f"ab (erlaubt {math.degrees(toleranz_rad):.2f} deg). Erst an den "
            f"Start fahren.")
    return True, zeilen, (f"Start passt: groesste Abweichung "
                          f"{math.degrees(abs(schlimmste[3])):.3f} deg "
                          f"({schlimmste[0]})")


def grenzen_pruefen(gelenke, punkte, grenzen, mehr=5):
    """Die Bahn gegen die Grenzen des Modells (URDF).

    grenzen: {gelenk: {"lower", "upper", "velocity", "kontinuierlich"}};
    fehlende oder nicht positive Werte pruefen nichts. Geschwindigkeit: der
    groessere Wert aus dem Tempo des Punkts und dem Weg zwischen zwei Punkten
    je Zeit. Liefert (ok, [Meldungen]).
    """
    meldungen = []
    for k, (t, lagen, tempi, _beschl) in enumerate(punkte):
        for i, name in enumerate(gelenke):
            g = grenzen.get(name) or {}
            if not g.get("kontinuierlich") and g.get("lower") is not None \
                    and g.get("upper") is not None \
                    and g["upper"] > g["lower"]:
                if lagen[i] < g["lower"] - 1e-6 or lagen[i] > g["upper"] + 1e-6:
                    meldungen.append(
                        f"Punkt {k}: {name} = {lagen[i]:.4f} liegt ausserhalb "
                        f"[{g['lower']:.4f}, {g['upper']:.4f}]")
            grenze = g.get("velocity")
            if not grenze or grenze <= 0:
                continue
            tempo = abs(tempi[i]) if tempi is not None else 0.0
            if k + 1 < len(punkte):
                dt = punkte[k + 1][0] - t
                if dt >= 1e-4:
                    tempo = max(tempo,
                                abs(punkte[k + 1][1][i] - lagen[i]) / dt)
            if tempo > grenze * 1.01:
                meldungen.append(
                    f"Punkt {k}: {name} fuehrt {tempo:.3f} rad/s, Grenze "
                    f"{grenze:.3f}")
    ok = not meldungen
    if len(meldungen) > mehr:
        meldungen = meldungen[:mehr] + [f"... und {len(meldungen) - mehr} "
                                        f"weitere"]
    return ok, meldungen


def umschalt_plan(liste, ziel):
    """Was beim Umschalten auf den Controller 'ziel' passiert.

    liste: {controller: (zustand, typ)} aus RoboterLeitung.controller().
    Liefert (aktivieren, deaktivieren, text). Wirft RoboterFehler, wenn es
    nicht geht. Deaktiviert werden alle aktiven Controller, die Achsen
    befehlen (BEWEGUNG_MARKEN): sie teilten sich die Befehlsschnittstellen
    mit dem Ziel.
    """
    if liste is None:
        raise RoboterFehler("Die Controllerliste ist nicht da (controller_"
                            "manager antwortet nicht)")
    if ziel not in liste:
        raise RoboterFehler(
            f"Controller '{ziel}' gibt es im controller_manager nicht "
            f"(vorhanden: {', '.join(sorted(liste)) or 'keine'})")
    zustand, _typ = liste[ziel]
    if zustand == "active":
        return [], [], f"{ziel} ist schon aktiv"
    if zustand != "inactive":
        raise RoboterFehler(
            f"{ziel} ist '{zustand}', nicht 'inactive': der Controller ist "
            f"nicht konfiguriert und laesst sich nicht schalten (Spawner oder "
            f"Treiber starten)")
    aus = sorted(n for n, (z, t) in liste.items()
                 if z == "active" and n != ziel
                 and any(m in t for m in BEWEGUNG_MARKEN))
    text = f"{ziel} aktivieren"
    if aus:
        text += f", {', '.join(aus)} deaktivieren"
    return [ziel], aus, text


# ============================================================================
# Soll-Ist-Aufzeichnung
# ============================================================================

class SollIst:
    """Soll und Ist je Achse aus dem Feedback der Aktion, fuer die CSV.

    Format wie die Exporte in TCP_Fahrten: Semikolon, Kopfzeilen
    '#schluessel;wert', Einheit im Spaltennamen. einheiten: {gelenk:
    (endung, faktor)}, etwa ("deg", 57.29...); ein Gelenk, das fehlt, bleibt
    in SI. Threadsicher: gefuettert aus dem Leitungs-Thread, geschrieben aus
    dem GUI-Thread.
    """

    def __init__(self, gelenke, einheiten=None, kopf=None):
        self.gelenke = list(gelenke)
        self.einheiten = dict(einheiten or {})
        self.kopf = dict(kopf or {})
        self.zeilen = []
        self.voll = False
        self._lock = threading.Lock()

    def punkt(self, t, soll, ist, fehler):
        """Eine Rueckmeldung; soll, ist, fehler in der Reihenfolge von
        gelenke (rad bzw. m)."""
        with self._lock:
            if len(self.zeilen) >= SOLLIST_MAX:
                self.voll = True
                return
            self.zeilen.append((float(t), list(soll), list(ist),
                                list(fehler)))

    def anzahl(self):
        with self._lock:
            return len(self.zeilen)

    def schreiben(self, pfad):
        """CSV schreiben. Liefert die Zahl der Zeilen; wirft OSError."""
        with self._lock:
            zeilen = list(self.zeilen)
            voll = self.voll
        endung = {n: self.einheiten.get(n, ("si", 1.0))[0]
                  for n in self.gelenke}
        faktor = {n: self.einheiten.get(n, ("si", 1.0))[1]
                  for n in self.gelenke}
        spalten = ["t_s"]
        for art in ("soll", "ist", "fehler"):
            spalten += [f"{n}_{art}_{endung[n]}" for n in self.gelenke]
        ordner = os.path.dirname(os.path.abspath(pfad))
        os.makedirs(ordner, exist_ok=True)
        with open(pfad, "w", encoding="utf-8", newline="") as datei:
            datei.write("#quelle;urdf_gui Echter Roboter (Soll/Ist)\n")
            datei.write(f"#erzeugt;{datetime.now():%Y-%m-%d %H:%M:%S}\n")
            for schluessel, wert in self.kopf.items():
                datei.write(f"#{schluessel};{wert}\n")
            datei.write("#einheiten;Drehachse deg, Schubachse mm, sonst SI; "
                        "soll = desired, ist = actual, fehler = error der "
                        "Aktion\n")
            if voll:
                datei.write(f"#abgeschnitten;nach {SOLLIST_MAX} Zeilen\n")
            datei.write(";".join(spalten) + "\n")
            for t, soll, ist, fehler in zeilen:
                felder = [f"{t:.4f}"]
                for werte in (soll, ist, fehler):
                    felder += [f"{w * faktor[n]:.6f}"
                               for n, w in zip(self.gelenke, werte)]
                datei.write(";".join(felder) + "\n")
        return len(zeilen)


# ============================================================================
# Leitung: ein Knoten fuer Ist-Stand, ros2_control und Fahrt
# ============================================================================

class RoboterLeitung:
    """Eigener Knoten mit eigenem Executor-Thread.

    Liest /joint_states, fragt den controller_manager, faehrt die Aktion.
    Absichtlich nicht in RosBridge (die bleibt auf Stand 3): die Leitung
    laeuft nur, solange verbunden ist, und ein Wechsel der Namen ist hier ein
    Neustart des Knotens, ohne den TF-Takt der Bruecke anzufassen.

    Aus dem GUI-Thread: start, stop, fahren, stoppen, vorschau,
    controller_umschalten sowie die Abfragen ist, sender, stand, controller,
    fahrt_info. Alles andere laeuft im Leitungs-Thread.
    """

    def __init__(self):
        self.fehler = collections.deque(maxlen=50)         # fuers Protokoll
        self.ereignisse = collections.deque(maxlen=200)    # (art, daten)
        self.themen = {"aktion": AKTION_STANDARD, "ist": IST_STANDARD,
                       "controller_manager": CONTROLLER_MANAGER}
        self.soll_ist = None                # SollIst der letzten Fahrt
        # Text, wenn die Vorschau nicht geht (siehe vorschau_pruefen); der
        # Aufbau setzt ihn. None: nichts bekannt dagegen.
        self.vorschau_fehler = None
        self._lock = threading.Lock()
        self._ist = None                    # (dict, monotonic)
        self._sender = []
        self._server = False
        self._controller = None             # (liste|None, fehler, monotonic)
        self._cm_future = None
        self._cm_t0 = 0.0
        self._zaehler = 0
        self._auftraege = collections.deque()
        self._info = {}
        self._node = None
        self._executor = None
        self._thread = None
        self._stop = threading.Event()
        self._client = None
        self._cm_list = None
        self._cm_switch = None
        self._pub_anzeige = None
        self._pub_srdf = None
        # Fahrt
        self._lauf = 0
        self._aktiv = False
        self._abbruch = False
        self._griff = None
        self._ziel_t0 = None
        self._fahrt_gelenke = []
        self._verloren_gemeldet = False

    # -- Lebenszyklus ----------------------------------------------------------

    @property
    def running(self):
        return self._node is not None

    @property
    def aktiv(self):
        """Laeuft gerade ein Ziel (gesendet, angenommen, noch kein Ergebnis)?"""
        return self._aktiv

    def start(self, aktion=None, ist_thema=None, controller_manager=None):
        """Knoten anlegen. None oder eine Fehlermeldung."""
        self.stop()
        try:
            import rclpy
            from rclpy.action import ActionClient
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import JointState
            from control_msgs.action import FollowJointTrajectory
            from controller_manager_msgs.srv import (ListControllers,
                                                     SwitchController)
        except ImportError as exc:
            return (f"ROS 2 nicht verfuegbar ({exc.name}); fuer "
                    f"ros2_control: control_msgs und controller_manager_msgs")
        if not rclpy.ok():
            return "ROS 2 laeuft nicht (kein Kontext)"

        def mit_strich(name):
            name = str(name).strip()
            return name if name.startswith("/") else "/" + name

        self.themen = {
            "aktion": mit_strich(aktion or AKTION_STANDARD),
            "ist": mit_strich(ist_thema or IST_STANDARD),
            "controller_manager": mit_strich(
                controller_manager or CONTROLLER_MANAGER).rstrip("/")}
        with self._lock:
            self._ist = None
            self._sender = []
            self._controller = None
        self._server = False
        self._cm_future = None
        self._aktiv = False
        self._abbruch = False
        self._griff = None
        self._lauf += 1
        self.ereignisse.clear()
        self._auftraege.clear()
        self._info = {}

        try:
            self._node = Node(KNOTEN)
            self._client = ActionClient(self._node, FollowJointTrajectory,
                                        self.themen["aktion"])
            self._node.create_subscription(
                JointState, self.themen["ist"],
                lambda msg: self._schuetzen("Ist", lambda: self._bei_ist(msg)),
                qos_profile_sensor_data)
            cm = self.themen["controller_manager"]
            self._cm_list = self._node.create_client(ListControllers,
                                                     f"{cm}/list_controllers")
            self._cm_switch = self._node.create_client(
                SwitchController, f"{cm}/switch_controller")
        except Exception as exc:
            # rclpy meldet bei einem ungueltigen Namen oft nur "invalid
            # allocator"; der Name steht in der Meldung dahinter.
            if self._node is not None:
                try:
                    self._node.destroy_node()
                except Exception:
                    pass
            self._node = None
            return (f"Knoten nicht anlegbar ({exc}); Namen pruefen: "
                    f"{self.themen['aktion']}, {self.themen['ist']}, "
                    f"{self.themen['controller_manager']}")
        try:
            from moveit_msgs.msg import DisplayTrajectory
            from std_msgs.msg import String
            qos = bahn_uebergabe.qos_dauerhaft()
            self._pub_anzeige = self._node.create_publisher(
                DisplayTrajectory, bahn_uebergabe.ANZEIGE_THEMA, qos)
            self._pub_srdf = self._node.create_publisher(
                String, bahn_uebergabe.SRDF_THEMA, qos)
        except ImportError:
            self._pub_anzeige = self._pub_srdf = None
            self.fehler.append("moveit_msgs fehlt: keine Vorschau in RViz")

        self._node.create_timer(
            0.01, lambda: self._schuetzen("Auftrag", self._auftraege_holen))
        self._node.create_timer(
            0.5, lambda: self._schuetzen("Beobachten", self._beobachten))
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._stop.clear()
        self._thread = threading.Thread(target=self._drehen, daemon=True)
        self._thread.start()
        return None

    def stop(self):
        """Knoten beenden. Ein laufendes Ziel wird vorher abgebrochen."""
        if self._node is None:
            return
        if self._aktiv and self._griff is not None:
            try:
                self._griff.cancel_goal_async()
            except Exception:
                pass
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._thread = None
        try:
            self._executor.shutdown()
            self._node.destroy_node()
        except Exception:                          # Kontext schon weg
            pass
        self._executor = None
        self._node = None
        self._client = self._cm_list = self._cm_switch = None
        self._pub_anzeige = self._pub_srdf = None
        self._griff = None
        self._aktiv = False
        self._server = False

    # -- Abfragen aus dem GUI-Thread ---------------------------------------------

    def ist(self):
        """({gelenk: Lage}, Alter in s) oder (None, None)."""
        with self._lock:
            if self._ist is None:
                return None, None
            werte, zeit = self._ist
            return dict(werte), time.monotonic() - zeit

    def sender(self):
        """Knoten, die auf dem Ist-Thema senden."""
        with self._lock:
            return list(self._sender)

    def controller(self):
        """(liste, fehler, alter_s): liste {name: (zustand, typ)} oder None."""
        with self._lock:
            if self._controller is None:
                return None, "noch nicht abgefragt", None
            liste, fehler, zeit = self._controller
            return (dict(liste) if liste is not None else None, fehler,
                    time.monotonic() - zeit)

    def stand(self):
        """Was fuer 'bereit' fehlt: {"server": bool, "ist_alter_s": float|None,
        "liste": dict|None, "liste_fehler": str|None}."""
        _ist, alter = self.ist()
        liste, fehler, _a = self.controller()
        return {"server": self._server, "ist_alter_s": alter,
                "liste": liste, "liste_fehler": fehler}

    def fahrt_info(self):
        """Zustand der Fahrt fuer die Anzeige: {"aktiv", "dauer_s", "t_soll",
        "fehler_max_rad", "zeilen"}."""
        info = dict(self._info)
        info["aktiv"] = self._aktiv
        info["dauer_s"] = (time.monotonic() - self._ziel_t0
                           if self._aktiv and self._ziel_t0 else None)
        info["zeilen"] = self.soll_ist.anzahl() if self.soll_ist else 0
        return info

    # -- Auftraege aus dem GUI-Thread -------------------------------------------

    def fahren(self, gelenke, punkte, toleranz_rad, soll_ist=None):
        """Die Bahn als Ziel an die Aktion. None oder eine Fehlermeldung.

        Die Pruefung laeuft hier noch einmal und gegen frische Ist-Werte:
        Knoten da, kein anderes Ziel offen, Aktionsserver bereit, Ist-Werte
        nicht aelter als IST_VERALTET_S, Bahn in sich stimmig, Start innerhalb
        der Toleranz. Gesendet wird im Leitungs-Thread; das Ergebnis kommt
        als ("ergebnis", {...}) in ereignisse.
        """
        if not self.running:
            return "Keine Verbindung (der Knoten laeuft nicht)"
        if self._aktiv:
            return "Es laeuft noch ein Ziel"
        ist, alter = self.ist()
        if ist is None:
            return f"Keine Ist-Werte auf {self.themen['ist']}"
        if alter > IST_VERALTET_S:
            return (f"Ist-Werte sind {alter:.1f} s alt (hoechstens "
                    f"{IST_VERALTET_S:g} s)")
        if not self._server:
            return f"Aktionsserver {self.themen['aktion']} ist nicht bereit"
        liste, _fehler, _alter = self.controller()
        soll = controller_aus_aktion(self.themen["aktion"])
        if liste is not None and soll in liste and liste[soll][0] != "active":
            return (f"Controller {soll} ist '{liste[soll][0]}', nicht aktiv: "
                    f"erst im controller_manager aktivieren")
        try:
            bahn_uebergabe.pruefe_punkte(gelenke, punkte)
        except bahn_uebergabe.UebergabeFehler as exc:
            return f"Bahn fehlerhaft: {exc}"
        ok, _zeilen, text = start_pruefen(gelenke, ist, punkte, toleranz_rad)
        if not ok:
            return text
        self._lauf += 1
        lauf = self._lauf
        self._abbruch = False
        self._aktiv = True
        self._griff = None
        self._verloren_gemeldet = False
        self._ziel_t0 = time.monotonic()
        self._fahrt_gelenke = list(gelenke)
        self.soll_ist = soll_ist
        self._info = {"t_soll": None, "fehler_max_rad": None,
                      "dauer_bahn_s": punkte[-1][0]}
        self._auftraege.append(("fahren", {"gelenke": list(gelenke),
                                           "punkte": list(punkte),
                                           "lauf": lauf}))
        return None

    def stoppen(self):
        """Das Ziel abbrechen. Gilt auch, wenn es noch nicht angenommen ist:
        dann bricht die Annahme es sofort ab. Liefert, ob ein Ziel lief."""
        lief = self._aktiv
        self._abbruch = True
        self._auftraege.appendleft(("stoppen", {}))
        return lief

    def vorschau(self, gelenke, punkte, model_id, start_lagen, srdf="",
                 nummer=0):
        """Die Bahn als DisplayTrajectory fuer RViz. None oder eine
        Fehlermeldung; die Antwort kommt als ("vorschau", {"nummer", "ok",
        "abonnenten", "text"})."""
        if not self.running:
            return "Keine Verbindung"
        if self.vorschau_fehler:
            return self.vorschau_fehler
        self._auftraege.append(("vorschau", {
            "gelenke": list(gelenke), "punkte": list(punkte),
            "model_id": str(model_id), "start": dict(start_lagen),
            "srdf": str(srdf or ""), "nummer": nummer}))
        return None

    def controller_umschalten(self, aktivieren, deaktivieren):
        """switch_controller am controller_manager. Antwort: ("umschalten",
        {"ok", "text"}). Nur im Stand erlaubt: waehrend einer Fahrt None."""
        if self._aktiv:
            return "Waehrend einer Fahrt wird nicht umgeschaltet"
        if not self.running:
            return "Keine Verbindung"
        self._auftraege.append(("umschalten", {
            "aktivieren": list(aktivieren),
            "deaktivieren": list(deaktivieren)}))
        return None

    # -- im Leitungs-Thread ---------------------------------------------------------

    def _ereignis(self, art, daten):
        self.ereignisse.append((art, daten))

    def _drehen(self):
        while not self._stop.is_set():
            try:
                self._executor.spin_once(timeout_sec=0.02)
            except Exception as exc:
                if type(exc).__name__ == "ExternalShutdownException":
                    return
                self.fehler.append(traceback.format_exc().strip()
                                   .split("\n")[-1])
                time.sleep(0.05)

    def _schuetzen(self, name, funktion):
        try:
            funktion()
        except Exception:
            self.fehler.append(f"{name}: " + traceback.format_exc().strip()
                               .split("\n")[-1])

    def _bei_ist(self, msg):
        n = len(msg.position)
        werte = {name: float(msg.position[i])
                 for i, name in enumerate(msg.name) if i < n}
        with self._lock:
            self._ist = (werte, time.monotonic())

    def _auftraege_holen(self):
        while True:
            try:
                art, daten = self._auftraege.popleft()
            except IndexError:
                return
            job = {"fahren": self._job_fahren, "stoppen": self._job_stoppen,
                   "vorschau": self._job_vorschau,
                   "umschalten": self._job_umschalten}[art]
            try:
                job(**daten)
            except Exception as exc:
                self.fehler.append(f"{art}: {exc}")
                if art == "fahren":
                    self._aktiv = False
                    self._ereignis("ergebnis", {
                        "ok": False, "abgebrochen": False,
                        "text": f"Senden fehlgeschlagen: {exc}"})
                elif art == "vorschau":
                    self._ereignis("vorschau", {
                        "nummer": daten.get("nummer"), "ok": False,
                        "abonnenten": 0, "text": f"Vorschau: {exc}"})
                elif art == "umschalten":
                    self._ereignis("umschalten", {
                        "ok": False, "text": f"Umschalten: {exc}"})

    def _beobachten(self):
        jetzt = time.monotonic()
        self._server = bool(self._client.server_is_ready())
        thema = self.themen["ist"]
        neu = sorted({i.node_name for i in
                      self._node.get_publishers_info_by_topic(thema)})
        with self._lock:
            self._sender = neu
        # controller_manager: etwa jede Sekunde fragen
        self._zaehler += 1
        if self._cm_future is not None and jetzt - self._cm_t0 > 3.0:
            try:
                self._cm_future.cancel()
            except Exception:
                pass
            self._cm_future = None
            with self._lock:
                self._controller = (None, "controller_manager antwortet "
                                    "nicht", jetzt)
        if self._cm_future is None and self._zaehler % 2 == 0:
            if self._cm_list.service_is_ready():
                from controller_manager_msgs.srv import ListControllers
                self._cm_t0 = jetzt
                self._cm_future = self._cm_list.call_async(
                    ListControllers.Request())
                self._cm_future.add_done_callback(
                    lambda f: self._schuetzen("Controllerliste",
                                              lambda: self._bei_liste(f)))
            else:
                cm = self.themen["controller_manager"]
                with self._lock:
                    self._controller = (
                        None, f"{cm}/list_controllers nicht erreichbar",
                        jetzt)
        # Fahrt ueberwachen
        if self._aktiv:
            if (self._griff is None and self._ziel_t0 is not None
                    and jetzt - self._ziel_t0 > ZIEL_ANTWORT_S):
                self._lauf += 1                # eine spaete Annahme bricht ab
                self._aktiv = False
                self._ereignis("ergebnis", {
                    "ok": False, "abgebrochen": False,
                    "text": f"Der Controller hat das Ziel {ZIEL_ANTWORT_S:g} s "
                            f"lang nicht beantwortet"})
            elif not self._verloren_gemeldet:
                _i, alter = self.ist()
                if alter is None or alter > VERLOREN_S or not self._server:
                    self._verloren_gemeldet = True
                    self._ereignis("verloren", {
                        "text": "waehrend der Fahrt: "
                                + ("Ist-Werte bleiben aus"
                                   if alter is None or alter > VERLOREN_S
                                   else "Aktionsserver ist weg")})

    def _bei_liste(self, zukunft):
        self._cm_future = None
        jetzt = time.monotonic()
        try:
            antwort = zukunft.result()
        except Exception as exc:
            with self._lock:
                self._controller = (None, f"list_controllers: {exc}", jetzt)
            return
        liste = {c.name: (str(c.state), str(c.type))
                 for c in antwort.controller}
        with self._lock:
            self._controller = (liste, None, jetzt)

    def _job_fahren(self, gelenke, punkte, lauf):
        if self._abbruch:
            self._aktiv = False
            self._ereignis("ergebnis", {"ok": False, "abgebrochen": True,
                                        "text": "abgebrochen vor dem Senden"})
            return
        goal = bahn_uebergabe.follow_goal(gelenke, punkte,
                                          GOAL_ZEIT_TOLERANZ_S)
        self._ziel_t0 = time.monotonic()
        zukunft = self._client.send_goal_async(
            goal, feedback_callback=lambda fb, l=lauf: self._schuetzen(
                "Rueckmeldung", lambda: self._rueckmeldung(fb, l)))
        zukunft.add_done_callback(
            lambda f, l=lauf: self._schuetzen(
                "Ziel", lambda: self._ziel_antwort(f, l)))

    def _job_stoppen(self):
        griff = self._griff
        if self._aktiv and griff is not None:
            griff.cancel_goal_async()

    def _ziel_antwort(self, zukunft, lauf):
        griff = zukunft.result()
        angenommen = griff is not None and griff.accepted
        if lauf != self._lauf:                     # veraltet
            if angenommen:
                griff.cancel_goal_async()
            return
        if not angenommen:
            self._aktiv = False
            self._ereignis("ergebnis", {
                "ok": False, "abgebrochen": False,
                "text": f"{self.themen['aktion']}: Ziel abgelehnt (Controller "
                        f"aktiv? Gelenknamen? Protokoll des Treibers)"})
            return
        self._griff = griff
        self._ereignis("angenommen", {
            "text": f"{self.themen['aktion']}: Ziel angenommen"})
        if self._abbruch:
            griff.cancel_goal_async()
        griff.get_result_async().add_done_callback(
            lambda f, l=lauf: self._schuetzen(
                "Ergebnis", lambda: self._ergebnis(f, l)))

    def _ergebnis(self, zukunft, lauf):
        from action_msgs.msg import GoalStatus
        antwort = zukunft.result()
        if lauf == self._lauf:
            self._aktiv = False
            self._griff = None
        if antwort is None:
            self._ereignis("ergebnis", {"ok": False, "abgebrochen": False,
                                        "text": "kein Ergebnis"})
            return
        ok, text = bahn_uebergabe.aktion_ergebnis_text(antwort.result)
        if antwort.status == GoalStatus.STATUS_CANCELED:
            ok, abgebrochen, text = False, True, "abgebrochen (STOPP)"
        elif antwort.status == GoalStatus.STATUS_ABORTED:
            ok, abgebrochen = False, False
            text = f"vom Controller abgebrochen: {text}"
        else:
            abgebrochen = False
        self._ereignis("ergebnis", {"ok": ok, "abgebrochen": abgebrochen,
                                    "text": text})

    def _rueckmeldung(self, nachricht, lauf):
        if lauf != self._lauf:
            return
        fb = nachricht.feedback
        namen = list(fb.joint_names)
        try:
            zuordnung = [namen.index(g) for g in self._fahrt_gelenke]
        except ValueError:
            return                                 # Feedback ohne diese Namen

        def wahl(punkt):
            pos = list(punkt.positions)
            return [pos[i] if i < len(pos) else 0.0 for i in zuordnung]

        soll, ist, fehler = wahl(fb.desired), wahl(fb.actual), wahl(fb.error)
        d = fb.desired.time_from_start
        self._info = {
            "t_soll": d.sec + d.nanosec * 1e-9,
            "fehler_max_rad": max((abs(f) for f in fehler), default=0.0),
            "dauer_bahn_s": self._info.get("dauer_bahn_s")}
        aufzeichnung = self.soll_ist
        if aufzeichnung is not None and self._ziel_t0 is not None:
            aufzeichnung.punkt(time.monotonic() - self._ziel_t0, soll, ist,
                               fehler)

    def _job_vorschau(self, gelenke, punkte, model_id, start, srdf, nummer):
        if self._pub_anzeige is None:
            self._ereignis("vorschau", {
                "nummer": nummer, "ok": False, "abonnenten": 0,
                "text": "moveit_msgs fehlt: keine Vorschau moeglich"})
            return
        if srdf:
            from std_msgs.msg import String
            self._pub_srdf.publish(String(data=srdf))
        self._pub_anzeige.publish(bahn_uebergabe.display_trajectory(
            gelenke, punkte, model_id, start))
        hoerer = self._pub_anzeige.get_subscription_count()
        self._ereignis("vorschau", {
            "nummer": nummer, "ok": hoerer > 0, "abonnenten": hoerer,
            "text": (f"DisplayTrajectory auf {bahn_uebergabe.ANZEIGE_THEMA}: "
                     f"{hoerer} Abonnent(en)"
                     + ("" if hoerer else " -- RViz mit der Anzeige "
                        "'Trajectory' auf dieses Thema starten"))})

    def _job_umschalten(self, aktivieren, deaktivieren):
        from controller_manager_msgs.srv import SwitchController
        from builtin_interfaces.msg import Duration
        if not self._cm_switch.service_is_ready():
            self._ereignis("umschalten", {
                "ok": False, "text": f"{self.themen['controller_manager']}/"
                                     f"switch_controller nicht erreichbar"})
            return
        anfrage = SwitchController.Request()
        # Die Felder heissen seit Jazzy anders (activate/deactivate statt
        # start/stop); beide Fassungen kommen vor.
        if hasattr(anfrage, "activate_controllers"):
            anfrage.activate_controllers = list(aktivieren)
            anfrage.deactivate_controllers = list(deaktivieren)
            anfrage.activate_asap = True
        else:
            anfrage.start_controllers = list(aktivieren)
            anfrage.stop_controllers = list(deaktivieren)
            anfrage.start_asap = True
        anfrage.strictness = SwitchController.Request.STRICT
        anfrage.timeout = Duration(sec=5, nanosec=0)
        zukunft = self._cm_switch.call_async(anfrage)
        beschreibung = (f"{', '.join(aktivieren) or '-'} aktiv, "
                        f"{', '.join(deaktivieren) or '-'} aus")

        def fertig(f):
            try:
                antwort = f.result()
                ok = bool(antwort.ok)
            except Exception as exc:
                self._ereignis("umschalten", {"ok": False,
                                              "text": f"Umschalten: {exc}"})
                return
            self._ereignis("umschalten", {
                "ok": ok, "text": ("Umgeschaltet: " if ok else
                                   "controller_manager lehnt ab: ")
                                  + beschreibung})
        zukunft.add_done_callback(
            lambda f: self._schuetzen("Umschalten", lambda: fertig(f)))


# ============================================================================
# Aufbau: die Verbindung herstellen
# ============================================================================

class Aufbau:
    """Verbindungsaufbau im Hintergrund-Thread.

    angaben: roboter_ip, eigene_ip, ur_typ, treiber_starten (bool), aktion,
    ist, controller_manager; optional frist_s, ports, dashboard_port (fuer
    Pruefstaende). befehl ersetzt die Befehlszeile des Treibers,
    paket_pruefen=False laesst die Suche nach dem Paket weg -- beides nur
    fuer Tests.

    zustand: "laeuft", "bereit", "fehler", "abgebrochen". text: was gerade
    geschieht bzw. warum es scheiterte. meldungen: (text, stufe) fuers
    Protokoll; die GUI leert sie im Takt -- hier wird nichts von Tk
    angefasst. Aufgeraeumt (Knoten und Treiber beenden) wird von der GUI,
    auch nach einem Fehler: sie sieht dann noch das Protokoll des Treibers.
    """

    def __init__(self, leitung, treiber, angaben, befehl=None,
                 paket_pruefen=True):
        self.leitung = leitung
        self.treiber = treiber
        self.angaben = dict(angaben)
        self.befehl = befehl
        self.paket_pruefen = paket_pruefen
        self.zustand = "laeuft"
        self.text = "startet"
        self.treiber_gestartet = False
        self.dashboard = None
        self.meldungen = collections.deque()
        self._abbruch = threading.Event()
        self._thread = threading.Thread(target=self._lauf, daemon=True)

    def start(self):
        self._thread.start()

    def abbrechen(self):
        self._abbruch.set()

    def warten(self, timeout=None):
        self._thread.join(timeout)
        return not self._thread.is_alive()

    # -- im Thread --------------------------------------------------------------

    def _melde(self, text, stufe="info"):
        self.meldungen.append((text, stufe))

    def _status(self, text):
        self.text = text

    def _fehler(self, text):
        # Erst die Meldung, dann der Zustand: wer den Zustand sieht, soll die
        # Meldung schon finden.
        self._melde(text, "error")
        self.text = text
        self.zustand = "fehler"

    def _lauf(self):
        try:
            self._ablauf()
        except Exception:
            self._fehler("Verbindungsaufbau: "
                         + traceback.format_exc().strip().split("\n")[-1])
        if self._abbruch.is_set() and self.zustand == "laeuft":
            self.zustand = "abgebrochen"
            self.text = "abgebrochen"

    def _ablauf(self):
        a = self.angaben
        treiber = bool(a.get("treiber_starten"))
        aktion = a.get("aktion") or AKTION_STANDARD
        ports = tuple(a.get("ports") or PRUEF_PORTS)

        # 1 Adressen
        self._status("IP-Adressen pruefen")
        ip = eigene = None
        try:
            if treiber or str(a.get("roboter_ip", "")).strip():
                ip = ip_pruefen(a.get("roboter_ip"), "Roboter-IP")
            if treiber:
                text = str(a.get("eigene_ip", "")).strip()
                eigene = ip_pruefen(text, "Eigene IP") if text else None
        except RoboterFehler as exc:
            return self._fehler(str(exc))
        if treiber and not eigene:
            eigene = lokale_ip_zu(ip)
            if not eigene:
                return self._fehler(
                    f"Eigene IP nicht zu ermitteln: kein Weg zu {ip}. "
                    f"Eintragen, unter welcher Adresse der Roboter diesen "
                    f"Rechner erreicht.")
            self._melde(f"Eigene IP automatisch: {eigene} (Weg zu {ip})")
        if self._abbruch.is_set():
            return

        # 2 Roboter anklopfen
        if ip:
            self._status(f"Roboter {ip} erreichbar?")
            ok, text = erreichbar(ip, ports, frist_s=2.0)
            if not ok and treiber:
                return self._fehler(
                    f"Roboter {ip} nicht erreichbar ({text}). Kabel, "
                    f"Adresse, Netz pruefen -- unter WSL2 braucht der "
                    f"Roboter einen Weg zurueck zum Rechner "
                    f"(networkingMode=mirrored).")
            self._melde(f"Roboter {ip}: {text}" if ok else
                        f"Roboter {ip} antwortet nicht ({text}); es wird "
                        f"trotzdem versucht", "ok" if ok else "warn")
        if self._abbruch.is_set():
            return

        # 3 Zustand der Steuerung (nur lesen, nur vor dem Treiber: der haelt
        # danach selbst eine Verbindung zum Dashboard-Server)
        if treiber and ip:
            self._status("Zustand der Steuerung lesen")
            try:
                self.dashboard = dashboard_lesen(
                    ip, a.get("dashboard_port", PORT_DASHBOARD))
                stufe, text = dashboard_text(self.dashboard)
                self._melde(text, "ok" if stufe == "ok" else "warn")
            except RoboterFehler as exc:
                self._melde(f"Zustand der Steuerung nicht lesbar ({exc})",
                            "warn")
        if self._abbruch.is_set():
            return

        # 4 Knoten
        self._status("ROS-Knoten starten")
        fehler = self.leitung.start(aktion, a.get("ist"),
                                    a.get("controller_manager"))
        if fehler:
            return self._fehler(fehler)
        self._status("Nachrichten fuer die Vorschau pruefen")
        ok, text = vorschau_pruefen()
        self.leitung.vorschau_fehler = None if ok else text
        if not ok:
            self._melde(f"Vorschau in RViz nicht moeglich: {text}", "warn")
        if self._abbruch.is_set():
            return

        # 5 Treiber
        if treiber:
            if self.paket_pruefen:
                import ros_fassung
                if not ros_fassung.paket_vorhanden(TREIBER_PAKET):
                    return self._fehler(
                        f"Paket {TREIBER_PAKET} nicht gefunden. Installieren: "
                        f"sudo apt install "
                        f"{ros_fassung.aktuell().apt_paket('ur-robot-driver')}"
                        f" (und setup.bash sourcen), oder den Haken "
                        f"'Treiber von der GUI starten' abschalten.")
            self._status("Laeuft schon ein Treiber?")
            ende = time.monotonic() + ENTDECKUNG_S
            while time.monotonic() < ende and not self._abbruch.is_set():
                if self.leitung.stand()["server"]:
                    return self._fehler(
                        f"Die Aktion {self.leitung.themen['aktion']} gibt es "
                        f"schon -- ein Treiber laeuft bereits. Zwei Treiber "
                        f"am selben Roboter stoeren sich: den anderen "
                        f"beenden oder den Haken 'Treiber von der GUI "
                        f"starten' abschalten.")
                time.sleep(0.1)
            if self._abbruch.is_set():
                return
            befehl = self.befehl or treiber_befehl(
                ip, a.get("ur_typ") or UR_TYP_STANDARD, eigene,
                controller_aus_aktion(aktion))
            self._status("Treiber starten")
            fehler = self.treiber.start(befehl)
            if fehler:
                return self._fehler(fehler)
            self.treiber_gestartet = True
            self._melde("Treiber gestartet: " + " ".join(befehl), "info")

        # 6 warten
        soll = controller_aus_aktion(aktion)
        beginn = time.monotonic()
        ende = beginn + float(a.get("frist_s", AUFBAU_FRIST_S))
        ohne_liste_seit = None
        while True:
            if self._abbruch.is_set():
                return
            if self.treiber_gestartet and not self.treiber.alive:
                rest = self.treiber.log_tail(6)
                return self._fehler(
                    f"Der Treiber hat sich beendet (Code "
                    f"{self.treiber.returncode()})"
                    + ("; zuletzt: " + " | ".join(rest) if rest else ""))
            st = self.leitung.stand()
            fehlt = []
            if not st["server"]:
                fehlt.append(f"Aktion {self.leitung.themen['aktion']}")
            if st["ist_alter_s"] is None or st["ist_alter_s"] > 1.0:
                fehlt.append(f"Ist-Werte auf {self.leitung.themen['ist']}")
            liste = st["liste"]
            if liste is not None:
                ohne_liste_seit = None
                if soll and soll not in liste:
                    fehlt.append(f"Controller {soll}")
                elif soll and liste[soll][0] not in ("active", "inactive"):
                    fehlt.append(f"Controller {soll} konfiguriert "
                                 f"(ist {liste[soll][0]})")
                elif soll and liste[soll][0] == "inactive" and not fehlt:
                    # Da, aber nicht aktiv: verbinden und dort aktivieren,
                    # wo die Controller stehen -- sonst kaeme man nie hin.
                    self._melde(
                        f"Controller {soll} ist 'inactive': nach dem "
                        f"Verbinden unter CONTROLLER aktivieren, erst dann "
                        f"laesst sich fahren", "warn")
            elif not fehlt:
                # Alles da, nur die Liste nicht: kurz Gnade, dann weiter.
                ohne_liste_seit = ohne_liste_seit or time.monotonic()
                if time.monotonic() - ohne_liste_seit < LISTE_GNADE_S:
                    fehlt.append("Controllerliste")
                else:
                    self._melde(
                        f"controller_manager antwortet nicht "
                        f"({st['liste_fehler']}): Zustand von {soll} "
                        f"unbekannt", "warn")
            if not fehlt:
                self.zustand = "bereit"
                self.text = "verbunden"
                return
            if time.monotonic() > ende:
                return self._fehler(
                    f"Nach {time.monotonic() - beginn:.0f} s nicht bereit: "
                    f"es fehlt " + ", ".join(fehlt)
                    + (" -- " + " | ".join(self.treiber.log_tail(4))
                       if self.treiber_gestartet else ""))
            self._status(f"Warte {time.monotonic() - beginn:.0f} s auf "
                         + ", ".join(fehlt))
            time.sleep(0.2)
