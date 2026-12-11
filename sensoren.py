"""sensoren -- Sensorwerte aus ROS 2 lesen und aufzeichnen: IMU am Flansch,
Ist-Stellung der Achsen.

Seit 2.6. Nur lesen, nie senden. Vier Teile:

    Umrechnung    imu_werte, gelenk_werte, magnetfeld_werte, ...:
                  Nachricht -> Zahlen und Zeichenketten. Ohne ROS-Import; die
                  Nachricht wird nur ueber ihre Felder gelesen, die Tests
                  reichen einfache Ersatzobjekte.
    Messung       letzter Wert, Anzahl, Rate und Alter. Threadsicher: der
                  Leser schreibt aus seinem Thread, die GUI liest aus ihrem.
    Aufzeichnung  schreibt jede Nachricht in CSV, IMU und Achsen in je eine
                  Datei. Ohne ROS; gefuettert aus dem Leser-Thread.
    SensorLeser   eigener Knoten (urdf_gui_sensoren) mit eigenem Executor-
                  Thread. Absichtlich nicht in RosBridge: die Sensoren
                  laufen nur, solange das Fenster offen ist, und ein
                  Themenwechsel ist hier ein Neustart des Knotens -- ohne
                  den TF-Takt der Bruecke anzufassen.

Zusatzthemen. Neben <ns>/data liest der Leser <ns>/mag, <ns>/temperature,
<ns>/linear_acceleration, <ns>/gravity und <ns>/status (ZUSATZ), wobei <ns>
das IMU-Thema ohne /data ist. So sendet imu_brick_knoten.py (Tinkerforge
IMU Brick 2.0). Eine andere IMU, die nur <ns>/data sendet, geht genauso;
die Zusatzwerte bleiben dann leer.

Der Leser nutzt den ROS-Kontext, den RosBridge.start anlegt (rclpy.init),
und legt selbst keinen an. Er muss vor RosBridge.shutdown gestoppt werden.

Dienstguete: qos_profile_sensor_data (BEST_EFFORT). Ein Abonnent mit
BEST_EFFORT hoert Sender beider Arten; ein RELIABLE-Abonnent hoerte die
meisten IMU-Treiber nicht, weil die selbst BEST_EFFORT senden.

/joint_states: In der Simulation sendet die GUI selbst (Knoten
urdf_gui_tf). Der Leser hoert dann ihre eigenen Werte; die Quellenzeile
im Fenster sagt das. Am echten Roboter sendet der joint_state_broadcaster
des Treibers.
"""

import collections
import math
import os
import threading
import time
import traceback
from datetime import datetime

# Muss zu MODUL_STAENDE in urdf_gui.py passen.
STAND = 1

IMU_THEMA = "/imu/data"
GELENK_THEMA = "/joint_states"
IMU_TYP = "sensor_msgs/msg/Imu"
GELENK_TYP = "sensor_msgs/msg/JointState"
MAGNET_TYP = "sensor_msgs/msg/MagneticField"
TEMPERATUR_TYP = "sensor_msgs/msg/Temperature"
VEKTOR_TYP = "geometry_msgs/msg/Vector3Stamped"
STATUS_TYP = "diagnostic_msgs/msg/DiagnosticStatus"

# Zusatzthemen neben <ns>/data: Schluessel, Endung, Typ. imu_brick_knoten.py
# sendet genau diese; die Endungen sind dort von hier uebernommen.
ZUSATZ = (("mag", "mag", MAGNET_TYP),
          ("temperatur", "temperature", TEMPERATUR_TYP),
          ("linear", "linear_acceleration", VEKTOR_TYP),
          ("schwere", "gravity", VEKTOR_TYP),
          ("status", "status", STATUS_TYP))

# Kalibrierstand des BNO055 im Status: Schluessel "kalibrierung_<name>",
# Wert 0 (nicht kalibriert) bis 3 (voll kalibriert). Name, Kurzform.
KALIBRIERUNG = (("system", "Sys"), ("gyroskop", "Gyr"),
                ("beschleunigung", "Acc"), ("magnetometer", "Mag"))
STUFEN = {0: "OK", 1: "WARNUNG", 2: "FEHLER", 3: "VERALTET"}

KNOTEN = "urdf_gui_sensoren"
EIGENER_KNOTEN = "urdf_gui_tf"           # Knoten der RosBridge, sendet TF und /joint_states

VERALTET_S = 0.5                         # aelter: gelb
RATE_FENSTER_S = 2.0                     # ueber so viele Sekunden wird die Rate gemittelt
QUELLEN_TAKT_S = 1.0                     # so oft wird nach Sendern gefragt

# Hierhin schreibt die Aufzeichnung, wenn im Fenster nichts anderes steht.
# Neben dieser Datei wie TCP_Fahrten, umlenkbar wie die Pfade in
# einstellungen.py.
AUFZEICHNUNG_ORDNER = (os.environ.get("URDF_GUI_SENSOREN")
                       or os.path.join(os.path.dirname(os.path.abspath(
                           __file__)), "Sensor_Aufzeichnungen"))


# ==========================================================================
# Umrechnung
# ==========================================================================

def _xyz(vektor):
    return (float(vektor.x), float(vektor.y), float(vektor.z))


def stempel_s(header):
    """header.stamp -> Sekunden als float."""
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def stempel_ns(header):
    """header.stamp -> ganze Nanosekunden. Schluessel zum Zusammenfuehren:
    alle Nachrichten eines Abtastschritts tragen denselben Stempel."""
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def namensraum(imu_thema):
    """'/imu/data' -> '/imu'. Ein Thema ohne /data ist selbst der
    Namensraum ('/imu' -> '/imu')."""
    thema = imu_thema.strip().rstrip("/")
    return thema[:-len("/data")] if thema.endswith("/data") else thema


def zusatz_thema(imu_thema, endung):
    return f"{namensraum(imu_thema)}/{endung}"


def imu_werte(msg):
    """sensor_msgs/Imu -> dict mit Zahlen.

    Nach REP 145 heisst covariance[0] == -1: dieses Feld liefert der Sensor
    nicht. Viele IMUs ohne eigene Lagefusion senden so eine Orientierung aus
    Nullen; sie wird dann nicht als Lage angezeigt.
    """
    q = msg.orientation
    return {
        "frame": str(msg.header.frame_id),
        "stempel": stempel_s(msg.header),
        "stempel_ns": stempel_ns(msg.header),
        "q": (float(q.x), float(q.y), float(q.z), float(q.w)),
        "hat_q": float(msg.orientation_covariance[0]) != -1.0,
        "w": _xyz(msg.angular_velocity),
        "hat_w": float(msg.angular_velocity_covariance[0]) != -1.0,
        "a": _xyz(msg.linear_acceleration),
        "hat_a": float(msg.linear_acceleration_covariance[0]) != -1.0,
    }


def gelenk_werte(msg):
    """sensor_msgs/JointState -> {"stempel", "gelenke": {name: (p, v, e)}}.

    velocity und effort duerfen leer sein (die Nachricht erlaubt es); dann
    steht dort None.
    """
    namen = list(msg.name)
    pos, vel, eff = list(msg.position), list(msg.velocity), list(msg.effort)

    def feld(liste, i):
        return float(liste[i]) if i < len(liste) else None

    return {"stempel": stempel_s(msg.header),
            "gelenke": {name: (feld(pos, i), feld(vel, i), feld(eff, i))
                        for i, name in enumerate(namen)}}


def magnetfeld_werte(msg):
    """sensor_msgs/MagneticField -> {"stempel", "stempel_ns", "frame", "v"}
    mit v in Tesla."""
    return {"stempel": stempel_s(msg.header),
            "stempel_ns": stempel_ns(msg.header),
            "frame": str(msg.header.frame_id),
            "v": _xyz(msg.magnetic_field)}


def temperatur_werte(msg):
    """sensor_msgs/Temperature -> {"stempel", "stempel_ns", "c"} in Grad C."""
    return {"stempel": stempel_s(msg.header),
            "stempel_ns": stempel_ns(msg.header),
            "c": float(msg.temperature)}


def vektor_werte(msg):
    """geometry_msgs/Vector3Stamped -> {"stempel", "stempel_ns", "frame", "v"}."""
    return {"stempel": stempel_s(msg.header),
            "stempel_ns": stempel_ns(msg.header),
            "frame": str(msg.header.frame_id),
            "v": _xyz(msg.vector)}


def stufe_lesen(level):
    """DiagnosticStatus.level ist unter Humble ein Byte (b'\\x01')."""
    if isinstance(level, (bytes, bytearray)):
        return level[0] if level else 0
    return int(level)


def status_werte(msg):
    """diagnostic_msgs/DiagnosticStatus -> dict. Werte bleiben Text."""
    return {"stufe": stufe_lesen(msg.level),
            "name": str(msg.name),
            "meldung": str(msg.message),
            "hardware_id": str(msg.hardware_id),
            "werte": {str(kv.key): str(kv.value) for kv in msg.values}}


def kalibrierung_aus(status):
    """Aus status_werte: {name: 0..3 oder None} fuer KALIBRIERUNG."""
    werte = (status or {}).get("werte", {})
    aus = {}
    for name, _kurz in KALIBRIERUNG:
        text = werte.get(f"kalibrierung_{name}")
        try:
            aus[name] = int(text)
        except (TypeError, ValueError):
            aus[name] = None
    return aus


def quaternion_matrix(q):
    """(x, y, z, w) -> 4x4 wie in matrix.py. Normiert vorher; ein Quaternion
    aus Nullen gibt die Einheitsmatrix."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        x, y, z, w = 0.0, 0.0, 0.0, 1.0
    else:
        x, y, z, w = x / n, y / n, z / n, w / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 0.0],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 0.0],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), 0.0],
            [0.0, 0.0, 0.0, 1.0]]


def betrag(v):
    return math.sqrt(sum(c * c for c in v))


# ==========================================================================
# Messung
# ==========================================================================

class Messung:
    """Letzter Wert einer Quelle samt Anzahl, Rate und Alter."""

    def __init__(self, fenster_s=RATE_FENSTER_S):
        self._fenster = fenster_s
        self._lock = threading.Lock()
        self._werte = None
        self._anzahl = 0
        self._zeiten = collections.deque()

    def eintragen(self, werte, jetzt=None):
        jetzt = time.monotonic() if jetzt is None else jetzt
        with self._lock:
            self._werte = werte
            self._anzahl += 1
            self._zeiten.append(jetzt)
            while self._zeiten and self._zeiten[0] < jetzt - self._fenster:
                self._zeiten.popleft()

    def leeren(self):
        with self._lock:
            self._werte = None
            self._anzahl = 0
            self._zeiten.clear()

    def lesen(self, jetzt=None):
        """None, solange nichts kam; sonst {"werte", "anzahl", "rate_hz",
        "alter_s"}. rate_hz ist None, solange weniger als zwei Nachrichten im
        Fenster liegen -- dann ist der Sender stehen geblieben oder sehr
        langsam, und eine Zahl waere geraten."""
        jetzt = time.monotonic() if jetzt is None else jetzt
        with self._lock:
            if self._werte is None:
                return None
            zeiten = [t for t in self._zeiten if t >= jetzt - self._fenster]
            rate = None
            if len(zeiten) >= 2 and zeiten[-1] > zeiten[0]:
                rate = (len(zeiten) - 1) / (zeiten[-1] - zeiten[0])
            return {"werte": self._werte, "anzahl": self._anzahl,
                    "rate_hz": rate, "alter_s": jetzt - self._zeiten[-1]}


def quellen_text(quelle, typ_soll):
    """Eine Zeile zu Sendern und Typ eines Themas, fuer das Fenster.

    quelle: {"sender": [Knotennamen], "typen": [Typnamen]} oder None.
    Liefert (Text, Stufe) mit Stufe "ok", "warn" oder "error".
    """
    if quelle is None:
        return "noch nicht abgefragt", "warn"
    typen = quelle.get("typen") or []
    if typen and typ_soll not in typen:
        return f"Thema hat den Typ {', '.join(typen)}, erwartet {typ_soll}", \
            "error"
    sender = quelle.get("sender") or []
    if not sender:
        return "kein Sender auf diesem Thema", "warn"
    namen = [f"{n} (diese GUI)" if n == EIGENER_KNOTEN else n
             for n in sender]
    return "Sender: " + ", ".join(namen), "ok"


# ==========================================================================
# Aufzeichnung
# ==========================================================================

IMU_SPALTEN = (
    "t_s", "stempel_s", "empfang_s",
    "qx", "qy", "qz", "qw",
    "wx_deg_s", "wy_deg_s", "wz_deg_s",
    "ax_m_s2", "ay_m_s2", "az_m_s2",
    "lin_x_m_s2", "lin_y_m_s2", "lin_z_m_s2",
    "g_x_m_s2", "g_y_m_s2", "g_z_m_s2",
    "mag_x_uT", "mag_y_uT", "mag_z_uT",
    "temp_degC",
    "kalib_sys", "kalib_gyr", "kalib_acc", "kalib_mag")

# So viele Zusatzwerte je Thema werden zum Zusammenfuehren vorgehalten. Bei
# 100 Hz eine gute halbe Sekunde -- weit mehr, als zwischen zwei Nachrichten
# desselben Abtastschritts liegen kann.
ZUSATZ_PUFFER = 64

# Nach so vielen Zeilen wird die Datei geleert. Bricht die GUI ab, fehlt
# hoechstens dieser Rest.
LEEREN_ZEILEN = 50


def _zahl(wert, stellen):
    return "" if wert is None else f"{wert:.{stellen}f}"


class Aufzeichnung:
    """Jede Nachricht eine Zeile, IMU und Achsen in getrennten CSV-Dateien.

    Format wie die Exporte in TCP_Fahrten: Semikolon, Kopfzeilen
    '#schluessel;wert', Einheit im Spaltennamen.

    IMU: je Nachricht auf <ns>/data eine Zeile. Die Zusatzwerte desselben
    Abtastschritts (gleicher Zeitstempel: mag, temperature,
    linear_acceleration, gravity) kommen in dieselbe Zeile. Weil sie auf
    eigenen Themen und in keiner festen Reihenfolge eintreffen, wird eine
    Zeile erst geschrieben, wenn die naechste IMU-Nachricht da ist (oder
    beim Beenden). Was bis dahin nicht kam, bleibt leer. kalib_* ist der
    letzte Stand von <ns>/status (1 Hz, aendert sich langsam).

    Achsen: je Nachricht auf dem Gelenkthema eine Zeile; die Spalten legt
    die erste Nachricht fest. Einheiten aus 'einheiten' ({gelenk: (endung,
    faktor)}, etwa ("deg", 57.29...) oder ("mm", 1000)); ein Gelenk, das
    dort fehlt, bleibt in SI (Endung si).

    Die Dateien entstehen erst mit der ersten Zeile. Kommt nichts, bleibt
    nichts liegen. Threadsicher: gefuettert aus dem Leser-Thread, beendet
    aus dem GUI-Thread.
    """

    def __init__(self, ordner=AUFZEICHNUNG_ORDNER, kopf=None, einheiten=None,
                 kennung=None):
        self.ordner = ordner
        self.kopf = {"imu": dict((kopf or {}).get("imu", {})),
                     "achsen": dict((kopf or {}).get("achsen", {}))}
        self.einheiten = dict(einheiten or {})
        kennung = kennung or datetime.now().strftime("%Y%m%d_%H%M%S")
        basis, nummer = f"sensoren_{kennung}", 1
        while True:
            self.pfad_imu = os.path.join(ordner, f"{basis}_imu.csv")
            self.pfad_achsen = os.path.join(ordner, f"{basis}_achsen.csv")
            if not (os.path.exists(self.pfad_imu)
                    or os.path.exists(self.pfad_achsen)):
                break
            nummer += 1
            basis = f"sensoren_{kennung}_{nummer}"
        self.zeilen_imu = 0
        self.zeilen_achsen = 0
        self.fehler = None
        self.beginn = time.monotonic()
        self._lock = threading.Lock()
        self._zu = False
        self._offen = None                         # (werte, empfang) der letzten IMU-Nachricht
        self._zusatz = {schluessel: collections.OrderedDict()
                        for schluessel, _e, _t in ZUSATZ
                        if schluessel != "status"}
        self._status = None
        self._dateien = {"imu": None, "achsen": None}
        self._t0 = {"imu": None, "achsen": None}
        self._achsen_namen = None

    @property
    def laeuft(self):
        return not self._zu

    def dauer_s(self):
        return time.monotonic() - self.beginn

    # -- aus dem Leser-Thread ------------------------------------------------

    def imu(self, werte, empfang):
        with self._lock:
            if self._zu:
                return
            vorher, self._offen = self._offen, (werte, empfang)
            if vorher is not None:
                self._imu_schreiben(*vorher)

    def zusatz(self, schluessel, werte):
        with self._lock:
            if self._zu:
                return
            if schluessel == "status":
                self._status = werte
                return
            puffer = self._zusatz.get(schluessel)
            if puffer is None or not werte.get("stempel_ns"):
                return
            puffer[werte["stempel_ns"]] = werte
            while len(puffer) > ZUSATZ_PUFFER:
                puffer.popitem(last=False)

    def gelenke(self, werte, empfang):
        with self._lock:
            if self._zu:
                return
            self._achsen_schreiben(werte, empfang)

    # -- aus dem GUI-Thread --------------------------------------------------

    def beenden(self):
        """Offene Zeile schreiben, Dateien schliessen. Mehrfach aufrufbar.
        Liefert {"imu": (pfad, zeilen), "achsen": (pfad, zeilen), "fehler"}."""
        with self._lock:
            if not self._zu:
                if self._offen is not None:
                    self._imu_schreiben(*self._offen)
                    self._offen = None
                self._zu = True
                for art, datei in self._dateien.items():
                    if datei is not None:
                        try:
                            datei.close()
                        except OSError as exc:
                            self.fehler = self.fehler or str(exc)
                        self._dateien[art] = None
        return {"imu": (self.pfad_imu, self.zeilen_imu),
                "achsen": (self.pfad_achsen, self.zeilen_achsen),
                "fehler": self.fehler}

    # -- intern, unter dem Lock ----------------------------------------------

    def _datei(self, art, pfad, kopf, spalten):
        """Die Datei zur ersten Zeile anlegen, samt Kopf. None nach Fehler."""
        datei = self._dateien[art]
        if datei is not None:
            return datei
        try:
            os.makedirs(self.ordner, exist_ok=True)
            datei = open(pfad, "w", encoding="utf-8", newline="")
            datei.write("#quelle;urdf_gui Sensoren\n")
            datei.write(f"#erzeugt;{datetime.now():%Y-%m-%d %H:%M:%S}\n")
            for schluessel, wert in kopf.items():
                datei.write(f"#{schluessel};{wert}\n")
            datei.write(";".join(spalten) + "\n")
        except OSError as exc:
            self.fehler = f"{pfad}: {exc}"
            self._zu = True
            return None
        self._dateien[art] = datei
        return datei

    def _zeile(self, art, datei, felder):
        try:
            datei.write(";".join(felder) + "\n")
            if art == "imu":
                self.zeilen_imu += 1
                zeilen = self.zeilen_imu
            else:
                self.zeilen_achsen += 1
                zeilen = self.zeilen_achsen
            if zeilen % LEEREN_ZEILEN == 0:
                datei.flush()
        except OSError as exc:
            self.fehler = str(exc)
            self._zu = True

    def _zeit(self, art, stempel, empfang):
        """t_s ab der ersten Zeile; ohne Stempel (0) nach Empfangszeit."""
        zeit = stempel if stempel > 0 else empfang
        if self._t0[art] is None:
            self._t0[art] = zeit
        return zeit - self._t0[art]

    def _imu_schreiben(self, werte, empfang):
        kopf = dict(self.kopf["imu"])
        kopf.setdefault("frame", werte.get("frame", ""))
        kopf.setdefault("zeit", "t_s ab der ersten Zeile; stempel_s ROS-Zeit "
                                "der Nachricht; empfang_s Systemzeit beim "
                                "Empfang")
        kopf.setdefault("zusatzwerte", "aus Nachrichten mit demselben "
                                       "Zeitstempel, leer wenn keine kam; "
                                       "kalib_* letzter Stand von status")
        datei = self._datei("imu", self.pfad_imu, kopf, IMU_SPALTEN)
        if datei is None:
            return
        schluessel = werte.get("stempel_ns")

        def zusatz(name):
            if not schluessel:
                return None
            return self._zusatz[name].pop(schluessel, None)

        felder = [_zahl(self._zeit("imu", werte["stempel"], empfang), 6),
                  _zahl(werte["stempel"], 9), _zahl(empfang, 6)]
        felder += ([_zahl(c, 6) for c in werte["q"]] if werte["hat_q"]
                   else [""] * 4)
        felder += ([_zahl(math.degrees(c), 4) for c in werte["w"]]
                   if werte["hat_w"] else [""] * 3)
        felder += ([_zahl(c, 4) for c in werte["a"]] if werte["hat_a"]
                   else [""] * 3)
        for name, faktor, stellen in (("linear", 1.0, 4), ("schwere", 1.0, 4),
                                      ("mag", 1e6, 3)):
            z = zusatz(name)
            felder += ([_zahl(c * faktor, stellen) for c in z["v"]] if z
                       else [""] * 3)
        temp = zusatz("temperatur")
        felder.append(_zahl(temp["c"], 2) if temp else "")
        kalib = kalibrierung_aus(self._status)
        felder += ["" if kalib[name] is None else str(kalib[name])
                   for name, _k in KALIBRIERUNG]
        self._zeile("imu", datei, felder)

    def _achsen_schreiben(self, werte, empfang):
        gelenke = werte["gelenke"]
        if self._achsen_namen is None:
            bekannt = [n for n in self.einheiten if n in gelenke]
            self._achsen_namen = bekannt + [n for n in gelenke
                                            if n not in self.einheiten]
        namen = self._achsen_namen
        endung = {n: self.einheiten.get(n, ("si", 1.0))[0] for n in namen}
        spalten = (["t_s", "stempel_s", "empfang_s"]
                   + [f"{n}_{endung[n]}" for n in namen]
                   + [f"{n}_{endung[n]}_s" for n in namen]
                   + [f"{n}_effort" for n in namen])
        kopf = dict(self.kopf["achsen"])
        kopf.setdefault("einheiten", "Drehachse deg und deg/s, Schubachse mm "
                                     "und mm/s, effort wie gesendet; si: "
                                     "nicht im Modell, unveraendert")
        datei = self._datei("achsen", self.pfad_achsen, kopf, spalten)
        if datei is None:
            return
        felder = [_zahl(self._zeit("achsen", werte["stempel"], empfang), 6),
                  _zahl(werte["stempel"], 9), _zahl(empfang, 6)]
        for index, stellen in ((0, 6), (1, 6), (2, 4)):
            for n in namen:
                wert = gelenke.get(n, (None, None, None))[index]
                faktor = 1.0 if index == 2 else self.einheiten.get(
                    n, ("si", 1.0))[1]
                felder.append(_zahl(None if wert is None else wert * faktor,
                                    stellen))
        self._zeile("achsen", datei, felder)


# ==========================================================================
# Leser
# ==========================================================================

class SensorLeser:
    """Eigener Knoten, abonniert IMU, Zusatzthemen und Gelenkzustand."""

    def __init__(self):
        self.imu = Messung()
        self.gelenke = Messung()
        self.zusatz = {schluessel: Messung() for schluessel, _e, _t in ZUSATZ}
        self.themen = {"imu": IMU_THEMA, "gelenke": GELENK_THEMA}
        self.fehler = collections.deque(maxlen=20)  # aus dem Leser-Thread
        self._quellen = {}
        self._lock = threading.Lock()
        self._node = None
        self._executor = None
        self._thread = None
        self._stop = threading.Event()
        self._aufzeichnung = None

    @property
    def running(self):
        return self._node is not None

    @property
    def aufzeichnung(self):
        return self._aufzeichnung

    def quellen(self):
        with self._lock:
            return dict(self._quellen)

    def aufzeichnung_starten(self, aufzeichnung):
        """Ab jetzt geht jede Nachricht auch in die Aufzeichnung."""
        self._aufzeichnung = aufzeichnung

    def aufzeichnung_loesen(self):
        """Aufzeichnung abhaengen (nicht beenden). Liefert sie zurueck."""
        aufzeichnung, self._aufzeichnung = self._aufzeichnung, None
        return aufzeichnung

    def start(self, imu_thema=None, gelenk_thema=None):
        """Knoten anlegen und lesen. None oder eine Fehlermeldung.

        IMU und Gelenke muessen sich abonnieren lassen, sonst Fehler. Ein
        Zusatzthema, das sich nicht abonnieren laesst, steht nur in fehler.
        """
        self.stop()
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import (Imu, JointState, MagneticField,
                                         Temperature)
            from geometry_msgs.msg import Vector3Stamped
        except ImportError as exc:
            return f"ROS 2 nicht verfuegbar ({exc.name})"
        try:
            from diagnostic_msgs.msg import DiagnosticStatus
        except ImportError:
            DiagnosticStatus = None
        if not rclpy.ok():
            return "ROS 2 laeuft nicht (kein Kontext)"
        if imu_thema:
            self.themen["imu"] = imu_thema
        if gelenk_thema:
            self.themen["gelenke"] = gelenk_thema
        for schluessel, endung, _typ in ZUSATZ:
            self.themen[schluessel] = zusatz_thema(self.themen["imu"], endung)
        self.imu.leeren()
        self.gelenke.leeren()
        for messung in self.zusatz.values():
            messung.leeren()
        with self._lock:
            self._quellen = {}

        self._node = Node(KNOTEN)
        pflicht = (("imu", Imu, IMU_TYP, self._bei_imu),
                   ("gelenke", JointState, GELENK_TYP, self._bei_gelenken))
        for schluessel, typ, typname, rueckruf in pflicht:
            thema = self.themen[schluessel]
            try:
                self._node.create_subscription(
                    typ, thema,
                    lambda msg, r=rueckruf, s=schluessel: self._schuetzen(
                        s, lambda: r(msg)),
                    qos_profile_sensor_data)
            except Exception as exc:
                # rclpy meldet hier oft nur "invalid allocator". Die beiden
                # ueblichen Ursachen sind ein ungueltiger Name und ein Thema,
                # das in diesem Prozess schon mit anderem Typ besteht (etwa
                # /rosout). Beides sagt die Meldung, die Ausnahme haengt an.
                self._node.destroy_node()
                self._node = None
                self.fehler.append(f"{thema}: {exc}")
                return (f"{thema} nicht als {typname} abonnierbar "
                        f"(ungueltiger Name oder anderer Typ)")

        umrechnung = {"mag": (MagneticField, magnetfeld_werte),
                      "temperatur": (Temperature, temperatur_werte),
                      "linear": (Vector3Stamped, vektor_werte),
                      "schwere": (Vector3Stamped, vektor_werte),
                      "status": (DiagnosticStatus, status_werte)}
        for schluessel, _endung, _typ in ZUSATZ:
            typ, umrechnen = umrechnung[schluessel]
            if typ is None:
                self.fehler.append("diagnostic_msgs fehlt: kein Knotenstatus")
                continue
            try:
                self._node.create_subscription(
                    typ, self.themen[schluessel],
                    lambda msg, s=schluessel, u=umrechnen: self._schuetzen(
                        s, lambda: self._bei_zusatz(s, u(msg))),
                    qos_profile_sensor_data)
            except Exception as exc:
                self.fehler.append(f"{self.themen[schluessel]} nicht "
                                   f"abonniert: {exc}")
        self._node.create_timer(
            QUELLEN_TAKT_S,
            lambda: self._schuetzen("Quellen", self._quellen_fragen))

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._stop.clear()
        self._thread = threading.Thread(target=self._drehen, daemon=True)
        self._thread.start()
        return None

    def stop(self):
        """Lesen beenden. Eine laufende Aufzeichnung wird dabei beendet --
        wer ihr Ergebnis melden will, beendet sie vorher selbst."""
        aufzeichnung = self.aufzeichnung_loesen()
        if aufzeichnung is not None:
            aufzeichnung.beenden()
        if self._node is None:
            return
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

    # -- im Leser-Thread -------------------------------------------------------

    def _bei_imu(self, msg):
        werte = imu_werte(msg)
        self.imu.eintragen(werte)
        aufzeichnung = self._aufzeichnung
        if aufzeichnung is not None:
            aufzeichnung.imu(werte, time.time())

    def _bei_gelenken(self, msg):
        werte = gelenk_werte(msg)
        self.gelenke.eintragen(werte)
        aufzeichnung = self._aufzeichnung
        if aufzeichnung is not None:
            aufzeichnung.gelenke(werte, time.time())

    def _bei_zusatz(self, schluessel, werte):
        self.zusatz[schluessel].eintragen(werte)
        aufzeichnung = self._aufzeichnung
        if aufzeichnung is not None:
            aufzeichnung.zusatz(schluessel, werte)

    def _drehen(self):
        while not self._stop.is_set():
            try:
                self._executor.spin_once(timeout_sec=0.05)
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

    def _quellen_fragen(self):
        """Laeuft im Leser-Thread: wer sendet, welcher Typ."""
        typen = dict(self._node.get_topic_names_and_types())
        neu = {}
        for schluessel, thema in self.themen.items():
            name = thema if thema.startswith("/") else "/" + thema
            sender = sorted({info.node_name for info in
                             self._node.get_publishers_info_by_topic(name)})
            neu[schluessel] = {"sender": sender,
                               "typen": list(typen.get(name, []))}
        with self._lock:
            self._quellen = neu
