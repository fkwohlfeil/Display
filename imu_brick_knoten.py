#!/usr/bin/env python3
"""ROS-2-Knoten fuer das Tinkerforge IMU Brick 2.0 (Bosch BNO055).

    python3 imu_brick_knoten.py                      # erstes IMU Brick an brickd
    python3 imu_brick_knoten.py --uid 6wVE2A --hz 100
    python3 imu_brick_knoten.py --fusion ohne_magnetometer
    python3 imu_brick_knoten.py --simulieren         # ohne Hardware, erfundene Werte
    python3 imu_brick_knoten.py --ros-args -r __ns:=/flansch   # Themen unter /flansch/imu/

Seit 2.6. Liest das Brick ueber den Brick Daemon (brickd) und sendet:

    imu/data                 sensor_msgs/Imu                   Lage, Drehrate, Beschleunigung
    imu/mag                  sensor_msgs/MagneticField         Magnetfeld in Tesla (nicht ohne Magnetometer)
    imu/temperature          sensor_msgs/Temperature           Temperatur im BNO055, Grad C
    imu/linear_acceleration  geometry_msgs/Vector3Stamped      Beschleunigung ohne Schwere, m/s2
    imu/gravity              geometry_msgs/Vector3Stamped      Schwerevektor, m/s2
    imu/status               diagnostic_msgs/DiagnosticStatus  1 Hz: Verbindung, Kalibrierung, Fusion
    /diagnostics             diagnostic_msgs/DiagnosticArray   dasselbe, fuer rqt_robot_monitor

Alle Werte eines Abtastschritts kommen aus einem Rueckruf des Bricks (All
Data) und tragen denselben Zeitstempel -- daran fuehrt die Aufzeichnung im
Fenster Sensoren sie wieder zusammen. imu/data folgt REP 145: Drehrate in
rad/s, Beschleunigung mit Schwere (flach liegend rund +9,81 m/s2 auf z),
Lage als Quaternion. Die Euler-Winkel des Bricks werden nicht gesendet:
dieselbe Lage steht eindeutig im Quaternion, und Tinkerforge raet wegen des
Gimbal Lock selbst davon ab.

Frame: --frame (Vorgabe imu_link), die Achsen des Bricks wie aufgedruckt.
Wie das Brick am Flansch sitzt, gehoert in die URDF: ein fester Frame
imu_link unter tool0 mit dem Einbauversatz.

Fusion. Mit Magnetometer (Vorgabe des Bricks) ist die Lage absolut, bezogen
auf magnetisch Nord. Am Roboterflansch stoeren Motoren, Bremsen und Stahl
das Magnetfeld; --fusion ohne_magnetometer gibt dann die verlaesslichere
Lage, allerdings relativ zum Einschalten. Der BNO055 schaltet das
Magnetometer dann ganz ab und liefert Nullen; imu/mag bleibt in dieser Art
still, statt ein Feld von null zu melden. --fusion unveraendert (Vorgabe)
laesst das Brick, wie es ist.

Verbindung. Der Knoten laeuft weiter, wenn brickd fehlt oder das Brick
abgezogen ist: er versucht es jede Sekunde neu und sagt in imu/status,
woran es liegt. Wird das Brick wieder eingesteckt, stellt er die
Datenrate neu ein (das Brick vergisst sie beim Abziehen).

Voraussetzungen fuer echte Hardware:
    - Brick Daemon von Tinkerforge (brickd), laeuft als Dienst
    - Python-Bindings: pip install tinkerforge
Fuer --simulieren und die Tests ist beides nicht noetig.
"""

import argparse
import collections
import math
import random
import sys
import threading
import time
from types import SimpleNamespace

import sensoren          # Themenendungen und Statusschluessel, mit der GUI geteilt

STAND = 1

KNOTEN = "imu_brick"
HOST = "localhost"
PORT = 4223
RATE_HZ = 100.0
FUSION_RATE_HZ = 100.0                 # so oft rechnet der BNO055 seine Fusion
FRAME = "imu_link"
IMU_V2 = 18                            # BrickIMUV2.DEVICE_IDENTIFIER

# Fusionsarten des Bricks (set_sensor_fusion_mode). "unveraendert" laesst sie.
FUSIONEN = {"aus": 0, "an": 1, "ohne_magnetometer": 2,
            "ohne_schnellkalibrierung": 3}
FUSION_UNVERAENDERT = "unveraendert"
FUSION_TEXT = {0: "aus", 1: "an (mit Magnetometer)",
               2: "ohne Magnetometer (Lage relativ)",
               3: "an, ohne schnelle Magnetometer-Kalibrierung"}
MIT_MAGNETOMETER = (1, 3)

# Rohwerte des Bricks sind die Register des BNO055, durchgereicht
# (Tinkerforge-Doku zum IMU Brick 2.0, BNO055-Datenblatt):
BESCHL_SKALA = 100.0                   # Beschleunigung, linear, Schwere: 1/100 m/s2
MAGNET_SKALA = 16.0                    # Magnetfeld: 1/16 uT
DREHRATE_SKALA = 16.0                  # Drehrate: 1/16 deg/s
EULER_SKALA = 16.0                     # Euler: 1/16 deg
# Quaternion: 2^14 je Einheit laut BNO055-Datenblatt; Tinkerforge nennt
# 16383. Gleichgueltig: das Quaternion wird ohnehin normiert.
QUATERNION_SKALA = 16384.0

# Streuungen fuer die Kovarianzen (Diagonale). Aus dem BNO055-Datenblatt
# abgeschaetzt, in den Fusionsarten gelten feste Bandbreiten:
#   Drehrate:  Rauschdichte 0,014 deg/s/sqrt(Hz), Bandbreite 32 Hz
#   Beschl.:   Rauschdichte 150 ug/sqrt(Hz), Bandbreite 62,5 Hz
#   Lage:      Annahme 1 deg (das Datenblatt nennt keinen festen Wert)
#   Magnetfeld: Annahme 1 uT
DREHRATE_VAR = (math.radians(0.014) * math.sqrt(32.0)) ** 2        # (rad/s)^2
BESCHL_VAR = (150e-6 * 9.80665 * math.sqrt(62.5)) ** 2             # (m/s2)^2
LAGE_VAR = math.radians(1.0) ** 2                                  # rad^2
MAGNET_VAR = (1e-6) ** 2                                           # T^2

VERALTET_S = 1.0                       # ohne Daten so lange: Fehler im Status
NEU_EINSTELLEN_S = 3.0                 # ohne Daten so lange: Datenrate neu setzen
SUCHE_S = 2.0                          # so lange auf Antworten der Suche warten


# ==========================================================================
# Umrechnung, ohne ROS
# ==========================================================================

def kalibrierung(byte):
    """Kalibrierbyte des BNO055 -> {name: 0..3}. Bits 6-7 System, 4-5
    Gyroskop, 2-3 Beschleunigung, 0-1 Magnetometer."""
    byte = int(byte)
    return {"system": (byte >> 6) & 3, "gyroskop": (byte >> 4) & 3,
            "beschleunigung": (byte >> 2) & 3, "magnetometer": byte & 3}


def brick_werte(acceleration, magnetic_field, angular_velocity, euler_angle,
                quaternion, linear_acceleration, gravity_vector, temperature,
                calibration_status):
    """Argumente wie CALLBACK_ALL_DATA des Bricks -> dict in ROS-Einheiten.

    q ist (x, y, z, w) wie in ROS, das Brick liefert (w, x, y, z). Ist die
    Fusion aus, liefert es kein Quaternion (Nullen): hat_q ist dann False,
    lineare Beschleunigung und Schwerevektor gelten ebenso nicht. In der
    Fusion ohne Magnetometer ist das Magnetometer aus und das Feld genau
    null (am echten Brick gemessen): hat_mag ist dann False. Dass ein echtes
    Feld in allen drei Achsen zugleich genau null ist, kommt bei einer
    Aufloesung von 1/16 uT praktisch nicht vor.
    """
    w, x, y, z = (float(c) for c in quaternion)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    hat_q = n > 0.5 * QUATERNION_SKALA
    q = (x / n, y / n, z / n, w / n) if hat_q else (0.0, 0.0, 0.0, 1.0)
    return {
        "q": q,
        "hat_q": hat_q,
        "hat_mag": any(int(c) != 0 for c in magnetic_field),
        "w": tuple(math.radians(c / DREHRATE_SKALA) for c in angular_velocity),
        "a": tuple(c / BESCHL_SKALA for c in acceleration),
        "lin": tuple(c / BESCHL_SKALA for c in linear_acceleration),
        "g": tuple(c / BESCHL_SKALA for c in gravity_vector),
        "mag": tuple(c / MAGNET_SKALA * 1e-6 for c in magnetic_field),
        "euler_deg": tuple(c / EULER_SKALA for c in euler_angle),
        "temperatur": float(temperature),
        "kalibrierung": kalibrierung(calibration_status),
    }


def periode_ms(rate_hz):
    """Datenrate -> Periode des All-Data-Rueckrufs in ganzen Millisekunden."""
    return max(1, int(round(1000.0 / max(float(rate_hz), 1e-3))))


# ==========================================================================
# Brick, ohne ROS
# ==========================================================================

class BrickLeser:
    """Verbindung zu brickd und zum IMU Brick 2.0. Kein ROS.

    tf: Objekt mit IPConnection, BrickIMUV2 und Error -- die Tinkerforge-
    Bindings (tinkerforge_laden) oder die Simulation (simulation).
    bei_daten(werte): Rueckruf mit brick_werte; laeuft im Rueckruf-Thread
    von Tinkerforge.

    takt() wird einmal je Sekunde gerufen (im Knoten aus dem Executor) und
    erledigt alles, was Anfragen an das Brick stellt: verbinden, suchen,
    einstellen, ueberwachen. Die Rueckrufe von Tinkerforge setzen nur
    Merker -- Anfragen aus einem Rueckruf heraus waeren erlaubt, aber dann
    gaebe es zwei Stellen, die das Brick einstellen.
    """

    def __init__(self, tf, host=HOST, port=PORT, uid="", rate_hz=RATE_HZ,
                 fusion=FUSION_UNVERAENDERT, bei_daten=None, melden=None):
        if fusion != FUSION_UNVERAENDERT and fusion not in FUSIONEN:
            raise ValueError(f"fusion: {fusion!r}, erlaubt "
                             f"{FUSION_UNVERAENDERT}, {', '.join(FUSIONEN)}")
        self.tf = tf
        self.host, self.port = host, int(port)
        self.uid = uid.strip()
        self.uid_vorgegeben = bool(self.uid)
        self.periode = periode_ms(rate_hz)
        self.fusion = fusion
        self.bei_daten = bei_daten or (lambda werte: None)
        self.melden = melden or (lambda text, stufe: None)

        self.zustand = "getrennt"              # getrennt, suche, verbunden, liest
        self.meldung = "noch nicht verbunden"
        self.identitaet = None                 # dict: uid, hardware, firmware
        self.fusion_ist = None
        self.anzahl = 0
        self.letzte_daten = None               # time.monotonic()
        self.werte = None                      # letzte brick_werte
        self.hinweis = ""
        self._datenfehler = None               # zuletzt gemeldeter Fehler im Rueckruf

        self._ipcon = None
        self._brick = None
        self._einstellen = False
        self._eingestellt = None               # time.monotonic()
        self._gefunden = collections.OrderedDict()   # uid -> device_identifier
        self._suche_seit = None
        self._lock = threading.Lock()

    # -- Rueckrufe von Tinkerforge (eigener Thread) ---------------------------

    def _bei_verbunden(self, _grund):
        # Auch nach einem automatischen Wiederverbinden: das Brick kann in
        # der Zwischenzeit neu gestartet sein.
        self._einstellen = True

    def _bei_getrennt(self, _grund):
        self.zustand = "getrennt"

    def _bei_aufzaehlung(self, uid, _verbunden_an, _position, _hardware,
                         _firmware, kennung, art):
        tf = self.tf.IPConnection
        with self._lock:
            if art == tf.ENUMERATION_TYPE_DISCONNECTED:
                self._gefunden.pop(uid, None)
            else:
                self._gefunden[uid] = kennung
        if uid != self.uid:
            return
        if art == tf.ENUMERATION_TYPE_DISCONNECTED:
            self.zustand = "verbunden"
            self._setze(f"IMU Brick {uid} abgezogen", "warn")
        elif art == tf.ENUMERATION_TYPE_CONNECTED:
            # Neu eingesteckt: das Brick hat seine Datenrate vergessen.
            self._einstellen = True

    def _bei_allen_daten(self, *roh):
        # Der Rueckruf-Thread von Tinkerforge faengt keine Ausnahmen
        # (ip_connection.callback_loop): eine einzige beendete ihn, und bis
        # zum naechsten Verbinden kaeme kein Rueckruf mehr. Darum alles hier
        # fangen und je Fehlertext nur einmal melden -- nicht 100-mal je s.
        try:
            werte = brick_werte(*roh)
            self.werte = werte
            self.anzahl += 1
            self.letzte_daten = time.monotonic()
            self.bei_daten(werte)
        except Exception as exc:
            text = f"Daten nicht verarbeitet: {exc}"
            if text != self._datenfehler:
                self._datenfehler = text
                try:
                    self.melden(text, "error")
                except Exception:
                    pass

    # -- Takt ---------------------------------------------------------------

    def _setze(self, meldung, stufe="info"):
        """Meldung aendern und nur dann ins Protokoll -- der Takt laeuft
        jede Sekunde und soll das Protokoll nicht fuellen."""
        if meldung != self.meldung:
            self.meldung = meldung
            self.melden(meldung, stufe)

    def takt(self, jetzt=None):
        jetzt = time.monotonic() if jetzt is None else jetzt
        ip = self.tf.IPConnection
        if self._ipcon is None:
            self._ipcon = ip()
            self._ipcon.register_callback(ip.CALLBACK_CONNECTED,
                                          self._bei_verbunden)
            self._ipcon.register_callback(ip.CALLBACK_DISCONNECTED,
                                          self._bei_getrennt)
            self._ipcon.register_callback(ip.CALLBACK_ENUMERATE,
                                          self._bei_aufzaehlung)
            self._ipcon.set_auto_reconnect(True)
            # Am USB antwortet das Brick in Millisekunden. Die Vorgabe von
            # 2,5 s hielte bei einer falschen UID den Takt zu lange auf.
            self._ipcon.set_timeout(1.0)

        verbindung = self._ipcon.get_connection_state()
        if verbindung == ip.CONNECTION_STATE_PENDING:
            self.zustand = "getrennt"
            self._setze(f"Verbindung zu brickd ({self.host}:{self.port}) "
                        f"verloren, verbinde neu", "warn")
            return
        if verbindung == ip.CONNECTION_STATE_DISCONNECTED:
            try:
                self._ipcon.connect(self.host, self.port)
            except Exception as exc:
                self.zustand = "getrennt"
                self._setze(f"brickd nicht erreichbar auf {self.host}:"
                            f"{self.port} ({exc}). Laeuft der Brick Daemon?",
                            "error")
                return
            self._einstellen = True
            self.zustand = "verbunden"

        if not self.uid and not self._suchen(jetzt):
            return

        if self._brick is None:
            self._brick = self.tf.BrickIMUV2(self.uid, self._ipcon)
            self._brick.register_callback(self.tf.BrickIMUV2.CALLBACK_ALL_DATA,
                                          self._bei_allen_daten)
            self._einstellen = True

        if self.zustand == "liest" and not self._einstellen:
            seit = jetzt - (self.letzte_daten or self._eingestellt or jetzt)
            if seit > NEU_EINSTELLEN_S:
                self._einstellen = True
            elif seit > VERALTET_S:
                self._setze(f"keine Daten seit ueber {VERALTET_S:g} s", "warn")
                return
        if self._einstellen:
            self._einstellen_jetzt(jetzt)

    def _suchen(self, jetzt):
        """UID nicht vorgegeben: das erste IMU Brick 2.0 an brickd nehmen.
        True, sobald eines gefunden ist."""
        with self._lock:
            imus = [uid for uid, kennung in self._gefunden.items()
                    if kennung == IMU_V2]
            andere = [f"{uid} (Geraet {kennung})"
                      for uid, kennung in self._gefunden.items()
                      if kennung != IMU_V2]
        if imus:
            self.uid = imus[0]
            text = f"IMU Brick 2.0 gefunden: {self.uid}"
            if len(imus) > 1:
                text += (f" (weitere: {', '.join(imus[1:])} -- mit --uid "
                         f"waehlen)")
            self.melden(text, "info")
            return True
        if self._suche_seit is None or jetzt - self._suche_seit >= SUCHE_S:
            if self._suche_seit is not None:
                self._setze("kein IMU Brick 2.0 an brickd gefunden"
                            + (f" (da: {', '.join(andere)})" if andere
                               else "") + ", suche weiter", "warn")
            try:
                self._ipcon.enumerate()
            except Exception as exc:
                self._setze(f"Suche fehlgeschlagen: {exc}", "error")
            self._suche_seit = jetzt
        self.zustand = "suche"
        return False

    def _einstellen_jetzt(self, jetzt):
        """Identitaet pruefen, Fusion setzen, Datenrate einstellen."""
        brick = self._brick
        try:
            ident = brick.get_identity()
            if ident.device_identifier != IMU_V2:
                self._setze(f"UID {self.uid} ist kein IMU Brick 2.0 (Geraet "
                            f"{ident.device_identifier})", "error")
                return
            self.identitaet = {
                "uid": ident.uid,
                "hardware": ".".join(str(c) for c in ident.hardware_version),
                "firmware": ".".join(str(c) for c in ident.firmware_version)}
            if self.fusion != FUSION_UNVERAENDERT:
                brick.set_sensor_fusion_mode(FUSIONEN[self.fusion])
            try:
                self.fusion_ist = brick.get_sensor_fusion_mode()
            except Exception:                    # Firmware vor 2.0.5
                self.fusion_ist = None
            brick.set_all_data_period(self.periode)
        except Exception as exc:
            self.zustand = "verbunden"
            self._setze(f"IMU Brick {self.uid} antwortet nicht ({exc})",
                        "error")
            return                               # naechster Takt versucht es neu
        self._einstellen = False
        self._eingestellt = jetzt
        self.zustand = "liest"
        if self.fusion_ist in MIT_MAGNETOMETER:
            self.hinweis = ("Fusion mit Magnetometer: am Flansch stoeren "
                            "Motoren und Bremsen das Magnetfeld -- "
                            "--fusion ohne_magnetometer erwaegen")
        else:
            self.hinweis = ""
        fusion = FUSION_TEXT.get(self.fusion_ist, "unbekannt")
        self._setze(f"liest IMU Brick 2.0 {self.uid} (Firmware "
                    f"{self.identitaet['firmware']}), alle {self.periode} ms, "
                    f"Fusion {fusion}", "ok")
        if self.hinweis:
            self.melden(self.hinweis, "warn")

    def beenden(self):
        """Datenrate auf null (Vorgabe des Bricks), Verbindung trennen."""
        if self._brick is not None:
            try:
                self._brick.set_all_data_period(0)
            except Exception:
                pass
        if self._ipcon is not None:
            try:
                self._ipcon.disconnect()
            except Exception:
                pass
        self.zustand = "getrennt"

    # -- Status -------------------------------------------------------------

    def status(self, jetzt=None):
        """(Stufe 0..2, Meldung, [(Schluessel, Wert)]) fuer imu/status."""
        jetzt = time.monotonic() if jetzt is None else jetzt
        frisch = (self.zustand == "liest" and self.letzte_daten is not None
                  and jetzt - self.letzte_daten <= VERALTET_S)
        stufe = 0 if frisch else 2
        meldung = self.meldung
        werte = [("zustand", self.zustand), ("uid", self.uid or "--"),
                 ("brickd", f"{self.host}:{self.port}"),
                 ("periode_ms", str(self.periode)),
                 ("nachrichten", str(self.anzahl)),
                 ("fusion", FUSION_TEXT.get(self.fusion_ist, "--"))]
        if self.identitaet:
            werte += [("firmware", self.identitaet["firmware"]),
                      ("hardware", self.identitaet["hardware"])]
        if self.werte is not None:
            for name, wert in self.werte["kalibrierung"].items():
                werte.append((f"kalibrierung_{name}", str(wert)))
            werte.append(("temperatur_c", f"{self.werte['temperatur']:g}"))
        if self.hinweis:
            werte.append(("hinweis", self.hinweis))
        return stufe, meldung, werte


# ==========================================================================
# Tinkerforge oder Simulation
# ==========================================================================

def tinkerforge_laden():
    """Die echten Bindings (pip install tinkerforge)."""
    from tinkerforge.ip_connection import IPConnection, Error
    from tinkerforge.brick_imu_v2 import BrickIMUV2
    return SimpleNamespace(IPConnection=IPConnection, BrickIMUV2=BrickIMUV2,
                           Error=Error, name="tinkerforge")


def simulation(erreichbar=True, mit_imu=True, zufall=None):
    """Ersatz fuer die Tinkerforge-Bindings, dieselbe Schnittstelle.

    Das Brick liefert Rohwerte wie das echte (ganze Zahlen in den Skalen
    oben), aus der Bewegung von imu_testsender.zustand: langsame Drehung um
    z, Pendeln um x, Schwere im Sensorsystem, dazu ein Erdmagnetfeld und
    etwas Rauschen. erreichbar=False: brickd laeuft nicht; mit_imu=False:
    an brickd haengt nur ein Master Brick.
    """
    import imu_testsender as bewegung

    zufall = zufall or random.Random()
    identitaet = collections.namedtuple(
        "Identity", ["uid", "connected_uid", "position", "hardware_version",
                     "firmware_version", "device_identifier"])

    class Error(Exception):
        TIMEOUT = -1
        NOT_CONNECTED = -8

        def __init__(self, value, description):
            super().__init__(description)
            self.value = value
            self.description = description

    class IPConnection:
        CALLBACK_ENUMERATE = 253
        CALLBACK_CONNECTED = 0
        CALLBACK_DISCONNECTED = 1
        ENUMERATION_TYPE_AVAILABLE = 0
        ENUMERATION_TYPE_CONNECTED = 1
        ENUMERATION_TYPE_DISCONNECTED = 2
        CONNECT_REASON_REQUEST = 0
        CONNECTION_STATE_DISCONNECTED = 0
        CONNECTION_STATE_CONNECTED = 1
        CONNECTION_STATE_PENDING = 2

        def __init__(self):
            self._rueckrufe = {}
            self._zustand = self.CONNECTION_STATE_DISCONNECTED
            self.bricks = []

        def register_callback(self, nummer, funktion):
            self._rueckrufe[nummer] = funktion

        def set_auto_reconnect(self, _an):
            pass

        def set_timeout(self, _sekunden):
            pass

        def get_connection_state(self):
            return self._zustand

        def connect(self, host, port):
            if not erreichbar:
                raise ConnectionRefusedError(111, "Connection refused")
            self._zustand = self.CONNECTION_STATE_CONNECTED
            rueckruf = self._rueckrufe.get(self.CALLBACK_CONNECTED)
            if rueckruf:
                rueckruf(self.CONNECT_REASON_REQUEST)

        def disconnect(self):
            for brick in self.bricks:
                brick.set_all_data_period(0)
            self._zustand = self.CONNECTION_STATE_DISCONNECTED

        def enumerate(self):
            if self._zustand != self.CONNECTION_STATE_CONNECTED:
                raise Error(Error.NOT_CONNECTED, "Not connected")
            rueckruf = self._rueckrufe.get(self.CALLBACK_ENUMERATE)
            if rueckruf is None:
                return
            rueckruf("SimMst", "0", "0", (2, 1, 0), (2, 4, 10), 13,
                     self.ENUMERATION_TYPE_AVAILABLE)
            if mit_imu:
                rueckruf("SimIMU", "0", "0", (2, 1, 0), (2, 0, 15), IMU_V2,
                         self.ENUMERATION_TYPE_AVAILABLE)

    class BrickIMUV2:
        DEVICE_IDENTIFIER = IMU_V2
        DEVICE_DISPLAY_NAME = "IMU Brick 2.0"
        CALLBACK_ALL_DATA = 40
        SENSOR_FUSION_OFF = 0
        SENSOR_FUSION_ON = 1
        SENSOR_FUSION_ON_WITHOUT_MAGNETOMETER = 2
        SENSOR_FUSION_ON_WITHOUT_FAST_MAGNETOMETER_CALIBRATION = 3

        def __init__(self, uid, ipcon):
            self.uid = uid
            self.ipcon = ipcon
            ipcon.bricks.append(self)
            self._rueckrufe = {}
            self._periode = 0
            self._fusion = 1
            self._faden = None
            self._halt = threading.Event()
            self._start = time.monotonic()

        def _da(self):
            if (self.ipcon.get_connection_state()
                    != IPConnection.CONNECTION_STATE_CONNECTED
                    or not mit_imu or self.uid != "SimIMU"):
                raise Error(Error.TIMEOUT, "Did not receive response for "
                                           "function 255 in time")

        def register_callback(self, nummer, funktion):
            self._rueckrufe[nummer] = funktion

        def get_identity(self):
            self._da()
            return identitaet(self.uid, "0", "0", (2, 1, 0), (2, 0, 15),
                              IMU_V2)

        def set_sensor_fusion_mode(self, modus):
            self._da()
            self._fusion = int(modus)

        def get_sensor_fusion_mode(self):
            self._da()
            return self._fusion

        def get_all_data_period(self):
            return self._periode

        def set_all_data_period(self, periode):
            self._periode = int(periode)
            self._halt.set()
            if self._faden is not None:
                self._faden.join(timeout=1.0)
                self._faden = None
            if self._periode > 0:
                self._da()
                self._halt = threading.Event()
                self._faden = threading.Thread(target=self._senden,
                                               daemon=True)
                self._faden.start()

        def _senden(self):
            halt, periode = self._halt, self._periode / 1000.0
            naechste = time.monotonic()
            while not halt.is_set():
                rueckruf = self._rueckrufe.get(self.CALLBACK_ALL_DATA)
                if rueckruf is not None:
                    rueckruf(*self.rohwerte(time.monotonic() - self._start))
                naechste += periode
                halt.wait(max(0.0, naechste - time.monotonic()))

        def rohwerte(self, t):
            """Neun Werte wie CALLBACK_ALL_DATA, ganze Zahlen."""
            q, w, schwere = bewegung.zustand(t)
            r = sensoren.quaternion_matrix(q)
            # Erdfeld etwa in Mitteleuropa, Welt x Ost, y Nord, z oben:
            # 20 uT nach Norden, 44 uT nach unten.
            feld = (0.0, 20.0, -44.0)
            mag = tuple(sum(r[k][i] * feld[k] for k in range(3))
                        for i in range(3))
            lin = tuple(zufall.gauss(0.0, 0.02) for _ in range(3))
            beschl = tuple(s + l + zufall.gauss(0.0, 0.01)
                           for s, l in zip(schwere, lin))
            x, y, z, qw = q
            gier = math.degrees(math.atan2(2 * (qw * z + x * y),
                                           1 - 2 * (y * y + z * z))) % 360
            roll = math.degrees(math.atan2(2 * (qw * x + y * z),
                                           1 - 2 * (x * x + y * y)))
            nick = math.degrees(math.asin(max(-1.0, min(1.0,
                                                         2 * (qw * y - z * x)))))
            fusion = self._fusion != 0
            # Wie am echten Brick: ohne Magnetometer ist es aus (Nullen,
            # Kalibrierung 0), die uebrigen Stufen stehen auf 3.
            ohne_mag = self._fusion == 2

            def ganz(werte, skala):
                return tuple(int(round(c * skala)) for c in werte)

            kalib = 0b11111111 if fusion else 0b00111100
            if ohne_mag:
                kalib = 0b11111100
            return (ganz(beschl, BESCHL_SKALA),
                    (0, 0, 0) if ohne_mag else ganz(mag, MAGNET_SKALA),
                    ganz((math.degrees(c) for c in w), DREHRATE_SKALA),
                    ganz((gier, roll, nick), EULER_SKALA) if fusion
                    else (0, 0, 0),
                    ganz((qw, x, y, z), QUATERNION_SKALA) if fusion
                    else (0, 0, 0, 0),
                    ganz(lin, BESCHL_SKALA) if fusion else (0, 0, 0),
                    ganz(schwere, BESCHL_SKALA) if fusion else (0, 0, 0),
                    31,
                    kalib)

    return SimpleNamespace(IPConnection=IPConnection, BrickIMUV2=BrickIMUV2,
                           Error=Error, name="simulation")


# ==========================================================================
# ROS 2
# ==========================================================================

def baue_knoten(tf, einstellung=None, name=KNOTEN):
    """Knoten bauen. einstellung: Vorgaben fuer die Parameter (host, port,
    uid, rate_hz, frame_id, fusion); --ros-args -p ... geht vor."""
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rcl_interfaces.msg import ParameterDescriptor
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import Vector3Stamped
    from sensor_msgs.msg import Imu, MagneticField, Temperature

    vorgabe = {"host": HOST, "port": PORT, "uid": "", "rate_hz": RATE_HZ,
               "frame_id": FRAME, "fusion": FUSION_UNVERAENDERT}
    vorgabe.update({k: v for k, v in (einstellung or {}).items()
                    if k in vorgabe and v is not None})
    endung = {schluessel: e for schluessel, e, _t in sensoren.ZUSATZ}
    stufen = (DiagnosticStatus.OK, DiagnosticStatus.WARN,
              DiagnosticStatus.ERROR)

    class ImuBrickKnoten(Node):

        def __init__(self):
            super().__init__(name)
            # dynamic_typing: -p rate_hz:=50 (ganze Zahl) soll gehen, auch
            # wenn die Vorgabe 100.0 heisst. Umgerechnet wird hier.
            frei = ParameterDescriptor(dynamic_typing=True)
            p = {k: self.declare_parameter(k, v, frei).value
                 for k, v in vorgabe.items()}
            p.update(host=str(p["host"]), port=int(p["port"]),
                     uid=str(p["uid"]), rate_hz=float(p["rate_hz"]),
                     frame_id=str(p["frame_id"]), fusion=str(p["fusion"]))
            self.frame = p["frame_id"]
            if p["rate_hz"] > FUSION_RATE_HZ:
                self.get_logger().warn(
                    f"rate_hz {p['rate_hz']}: der BNO055 rechnet die Fusion "
                    f"mit {FUSION_RATE_HZ:g} Hz, mehr liefert Wiederholungen")
            sensor = qos_profile_sensor_data
            self.pub_imu = self.create_publisher(Imu, "imu/data", sensor)
            self.pub_mag = self.create_publisher(
                MagneticField, "imu/" + endung["mag"], sensor)
            self.pub_temp = self.create_publisher(
                Temperature, "imu/" + endung["temperatur"], sensor)
            self.pub_lin = self.create_publisher(
                Vector3Stamped, "imu/" + endung["linear"], sensor)
            self.pub_schwere = self.create_publisher(
                Vector3Stamped, "imu/" + endung["schwere"], sensor)
            self.pub_status = self.create_publisher(
                DiagnosticStatus, "imu/" + endung["status"], 10)
            self.pub_diag = self.create_publisher(
                DiagnosticArray, "/diagnostics", 10)
            self.leser = BrickLeser(
                tf, host=p["host"], port=p["port"], uid=p["uid"],
                rate_hz=p["rate_hz"], fusion=p["fusion"],
                bei_daten=self._senden, melden=self._melden)
            self.create_timer(1.0, self._takt)
            self.get_logger().info(
                f"{tf.name}: brickd {p['host']}:{p['port']}, UID "
                f"{p['uid'] or '(erstes IMU Brick 2.0)'}, "
                f"{p['rate_hz']:g} Hz, frame {self.frame}, "
                f"Fusion {p['fusion']}")
            self._takt()                       # gleich verbinden

        def _melden(self, text, stufe):
            # Je Stufe eine eigene Aufrufstelle: rclpy merkt sich die Stufe
            # je Zeile und wirft, wenn dieselbe Zeile sie wechselt.
            log = self.get_logger()
            if stufe == "error":
                log.error(text)
            elif stufe == "warn":
                log.warning(text)
            else:
                log.info(text)

        def _senden(self, werte):
            """Im Rueckruf-Thread von Tinkerforge."""
            try:
                self._senden_jetzt(werte)
            except Exception:
                # Beim Beenden faehrt der Signal-Handler den Kontext
                # herunter, waehrend noch Daten kommen: dann still. Sonst
                # weiterreichen, BrickLeser meldet es.
                if self.context.ok():
                    raise

        def _senden_jetzt(self, werte):
            """Ein Stempel fuer alle Nachrichten eines Abtastschritts."""
            stempel = self.get_clock().now().to_msg()
            imu = Imu()
            imu.header.stamp = stempel
            imu.header.frame_id = self.frame
            (imu.orientation.x, imu.orientation.y, imu.orientation.z,
             imu.orientation.w) = werte["q"]
            (imu.angular_velocity.x, imu.angular_velocity.y,
             imu.angular_velocity.z) = werte["w"]
            (imu.linear_acceleration.x, imu.linear_acceleration.y,
             imu.linear_acceleration.z) = werte["a"]
            for i in (0, 4, 8):
                imu.orientation_covariance[i] = LAGE_VAR
                imu.angular_velocity_covariance[i] = DREHRATE_VAR
                imu.linear_acceleration_covariance[i] = BESCHL_VAR
            if not werte["hat_q"]:
                imu.orientation_covariance[0] = -1.0   # REP 145: keine Lage
            self.pub_imu.publish(imu)

            if werte["hat_mag"]:               # ohne Magnetometer: Nullen
                mag = MagneticField()
                mag.header = imu.header
                (mag.magnetic_field.x, mag.magnetic_field.y,
                 mag.magnetic_field.z) = werte["mag"]
                for i in (0, 4, 8):
                    mag.magnetic_field_covariance[i] = MAGNET_VAR
                self.pub_mag.publish(mag)

            temp = Temperature()
            temp.header = imu.header
            temp.temperature = werte["temperatur"]
            self.pub_temp.publish(temp)

            if werte["hat_q"]:                 # ohne Fusion keine Werte
                for pub, schluessel in ((self.pub_lin, "lin"),
                                        (self.pub_schwere, "g")):
                    vektor = Vector3Stamped()
                    vektor.header = imu.header
                    vektor.vector.x, vektor.vector.y, vektor.vector.z = \
                        werte[schluessel]
                    pub.publish(vektor)

        def _takt(self):
            self.leser.takt()
            stufe, meldung, werte = self.leser.status()
            status = DiagnosticStatus()
            status.level = stufen[stufe]
            status.name = f"{self.get_name()}: IMU Brick 2.0"
            status.message = meldung
            status.hardware_id = self.leser.uid or "IMU Brick 2.0"
            status.values = [KeyValue(key=k, value=v) for k, v in werte]
            self.pub_status.publish(status)
            feld = DiagnosticArray()
            feld.header.stamp = self.get_clock().now().to_msg()
            feld.status = [status]
            self.pub_diag.publish(feld)

        def beenden(self):
            self.leser.beenden()

    return ImuBrickKnoten()


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if "--ros-args" in argv:
        i = argv.index("--ros-args")
        eigene, ros = argv[:i], argv[i:]
    else:
        eigene, ros = argv, []
    parser = argparse.ArgumentParser(
        description="ROS-2-Knoten fuer das Tinkerforge IMU Brick 2.0 "
                    "(BNO055). Weitere ROS-Argumente nach --ros-args.")
    parser.add_argument("--uid", default="",
                        help="UID des Bricks (leer: das erste gefundene)")
    parser.add_argument("--host", default=HOST, help="Rechner mit brickd")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--hz", type=float, default=RATE_HZ,
                        help="Datenrate (BNO055-Fusion: 100 Hz)")
    parser.add_argument("--frame", default=FRAME, help="frame_id")
    parser.add_argument("--fusion", default=FUSION_UNVERAENDERT,
                        choices=[FUSION_UNVERAENDERT] + list(FUSIONEN))
    parser.add_argument("--simulieren", action="store_true",
                        help="ohne Hardware: simuliertes Brick")
    args = parser.parse_args(eigene)

    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException
    except ImportError as exc:
        sys.exit(f"ROS 2 nicht verfuegbar ({exc.name}). setup.bash sourcen.")
    if args.simulieren:
        tf = simulation()
    else:
        try:
            tf = tinkerforge_laden()
        except ImportError:
            sys.exit("Python-Bindings von Tinkerforge fehlen: "
                     "pip install tinkerforge  (oder --simulieren)")

    rclpy.init(args=[sys.argv[0]] + ros)
    knoten = baue_knoten(tf, {"host": args.host, "port": args.port,
                              "uid": args.uid, "rate_hz": args.hz,
                              "frame_id": args.frame, "fusion": args.fusion})
    try:
        rclpy.spin(knoten)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # SIGTERM: der Signal-Handler faehrt den Kontext herunter, waehrend
        # spin noch wartet. Humble wirft dann mitunter RCLError ("context is
        # not valid") statt ExternalShutdownException -- ein normales Ende.
        if rclpy.ok():
            raise
    finally:
        knoten.beenden()
        knoten.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
