"""bahn_uebergabe -- geplante Bahnen an ROS 2 weitergeben.

rclpy und die Nachrichtentypen werden erst in den Funktionen importiert; das
Modul laedt auch ohne gesourctes Environment (wie ros_bruecke). Die reinen
Teile (Punkte lesen, umrechnen, zwischen den Punkten auswerten) laufen ohne
ROS und sind so auch ohne ROS pruefbar.

Vier Wege, je fuer eine andere Gegenstelle:

    thema       trajectory_msgs/JointTrajectory auf einem Thema (Standard
                THEMA_STANDARD), Zuverlaessigkeit RELIABLE, TRANSIENT_LOCAL,
                Tiefe 1: wer spaeter zuhoert, bekommt die letzte Bahn noch.
                Fuer eigene Knoten oder den Eingang
                /<controller>/joint_trajectory eines joint_trajectory_controller.
    aktion      control_msgs/action/FollowJointTrajectory an einen Controller
                (Standard AKTION_STANDARD). Die Bahn wird dort gefahren; das
                Ergebnis kommt zurueck.
    anzeige     moveit_msgs/DisplayTrajectory auf ANZEIGE_THEMA. Die Anzeige
                "Trajectory" in RViz (moveit_rviz_plugin) spielt sie ab und
                zeichnet die Spur.
    gelenke     Abspielen ueber /joint_states in Echtzeit, mit den
                Mimic-Gelenken. Bewegt das Modell in RViz wie "Folge fahren"
                in der Oberflaeche -- nur ohne laufende Oberflaeche, die
                selbst /joint_states sendet.

Gesendet werden nur die aktiven Gelenke (ohne Mimic): ein Controller
befiehlt nur sie. Zeiten sind relativ zum Bahnbeginn (time_from_start); der
Stempel im Kopf bleibt null, also "sofort" fuer einen Controller.
"""

import csv
import math
import time

# Muss zu MODUL_STAENDE in urdf_gui.py passen.
STAND = 1

THEMA_STANDARD = "/urdf_gui/geplante_bahn"
AKTION_STANDARD = "/joint_trajectory_controller/follow_joint_trajectory"
ANZEIGE_THEMA = "/display_planned_path"
# Die Anzeige "Trajectory" (MoveIt) laedt ihr Modell aus Parameter oder Thema
# robot_description und robot_description_semantic und wartet sonst bis zu
# 10 s. Das SRDF geht deshalb mit der Anzeige hinaus, TRANSIENT_LOCAL.
SRDF_THEMA = "/robot_description_semantic"
GELENKE_THEMA = "/joint_states"
WEGE = ("thema", "aktion", "anzeige", "gelenke")

# Takt beim Abspielen ueber /joint_states.
ABSPIEL_HZ = 50.0

# So lange wird auf den Aktionsserver gewartet, bevor er als nicht da gilt.
AKTION_WARTEN_S = 5.0

# Zuschlag auf die Bahndauer, bis das Ergebnis einer Aktion da sein muss.
AKTION_ZUSCHLAG_S = 30.0


class UebergabeFehler(RuntimeError):
    pass


# ----------------------------------------------------------------------------
# Punkte (ohne ROS)
# ----------------------------------------------------------------------------

def pruefe_punkte(gelenke, punkte):
    """Punkte [(t, lagen, tempi, beschl), ...] gegen gelenke pruefen.

    lagen, tempi und beschl sind Listen in der Reihenfolge von gelenke;
    tempi und beschl duerfen None sein. Die Zeiten muessen streng steigen
    und bei null beginnen. Wirft UebergabeFehler.
    """
    if not gelenke:
        raise UebergabeFehler("Keine Gelenke")
    if len(punkte) < 2:
        raise UebergabeFehler("Weniger als zwei Punkte")
    n = len(gelenke)
    letzte = None
    for nummer, (t, lagen, tempi, beschl) in enumerate(punkte):
        if not math.isfinite(t):
            raise UebergabeFehler(f"Punkt {nummer}: Zeit nicht endlich")
        if letzte is not None and not t > letzte:
            raise UebergabeFehler(f"Punkt {nummer}: Zeit {t} steigt nicht")
        letzte = t
        for name, werte in (("Lagen", lagen), ("Tempi", tempi),
                            ("Beschleunigungen", beschl)):
            if werte is None:
                continue
            if len(werte) != n:
                raise UebergabeFehler(f"Punkt {nummer}: {len(werte)} {name}, "
                                      f"erwartet {n}")
            if not all(math.isfinite(w) for w in werte):
                raise UebergabeFehler(f"Punkt {nummer}: {name} nicht endlich")
    if abs(punkte[0][0]) > 1e-9:
        raise UebergabeFehler(f"Die Bahn beginnt bei t = {punkte[0][0]}, "
                              f"nicht bei 0")


def aus_folge(gelenke, seq_points, beschleunigungen=None):
    """Aus den Punkten der Oberflaeche [(t, {gelenk: q}, {gelenk: v})].

    Die Zeit wird auf den ersten Punkt bezogen. beschleunigungen ist
    optional eine Liste von Listen in der Reihenfolge von gelenke.
    """
    if not seq_points:
        raise UebergabeFehler("Keine geplante Folge")
    t0 = float(seq_points[0][0])
    punkte = []
    for nummer, (t, lagen, tempi) in enumerate(seq_points):
        fehlt = [g for g in gelenke if g not in lagen]
        if fehlt:
            raise UebergabeFehler(f"Punkt {nummer} ohne {', '.join(fehlt)}")
        a = None
        if beschleunigungen is not None:
            a = [float(x) for x in beschleunigungen[nummer]]
        punkte.append((float(t) - t0,
                       [float(lagen[g]) for g in gelenke],
                       [float((tempi or {}).get(g, 0.0)) for g in gelenke],
                       a))
    pruefe_punkte(gelenke, punkte)
    return punkte


def aus_antwort(antwort):
    """Aus der Antwort von copp_rechner/copp_wrapper (oder totg_rechner).

    punkte ist dort [[t, [q], [v]], ...]; beschleunigungen ist eine
    parallele Liste, wenn vorhanden. Liefert (gelenke, punkte).
    """
    if not antwort.get("ok", True):
        raise UebergabeFehler(str(antwort.get("fehler") or "Antwort nicht ok"))
    gelenke = [str(g) for g in antwort.get("gelenke") or []]
    roh = antwort.get("punkte") or []
    beschl = antwort.get("beschleunigungen")
    if beschl is not None and len(beschl) != len(roh):
        beschl = None
    t0 = float(roh[0][0]) if roh else 0.0
    punkte = []
    for nummer, eintrag in enumerate(roh):
        t, lagen, tempi = eintrag[0], eintrag[1], eintrag[2]
        punkte.append((float(t) - t0, [float(x) for x in lagen],
                       [float(x) for x in tempi],
                       None if beschl is None
                       else [float(x) for x in beschl[nummer]]))
    pruefe_punkte(gelenke, punkte)
    return gelenke, punkte


def aus_csv(pfad):
    """Aus einer Bahn-CSV der Oberflaeche (plan_*.csv oder bahn_*.csv).

    Gelesen werden t_s und je Gelenk <name>_deg (Drehachse, Grad) oder
    <name>_m (Schubachse, Meter) -- die Spalten zwischen c_*_deg und dem
    ersten Frame-Block, genau in der Reihenfolge des Rekorders. Mimic-
    Gelenke (Zeilen #kopplung) werden weggelassen: ein Controller befiehlt
    sie nicht. Die CSV traegt keine Geschwindigkeiten; sie werden aus den
    Lagen mit zentralen Differenzen geschaetzt, an den Enden null.

    Liefert (gelenke, punkte, kopplungen) mit kopplungen = {gelenk:
    (fuehrung, faktor, versatz)} aus den #kopplung-Zeilen (Versatz in rad
    bzw. m).
    """
    with open(pfad, newline="", encoding="utf-8") as datei:
        probe = datei.readline()
        trenner = ";" if probe.count(";") >= probe.count(",") else ","
        datei.seek(0)
        zeilen = list(csv.reader(datei, delimiter=trenner))
    meta = [z for z in zeilen if z and z[0].strip().startswith("#")]
    daten = [z for z in zeilen if z and not z[0].strip().startswith("#")]
    if len(daten) < 3:
        raise UebergabeFehler(f"{pfad}: weniger als zwei Datenzeilen")
    kopf = [s.strip() for s in daten[0]]
    if "t_s" not in kopf:
        raise UebergabeFehler(f"{pfad}: Spalte t_s fehlt")
    gekoppelt = {}
    kette_gelenke, kette_links = set(), set()
    for z in meta:
        art = z[0].strip()
        if art == "#kopplung" and len(z) >= 5:
            gekoppelt[z[1].strip()] = (z[2].strip(), float(z[3]), float(z[4]))
        elif art == "#kette" and len(z) >= 4:
            kette_links.update((z[1].strip(), z[2].strip()))
            kette_gelenke.add(z[3].strip())
    # Gelenkspalten: nach den drei Winkeln des TCP, vor dem ersten Frame.
    try:
        anfang = next(i for i, name in enumerate(kopf)
                      if name.startswith("c_") and name.endswith("_deg")) + 1
    except StopIteration:
        raise UebergabeFehler(f"{pfad}: TCP-Winkelspalten fehlen")
    if kette_links:
        # Frames sind Links der Kette: an ihrem Namen erkennen, nicht am
        # Muster _x_m/_y_m/_z_m -- das traegt auch eine Schubachse "slide_x".
        ende = next((i for i in range(anfang, len(kopf))
                     if kopf[i].endswith("_x_m")
                     and kopf[i][:-4] in kette_links), len(kopf))
    else:
        ende = next((i for i in range(anfang, len(kopf))
                     if kopf[i].endswith("_x_m") and i + 2 < len(kopf)
                     and kopf[i + 1].endswith("_y_m")
                     and kopf[i + 2].endswith("_z_m")), len(kopf))
    spalten = []
    for i in range(anfang, ende):
        name = kopf[i]
        if name.endswith("_deg"):
            stamm, faktor = name[:-4], math.pi / 180.0
        elif name.endswith("_m"):
            stamm, faktor = name[:-2], 1.0
        else:
            continue
        if kette_gelenke and stamm not in kette_gelenke:
            continue
        spalten.append((stamm, i, faktor))
    # Versatz der Kopplung: in der CSV in Grad bei Drehachsen (wie im
    # Rekorder), hier in rad.
    einheit = {name: faktor for name, _i, faktor in spalten}
    kopplungen = {name: (fuehrung, faktor, versatz * einheit.get(name, 1.0))
                  for name, (fuehrung, faktor, versatz) in gekoppelt.items()}
    aktiv = [(name, i, f) for name, i, f in spalten if name not in gekoppelt]
    if not aktiv:
        raise UebergabeFehler(f"{pfad}: keine Gelenkspalten")
    it = kopf.index("t_s")
    zeiten, lagen = [], []
    for z in daten[1:]:
        if len(z) < len(kopf):
            continue
        t = float(z[it])
        if zeiten and not t > zeiten[-1]:
            continue                                  # wie bereinige_zeitreihe
        zeiten.append(t)
        lagen.append([float(z[i]) * f for _n, i, f in aktiv])
    t0 = zeiten[0]
    punkte = []
    for k in range(len(zeiten)):
        if 0 < k < len(zeiten) - 1:
            h = zeiten[k + 1] - zeiten[k - 1]
            v = [(b - a) / h for a, b in zip(lagen[k - 1], lagen[k + 1])]
        else:
            v = [0.0] * len(aktiv)
        punkte.append((zeiten[k] - t0, lagen[k], v, None))
    gelenke = [name for name, _i, _f in aktiv]
    pruefe_punkte(gelenke, punkte)
    return gelenke, punkte, kopplungen


def zwischenwert(punkte, t):
    """Lagen zur Zeit t: kubisch nach Hermite mit den Tempi der Punkte,
    linear, wo keine da sind. Ausserhalb geklemmt."""
    if t <= punkte[0][0]:
        return list(punkte[0][1])
    if t >= punkte[-1][0]:
        return list(punkte[-1][1])
    lo, hi = 0, len(punkte) - 1
    while hi - lo > 1:
        mitte = (lo + hi) // 2
        if punkte[mitte][0] <= t:
            lo = mitte
        else:
            hi = mitte
    t0, q0, v0, _ = punkte[lo]
    t1, q1, v1, _ = punkte[hi]
    h = t1 - t0
    s = (t - t0) / h
    if v0 is None or v1 is None:
        return [a + s * (b - a) for a, b in zip(q0, q1)]
    h00 = 2 * s ** 3 - 3 * s ** 2 + 1
    h10 = s ** 3 - 2 * s ** 2 + s
    h01 = -2 * s ** 3 + 3 * s ** 2
    h11 = s ** 3 - s ** 2
    return [h00 * a + h10 * h * va + h01 * b + h11 * h * vb
            for a, b, va, vb in zip(q0, q1, v0, v1)]


def mit_kopplungen(gelenke, lagen, kopplungen):
    """Lagen aller Gelenke samt Mimic: wert = faktor * fuehrung + versatz."""
    alle = dict(zip(gelenke, lagen))
    for name, (fuehrung, faktor, versatz) in kopplungen.items():
        if fuehrung in alle:
            alle[name] = faktor * alle[fuehrung] + versatz
    return alle


def zeit_teile(t):
    """Sekunden in (sec, nanosec), ohne dass nanosec 1e9 erreicht."""
    ns = int(round(float(t) * 1e9))
    return ns // 1_000_000_000, ns % 1_000_000_000


# ----------------------------------------------------------------------------
# Nachrichten (rclpy-Typen, erst hier importiert)
# ----------------------------------------------------------------------------

def joint_trajectory(gelenke, punkte, frame_id=""):
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    msg = JointTrajectory()
    msg.header.frame_id = frame_id
    msg.joint_names = list(gelenke)
    for t, lagen, tempi, beschl in punkte:
        p = JointTrajectoryPoint()
        p.positions = [float(x) for x in lagen]
        if tempi is not None:
            p.velocities = [float(x) for x in tempi]
        if beschl is not None:
            p.accelerations = [float(x) for x in beschl]
        sec, nanosec = zeit_teile(t)
        p.time_from_start = Duration(sec=sec, nanosec=nanosec)
        msg.points.append(p)
    return msg


def display_trajectory(gelenke, punkte, model_id, start_lagen):
    """DisplayTrajectory fuer RViz. start_lagen: {gelenk: wert} aller
    beweglichen Gelenke samt Mimic (Startzustand der Anzeige)."""
    from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
    msg = DisplayTrajectory()
    msg.model_id = str(model_id)
    bahn = RobotTrajectory()
    bahn.joint_trajectory = joint_trajectory(gelenke, punkte)
    msg.trajectory = [bahn]
    msg.trajectory_start.joint_state.name = list(start_lagen)
    msg.trajectory_start.joint_state.position = [
        float(v) for v in start_lagen.values()]
    return msg


def follow_goal(gelenke, punkte, zeit_toleranz_s=0.5):
    from control_msgs.action import FollowJointTrajectory
    from builtin_interfaces.msg import Duration
    goal = FollowJointTrajectory.Goal()
    goal.trajectory = joint_trajectory(gelenke, punkte)
    sec, nanosec = zeit_teile(zeit_toleranz_s)
    goal.goal_time_tolerance = Duration(sec=sec, nanosec=nanosec)
    return goal


def aktion_ergebnis_text(ergebnis):
    """error_code und error_string einer FollowJointTrajectory.Result."""
    from control_msgs.action import FollowJointTrajectory
    namen = {
        FollowJointTrajectory.Result.SUCCESSFUL: "SUCCESSFUL",
        FollowJointTrajectory.Result.INVALID_GOAL: "INVALID_GOAL",
        FollowJointTrajectory.Result.INVALID_JOINTS: "INVALID_JOINTS",
        FollowJointTrajectory.Result.OLD_HEADER_TIMESTAMP:
            "OLD_HEADER_TIMESTAMP",
        FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED:
            "PATH_TOLERANCE_VIOLATED",
        FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED:
            "GOAL_TOLERANCE_VIOLATED",
    }
    code = int(ergebnis.error_code)
    text = namen.get(code, f"Code {code}")
    if ergebnis.error_string:
        text += f" ({ergebnis.error_string})"
    return code == FollowJointTrajectory.Result.SUCCESSFUL, text


def qos_dauerhaft():
    from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                           HistoryPolicy)
    return QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


# ----------------------------------------------------------------------------
# Eigener Knoten fuer die Kommandozeile
# ----------------------------------------------------------------------------

class Uebergabe:
    """Ein kurzer rclpy-Knoten, der eine Bahn auf den gewaehlten Wegen
    weitergibt. Fuer copp_bahn.py; die Oberflaeche nimmt RosBridge."""

    def __init__(self, knotenname="copp_bahn"):
        try:
            import rclpy
            from rclpy.node import Node
        except ImportError as fehler:
            raise UebergabeFehler(
                f"ROS 2 nicht verfuegbar ({fehler.name}). setup.bash "
                f"sourcen.") from None
        self._rclpy = rclpy
        self._eigenes_init = not rclpy.ok()
        if self._eigenes_init:
            rclpy.init()
        self.node = Node(knotenname)
        self._publisher = []

    def melden(self, text):
        print(text, flush=True)

    def _drehen(self, sekunden):
        """Den Knoten eine Weile bedienen (Entdeckung, Zustellung)."""
        ende = time.monotonic() + sekunden
        while time.monotonic() < ende:
            self._rclpy.spin_once(self.node, timeout_sec=0.05)

    def thema(self, gelenke, punkte, name=THEMA_STANDARD, halten_s=2.0):
        """JointTrajectory senden und halten_s lang fuer Spaetkommer da sein."""
        from trajectory_msgs.msg import JointTrajectory
        pub = self.node.create_publisher(JointTrajectory, name,
                                         qos_dauerhaft())
        self._publisher.append(pub)
        self._drehen(0.3)
        pub.publish(joint_trajectory(gelenke, punkte))
        self._drehen(halten_s)
        hoerer = pub.get_subscription_count()
        self.melden(f"JointTrajectory auf {name}: {len(punkte)} Punkte, "
                    f"{punkte[-1][0]:.3f} s, {hoerer} Abonnent(en)")
        return hoerer

    def anzeige(self, gelenke, punkte, model_id, start_lagen,
                name=ANZEIGE_THEMA, halten_s=2.0, srdf=None):
        from moveit_msgs.msg import DisplayTrajectory
        if srdf:
            from std_msgs.msg import String
            semantik = self.node.create_publisher(String, SRDF_THEMA,
                                                  qos_dauerhaft())
            self._publisher.append(semantik)
            semantik.publish(String(data=srdf))
        pub = self.node.create_publisher(DisplayTrajectory, name, 10)
        self._publisher.append(pub)
        # RViz abonniert ohne TRANSIENT_LOCAL: erst warten, bis es da ist.
        ende = time.monotonic() + halten_s
        while pub.get_subscription_count() == 0 and time.monotonic() < ende:
            self._drehen(0.1)
        hoerer = pub.get_subscription_count()
        pub.publish(display_trajectory(gelenke, punkte, model_id,
                                       start_lagen))
        self._drehen(0.5)
        self.melden(f"DisplayTrajectory auf {name} (Modell {model_id}): "
                    f"{hoerer} Abonnent(en)"
                    + ("" if hoerer else " -- RViz mit Anzeige 'Trajectory' "
                       "auf dieses Thema starten"))
        return hoerer

    def aktion(self, gelenke, punkte, name=AKTION_STANDARD,
               warten_s=AKTION_WARTEN_S):
        """FollowJointTrajectory senden und auf das Ergebnis warten.
        Liefert (ok, text)."""
        from rclpy.action import ActionClient
        from control_msgs.action import FollowJointTrajectory
        client = ActionClient(self.node, FollowJointTrajectory, name)
        if not client.wait_for_server(timeout_sec=warten_s):
            client.destroy()
            return False, f"Aktionsserver {name} antwortet nicht ({warten_s:g} s)"
        zukunft = client.send_goal_async(follow_goal(gelenke, punkte))
        self._rclpy.spin_until_future_complete(self.node, zukunft,
                                               timeout_sec=warten_s)
        griff = zukunft.result()
        if griff is None or not griff.accepted:
            client.destroy()
            return False, f"{name}: Ziel abgelehnt"
        self.melden(f"{name}: Ziel angenommen, Bahn {punkte[-1][0]:.3f} s "
                    f"wird gefahren")
        ergebnis = griff.get_result_async()
        self._rclpy.spin_until_future_complete(
            self.node, ergebnis,
            timeout_sec=punkte[-1][0] + AKTION_ZUSCHLAG_S)
        if not ergebnis.done():
            griff.cancel_goal_async()
            self._drehen(0.5)
            client.destroy()
            return False, f"{name}: kein Ergebnis innerhalb der Bahndauer + " \
                          f"{AKTION_ZUSCHLAG_S:g} s, Ziel abgebrochen"
        ok, text = aktion_ergebnis_text(ergebnis.result().result)
        client.destroy()
        return ok, f"{name}: {text}"

    def abspielen(self, gelenke, punkte, kopplungen=None, hz=ABSPIEL_HZ,
                  tempo=1.0, name=GELENKE_THEMA):
        """In Echtzeit ueber /joint_states (mal tempo). Mimic-Gelenke aus
        kopplungen = {gelenk: (fuehrung, faktor, versatz)}."""
        from sensor_msgs.msg import JointState
        pub = self.node.create_publisher(JointState, name, 10)
        self._publisher.append(pub)
        self._drehen(0.3)
        dauer = punkte[-1][0]
        schritt = 1.0 / hz
        beginn = time.monotonic()
        gesendet = 0
        while True:
            t = (time.monotonic() - beginn) * tempo
            lagen = zwischenwert(punkte, min(t, dauer))
            alle = mit_kopplungen(gelenke, lagen, kopplungen or {})
            msg = JointState()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.name = list(alle)
            msg.position = [float(v) for v in alle.values()]
            pub.publish(msg)
            gesendet += 1
            if t >= dauer:
                break
            self._rclpy.spin_once(self.node, timeout_sec=0.0)
            naechste = beginn + gesendet * schritt
            time.sleep(max(0.0, naechste - time.monotonic()))
        self.melden(f"{name}: {gesendet} Zustaende in "
                    f"{time.monotonic() - beginn:.2f} s abgespielt")
        return gesendet

    def schliessen(self):
        for pub in self._publisher:
            try:
                self.node.destroy_publisher(pub)
            except Exception:
                pass
        self.node.destroy_node()
        if self._eigenes_init and self._rclpy.ok():
            self._rclpy.shutdown()
