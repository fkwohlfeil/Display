#!/usr/bin/env python3
"""TOTG aus MoveIt fuer eine Achszielfolge. Hilfsprozess der Oberflaeche.

Aufruf:
    totg_rechner.py AUFTRAG.json ANTWORT.json
    totg_rechner.py --pruefen

Warum ein eigener Prozess

    TimeOptimalTrajectoryGeneration ist C++ und haengt an keinem Dienst
    von move_group. Erreichbar ist es aus Python nur ueber moveit_py, und
    moveit_py bringt einen eigenen rclcpp-Knoten mit eigenem Executor mit.
    Das gehoert nicht in den Prozess der Oberflaeche, in dem schon rclpy
    laeuft: zwei Laufzeiten mit je eigenem init und shutdown in einem
    Prozess sind eine Fehlersuche, die niemand fuehren will. Ein kurzer
    Kindprozess je Auftrag kostet ein paar Sekunden und nimmt diese Klasse
    von Fehlern heraus.

Warum dieselbe Parameterdatei

    TOTG liest die Achsgrenzen aus dem RobotModel, und das RobotModel
    liest sie aus robot_description_planning. Genommen wird deshalb die
    Datei, mit der move_group gestartet wurde -- dieselben Grenzen, dieselbe
    URDF, dieselbe SRDF. Eine einzige Aenderung ist noetig und steht in
    params_fuer_moveitpy: move_group liest planning_pipelines als Liste,
    MoveItCpp dagegen als planning_pipelines.pipeline_names. Beides in
    einer Datei geht nicht, also bekommt dieser Prozess eine Abschrift.

Was nicht passiert

    Es wird nicht gefahren, nicht geglaettet und nicht nachgebessert. Die
    Antwort ist die Ausgabe von applyTOTGTimeParameterization, abgetastet
    im Takt resample_dt, wie MoveIt sie liefert. Scheitert TOTG, steht der
    Grund in der Ausgabe dieses Prozesses; die Oberflaeche zeigt deren
    letzte Zeilen.

Humble

    moveit_py 2.5.10 bindet RobotTrajectory ohne
    apply_totg_time_parameterization. Bietet moveit_py die Methode nicht an
    und laeuft MoveIt in der Humble-Form (ros_fassung), rechnet
    totg_nachbau.py: derselbe Algorithmus nach MoveIt 2.12.4, in Python,
    mit Grenzen, Gruppe und Kopplungen aus derselben Parameterdatei. Die
    Antwort sagt in totg_quelle und moveit_version, welcher Weg es war --
    Bericht und CSV tragen es mit. Unter Jazzy aendert sich nichts: dort
    rechnet MoveIt, und fehlt moveit_py, ist das wie bisher ein Fehler.

Die Antwort wird erst in eine Nebendatei geschrieben und dann umbenannt.
Eine halb geschriebene Antwort kann die Oberflaeche damit nicht lesen.
"""

import json
import os
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import ros_fassung

KNOTEN_PRAEFIX = "urdf_gui_totg_"

# Stand dieses Rechners. Ein Auftrag mit hoeherem Stand traegt Felder, die
# hier nicht verstanden wuerden -- er wird abgelehnt, nicht halb gerechnet.
STAND = 2

# Woher TOTG kommt. Steht als totg_quelle in der Antwort.
QUELLE_MOVEIT = "MoveIt (moveit_py)"
QUELLE_NACHBAU = "Nachbau (totg_nachbau.py)"

# Was moveit_py fuer den MoveIt-Weg mitbringen muss.
MOVEIT_PY_MODULE = ("moveit.planning", "moveit.core.robot_trajectory",
                    "moveit_msgs.msg", "trajectory_msgs.msg")


def params_fuer_moveitpy(text):
    """Parameterdatei von move_group in eine fuer MoveItPy umschreiben.

    Aus planning_pipelines: [a, b] wird planning_pipelines.pipeline_names.
    Alles andere bleibt, wie es ist. Der Wurzelschluessel /** gilt fuer
    jeden Knoten und damit auch fuer diesen.
    """
    import yaml

    daten = yaml.safe_load(text)
    if not isinstance(daten, dict) or not daten:
        raise ValueError("Parameterdatei ist leer oder kein Objekt")
    for knoten in daten.values():
        if not isinstance(knoten, dict):
            continue
        werte = knoten.get("ros__parameters")
        if not isinstance(werte, dict):
            continue
        pipelines = werte.get("planning_pipelines")
        if isinstance(pipelines, list):
            werte["planning_pipelines"] = {"pipeline_names": list(pipelines)}
        # Der Szenendienst gehoert move_group. Ein zweiter Anbieter unter
        # demselben Namen waere fuer RViz nicht zu unterscheiden.
        werte.setdefault("planning_scene_monitor_options", {})
        werte["planning_scene_monitor_options"].setdefault(
            "name", "planning_scene_monitor_totg")

    class Schreiber(yaml.SafeDumper):
        """URDF und SRDF als Literalblock, wie in der Vorlage."""

    def text_darstellen(dumper, wert):
        stil = "|" if "\n" in wert else None
        return dumper.represent_scalar("tag:yaml.org,2002:str", wert, style=stil)

    Schreiber.add_representer(str, text_darstellen)
    return yaml.dump(daten, Dumper=Schreiber, default_flow_style=False,
                     sort_keys=False, allow_unicode=True, width=4096)


def verketten(teile):
    """Abschnitte zu einer Bahn aneinanderhaengen.

    Jeder Abschnitt beginnt bei t = 0 am Ende des vorigen. Sein erster
    Stuetzpunkt ist derselbe Ort im selben Stillstand wie der letzte des
    vorigen und faellt deshalb weg -- dieselbe Regel wie bei den
    Teilbahnen von Pilz in RosBridge._read_sequence. Liefert (punkte,
    teilbahnen) mit der Zahl der uebernommenen Punkte je Abschnitt.
    """
    punkte = []
    teilbahnen = []
    versatz = 0.0
    for teil in teile:
        roh = list(teil)
        if punkte and roh:
            roh = roh[1:]
        for zeit, lagen, tempi in roh:
            punkte.append([float(zeit) + versatz, list(lagen), list(tempi)])
        teilbahnen.append(len(roh))
        if punkte:
            versatz = punkte[-1][0]
    return punkte, teilbahnen


def moveit_version():
    """Fassung und Herkunft von moveit_core, fuer die Protokollzeile."""
    try:
        from ament_index_python.packages import get_package_share_directory
        pfad = get_package_share_directory("moveit_core")
        wurzel = ET.parse(os.path.join(pfad, "package.xml")).getroot()
        fassung = (wurzel.findtext("version") or "").strip()
        return fassung, pfad
    except Exception as fehler:                        # nur Auskunft
        return f"unbekannt ({fehler})", ""


def schreibe_antwort(pfad, daten):
    ordner = os.path.dirname(os.path.abspath(pfad))
    griff, zwischen = tempfile.mkstemp(prefix=".antwort_", dir=ordner)
    with os.fdopen(griff, "w", encoding="utf-8") as datei:
        json.dump(daten, datei)
        datei.write("\n")
    os.replace(zwischen, pfad)


def totg_quelle():
    """Wer TOTG rechnet: QUELLE_MOVEIT, QUELLE_NACHBAU oder None.

    MoveIt, wann immer moveit_py die Methode anbietet. Der Nachbau nur,
    wenn sie fehlt und MoveIt in der Humble-Form laeuft -- dort gibt es
    keinen Weg zu MoveIt. Sonst None: unter Jazzy fehlt dann moveit_py,
    und das soll als solches gemeldet werden, nicht still ersetzt.
    """
    try:
        from moveit.core.robot_trajectory import RobotTrajectory
    except ImportError:
        RobotTrajectory = None
    if (RobotTrajectory is not None
            and hasattr(RobotTrajectory, "apply_totg_time_parameterization")):
        return QUELLE_MOVEIT
    if ros_fassung.aktuell().humble:
        return QUELLE_NACHBAU
    return None


def parameter_lesen(pfad):
    """Der ros__parameters-Block der Parameterdatei von move_group."""
    import yaml

    with open(pfad, encoding="utf-8") as datei:
        daten = yaml.safe_load(datei)
    for knoten in (daten or {}).values():
        if isinstance(knoten, dict) and isinstance(
                knoten.get("ros__parameters"), dict):
            return knoten["ros__parameters"]
    raise ValueError(f"{pfad}: kein ros__parameters-Block")


def rechne(auftrag, arbeitsordner):
    """Die eigentliche Rechnung. Gibt das Antwortwoerterbuch zurueck."""
    if int(auftrag.get("stand", 1)) > STAND:
        raise RuntimeError(f"Auftrag hat Stand {auftrag.get('stand')}, "
                           f"totg_rechner.py kennt nur {STAND}. Datei "
                           f"neben der GUI erneuern.")
    quelle = totg_quelle()
    if quelle == QUELLE_NACHBAU:
        return rechne_nachbau(auftrag)
    if quelle is None:
        raise RuntimeError(
            "moveit_py fehlt oder kennt kein TOTG. sudo apt install "
            + ros_fassung.aktuell().apt_paket("moveit-py")
            + ", oder im Workspace ~/ws_moveit mitbauen und neu sourcen. "
            "Pruefen: python3 totg_rechner.py --pruefen")
    from moveit.planning import MoveItPy
    from moveit.core.robot_state import RobotState
    from moveit.core.robot_trajectory import RobotTrajectory
    from moveit_msgs.msg import RobotTrajectory as BahnNachricht
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration

    with open(auftrag["params_datei"], encoding="utf-8") as datei:
        abschrift = params_fuer_moveitpy(datei.read())
    params = os.path.join(arbeitsordner, "totg_params.yaml")
    with open(params, "w", encoding="utf-8") as datei:
        datei.write(abschrift)

    beginn = time.monotonic()
    moveit = MoveItPy(node_name=f"{KNOTEN_PRAEFIX}{os.getpid()}",
                      launch_params_filepaths=[params],
                      provide_planning_service=False)
    start_s = time.monotonic() - beginn

    modell = moveit.get_robot_model()
    gruppe = auftrag["gruppe"]
    if not modell.has_joint_model_group(gruppe):
        raise RuntimeError(f"Gruppe {gruppe} gibt es im Modell nicht")
    gelenke = list(auftrag["gelenke"])
    aktiv = list(modell.get_joint_model_group(gruppe).active_joint_model_names)
    if sorted(aktiv) != sorted(gelenke):
        raise RuntimeError(f"Die Gruppe fuehrt {aktiv}, der Auftrag {gelenke}")

    wegpunkte = auftrag["wegpunkte"]
    stuecke = auftrag.get("abschnitte") or [[0, len(wegpunkte) - 1]]
    namen = auftrag.get("namen") or [str(i) for i in range(len(wegpunkte))]
    teile = []
    rechenzeit = 0.0
    for anfang, ende in stuecke:
        # Jeder Abschnitt beginnt im Stillstand an seinem ersten Wegpunkt.
        # Die uebrigen Gelenke (gekoppelte) stehen wie beim Start; TOTG
        # rechnet ohnehin nur mit den aktiven der Gruppe.
        werte = {k: float(v) for k, v in auftrag["start"].items()}
        werte.update(zip(gelenke, (float(w) for w in wegpunkte[anfang])))
        stand = RobotState(modell)
        stand.joint_positions = werte
        stand.update()

        nachricht = BahnNachricht()
        nachricht.joint_trajectory.joint_names = gelenke
        for nummer, lage in enumerate(wegpunkte[anfang:ende + 1]):
            punkt = JointTrajectoryPoint()
            punkt.positions = [float(w) for w in lage]
            # Platzhalter. TOTG liest nur die Lagen und setzt die Zeit neu.
            punkt.time_from_start = Duration(sec=nummer, nanosec=0)
            nachricht.joint_trajectory.points.append(punkt)

        bahn = RobotTrajectory(modell)
        bahn.set_robot_trajectory_msg(stand, nachricht)
        bahn.joint_model_group_name = gruppe

        rechnung = time.monotonic()
        ok = bahn.apply_totg_time_parameterization(
            float(auftrag["velocity_scaling"]),
            float(auftrag["acceleration_scaling"]),
            path_tolerance=float(auftrag["path_tolerance"]),
            resample_dt=float(auftrag["resample_dt"]),
            min_angle_change=float(auftrag["min_angle_change"]))
        rechenzeit += time.monotonic() - rechnung
        if not ok:
            raise RuntimeError(
                f"applyTOTGTimeParameterization lieferte false im Abschnitt "
                f"{namen[anfang]} -> {namen[ende]}. Grund in den Zeilen "
                f"darueber.")

        antwort = bahn.get_robot_trajectory_msg(joint_filter=gelenke)
        folge = antwort.joint_trajectory
        reihe = [list(folge.joint_names).index(name) for name in gelenke]
        teil = []
        for punkt in folge.points:
            zeit = (punkt.time_from_start.sec
                    + punkt.time_from_start.nanosec * 1e-9)
            lagen = [float(punkt.positions[i]) for i in reihe]
            tempi = ([float(punkt.velocities[i]) for i in reihe]
                     if len(punkt.velocities) == len(folge.joint_names)
                     else [0.0] * len(gelenke))
            teil.append([zeit, lagen, tempi])
        teile.append(teil)

    punkte, teilbahnen = verketten(teile)
    fassung, pfad = moveit_version()
    return {
        "ok": True,
        "gelenke": gelenke,
        "punkte": punkte,
        "dauer_s": float(punkte[-1][0]) if punkte else 0.0,
        "teilbahnen": teilbahnen,
        "eingang": len(auftrag["wegpunkte"]),
        "rechenzeit_s": rechenzeit,
        "start_s": start_s,
        "moveit_version": fassung,
        "moveit_pfad": pfad,
        "totg_quelle": QUELLE_MOVEIT,
    }


def rechne_nachbau(auftrag):
    """Wie rechne, mit totg_nachbau statt moveit_py. Fuer Humble.

    Derselbe Ablauf Abschnitt fuer Abschnitt: Bezugszustand ist der Start
    mit dem ersten Wegpunkt des Abschnitts, die Wegpunkte gehen als
    Achswerte hinein, heraus kommen Zeit, Lagen und Geschwindigkeiten im
    Takt resample_dt -- in derselben Form wie aus der Antwortnachricht von
    MoveIt. Kein Knoten, kein rclpy: die Parameterdatei wird gelesen, nicht
    geladen.
    """
    import totg_nachbau

    beginn = time.monotonic()
    try:
        modell = totg_nachbau.Modell(parameter_lesen(auftrag["params_datei"]),
                                     auftrag["gruppe"])
    except totg_nachbau.TotgFehler as fehler:
        raise RuntimeError(str(fehler)) from None
    start_s = time.monotonic() - beginn

    gelenke = list(auftrag["gelenke"])
    if sorted(modell.aktive) != sorted(gelenke):
        raise RuntimeError(f"Die Gruppe fuehrt {modell.aktive}, der Auftrag "
                           f"{gelenke}")
    hinweis = totg_nachbau.kopplungs_hinweis(modell)
    if hinweis:
        print(f"[INFO] [totg_nachbau]: {hinweis}", flush=True)

    wegpunkte = auftrag["wegpunkte"]
    stuecke = auftrag.get("abschnitte") or [[0, len(wegpunkte) - 1]]
    namen = auftrag.get("namen") or [str(i) for i in range(len(wegpunkte))]
    teile = []
    rechenzeit = 0.0
    for anfang, ende in stuecke:
        werte = {k: float(v) for k, v in auftrag["start"].items()}
        werte.update(zip(gelenke, (float(w) for w in wegpunkte[anfang])))
        lagen = [[float(w) for w in lage]
                 for lage in wegpunkte[anfang:ende + 1]]
        rechnung = time.monotonic()
        try:
            teil = totg_nachbau.zeitparametrieren(
                modell, werte, gelenke, lagen,
                float(auftrag["velocity_scaling"]),
                float(auftrag["acceleration_scaling"]),
                path_tolerance=float(auftrag["path_tolerance"]),
                resample_dt=float(auftrag["resample_dt"]),
                min_angle_change=float(auftrag["min_angle_change"]))
        except totg_nachbau.TotgFehler as fehler:
            raise RuntimeError(
                f"TOTG (Nachbau von {totg_nachbau.VORLAGE}) scheitert im "
                f"Abschnitt {namen[anfang]} -> {namen[ende]}: {fehler}"
            ) from None
        rechenzeit += time.monotonic() - rechnung
        teile.append(teil)

    punkte, teilbahnen = verketten(teile)
    fassung, pfad = moveit_version()
    return {
        "ok": True,
        "gelenke": gelenke,
        "punkte": punkte,
        "dauer_s": float(punkte[-1][0]) if punkte else 0.0,
        "teilbahnen": teilbahnen,
        "eingang": len(auftrag["wegpunkte"]),
        "rechenzeit_s": rechenzeit,
        "start_s": start_s,
        # Steht in Bericht und CSV unter moveit_version. Genannt wird, wonach
        # gerechnet wurde, und welche Fassung geladen war.
        "moveit_version": (f"{totg_nachbau.VORLAGE.split()[-1]} nachgebaut "
                           f"(Python), geladen {fassung}"),
        "moveit_pfad": pfad,
        "totg_quelle": QUELLE_NACHBAU,
        "totg_nachbau_stand": totg_nachbau.STAND,
    }


def fehlende_module(module):
    """Welche der Module sich nicht importieren lassen, mit Grund."""
    fehlend = []
    for modul in module:
        try:
            __import__(modul)
        except ImportError as fehler:
            fehlend.append(f"{modul} ({fehler})")
    return fehlend


def moveit_py_pruefen(module=MOVEIT_PY_MODULE):
    """Sind yaml und moveit_py da? Druckt den Befund, gibt 0 oder 1.

    Auch fuer intrinsic_lin_rechner: der braucht moveit_py fuer die
    Kinematik unter Humble genauso wie unter Jazzy.
    """
    fehlend = fehlende_module(("yaml",) + tuple(module))
    fassung, pfad = moveit_version()
    print(f"moveit_core {fassung} {pfad}")
    if fehlend:
        print("fehlt: " + "; ".join(fehlend))
        print(f"moveit_py: sudo apt install "
              f"{ros_fassung.aktuell().apt_paket('moveit-py')}, oder im "
              f"Workspace ~/ws_moveit mitbauen und neu sourcen.")
        return 1
    print("ok")
    return 0


def pruefen():
    """Nur nachsehen, womit TOTG rechnen wuerde und ob es da ist. Kein Knoten."""
    print(ros_fassung.aktuell().beschreibung())
    quelle = totg_quelle()
    if quelle != QUELLE_NACHBAU:
        if quelle == QUELLE_MOVEIT:
            print(f"TOTG: {QUELLE_MOVEIT}")
        return moveit_py_pruefen()
    import totg_nachbau
    fassung, pfad = moveit_version()
    print(f"moveit_core {fassung} {pfad}")
    print(f"TOTG: {QUELLE_NACHBAU}, Stand {totg_nachbau.STAND}, nach "
          f"{totg_nachbau.VORLAGE} -- moveit_py dieser Fassung bindet kein "
          f"TOTG")
    fehlend = fehlende_module(("yaml",))
    if fehlend:
        print("fehlt: " + "; ".join(fehlend))
        return 1
    print("ok")
    return 0


def main(argv):
    if len(argv) == 2 and argv[1] == "--pruefen":
        return pruefen()
    if len(argv) != 3:
        print(__doc__)
        return 2
    auftrag_pfad, antwort_pfad = argv[1], argv[2]
    try:
        with open(auftrag_pfad, encoding="utf-8") as datei:
            auftrag = json.load(datei)
        daten = rechne(auftrag, os.path.dirname(os.path.abspath(antwort_pfad)))
    except Exception as fehler:
        import traceback
        traceback.print_exc()
        daten = {"ok": False, "fehler": f"{type(fehler).__name__}: {fehler}"}
    schreibe_antwort(antwort_pfad, daten)
    sys.stdout.flush()
    sys.stderr.flush()
    # MoveItPy haengt seinen Executor-Thread ab. Ein normales Ende kann an
    # ihm haengen bleiben; die Antwort liegt zu diesem Zeitpunkt schon da.
    os._exit(0 if daten.get("ok") else 1)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
