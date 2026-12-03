#!/usr/bin/env python3
"""copp_bahn -- TOPP3/COPP3 ohne Oberflaeche: planen, als CSV speichern, an
ROS 2 weitergeben.

Aufruf:
    copp_bahn.py planen AUFTRAG.json [Optionen]
    copp_bahn.py senden QUELLE.csv|ANTWORT.json --ros WEGE [Optionen]
    copp_bahn.py --pruefen

planen

    AUFTRAG ist ein Auftrag der Oberflaeche: Fuer jede TOTG- und COPP-Folge
    liegt er unter /tmp/urdf_gui_totg_*/auftrag.json, bis der naechste
    Auftrag beginnt oder die Oberflaeche endet (wie bei
    intrinsic_lin_auftrag.py). Ein TOTG-Auftrag wird zum COPP-Auftrag
    ergaenzt: Grenzen samt Ruck aus seiner Parameterdatei, die Felder fuer
    COPP aus den Optionen. Ein Auftrag von Hand braucht mindestens gelenke,
    wegpunkte und grenzen (max_velocity, max_acceleration, max_jerk, je
    Achse) oder params_datei.

    Gerechnet wird wie in der Oberflaeche (copp_rechner.rechne, also der
    copp_wrapper). Die Bahn geht als CSV im Format des Exports der
    Oberflaeche nach TCP_Fahrten/ (oder --csv), mit TCP und allen Frames aus
    der Vorwaertskinematik der URDF -- bahn_viewer3.py liest sie wie jede
    andere geplante Bahn. Die URDF kommt aus der Parameterdatei des Auftrags
    oder aus --urdf.

senden

    Eine geplante Bahn an ROS 2 weitergeben: eine CSV der Oberflaeche
    (plan_*.csv, auch von Pilz, TOTG oder Intrinsic) oder eine Antwort von
    copp_rechner (--antwort beim Planen).

ROS 2 (--ros, durch Komma getrennt, siehe bahn_uebergabe.py)

    thema     trajectory_msgs/JointTrajectory auf --thema
    aktion    control_msgs FollowJointTrajectory an --aktion, wartet auf das
              Ergebnis
    anzeige   moveit_msgs/DisplayTrajectory auf /display_planned_path (RViz,
              Anzeige "Trajectory")
    gelenke   Abspielen ueber /joint_states in Echtzeit (--tempo); nicht
              neben einer laufenden Oberflaeche, die selbst /joint_states
              sendet

Vorher: source /opt/ros/<distro>/setup.bash (nur fuer --ros).
"""

import argparse
import json
import math
import os
import shutil
import sys
import tempfile
import xml.etree.ElementTree as ET
from datetime import datetime

import bahn_uebergabe
import copp_folge
import copp_rechner
import konvention
import totg_folge
from bahn import PathRecorder
from einstellungen import BAHN_DIR, BAHN_VIEWER
from kinematik import forward_kinematics, leaf_links, root_links
from urdf_modell import apply_couplings, is_rotational, parse_root

HIER = os.path.dirname(os.path.abspath(__file__))


class Fehler(RuntimeError):
    pass


# ----------------------------------------------------------------------------
# Auftrag
# ----------------------------------------------------------------------------

def auftrag_ergaenzen(roh, optionen):
    """Aus einem TOTG-, COPP- oder Hand-Auftrag einen COPP-Auftrag machen.

    Optionen, die gesetzt sind, gehen vor; sonst gilt, was im Auftrag steht,
    sonst die Voreinstellung der Oberflaeche. Liefert (auftrag, hinweise).
    """
    hinweise = []
    if "gelenke" not in roh or "wegpunkte" not in roh:
        raise Fehler("Auftrag ohne gelenke oder wegpunkte")
    auftrag = dict(roh)
    gelenke = [str(g) for g in auftrag["gelenke"]]
    wegpunkte = [[float(w) for w in p] for p in auftrag["wegpunkte"]]
    if any(len(p) != len(gelenke) for p in wegpunkte):
        raise Fehler("Ein Wegpunkt passt nicht zu den Gelenken")
    if roh.get("verfahren") != copp_folge.VERFAHREN_COPP:
        hinweise.append("TOTG- oder Hand-Auftrag, zu COPP ergaenzt")
        auftrag["totg_stand"] = roh.get("stand")
    auftrag["stand"] = copp_folge.AUFTRAG_STAND
    auftrag["verfahren"] = copp_folge.VERFAHREN_COPP
    auftrag.setdefault("namen", [f"P{i}" for i in range(len(wegpunkte))])
    auftrag.setdefault("velocity_scaling", 1.0)
    auftrag.setdefault("acceleration_scaling", 1.0)
    auftrag.setdefault("min_angle_change", totg_folge.MIN_ANGLE_CHANGE)

    def setzen(schluessel, wert, standard):
        if wert is not None:
            auftrag[schluessel] = wert
        else:
            auftrag.setdefault(schluessel, standard)

    setzen("path_tolerance", optionen.path_tolerance,
           totg_folge.PATH_TOLERANCE_STANDARD)
    setzen("resample_dt", optionen.resample_dt,
           totg_folge.RESAMPLE_DT_STANDARD)
    setzen("stuetzabstand_rad", optionen.stuetzabstand,
           copp_folge.STUETZABSTAND_STANDARD)
    setzen("iterationen", optionen.iterationen, copp_folge.ITERATIONEN)
    verfeinerung = dict(auftrag.get("verfeinerung") or {})
    if getattr(optionen, "runden", None) is not None:
        verfeinerung["runden"] = optionen.runden
    if getattr(optionen, "ziel_rel", None) is not None:
        verfeinerung["ziel_rel"] = optionen.ziel_rel
    if verfeinerung:
        auftrag["verfeinerung"] = verfeinerung
    auftrag.setdefault("stuetzstellen_min", copp_folge.STUETZSTELLEN_MIN)
    auftrag.setdefault("stuetzstellen_max", copp_folge.STUETZSTELLEN_MAX)
    if optionen.loeser is not None:
        auftrag["loeser"] = copp_folge.LOESER_KENNUNG[optionen.loeser]
    auftrag.setdefault("loeser",
                       copp_folge.LOESER_KENNUNG[copp_folge.LOESER_STANDARD])
    ziele = dict(auftrag.get("ziele") or {"zeit": 1.0,
                                          "energie": copp_folge.ENERGIE_STANDARD,
                                          "ruckvariation":
                                              copp_folge.RUCKVARIATION_STANDARD})
    if optionen.w_energie is not None:
        ziele["energie"] = optionen.w_energie
    if optionen.w_ruckvar is not None:
        ziele["ruckvariation"] = optionen.w_ruckvar
    auftrag["ziele"] = ziele
    if optionen.override_v is not None:
        auftrag["velocity_scaling"] = optionen.override_v / 100.0
    if optionen.override_a is not None:
        auftrag["acceleration_scaling"] = optionen.override_a / 100.0
    auftrag["jerk_scaling"] = float(auftrag["acceleration_scaling"])

    anzeige = {v: k for k, v in copp_folge.LOESER_KENNUNG.items()}.get(
        auftrag["loeser"], auftrag["loeser"])
    befunde = copp_folge.pruefe_parameter(
        anzeige, auftrag["path_tolerance"], auftrag["resample_dt"],
        auftrag["stuetzabstand_rad"], ziele.get("energie", 0.0),
        ziele.get("ruckvariation", 0.0))
    if befunde:
        raise Fehler("; ".join(b.text for b in befunde))
    for schluessel in ("velocity_scaling", "acceleration_scaling"):
        if not 0.0 < float(auftrag[schluessel]) <= 1.0:
            raise Fehler(f"{schluessel} {auftrag[schluessel]} liegt nicht in "
                         f"(0, 1]")

    if not auftrag.get("abschnitte"):
        grenzen, umkehr = totg_folge.abschnitte(
            wegpunkte, (), auftrag["min_angle_change"])
        auftrag["abschnitte"] = [[a, b] for a, b in zip(grenzen, grenzen[1:])]
        auftrag["umkehr"] = umkehr
        if umkehr:
            hinweise.append("Umkehr, dort wird angehalten: "
                            + ", ".join(auftrag["namen"][i] for i in umkehr))
    if not auftrag.get("grenzen"):
        if not auftrag.get("params_datei"):
            raise Fehler("Auftrag ohne grenzen und ohne params_datei")
        try:
            grenzen, grenz_hinweise = copp_folge.grenzen_aus_datei(
                auftrag["params_datei"], gelenke)
        except (OSError, ValueError, KeyError, ET.ParseError) as fehler:
            raise Fehler(f"Achsgrenzen nicht lesbar: {fehler}") from None
        auftrag["grenzen"] = grenzen
        hinweise.extend(grenz_hinweise)
    else:
        grenzen = auftrag["grenzen"]
        fehlt = [k for k in ("max_velocity", "max_acceleration", "max_jerk")
                 if k not in grenzen]
        if fehlt:
            raise Fehler(f"grenzen ohne {', '.join(fehlt)}")
        n = len(gelenke)
        grenzen.setdefault("min_position", [-copp_folge.ENDLOS] * n)
        grenzen.setdefault("max_position", [copp_folge.ENDLOS] * n)
    if optionen.wrapper:
        auftrag["wrapper"] = optionen.wrapper
    auftrag.setdefault("wrapper", copp_folge.wrapper_pfad())
    if not auftrag.get("start"):
        auftrag["start"] = dict(zip(gelenke, wegpunkte[0]))
    return auftrag, hinweise


# ----------------------------------------------------------------------------
# Modell und CSV
# ----------------------------------------------------------------------------

def modell_laden(auftrag, urdf_pfad=None):
    """(xml, params oder None) -- aus --urdf oder der Parameterdatei."""
    params = None
    if auftrag.get("params_datei") and os.path.isfile(auftrag["params_datei"]):
        try:
            params = copp_folge.parameter_lesen(auftrag["params_datei"])
        except (OSError, ValueError):
            params = None
    if urdf_pfad:
        with open(urdf_pfad, encoding="utf-8") as datei:
            return datei.read(), params
    if params and params.get("robot_description"):
        return params["robot_description"], params
    raise Fehler("Keine URDF: --urdf angeben (die Parameterdatei des "
                 "Auftrags fehlt oder traegt keine robot_description)")


def tcp_waehlen(links, joints, gewuenscht=None, params=None, gruppe=None):
    """Wie UrdfViewer._tcp_link: gewaehlt, sonst Tip der Gruppe aus der
    SRDF, sonst das einzige Blatt ausser der Wurzel."""
    bekannt = {l["name"] for l in links}
    if gewuenscht:
        if gewuenscht not in bekannt:
            raise Fehler(f"TCP {gewuenscht} steht nicht in der URDF")
        return gewuenscht
    srdf = (params or {}).get("robot_description_semantic")
    if srdf and gruppe:
        try:
            wurzel = ET.fromstring(srdf)
            for g in wurzel.findall("group"):
                if g.get("name") == gruppe and len(g.findall("chain")) == 1:
                    tip = g.find("chain").get("tip_link")
                    if tip in bekannt:
                        return tip
        except ET.ParseError:
            pass
    wurzeln = root_links(links, joints)
    basis = wurzeln[0] if wurzeln else "?"
    blaetter = [n for n in leaf_links(links, joints) if n != basis]
    if len(blaetter) == 1:
        return blaetter[0]
    raise Fehler("TCP nicht eindeutig: --tcp angeben (Blaetter: "
                 + ", ".join(blaetter) + ")")


def _frame_reihenfolge(links, joints, tcp):
    """Vater vor Kind, TCP zuletzt -- wie _frame_order/_record_frames."""
    eltern = {l["name"]: "" for l in links}
    for j in joints:
        if j["child"] in eltern and j["parent"]:
            eltern[j["child"]] = j["parent"]
    reihe, offen = [], [l["name"] for l in links]
    while offen:
        weiter = False
        for name in list(offen):
            if eltern.get(name, "") in offen:
                continue
            reihe.append(name)
            offen.remove(name)
            weiter = True
        if not weiter:
            reihe.extend(offen)
            break
    if tcp in reihe:
        reihe = [n for n in reihe if n != tcp] + [tcp]
    return reihe


def kopplungen_aus_urdf(joints):
    return {j["name"]: (j["mimic"]["joint"], float(j["mimic"]["multiplier"]),
                        float(j["mimic"]["offset"]))
            for j in joints if j["mimic"] is not None and j["type"] != "fixed"}


def csv_schreiben(pfad, urdf_xml, tcp, gelenke, start, punkte, zusatz,
                  drehkonvention=konvention.STANDARD):
    """Bahn wie UrdfViewer._seq_export schreiben. punkte: [(t, [q], ...)].

    Alle Schwellen null und Platz fuer jeden Punkt: es wird nichts gefiltert
    und nichts verworfen. Liefert die Zahl der geschriebenen Punkte.
    """
    name, links, joints = parse_root(ET.fromstring(urdf_xml))
    beweglich = [j for j in joints if j["type"] != "fixed"]
    spalten = [f"{j['name']}_{'deg' if is_rotational(j) else 'm'}"
               for j in beweglich]
    frames = _frame_reihenfolge(links, joints, tcp)
    kette = [(j["child"], j["parent"], j["name"]) for j in joints]
    kopplungen = []
    for j in beweglich:
        if j["mimic"] is None:
            continue
        versatz = (math.degrees(j["mimic"]["offset"]) if is_rotational(j)
                   else j["mimic"]["offset"])
        kopplungen.append((j["name"], j["mimic"]["joint"],
                           j["mimic"]["multiplier"], versatz))
    rekorder = PathRecorder(max_points=len(punkte) + 1, min_dist=0.0,
                            min_angle=0.0, min_joint=0.0)
    rekorder.start(spalten, frames, kette, couplings=kopplungen,
                   robot_name=name or "", drehkonvention=drehkonvention)
    stand = {j["name"]: float(start.get(j["name"], 0.0)) for j in beweglich}
    geschrieben = 0
    for t, lagen, *_rest in punkte:
        stand.update(zip(gelenke, (float(x) for x in lagen)))
        apply_couplings(joints, stand)
        lagen_alle = forward_kinematics(links, joints, stand)
        if tcp not in lagen_alle:
            raise Fehler(f"TCP {tcp} hat keine Lage (abgehaengter Teilbaum?)")
        xyz, abc = konvention.to_xyz_abc(lagen_alle[tcp], rekorder.konvention)
        werte = [math.degrees(stand[j["name"]]) if is_rotational(j)
                 else stand[j["name"]] for j in beweglich]
        flach = []
        for frame in frames:
            matrix = lagen_alle.get(frame)
            if matrix is None:
                flach.extend((0.0,) * 6)
                continue
            f_xyz, f_abc = konvention.to_xyz_abc(matrix, rekorder.konvention)
            flach.extend(f_xyz)
            flach.extend(f_abc)
        if rekorder.sample(xyz, abc, werte, flach, now=t):
            geschrieben += 1
    if rekorder.overflow:
        raise Fehler("Rekorder uebergelaufen -- das darf nicht sein")
    rekorder.write_csv(pfad, zusatz=zusatz)
    return geschrieben


def herkunft_bauen(auftrag, gelesen, urdf_xml, tcp):
    """Wie _seq_herkunft_bauen der Oberflaeche, fuer copp_bahn."""
    copp = gelesen["copp"]
    punkte = gelesen["points"]
    herkunft = {
        "verfahren": copp_folge.VERFAHREN_COPP,
        "dauer_s": float(punkte[-1][0] - punkte[0][0]),
        "teilbahnen": ",".join(str(n) for n in gelesen["teilbahnen"]),
        "verworfen": 0,
        "override_v": float(auftrag["velocity_scaling"]) * 100.0,
        "override_a": float(auftrag["acceleration_scaling"]) * 100.0,
        "hinweis": "geplant mit copp_bahn.py, ohne Oberflaeche",
    }
    name, endabweichung = totg_folge.endabweichung(punkte, auftrag)
    copp["endabweichung"] = endabweichung
    copp_folge.herkunft_ergaenzen(herkunft, auftrag, gelesen)
    # Ecken: TCP-Lage der inneren Wegpunkte gegen die geplante TCP-Bahn.
    _n, links, joints = parse_root(ET.fromstring(urdf_xml))
    stand = {j["name"]: 0.0 for j in joints if j["type"] != "fixed"}
    stand.update({k: float(v) for k, v in (auftrag.get("start") or {}).items()})
    gelenke = auftrag["gelenke"]
    ecken = []
    for i in range(1, len(auftrag["wegpunkte"]) - 1):
        s = dict(stand)
        s.update(zip(gelenke, auftrag["wegpunkte"][i]))
        apply_couplings(joints, s)
        m = forward_kinematics(links, joints, s).get(tcp)
        if m is not None:
            ecken.append((auftrag["namen"][i], (m[0][3], m[1][3], m[2][3])))
    if ecken:
        zeiten, orte = [], []
        for t, lagen, _v in punkte:
            s = dict(stand)
            s.update(lagen)
            apply_couplings(joints, s)
            m = forward_kinematics(links, joints, s).get(tcp)
            if m is not None:
                zeiten.append(float(t))
                orte.append((m[0][3], m[1][3], m[2][3]))
        herkunft["ecken"] = totg_folge.eckwerte(zeiten, orte, ecken)
    return herkunft


# ----------------------------------------------------------------------------
# ROS 2
# ----------------------------------------------------------------------------

def wege_lesen(text):
    wege = [w.strip() for w in (text or "").split(",") if w.strip()]
    falsch = [w for w in wege if w not in bahn_uebergabe.WEGE]
    if falsch:
        raise Fehler(f"Unbekannte Wege {', '.join(falsch)} "
                     f"(erlaubt: {', '.join(bahn_uebergabe.WEGE)})")
    return wege


def an_ros(wege, gelenke, punkte, optionen, model_id, start_alle,
           kopplungen, srdf=None):
    """Die Bahn auf den gewaehlten Wegen weitergeben. Liefert den
    Rueckgabewert (0 ok, 1 ein Weg scheiterte)."""
    if not wege:
        return 0
    if "gelenke" in wege and "aktion" in wege:
        print("Hinweis: aktion und gelenke zugleich -- der Controller faehrt, "
              "und /joint_states zeigt dieselbe Bahn ein zweites Mal.")
    knoten = bahn_uebergabe.Uebergabe()
    code = 0
    try:
        if "thema" in wege:
            knoten.thema(gelenke, punkte, optionen.thema)
        if "anzeige" in wege:
            knoten.anzeige(gelenke, punkte, model_id, start_alle, srdf=srdf)
        if "aktion" in wege:
            ok, text = knoten.aktion(gelenke, punkte, optionen.aktion)
            print(("" if ok else "Fehler: ") + text)
            code = code or (0 if ok else 1)
        if "gelenke" in wege:
            knoten.abspielen(gelenke, punkte, kopplungen, tempo=optionen.tempo)
    finally:
        knoten.schliessen()
    return code


# ----------------------------------------------------------------------------
# Befehle
# ----------------------------------------------------------------------------

def befehl_planen(optionen):
    with open(optionen.auftrag, encoding="utf-8") as datei:
        roh = json.load(datei)
    auftrag, hinweise = auftrag_ergaenzen(roh, optionen)
    for h in hinweise:
        print(f"Hinweis: {h}")
    wege = wege_lesen(optionen.ros)
    # Arbeitsordner fuer Wrapper-Auftrag und -Antwort: nach Erfolg weg, nach
    # einem Fehler bleibt er zur Aufklaerung liegen und wird genannt.
    ordner = tempfile.mkdtemp(prefix="copp_bahn_")
    try:
        antwort = copp_rechner.rechne(auftrag, ordner)
    except Exception:
        print(f"Arbeitsordner (bleibt liegen): {ordner}", file=sys.stderr)
        raise
    shutil.rmtree(ordner, ignore_errors=True)
    antwort.pop("arbeitsordner_wrapper", None)
    antwort["ok"] = True
    if optionen.antwort:
        copp_rechner.schreibe_antwort(optionen.antwort, antwort)
        print(f"Antwort nach {optionen.antwort}")
    gelesen = copp_folge.antwort_lesen(json.dumps(antwort),
                                       auftrag["gelenke"])
    copp = gelesen["copp"]
    print(f"{copp['loeser_anzeige']} (copp {copp['copp_version']}): "
          f"{len(gelesen['points'])} Punkte, Dauer {copp['dauer_s']:.4f} s, "
          f"Teilbahnen {gelesen['teilbahnen']}, Rechenzeit "
          f"{gelesen['planning_time']:.2f} s")
    print(f"Auslastung abgetastet: v {copp['v_faktor_max']:.4f}, a "
          f"{copp['a_faktor_max']:.4f}, Ruck {copp['j_faktor_max']:.4f}; an "
          f"den Stuetzstellen v {copp['v_faktor_max_stuetzstellen']:.4f}, a "
          f"{copp['a_faktor_max_stuetzstellen']:.4f}, Ruck "
          f"{copp['j_faktor_max_stuetzstellen']:.4f}")
    if copp.get("zielwert") is not None:
        print(f"Ziel: Energie {copp['energie_s']:.4f} s, Momentvariation "
              f"{copp['ruckvariation']:.4f}, Zielwert {copp['zielwert']:.4f}")
    for h in copp["hinweise"]:
        print(f"Hinweis: {h}")

    urdf_xml = params = None
    tcp = None
    if not optionen.keine_csv or "anzeige" in wege or "gelenke" in wege:
        urdf_xml, params = modell_laden(auftrag, optionen.urdf)
        _name, links, joints = parse_root(ET.fromstring(urdf_xml))
    if not optionen.keine_csv:
        tcp = tcp_waehlen(links, joints, optionen.tcp, params,
                          auftrag.get("gruppe"))
        herkunft = herkunft_bauen(auftrag, gelesen, urdf_xml, tcp)
        pfad = optionen.csv
        if not pfad:
            os.makedirs(BAHN_DIR, exist_ok=True)
            pfad = os.path.join(
                BAHN_DIR, f"plan_copp_{auftrag['loeser']}_"
                          f"{datetime.now():%Y%m%d_%H%M%S}.csv")
        punkte = [(t, [lagen[g] for g in auftrag["gelenke"]])
                  for t, lagen, _v in gelesen["points"]]
        zahl = csv_schreiben(pfad, urdf_xml, tcp, auftrag["gelenke"],
                             auftrag.get("start") or {}, punkte,
                             copp_folge.zusatzzeilen(herkunft),
                             optionen.drehkonvention)
        print(f"{zahl} Punkte nach {pfad} (TCP {tcp}). Ansehen mit python3 "
              f"{os.path.join(HIER, BAHN_VIEWER)} {pfad}")

    if not wege:
        return 0
    gelenke, punkte = bahn_uebergabe.aus_antwort(antwort)
    model_id, kopplungen = "", {}
    start_alle = dict(zip(gelenke, punkte[0][1]))
    if urdf_xml is not None:
        model_id, _links, joints = parse_root(ET.fromstring(urdf_xml))
        kopplungen = kopplungen_aus_urdf(joints)
        start_alle = bahn_uebergabe.mit_kopplungen(gelenke, punkte[0][1],
                                                   kopplungen)
        for j in joints:
            if j["type"] != "fixed":
                start_alle.setdefault(j["name"], float(
                    (auftrag.get("start") or {}).get(j["name"], 0.0)))
    srdf = (params or {}).get("robot_description_semantic")
    return an_ros(wege, gelenke, punkte, optionen, model_id or "",
                  start_alle, kopplungen, srdf=srdf)


def befehl_senden(optionen):
    wege = wege_lesen(optionen.ros)
    if not wege:
        raise Fehler("Kein Weg gewaehlt: --ros thema,aktion,anzeige,gelenke")
    quelle = optionen.quelle
    model_id = optionen.modell or ""
    if quelle.lower().endswith(".csv"):
        gelenke, punkte, kopplungen = bahn_uebergabe.aus_csv(quelle)
        if not model_id:
            with open(quelle, encoding="utf-8") as datei:
                kopf = datei.readline().strip().split(";")
            if kopf and kopf[0] == "#roboter" and len(kopf) > 1:
                model_id = kopf[1]
    else:
        with open(quelle, encoding="utf-8") as datei:
            gelenke, punkte = bahn_uebergabe.aus_antwort(json.load(datei))
        kopplungen = {}
        if optionen.urdf:
            with open(optionen.urdf, encoding="utf-8") as datei:
                name, _links, joints = parse_root(ET.fromstring(datei.read()))
            kopplungen = kopplungen_aus_urdf(joints)
            model_id = model_id or name or ""
    print(f"{quelle}: {len(gelenke)} Gelenke ({', '.join(gelenke)}), "
          f"{len(punkte)} Punkte, {punkte[-1][0]:.3f} s")
    start_alle = bahn_uebergabe.mit_kopplungen(gelenke, punkte[0][1],
                                               kopplungen)
    return an_ros(wege, gelenke, punkte, optionen, model_id, start_alle,
                  kopplungen)


def befehl_pruefen():
    print(f"copp_bahn, Wrapper {copp_folge.wrapper_pfad()}")
    code = copp_rechner.pruefen()
    try:
        import rclpy  # noqa: F401
        from control_msgs.action import FollowJointTrajectory  # noqa: F401
        from moveit_msgs.msg import DisplayTrajectory  # noqa: F401
        from trajectory_msgs.msg import JointTrajectory  # noqa: F401
        print("ROS 2: rclpy, control_msgs, moveit_msgs, trajectory_msgs ok")
    except ImportError as fehler:
        print(f"ROS 2 fuer --ros nicht verfuegbar: {fehler}. setup.bash "
              f"sourcen.")
    return code


def main(argv=None):
    if argv is None:
        argv = sys.argv[1:]
    if argv[:1] == ["--pruefen"]:
        return befehl_pruefen()
    parser = argparse.ArgumentParser(
        prog="copp_bahn.py", description=__doc__.split("\n\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter)
    teile = parser.add_subparsers(dest="befehl", required=True)

    def ros_optionen(p):
        p.add_argument("--ros", default="",
                       help="Wege, durch Komma getrennt: "
                            + ",".join(bahn_uebergabe.WEGE))
        p.add_argument("--thema", default=bahn_uebergabe.THEMA_STANDARD,
                       help="Thema fuer JointTrajectory (Standard %(default)s)")
        p.add_argument("--aktion", default=bahn_uebergabe.AKTION_STANDARD,
                       help="FollowJointTrajectory-Aktion "
                            "(Standard %(default)s)")
        p.add_argument("--tempo", type=float, default=1.0,
                       help="Faktor beim Abspielen ueber /joint_states")
        p.add_argument("--urdf", help="URDF-Datei (sonst aus der "
                                      "Parameterdatei des Auftrags)")

    p = teile.add_parser("planen", help="Auftrag rechnen, CSV schreiben")
    p.add_argument("auftrag")
    p.add_argument("--loeser", choices=copp_folge.LOESER)
    p.add_argument("--path-tolerance", type=float, dest="path_tolerance")
    p.add_argument("--resample-dt", type=float, dest="resample_dt")
    p.add_argument("--stuetzabstand", type=float)
    p.add_argument("--iterationen", type=int)
    p.add_argument("--runden", type=int,
                   help="Verfeinerungsrunden zwischen den Stuetzstellen "
                        "(Standard 5, 0 = aus)")
    p.add_argument("--ziel-rel", type=float, dest="ziel_rel",
                   help="erlaubte Ueberschreitung zwischen den Stuetzstellen "
                        "(Standard 0.005 = 0,5 %%)")
    p.add_argument("--w-energie", type=float, dest="w_energie")
    p.add_argument("--w-ruckvar", type=float, dest="w_ruckvar")
    p.add_argument("--override-v", type=float, dest="override_v",
                   help="Prozent, ersetzt velocity_scaling des Auftrags")
    p.add_argument("--override-a", type=float, dest="override_a",
                   help="Prozent, ersetzt acceleration_scaling (und Ruck)")
    p.add_argument("--wrapper", help="Pfad zum copp_wrapper")
    p.add_argument("--csv", help="Zieldatei (Standard TCP_Fahrten/plan_copp_...)")
    p.add_argument("--keine-csv", action="store_true", dest="keine_csv")
    p.add_argument("--antwort", help="Antwort von copp_rechner als JSON ablegen")
    p.add_argument("--tcp", help="TCP-Link (sonst Tip der Gruppe bzw. einziges "
                                 "Blatt)")
    p.add_argument("--drehkonvention", default=konvention.STANDARD,
                   choices=konvention.KONVENTIONEN,
                   help="Winkel der CSV (Standard %(default)s)")
    ros_optionen(p)

    p = teile.add_parser("senden", help="CSV oder Antwort an ROS 2 geben")
    p.add_argument("quelle")
    p.add_argument("--modell", help="model_id fuer DisplayTrajectory")
    ros_optionen(p)

    optionen = parser.parse_args(argv)
    try:
        if optionen.befehl == "planen":
            return befehl_planen(optionen)
        return befehl_senden(optionen)
    except (Fehler, copp_rechner.CoppFehler,
            bahn_uebergabe.UebergabeFehler, OSError, ValueError) as fehler:
        print(f"Fehler: {fehler}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
