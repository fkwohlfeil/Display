#!/usr/bin/env python3
"""Punktfolge ueber TOPP3/COPP3 aus der Crate copp. Reine Rechnung.

Dieses Modul kennt kein Tkinter, kein ROS und kein NumPy -- dieselbe
Trennung wie sequenz.py, totg_folge.py und intrinsic_folge.py. Es baut aus
der Nutzlast, die sequenz.Folge fuer /plan_sequence_path zusammenstellt,
den Auftrag fuer copp_rechner.py, liest dessen Antwort und liefert die
Kommentarzeilen der CSV. Gerechnet wird die Bahn nicht hier, sondern im
copp_wrapper (Rust, Crate copp 0.2.2): TOPP3-SOCP, TOPP3-LP oder COPP3-SOCP.

Was COPP anders macht als Pilz, TOTG und Intrinsic

    Ruck. TOPP3 und COPP3 begrenzen neben Geschwindigkeit und
    Beschleunigung auch den Ruck jeder Achse. Die Grenzen kommen aus der
    Parameterdatei von move_group (robot_description_planning/joint_limits,
    max_jerk), dieselbe Datei wie bei TOTG und Intrinsic. Fehlt eine
    Ruckgrenze, ist das ein Fehler und wird nicht still ergaenzt.

    Pfad. Wie bei TOTG verbinden Geraden im Gelenkraum die Achsziele;
    LIN und CIRC haben keine Wirkung. An einer verschliffenen Ecke liegt
    statt des Kreisbogens von TOTG ein Bogen 7. Grades, der in Lage,
    Tangente, Kruemmung und deren Ableitung stetig an die Geraden
    anschliesst (C3). Erst damit ist der Ruck auf der Bahn beschraenkt.
    path_tolerance hat dieselbe Bedeutung wie bei TOTG: die groesste
    Abweichung des Bogens vom Achsziel im Gelenkraum (rad, m).

    Radius. Wie bei TOTG wird nur gelesen, ob er null ist. Radius 0 heisst
    Genauhalt, dort endet ein Abschnitt; jeder Abschnitt beginnt und endet
    im Stillstand. Umkehrpunkte im Gelenkraum werden ebenfalls zur
    Abschnittsgrenze, nach derselben Regel wie bei TOTG.

    Override. Ein Geschwindigkeits- und ein Beschleunigungsfaktor fuer die
    ganze Bahn, wie bei TOTG. Der Ruck wird mit dem Beschleunigungsfaktor
    skaliert.

    Ziel. TOPP3 ist zeitoptimal. COPP3 minimiert eine gewichtete Summe aus
    Fahrzeit, Energie (Integral der quadrierten, mit 1/max_acceleration
    normierten Achsbeschleunigung) und Momentvariation (Summe ihrer
    Aenderungen). Ein Robotermodell mit Massen gibt es nicht: Moment heisst
    hier Beschleunigung einer Punktmasse.

    Zu dichte Punkte. Wie bei TOTG verworfen, wenn keine Achse um mehr als
    min_angle_change vom zuletzt behaltenen abweicht -- gemeldet.

    Keine Kollisionspruefung, keine kartesischen Grenzen. Das steht im
    Bericht und in der CSV.
"""

import json
import os
import xml.etree.ElementTree as ET

import sequenz
import totg_folge

VERFAHREN_COPP = "COPP"

# Stand des Moduls. urdf_gui verlangt genau 1.
STAND = 1

# Stand des Auftrags fuer copp_rechner.py (dessen STAND).
AUFTRAG_STAND = 1

# Loeser: Anzeige im Folgenfenster -> Kennung im Auftrag.
LOESER = ("TOPP3-SOCP", "TOPP3-LP", "COPP3-SOCP")
LOESER_KENNUNG = {"TOPP3-SOCP": "topp3_socp",
                  "TOPP3-LP": "topp3_lp",
                  "COPP3-SOCP": "copp3_socp"}
LOESER_STANDARD = "TOPP3-SOCP"

# Voreinstellungen im Folgenfenster. path_tolerance und resample_dt teilt
# COPP mit TOTG (dasselbe Feld, dieselbe Bedeutung).
STUETZABSTAND_STANDARD = 0.005      # rad je Stuetzstelle des Loesers
STUETZABSTAND_MIN = 1.0e-4
STUETZABSTAND_MAX = 0.5
STUETZSTELLEN_MIN = 51              # je Abschnitt
STUETZSTELLEN_MAX = 2001
ITERATIONEN = 3                     # Loesungen, jede um die vorige linearisiert
ENERGIE_STANDARD = 0.1              # Gewicht, nur COPP3 (wie im Beispiel der Crate)
RUCKVARIATION_STANDARD = 0.0        # Gewicht, nur COPP3
GEWICHT_MAX = 1000.0

# Rechner und Wrapper. Der Wrapper liegt fertig gebaut im Projekt;
# COPP_WRAPPER in der Umgebung geht vor.
HIER = os.path.dirname(os.path.abspath(__file__))
RECHNER = os.path.join(HIER, "copp_rechner.py")
WRAPPER_STANDARD = os.path.join(HIER, "copp_wrapper", "bin", "copp_wrapper")


def wrapper_pfad():
    return os.environ.get("COPP_WRAPPER") or WRAPPER_STANDARD


# So lange darf der Rechner brauchen. Kein MoveItPy; die Zeit geht in die
# Kegelprogramme (Clarabel): je Abschnitt bis zu ITERATIONEN Loesungen, und
# das in bis zu sechs Verfeinerungsrunden. Ein langer Abschnitt mit vielen
# Ecken braucht damit 10 bis 30 s; Abschnitte laufen parallel.
FRIST_S = 300.0

# Fuer continuous-Gelenke: JSON kennt kein unendlich (wie bei Intrinsic).
ENDLOS = 1.0e9


# ----------------------------------------------------------------------------
# Eingabe
# ----------------------------------------------------------------------------

def _zahl(roh, name, befunde):
    try:
        wert = float(roh)
    except (TypeError, ValueError):
        befunde.append(sequenz.Befund(
            sequenz.FEHLER, f"{name} {roh!r} ist keine Zahl"))
        return None
    if wert != wert or wert in (float("inf"), float("-inf")):
        befunde.append(sequenz.Befund(
            sequenz.FEHLER, f"{name} {roh!r} ist keine endliche Zahl"))
        return None
    return wert


def _umbenannt(befund):
    """Ein Befund aus totg_folge, mit COPP statt TOTG im Text.

    Die Regeln sind dieselben (Override, Genauhalt, Umkehr, zu dichte
    Punkte); nur was ausdruecklich MoveIt betrifft, faellt weg.
    """
    text = (befund.text
            .replace("; MoveIt warnt dabei selbst, dass die Toleranz nicht "
                     "richtig wirkt.", ".")
            .replace("Mit path_tolerance", "Ueberschliffen mit path_tolerance")
            .replace(" verschliffen: ", ": ")
            .replace("TOTG", "COPP"))
    return sequenz.Befund(befund.stufe, text, stelle=befund.stelle,
                          paar=befund.paar)


def pruefe_parameter(loeser, path_tolerance, resample_dt,
                     stuetzabstand=STUETZABSTAND_STANDARD,
                     energie=ENERGIE_STANDARD,
                     ruckvariation=RUCKVARIATION_STANDARD):
    """Befunde zu den Feldern im Folgenfenster. Nur Fehler."""
    befunde = [_umbenannt(b) for b in
               totg_folge.pruefe_parameter(path_tolerance, resample_dt)]
    if loeser not in LOESER:
        befunde.append(sequenz.Befund(
            sequenz.FEHLER,
            f"Loeser {loeser!r} unbekannt ({', '.join(LOESER)})"))
    abstand = _zahl(stuetzabstand, "stuetzabstand", befunde)
    if abstand is not None and not (
            STUETZABSTAND_MIN <= abstand <= STUETZABSTAND_MAX):
        befunde.append(sequenz.Befund(
            sequenz.FEHLER,
            f"stuetzabstand {abstand:g} rad liegt nicht in "
            f"[{STUETZABSTAND_MIN:g}, {STUETZABSTAND_MAX:g}]"))
    for name, roh in (("w_energie", energie), ("w_ruckvar", ruckvariation)):
        wert = _zahl(roh, name, befunde)
        if wert is not None and not 0.0 <= wert <= GEWICHT_MAX:
            befunde.append(sequenz.Befund(
                sequenz.FEHLER,
                f"{name} {wert:g} liegt nicht in [0, {GEWICHT_MAX:g}]"))
    return tuple(befunde)


def grenzen_aus_parametern(params, gelenke):
    """Achsgrenzen samt Ruck aus dem ros__parameters-Block von move_group.

    Positionen aus der URDF (continuous: +-ENDLOS), v, a und Ruck aus
    robot_description_planning/joint_limits -- dieselben Werte, mit denen
    move_group rechnet. v darf aus der URDF kommen (gemeldet), a und Ruck
    nicht: die URDF kennt sie nicht. Liefert (grenzen, hinweise), wirft
    ValueError, wenn eine Grenze fehlt.
    """
    urdf = ET.fromstring(params["robot_description"])
    planung = (params.get("robot_description_planning") or {}).get(
        "joint_limits") or {}
    gelenk_xml = {j.get("name"): j for j in urdf.findall("joint")}
    grenzen = {"min_position": [], "max_position": [], "max_velocity": [],
               "max_acceleration": [], "max_jerk": []}
    hinweise = []
    for name in gelenke:
        j = gelenk_xml.get(name)
        if j is None:
            raise ValueError(f"Gelenk {name} steht nicht in der URDF")
        art = j.get("type")
        limit = j.find("limit")
        if art == "continuous":
            unten, oben = -ENDLOS, ENDLOS
            hinweise.append(f"{name}: continuous, Positionsgrenze "
                            f"+-{ENDLOS:g}")
        else:
            if (limit is None or limit.get("lower") is None
                    or limit.get("upper") is None):
                raise ValueError(f"Gelenk {name} ({art}) ohne lower/upper")
            unten, oben = float(limit.get("lower")), float(limit.get("upper"))
        eintrag = planung.get(name) or {}
        if eintrag.get("has_velocity_limits") and "max_velocity" in eintrag:
            v = float(eintrag["max_velocity"])
        elif limit is not None and limit.get("velocity") is not None:
            v = float(limit.get("velocity"))
            hinweise.append(f"{name}: max_velocity aus der URDF")
        else:
            raise ValueError(f"Gelenk {name} ohne Geschwindigkeitsgrenze")
        if (eintrag.get("has_acceleration_limits")
                and "max_acceleration" in eintrag):
            a = float(eintrag["max_acceleration"])
        else:
            raise ValueError(
                f"Gelenk {name} ohne Beschleunigungsgrenze in "
                f"robot_description_planning -- TOPP3 und COPP3 brauchen sie")
        if eintrag.get("has_jerk_limits") and "max_jerk" in eintrag:
            r = float(eintrag["max_jerk"])
        else:
            raise ValueError(
                f"Gelenk {name} ohne Ruckgrenze in robot_description_planning "
                f"-- TOPP3 und COPP3 brauchen sie. Im Parameterfenster unter "
                f"Achsgrenzen 'jerk' eintragen und move_group neu starten.")
        for wert, art_name in ((v, "max_velocity"), (a, "max_acceleration"),
                               (r, "max_jerk")):
            if not wert > 0.0:
                raise ValueError(f"Gelenk {name}: {art_name} {wert:g} ist "
                                 f"nicht groesser null")
        grenzen["min_position"].append(unten)
        grenzen["max_position"].append(oben)
        grenzen["max_velocity"].append(v)
        grenzen["max_acceleration"].append(a)
        grenzen["max_jerk"].append(r)
    return grenzen, hinweise


def parameter_lesen(pfad):
    """Der erste ros__parameters-Block der YAML-Datei (wie Intrinsic)."""
    import yaml
    with open(pfad, encoding="utf-8") as datei:
        daten = yaml.safe_load(datei)
    for knoten in (daten or {}).values():
        if isinstance(knoten, dict) and isinstance(
                knoten.get("ros__parameters"), dict):
            return knoten["ros__parameters"]
    raise ValueError(f"{pfad}: kein ros__parameters-Block")


def grenzen_aus_datei(params_datei, gelenke):
    return grenzen_aus_parametern(parameter_lesen(params_datei), gelenke)


def anfrage(nutzlast, gelenke, drehend, params_datei,
            loeser=LOESER_STANDARD,
            path_tolerance=totg_folge.PATH_TOLERANCE_STANDARD,
            resample_dt=totg_folge.RESAMPLE_DT_STANDARD,
            stuetzabstand=STUETZABSTAND_STANDARD,
            energie=ENERGIE_STANDARD,
            ruckvariation=RUCKVARIATION_STANDARD,
            min_angle_change=totg_folge.MIN_ANGLE_CHANGE,
            wrapper=None, grenzen_lesen=None):
    """Auftrag fuer copp_rechner.py aus der Nutzlast der Folge.

    Dieselben Pruefungen und dieselbe Zerlegung wie totg_folge.anfrage --
    der Auftrag ist ein TOTG-Auftrag mit den Feldern fuer COPP dazu. So
    rechnen beide auf derselben Polylinie, und ein Vergleich misst das
    Verfahren und nicht die Eingabe. grenzen_lesen(params_datei, gelenke)
    -> (grenzen, hinweise) ist fuer Tests austauschbar.

    Liefert (auftrag, befunde). Traegt befunde einen Fehler, ist auftrag
    None.
    """
    befunde = list(pruefe_parameter(loeser, path_tolerance, resample_dt,
                                    stuetzabstand, energie, ruckvariation))
    if any(b.stufe == sequenz.FEHLER for b in befunde):
        return None, tuple(befunde)
    wrapper = wrapper or wrapper_pfad()
    if not (os.path.isfile(wrapper) and os.access(wrapper, os.X_OK)):
        befunde.append(sequenz.Befund(
            sequenz.FEHLER,
            f"copp_wrapper nicht ausfuehrbar: {wrapper}. Er liegt fertig "
            f"gebaut in copp_wrapper/bin/ (Ausfuehrrecht: chmod +x) oder "
            f"wird ueber COPP_WRAPPER gesetzt."))
        return None, tuple(befunde)

    totg, totg_befunde = totg_folge.anfrage(
        nutzlast, gelenke, drehend, params_datei,
        path_tolerance=float(path_tolerance),
        resample_dt=float(resample_dt),
        min_angle_change=min_angle_change)
    # Die Texte von TOTG passen fast: es wird nur der Name ersetzt. Das
    # Verwerfen zu dichter Punkte gilt hier genauso -- dieselbe Regel,
    # angewandt in copp_rechner statt in MoveIt.
    befunde.extend(_umbenannt(b) for b in totg_befunde)
    if totg is None:
        return None, tuple(befunde)

    lesen = grenzen_lesen or grenzen_aus_datei
    try:
        grenzen, grenz_hinweise = lesen(params_datei, totg["gelenke"])
    except (OSError, ValueError, KeyError, ET.ParseError) as fehler:
        befunde.append(sequenz.Befund(
            sequenz.FEHLER, f"Achsgrenzen nicht lesbar: {fehler}"))
        return None, tuple(befunde)
    for hinweis in grenz_hinweise:
        befunde.append(sequenz.Befund(sequenz.HINWEIS, hinweis))

    kennung = LOESER_KENNUNG[loeser]
    if kennung != "copp3_socp" and (float(energie) > 0.0
                                    or float(ruckvariation) > 0.0):
        befunde.append(sequenz.Befund(
            sequenz.HINWEIS,
            f"{loeser} ist zeitoptimal: w_energie und w_ruckvar wirken nur "
            f"bei COPP3-SOCP."))
    befunde.append(sequenz.Befund(
        sequenz.HINWEIS,
        "Ruckgrenzen aus der Parameterdatei, mit dem Beschleunigungs-"
        "Override skaliert: " + ", ".join(
            f"{name} {wert * totg['acceleration_scaling']:g}"
            for name, wert in zip(totg["gelenke"], grenzen["max_jerk"]))
        + " rad/s^3 bzw. m/s^3."))

    auftrag = dict(totg)
    auftrag.update({
        "stand": AUFTRAG_STAND,
        "verfahren": VERFAHREN_COPP,
        "wrapper": str(wrapper),
        "loeser": kennung,
        "jerk_scaling": float(totg["acceleration_scaling"]),
        "stuetzabstand_rad": float(stuetzabstand),
        "stuetzstellen_min": STUETZSTELLEN_MIN,
        "stuetzstellen_max": STUETZSTELLEN_MAX,
        "iterationen": ITERATIONEN,
        "ziele": {"zeit": 1.0, "energie": float(energie),
                  "ruckvariation": float(ruckvariation)},
        "grenzen": grenzen,
        "grenzen_hinweise": list(grenz_hinweise),
        # Der TOTG-Teil traegt seinen eigenen Stand; hier gilt der von COPP.
        "totg_stand": totg["stand"],
    })
    return auftrag, tuple(befunde)


def auftrag_text(auftrag):
    """Als JSON, wie totg_folge.auftrag_text."""
    return json.dumps(auftrag, indent=1, sort_keys=True) + "\n"


# ----------------------------------------------------------------------------
# Antwort
# ----------------------------------------------------------------------------

def antwort_lesen(text, gelenke):
    """Antwort von copp_rechner.py in die Form von _read_sequence.

    Das Grundgeruest ist dasselbe wie bei TOTG und wird mit
    totg_folge.antwort_lesen gelesen -- mit denselben Pruefungen. Dazu kommt
    der Block "copp" mit dem, was nur diese Rechnung liefert.
    """
    gelesen = totg_folge.antwort_lesen(text, gelenke)
    daten = json.loads(text)
    basis = gelesen.pop("totg")
    proben = daten.get("grenzpruefung") or {}
    stuetz = daten.get("grenzpruefung_stuetzstellen") or {}
    kennwerte = daten.get("kennwerte") or {}
    abschnitte = daten.get("abschnitte") or []
    vorgaben = daten.get("vorgaben") or {}
    gelesen["copp"] = dict(
        basis,
        loeser=str(daten.get("loeser", "")),
        loeser_anzeige=str(daten.get("loeser_anzeige", "")),
        copp_version=str(daten.get("copp_version", "")),
        wrapper_stand=daten.get("stand"),
        rechner_stand=daten.get("rechner_stand"),
        rechner=str(daten.get("rechner", "")),
        v_faktor_max=proben.get("v_faktor_max"),
        a_faktor_max=proben.get("a_faktor_max"),
        j_faktor_max=proben.get("j_faktor_max"),
        grenzen_eingehalten=proben.get("eingehalten"),
        v_faktor_max_stuetzstellen=stuetz.get("v_faktor_max"),
        a_faktor_max_stuetzstellen=stuetz.get("a_faktor_max"),
        j_faktor_max_stuetzstellen=stuetz.get("j_faktor_max"),
        grenzen_stuetzstellen_eingehalten=stuetz.get("eingehalten"),
        position_verletzungen=daten.get("position_verletzungen"),
        stuetzstellen=[a.get("stuetzstellen") for a in abschnitte],
        iterationen=[len(a.get("iterationen") or ()) for a in abschnitte],
        # Verfeinerungsrunden je Abschnitt (0: das Startgitter genuegte) und
        # die groesste Ueberschreitung, die zwischen den Stuetzstellen blieb.
        verfeinerung_runden=[max(0, len(a.get("verfeinerung") or ()) - 1)
                             for a in abschnitte],
        ueberschreitung_zwischen=max(
            [float(a.get("ueberschreitung_zwischen_stuetzstellen") or 0.0)
             for a in abschnitte] or [0.0]),
        ecken=[e for a in abschnitte for e in a.get("ecken") or ()],
        energie_s=kennwerte.get("energie_s"),
        ruckvariation=kennwerte.get("ruckvariation"),
        zielwert=kennwerte.get("zielwert"),
        ohne_bewegung=[str(n) for n in daten.get("ohne_bewegung") or ()],
        verworfen_punkte=[str(n) for n in daten.get("verworfen_punkte") or ()],
        hinweise=[str(h) for h in daten.get("hinweise") or ()],
        vorgaben=vorgaben,
        beschleunigungen=daten.get("beschleunigungen") or [],
        rucke=daten.get("rucke") or [],
    )
    return gelesen


# ----------------------------------------------------------------------------
# CSV
# ----------------------------------------------------------------------------

# Schluessel aus herkunft, die zusaetzlich zu totg_folge.zusatzzeilen als
# Kommentarzeilen in die CSV gehen.
ZUSATZ_SCHLUESSEL = (
    "loeser", "copp_version", "wrapper_stand", "stuetzabstand_rad",
    "stuetzstellen", "iterationen", "verfeinerung_runden",
    "ueberschreitung_zwischen", "w_zeit", "w_energie", "w_ruckvar",
    "jerk_scaling", "max_jerk", "v_faktor_max", "a_faktor_max",
    "j_faktor_max", "grenzen_eingehalten", "v_faktor_max_stuetzstellen",
    "a_faktor_max_stuetzstellen", "j_faktor_max_stuetzstellen",
    "grenzen_stuetzstellen_eingehalten", "energie_s", "ruckvariation",
    "zielwert", "ruck_begrenzt", "bahnform", "robotermodell", "kollision")


def zusatzzeilen(herkunft):
    """Kommentarzeilen fuer die CSV: die von TOTG und die von COPP."""
    zeilen = totg_folge.zusatzzeilen(herkunft)
    for schluessel in ZUSATZ_SCHLUESSEL:
        if schluessel in herkunft and herkunft[schluessel] is not None:
            wert = herkunft[schluessel]
            if isinstance(wert, float):
                text = repr(wert)
            elif isinstance(wert, (list, tuple)):
                text = ",".join(repr(w) if isinstance(w, float) else str(w)
                                for w in wert)
            else:
                text = str(wert)
            zeilen.append(["#" + schluessel, text])
    for hinweis in herkunft.get("copp_hinweise", ()):
        zeilen.append(["#copp_hinweis", str(hinweis)])
    return zeilen


def herkunft_ergaenzen(herkunft, auftrag, ergebnis):
    """Die COPP-Schluessel fuer herkunft aus Auftrag und gelesener Antwort.

    Gemeinsam fuer die Oberflaeche (_seq_herkunft_bauen) und copp_bahn.py,
    damit beide dieselben Zeilen in die CSV schreiben.
    """
    copp = ergebnis.get("copp") or {}
    for schluessel in ("path_tolerance", "resample_dt", "min_angle_change",
                       "stuetzabstand_rad", "jerk_scaling"):
        if schluessel in auftrag:
            herkunft[schluessel] = float(auftrag[schluessel])
    herkunft["loeser"] = copp.get("loeser_anzeige") or auftrag.get("loeser")
    ziele = auftrag.get("ziele") or {}
    if auftrag.get("loeser") == "copp3_socp":
        herkunft["w_zeit"] = float(ziele.get("zeit", 1.0))
        herkunft["w_energie"] = float(ziele.get("energie", 0.0))
        herkunft["w_ruckvar"] = float(ziele.get("ruckvariation", 0.0))
    grenzen = auftrag.get("grenzen") or {}
    if grenzen.get("max_jerk"):
        herkunft["max_jerk"] = [float(x) for x in grenzen["max_jerk"]]
    for schluessel in ("copp_version", "wrapper_stand", "stuetzstellen",
                       "iterationen", "verfeinerung_runden",
                       "ueberschreitung_zwischen", "v_faktor_max",
                       "a_faktor_max",
                       "j_faktor_max", "grenzen_eingehalten",
                       "v_faktor_max_stuetzstellen",
                       "a_faktor_max_stuetzstellen",
                       "j_faktor_max_stuetzstellen",
                       "grenzen_stuetzstellen_eingehalten", "energie_s",
                       "ruckvariation", "zielwert", "endabweichung"):
        if copp.get(schluessel) is not None:
            herkunft[schluessel] = copp[schluessel]
    herkunft["copp_hinweise"] = list(copp.get("hinweise") or ())
    herkunft["ruck_begrenzt"] = True
    herkunft["bahnform"] = ("Geraden im Gelenkraum, Ueberschleifen mit "
                            "Bezier-Bogen 7. Grades (C3)")
    herkunft["robotermodell"] = "Punktmasse"
    herkunft["kollision"] = "nicht geprueft"
    namen = auftrag.get("namen") or []
    umkehr = [namen[i] for i in auftrag.get("umkehr", ())
              if 0 <= i < len(namen)]
    if umkehr:
        herkunft["umkehr"] = ",".join(umkehr)
    return herkunft
