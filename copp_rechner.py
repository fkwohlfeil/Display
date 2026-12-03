#!/usr/bin/env python3
"""TOPP3/COPP3 aus der Crate copp fuer eine Achszielfolge. Hilfsprozess der
Oberflaeche.

Aufruf:
    copp_rechner.py AUFTRAG.json ANTWORT.json
    copp_rechner.py --pruefen [WRAPPER]

Warum ein eigener Prozess

    Wie bei TOTG und Intrinsic laeuft die Rechnung neben der Oberflaeche,
    gestartet von totg_prozess.TotgProzess, abgefragt im Fusszeilentakt. Der
    Tk-Thread wartet auf nichts. Gerechnet wird im copp_wrapper (Rust, Crate
    copp 0.2.2); dieser Prozess baut dessen Auftrag, ruft ihn und bringt die
    Antwort in die Form von totg_rechner.

Was hier passiert

    Je Abschnitt (aus copp_folge.anfrage, dieselbe Zerlegung wie bei TOTG)
    werden die zu dichten Punkte verworfen -- nach derselben Regel wie in
    MoveIt (totg_folge.behaltene_punkte, min_angle_change). Ein Abschnitt,
    dessen Enden danach zusammenfallen, hat keine Bewegung und faellt weg;
    er steht mit 0 Punkten in "teilbahnen" und namentlich in
    "ohne_bewegung". Die Achsgrenzen stehen im Auftrag ("grenzen"); fehlen
    sie, werden sie aus der Parameterdatei gelesen (copp_folge).

Was nicht passiert

    Keine Rueckwaertskinematik (die Achsziele hat die Oberflaeche schon),
    kein MoveItPy, keine Kollisionspruefung. Nichts wird still geaendert:
    was der Wrapper meldet, steht ungekuerzt in "hinweise".

Die Antwort wird erst in eine Nebendatei geschrieben und dann umbenannt.
Eine halb geschriebene Antwort kann die Oberflaeche damit nicht lesen.
"""

import json
import math
import os
import subprocess
import sys
import tempfile
import time

import copp_folge
import totg_folge

# Stand des Rechners. Ein Auftrag mit hoeherem Stand wird abgelehnt.
STAND = 1

# Stand des Wrapper-Auftrags (dessen auftrag::STAND). Ein aelterer Wrapper
# lehnt ihn ab; --pruefen sagt es vorher.
WRAPPER_STAND = 1

# Laenger als die Frist der Oberflaeche wartet niemand; die bricht ohnehin
# die ganze Prozessgruppe ab. Fuer den Aufruf von Hand.
WRAPPER_FRIST_S = 600.0

# Zwei Punkte gelten als derselbe Ort (Euklid-Norm im Gelenkraum).
GLEICH = 1e-12


class CoppFehler(RuntimeError):
    pass


def schreibe_antwort(pfad, daten):
    """Atomar: Nebendatei, dann umbenennen (wie totg_rechner)."""
    ordner = os.path.dirname(os.path.abspath(pfad))
    griff, zwischen = tempfile.mkstemp(prefix=".antwort_", dir=ordner)
    with os.fdopen(griff, "w", encoding="utf-8") as datei:
        json.dump(daten, datei)
        datei.write("\n")
    os.replace(zwischen, pfad)


def _abstand(a, b):
    return math.sqrt(sum((float(x) - float(y)) ** 2 for x, y in zip(a, b)))


def wrapper_auftrag(auftrag):
    """Auftrag fuer copp_wrapper aus dem Auftrag der Oberflaeche.

    Liefert (wrapper_auftrag, karte) mit karte = {"abschnitte": [Index des
    Oberflaechen-Abschnitts je Wrapper-Abschnitt], "ohne_bewegung": [...],
    "verworfen": [...], "anzahl": Zahl der Oberflaechen-Abschnitte}.
    """
    gelenke = [str(g) for g in auftrag["gelenke"]]
    wegpunkte = [[float(w) for w in p] for p in auftrag["wegpunkte"]]
    namen = [str(n) for n in auftrag.get("namen")
             or [f"P{i}" for i in range(len(wegpunkte))]]
    if len(namen) != len(wegpunkte):
        raise CoppFehler("namen und wegpunkte sind verschieden lang")
    abschnitte = auftrag.get("abschnitte") or [[0, len(wegpunkte) - 1]]
    toleranz = float(auftrag["path_tolerance"])
    schwelle = float(auftrag.get("min_angle_change",
                                 totg_folge.MIN_ANGLE_CHANGE))

    w_punkte, w_namen, w_toleranz, w_abschnitte = [], [], [], []
    karte = {"abschnitte": [], "ohne_bewegung": [], "verworfen": [],
             "anzahl": len(abschnitte)}
    for nummer, (anfang, ende) in enumerate(abschnitte):
        anfang, ende = int(anfang), int(ende)
        stueck = wegpunkte[anfang:ende + 1]
        behalten = [anfang + i for i in
                    totg_folge.behaltene_punkte(stueck, schwelle)]
        if behalten[0] != anfang:
            # Faellt der letzte Punkt mit dem ersten zusammen, ersetzt
            # behaltene_punkte den ersten. Die Grenze bleibt die Grenze.
            behalten = [anfang] + behalten
        weg = [i for i in range(anfang, ende + 1) if i not in behalten]
        karte["verworfen"].extend(namen[i] for i in weg)
        if (len(behalten) < 2
                or _abstand(wegpunkte[anfang], wegpunkte[ende]) <= GLEICH
                and len(behalten) == 2):
            karte["ohne_bewegung"].append(f"{namen[anfang]} -> {namen[ende]}")
            continue
        if not w_punkte or _abstand(w_punkte[-1], wegpunkte[anfang]) > GLEICH:
            if w_punkte:
                # Ein uebersprungener Abschnitt ohne Bewegung lag dazwischen;
                # seine Enden fallen zusammen, also ist das derselbe Ort.
                raise CoppFehler(
                    f"Abschnitt {namen[anfang]} beginnt nicht, wo der vorige "
                    f"endet")
            w_punkte.append(wegpunkte[anfang])
            w_namen.append(namen[anfang])
            w_toleranz.append(0.0)
        start_index = len(w_punkte) - 1
        for i in behalten[1:]:
            w_punkte.append(wegpunkte[i])
            w_namen.append(namen[i])
            w_toleranz.append(toleranz)
        w_toleranz[-1] = 0.0                       # Abschnittsende: Halt
        w_abschnitte.append([start_index, len(w_punkte) - 1])
        karte["abschnitte"].append(nummer)
    if not w_abschnitte:
        raise CoppFehler("Keine Bewegung: alle Wegpunkte liegen innerhalb "
                         f"{schwelle:g} je Achse beim Start")

    grenzen = auftrag.get("grenzen")
    if not grenzen:
        if not auftrag.get("params_datei"):
            raise CoppFehler("Auftrag ohne grenzen und ohne params_datei")
        grenzen, _hinweise = copp_folge.grenzen_aus_datei(
            auftrag["params_datei"], gelenke)
    ziele = auftrag.get("ziele") or {}
    job = {
        "stand": WRAPPER_STAND,
        "loeser": str(auftrag.get("loeser") or "topp3_socp"),
        "gelenke": gelenke,
        "wegpunkte": w_punkte,
        "namen": w_namen,
        "abschnitte": w_abschnitte,
        "ueberschleifen_rad": w_toleranz,
        "grenzen": {schluessel: [float(x) for x in grenzen[schluessel]]
                    for schluessel in ("min_position", "max_position",
                                       "max_velocity", "max_acceleration",
                                       "max_jerk")},
        "velocity_scaling": float(auftrag["velocity_scaling"]),
        "acceleration_scaling": float(auftrag["acceleration_scaling"]),
        "jerk_scaling": float(auftrag.get("jerk_scaling",
                                          auftrag["acceleration_scaling"])),
        "resample_dt": float(auftrag["resample_dt"]),
        "stuetzstellen": {
            "abstand_rad": float(auftrag.get(
                "stuetzabstand_rad", copp_folge.STUETZABSTAND_STANDARD)),
            "min": int(auftrag.get("stuetzstellen_min",
                                   copp_folge.STUETZSTELLEN_MIN)),
            "max": int(auftrag.get("stuetzstellen_max",
                                   copp_folge.STUETZSTELLEN_MAX)),
        },
        "iterationen": int(auftrag.get("iterationen", copp_folge.ITERATIONEN)),
        "ziele": {"zeit": float(ziele.get("zeit", 1.0)),
                  "energie": float(ziele.get("energie", 0.0)),
                  "ruckvariation": float(ziele.get("ruckvariation", 0.0))},
        "roh_ausgeben": bool(auftrag.get("roh_ausgeben", False)),
    }
    if auftrag.get("verfeinerung"):
        job["verfeinerung"] = dict(auftrag["verfeinerung"])
    return job, karte


def wrapper_rufen(wrapper, job, ordner, frist=WRAPPER_FRIST_S):
    """copp_wrapper mit job aufrufen. Liefert die gelesene Antwort."""
    pfad_auftrag = os.path.join(ordner, "wrapper_auftrag.json")
    pfad_antwort = os.path.join(ordner, "wrapper_antwort.json")
    with open(pfad_auftrag, "w", encoding="utf-8") as datei:
        json.dump(job, datei)
        datei.write("\n")
    try:
        lauf = subprocess.run([wrapper, pfad_auftrag, pfad_antwort],
                              capture_output=True, text=True, timeout=frist)
    except subprocess.TimeoutExpired:
        raise CoppFehler(f"copp_wrapper antwortet nach {frist:g} s nicht")
    except OSError as fehler:
        raise CoppFehler(f"copp_wrapper nicht startbar: {wrapper}: {fehler}")
    try:
        with open(pfad_antwort, encoding="utf-8") as datei:
            antwort = json.load(datei)
    except (OSError, ValueError) as fehler:
        raise CoppFehler(
            f"copp_wrapper ohne lesbare Antwort, Code {lauf.returncode}: "
            f"{fehler}. Ausgabe: {(lauf.stderr or '')[-400:]}")
    if not antwort.get("ok"):
        raise CoppFehler(f"copp_wrapper: {antwort.get('fehler') or 'ohne Angabe gescheitert'}")
    return antwort


def rechne(auftrag, arbeitsordner):
    """Den Auftrag der Oberflaeche rechnen. Liefert die Antwort (dict)."""
    beginn = time.monotonic()
    stand = int(auftrag.get("stand", 1))
    if auftrag.get("verfahren") != copp_folge.VERFAHREN_COPP:
        raise CoppFehler("Kein COPP-Auftrag (verfahren fehlt oder ist "
                         "anders). Einen TOTG-Auftrag wandelt copp_bahn.py um.")
    if stand > STAND:
        raise CoppFehler(f"Auftrag hat Stand {stand}, copp_rechner.py kennt "
                         f"nur {STAND}")
    for schluessel in ("gelenke", "wegpunkte", "velocity_scaling",
                       "acceleration_scaling", "resample_dt",
                       "path_tolerance"):
        if schluessel not in auftrag:
            raise CoppFehler(f"Auftrag ohne {schluessel}")
    wrapper = auftrag.get("wrapper") or copp_folge.wrapper_pfad()
    if not (os.path.isfile(wrapper) and os.access(wrapper, os.X_OK)):
        raise CoppFehler(f"copp_wrapper nicht ausfuehrbar: {wrapper}")

    job, karte = wrapper_auftrag(auftrag)
    ordner = tempfile.mkdtemp(prefix="copp_lauf_", dir=arbeitsordner)
    antwort = wrapper_rufen(wrapper, job, ordner,
                            float(auftrag.get("wrapper_frist_s",
                                              WRAPPER_FRIST_S)))

    # teilbahnen je Abschnitt der Oberflaeche, 0 fuer die ohne Bewegung.
    teilbahnen = [0] * karte["anzahl"]
    for zahl, nummer in zip(antwort.get("teilbahnen") or [],
                            karte["abschnitte"]):
        teilbahnen[nummer] = int(zahl)
    hinweise = list(antwort.get("hinweise") or [])
    if karte["ohne_bewegung"]:
        hinweise.append("Abschnitt(e) ohne Bewegung: "
                        + ", ".join(karte["ohne_bewegung"]))
    antwort.update({
        "gelenke": [str(g) for g in auftrag["gelenke"]],
        "teilbahnen": teilbahnen,
        "teilbahnen_wrapper": antwort.get("teilbahnen") or [],
        "eingang": len(auftrag["wegpunkte"]),
        "start_s": 0.0,
        "rechner": "copp_rechner",
        "rechner_stand": STAND,
        "wrapper_pfad": wrapper,
        "wrapper_rechenzeit_s": antwort.get("rechenzeit_s"),
        "rechenzeit_s": time.monotonic() - beginn,
        "ohne_bewegung": karte["ohne_bewegung"],
        "verworfen_punkte": karte["verworfen"],
        "hinweise": hinweise,
        "arbeitsordner_wrapper": ordner,
    })
    # Die Kennung des Wrappers nicht mit der des Rechners verwechseln.
    antwort["stand"] = antwort.get("stand")
    return antwort


def pruefen(wrapper=None):
    """Was der Rechner braucht: Wrapper (Stand) und, fuer Auftraege ohne
    Grenzen, PyYAML. Gibt 0 zurueck, wenn alles da ist."""
    print(f"copp_rechner Stand {STAND}")
    code = 0
    try:
        import yaml  # noqa: F401
        print("PyYAML ok")
    except ImportError:
        print("PyYAML fehlt: Auftraege ohne 'grenzen' sind nicht rechenbar")
    wrapper = wrapper or copp_folge.wrapper_pfad()
    if not os.path.isfile(wrapper):
        print(f"Wrapper fehlt: {wrapper}")
        return 1
    if not os.access(wrapper, os.X_OK):
        print(f"Wrapper nicht ausfuehrbar: {wrapper} (chmod +x)")
        return 1
    try:
        lauf = subprocess.run([wrapper, "--pruefen"], capture_output=True,
                              text=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired) as fehler:
        print(f"Wrapper nicht startbar: {fehler}")
        return 1
    print(lauf.stdout.rstrip())
    if lauf.returncode != 0:
        if lauf.stderr:
            print(lauf.stderr.rstrip())
        return 1
    try:
        stand = int(lauf.stdout.split("Stand")[1].split(",")[0])
    except (IndexError, ValueError):
        stand = 0
    if stand < WRAPPER_STAND:
        print(f"Wrapper hat Stand {stand}, noetig ist {WRAPPER_STAND}. "
              f"Neu bauen.")
        return 1
    return code


def main(argv):
    if len(argv) >= 2 and argv[1] == "--pruefen":
        return pruefen(argv[2] if len(argv) > 2 else None)
    if len(argv) != 3:
        print(__doc__)
        return 2
    _, pfad_auftrag, pfad_antwort = argv
    try:
        with open(pfad_auftrag, encoding="utf-8") as datei:
            auftrag = json.load(datei)
        daten = rechne(auftrag,
                       os.path.dirname(os.path.abspath(pfad_antwort)))
        daten["ok"] = True
    except Exception as fehler:                       # alles in die Antwort
        import traceback
        traceback.print_exc()
        daten = {"ok": False,
                 "fehler": f"{type(fehler).__name__}: {fehler}"}
    schreibe_antwort(pfad_antwort, daten)
    sys.stdout.flush()
    sys.stderr.flush()
    return 0 if daten.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
