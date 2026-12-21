"""roboter_freigabe -- Betriebsart Echter Roboter: was frei ist, was gesperrt.

Seit 2.6. Die Sperrlogik des Fensters 'Echter Roboter'. Kein Tkinter, kein
ROS -- test_roboter_freigabe.py laeuft ohne Bildschirm und ohne gesourctes
Environment. Die Handlungen hier schalten nur den Zustand weiter; was
wirklich geschieht (Treiber starten, Ist-Stand pruefen, Ziel senden), tut
urdf_gui.py mit roboter_verbindung.py -- und ruft diese Klasse, erst wenn es
gelang. Welches Bedienelement daraus frei oder gesperrt (ausgegraut) ist,
steht allein hier.

Ablauf im Modus Echter Roboter, jede Stufe gibt erst die naechste frei:

    Verbinden -> 1 Startzustand pruefen -> 2 Vorschau in RViz
              -> 3 Bestaetigen -> 4 Fahren -> STOPP

Verbinden dauert: der Treiber faehrt hoch, die Steuerung meldet sich. In
dieser Zeit ist der Zustand 'verbindet'; aus ihm geht es zu 'verbunden'
(verbinden) oder zurueck (trennen, wenn es scheitert oder abgebrochen wird).

Was eine Stufe zuruecksetzt:

    - STOPP und Trennen setzen 1 bis 3 zurueck: der Roboter steht danach
      woanders, der Startzustand ist neu zu pruefen.
    - Ein geaenderter Auftrag (andere Bahn, andere Starttoleranz) setzt
      1 bis 3 ebenso zurueck: geprueft und gezeigt wurde der alte.
    - Reisst die Verbindung ab (verbindung_verloren), ist alles zurueck.

Gesperrt bleibt ausserdem:

    - Die Betriebsart, solange verbunden wird oder verbunden ist. Wer
      wechseln will, trennt zuerst -- ein Wechsel mitten in der Verbindung
      liesse offen, wer die Achsen gerade fuehrt.
    - Adressen, Aktion und Ist-Thema, solange verbunden wird oder verbunden
      ist. Sie legen fest, mit wem gesprochen wird.
    - Das Umschalten der Controller, solange der Roboter faehrt.
    - Fahren, solange im Hauptfenster STOP gedrueckt ist oder dort selbst
      eine Fahrt laeuft (extern_grund).
    - Waehrend der Fahrt alles ausser STOPP.

Im Modus Echter Roboter gesperrt sind die Wege, auf denen die Oberflaeche
die Achsen selbst stellt: eigene TF-Ausgabe, Abspielen ueber /joint_states,
Schieberegler. Das Fenster zeigt das an (SIM_WEGE), und urdf_gui.py setzt es
durch: es haelt die TF-Ausgabe an und sperrt die Sollwertfelder. Zwei
Sender auf /joint_states -- die GUI und der Treiber -- waeren genau das, was
den Ist-Stand verfaelscht.
"""

# Muss zu MODUL_STAENDE in urdf_gui.py passen.
# 2: Zustand 'verbindet', verbindung_beginnen/verbindung_verloren, Element
#    'controller'; die Handlungen wirken jetzt (vorher Entwurf).
STAND = 2

MODUS_SIM = "sim"
MODUS_ECHT = "echt"
MODI = ((MODUS_SIM, "Simulation"), (MODUS_ECHT, "Echter Roboter"))

# Der UR-Treiber (ur_robot_driver) faehrt ueber den skalierten Controller:
# er haelt die Bahn auch dann zeitlich richtig, wenn am Teach Pendant der
# Speed-Slider unter 100 % steht. Der zweite Name ist der Standard aus
# bahn_uebergabe (ros2_control ohne Skalierung, z. B. Mock-Hardware).
AKTION_ECHT = "/scaled_joint_trajectory_controller/follow_joint_trajectory"
AKTIONEN = (AKTION_ECHT,
            "/joint_trajectory_controller/follow_joint_trajectory")
IST_THEMA = "/joint_states"

# Groesste erlaubte Abweichung je Achse zwischen Ist-Stand und erstem
# Bahnpunkt. Darueber lehnt der Controller ab oder der Roboter ruckt an.
START_TOL_RAD = 0.01

BAHNQUELLEN = ("Zuletzt geplante Folge", "CSV aus TCP_Fahrten")

# Die vier Stufen des Auftrags: Schluessel, Beschriftung.
SCHRITTE = (("pruefen", "Startzustand pruefen"),
            ("vorschau", "Vorschau in RViz"),
            ("bestaetigen", "Bestaetigen"),
            ("fahren", "Fahren"))

# Wege der Simulation, die im Modus Echter Roboter gesperrt sind:
# Schluessel, Beschriftung, Text frei, Text gesperrt.
SIM_WEGE = (("tf", "Eigene TF-Ausgabe der GUI", "aktiv", "aus"),
            ("abspielen", "Folge fahren ueber /joint_states", "frei",
             "gesperrt"),
            ("schieber", "Schieberegler stellen die Achsen", "frei",
             "zeigen Ist-Werte"))

# Alle Bedienelemente, die freigaben() kennt.
ELEMENTE = ("modus", "verbinden", "trennen", "verbindung", "auftrag",
            "pruefen", "vorschau", "bestaetigen", "fahren", "stopp",
            "aufzeichnen", "export", "ist_werte", "controller")


class Freigabe:
    """Zustand der Betriebsart und die Freigaben, die daraus folgen.

    Jede Handlung liefert True, wenn sie angenommen wurde, sonst False und
    aendert nichts. Die Oberflaeche ruft sie nur bei freier Taste; die
    Pruefung hier ist die zweite Sicherung, nicht die erste.
    """

    def __init__(self):
        self.modus = MODUS_SIM
        self.verbindet = False              # Verbindung wird aufgebaut
        self.verbunden = False
        self.geprueft = False
        self.vorschau = False
        self.bestaetigt = False
        self.faehrt = False
        self.aufzeichnen = True
        self.aufzeichnung = False           # eine Soll-Ist-Aufzeichnung liegt vor

    # -- Abfragen -----------------------------------------------------------

    @property
    def echt(self):
        return self.modus == MODUS_ECHT

    def erledigt(self, schritt):
        """Ob eine Stufe des Auftrags erledigt ist ("fahren": laeuft)."""
        return {"pruefen": self.geprueft, "vorschau": self.vorschau,
                "bestaetigen": self.bestaetigt,
                "fahren": self.faehrt}[schritt]

    def freigaben(self, extern_grund=None):
        """{element: bool} fuer alle ELEMENTE.

        extern_grund: Text, wenn das Hauptfenster das Fahren verbietet
        (STOP gedrueckt, eigene Fahrt laeuft), sonst None.
        """
        ruhig = not self.faehrt
        offen = not self.verbunden and not self.verbindet
        return {
            "modus": offen and ruhig,
            "verbinden": self.echt and offen,
            "trennen": (self.verbunden or self.verbindet) and ruhig,
            "verbindung": self.echt and offen,
            "auftrag": self.echt and ruhig,
            "pruefen": self.verbunden and ruhig,
            "vorschau": self.verbunden and self.geprueft and ruhig,
            "bestaetigen": self.verbunden and self.vorschau and ruhig,
            "fahren": (self.verbunden and self.bestaetigt and ruhig
                       and extern_grund is None),
            "stopp": self.faehrt,
            "aufzeichnen": self.echt and ruhig,
            "export": self.aufzeichnung and ruhig,
            "ist_werte": self.verbunden,
            "controller": self.verbunden and ruhig,
        }

    def sim_weg_frei(self, _weg):
        """Ob ein Weg aus SIM_WEGE frei ist. Heute fuer alle gleich."""
        return not self.echt

    def zustand_text(self):
        if not self.echt:
            return "Simulation -- die GUI stellt die Achsen selbst"
        if self.verbindet:
            return "Echter Roboter -- verbindet ..."
        if not self.verbunden:
            return "Echter Roboter -- nicht verbunden"
        if self.faehrt:
            return "Echter Roboter -- FAEHRT"
        return "Echter Roboter -- verbunden, steht"

    def hinweis(self, extern_grund=None):
        """Was als Naechstes zu tun ist, oder warum es nicht weitergeht."""
        if not self.echt:
            return ("Betriebsart 'Echter Roboter' waehlen, um einen "
                    "Auftrag vorzubereiten.")
        if self.verbindet:
            return ("Die Verbindung wird aufgebaut (Adressen, Treiber, "
                    "Controller). Trennen bricht ab.")
        if not self.verbunden:
            return ("Roboter-IP eintragen, Aktion und Ist-Thema pruefen, "
                    "dann verbinden.")
        if self.faehrt:
            return "Der Roboter faehrt. Frei ist nur STOPP."
        if not self.geprueft:
            return ("1: Ist-Stand gegen den ersten Bahnpunkt pruefen "
                    "(Starttoleranz).")
        if not self.vorschau:
            return "2: Bahn als Geist in RViz ansehen (DisplayTrajectory)."
        if not self.bestaetigt:
            return ("3: Bestaetigen -- Arbeitsraum frei, Not-Halt in "
                    "Reichweite, Speed-Slider niedrig.")
        if extern_grund is not None:
            return f"Fahren gesperrt: {extern_grund}."
        return "4: Fahren ist frei."

    # -- Handlungen ---------------------------------------------------------

    def _auftrag_zuruecksetzen(self):
        self.geprueft = self.vorschau = self.bestaetigt = False

    def modus_setzen(self, modus):
        if modus not in (MODUS_SIM, MODUS_ECHT):
            return False
        if not self.freigaben()["modus"]:
            return False
        self.modus = modus
        return True

    def verbindung_beginnen(self):
        """Der Aufbau startet: Treiber, Aktion, Ist-Werte, Controller."""
        if not self.freigaben()["verbinden"]:
            return False
        self.verbindet = True
        self._auftrag_zuruecksetzen()
        return True

    def verbinden(self):
        """Die Verbindung steht. Auch ohne vorheriges verbindung_beginnen."""
        if not (self.verbindet or self.freigaben()["verbinden"]):
            return False
        self.verbindet = False
        self.verbunden = True
        self._auftrag_zuruecksetzen()
        return True

    def trennen(self):
        """Trennen -- oder den Aufbau abbrechen bzw. nach einem Fehler
        zuruecknehmen."""
        if not self.freigaben()["trennen"]:
            return False
        self.verbunden = False
        self.verbindet = False
        self._auftrag_zuruecksetzen()
        return True

    def verbindung_verloren(self):
        """Der Roboter schweigt oder der Treiber ist weg. Gilt auch
        waehrend der Fahrt: sie ist dann zu Ende, ob der Roboter es meldet
        oder nicht."""
        if not (self.verbunden or self.verbindet):
            return False
        if self.faehrt and self.aufzeichnen:
            self.aufzeichnung = True
        self.faehrt = False
        self.verbunden = False
        self.verbindet = False
        self._auftrag_zuruecksetzen()
        return True

    def auftrag_geaendert(self):
        """Andere Bahn oder Starttoleranz: Pruefung und Vorschau gelten
        nicht mehr."""
        if not self.freigaben()["auftrag"]:
            return False
        self._auftrag_zuruecksetzen()
        return True

    def pruefen(self):
        if not self.freigaben()["pruefen"]:
            return False
        self.geprueft = True
        return True

    def vorschau_zeigen(self):
        if not self.freigaben()["vorschau"]:
            return False
        self.vorschau = True
        return True

    def bestaetigen(self):
        if not self.freigaben()["bestaetigen"]:
            return False
        self.bestaetigt = True
        return True

    def fahren(self, extern_grund=None):
        if not self.freigaben(extern_grund)["fahren"]:
            return False
        self.faehrt = True
        return True

    def stoppen(self):
        """STOPP -- und das Ende der Fahrt, wenn der Roboter sein Ergebnis
        meldet: in beiden Faellen steht der Roboter danach woanders."""
        if not self.freigaben()["stopp"]:
            return False
        self.faehrt = False
        self._auftrag_zuruecksetzen()
        if self.aufzeichnen:
            self.aufzeichnung = True
        return True

    def aufzeichnen_setzen(self, an):
        if not self.freigaben()["aufzeichnen"]:
            return False
        self.aufzeichnen = bool(an)
        return True
