//! Rechnung: Abschnitt fuer Abschnitt Pfad, Loeser, Zeitgesetz, Abtastung
//! und Grenzpruefung; danach Verkettung zur Antwort.

use crate::COPP_VERSION;
use crate::auftrag::{Auftrag, Loeser, STAND};
use crate::bahn::Bahn;
use crate::zeitgesetz::Zeitgesetz;
use copp::diag::CoppError;
use copp::robot::Robot;
use copp::solver::copp3_socp::{Copp3ProblemBuilder, CoppObjective, copp3_socp};
use copp::solver::topp2_ra::{ReachSet2OptionsBuilder, Topp2ProblemBuilder, topp2_ra};
use copp::solver::topp3_lp::{force_positive_a, topp3_lp};
use copp::solver::topp3_socp::{
    ClarabelOptions, ClarabelOptionsBuilder, Topp3ProblemBuilder, Topp3Profile, topp3_socp,
};
use nalgebra::DMatrix;
use rayon::prelude::*;
use serde_json::{Value, json};
use std::time::Instant;

/// Relative Toleranz der Grenzpruefung gegen reine Rundungsmeldungen, wie
/// kPruefToleranz im intrinsic_toppra_wrapper. Alles darueber zaehlt.
pub const PRUEF_TOLERANZ: f64 = 1e-9;

/// Ab diesem Anteil ueber der Grenze steht eine Zeile in "hinweise".
pub const HINWEIS_SCHWELLE: f64 = 1e-6;

/// Obergrenze der Stillstandsintervalle an Anfang und Ende (Crate-Standard).
pub const STILLSTAND_MAX: usize = 1;

/// Untergrenze fuer 1/sqrt(a) bei der Linearisierung (Crate-Standard).
pub const A_LIN_UNTERGRENZE: f64 = 1e-10;

/// Ein abgetasteter Punkt: Zeit, Lage, Geschwindigkeit, Beschleunigung, Ruck.
pub struct Punkt {
    pub t: f64,
    pub q: Vec<f64>,
    pub v: Vec<f64>,
    pub a: Vec<f64>,
    pub j: Vec<f64>,
}

/// Wirksame Grenzen je Achse (nach den Overrides).
pub struct Grenzwerte {
    pub v: Vec<f64>,
    pub a: Vec<f64>,
    pub j: Vec<f64>,
}

/// Hoechste Auslastung je Achse und Zahl der Verletzungen.
#[derive(Clone)]
pub struct Pruefung {
    pub punkte: usize,
    pub v: Vec<f64>,
    pub a: Vec<f64>,
    pub j: Vec<f64>,
    pub v_verletzungen: usize,
    pub a_verletzungen: usize,
    pub j_verletzungen: usize,
}

impl Pruefung {
    fn neu(dim: usize) -> Pruefung {
        Pruefung {
            punkte: 0,
            v: vec![0.0; dim],
            a: vec![0.0; dim],
            j: vec![0.0; dim],
            v_verletzungen: 0,
            a_verletzungen: 0,
            j_verletzungen: 0,
        }
    }

    fn nimm(&mut self, p: &Punkt, g: &Grenzwerte) {
        self.punkte += 1;
        let (mut fv, mut fa, mut fj) = (0.0f64, 0.0f64, 0.0f64);
        for i in 0..self.v.len() {
            let (rv, ra, rj) = (p.v[i].abs() / g.v[i], p.a[i].abs() / g.a[i], p.j[i].abs() / g.j[i]);
            self.v[i] = self.v[i].max(rv);
            self.a[i] = self.a[i].max(ra);
            self.j[i] = self.j[i].max(rj);
            fv = fv.max(rv);
            fa = fa.max(ra);
            fj = fj.max(rj);
        }
        self.v_verletzungen += (fv > 1.0 + PRUEF_TOLERANZ) as usize;
        self.a_verletzungen += (fa > 1.0 + PRUEF_TOLERANZ) as usize;
        self.j_verletzungen += (fj > 1.0 + PRUEF_TOLERANZ) as usize;
    }

    fn vereinen(&mut self, o: &Pruefung) {
        self.punkte += o.punkte;
        for i in 0..self.v.len() {
            self.v[i] = self.v[i].max(o.v[i]);
            self.a[i] = self.a[i].max(o.a[i]);
            self.j[i] = self.j[i].max(o.j[i]);
        }
        self.v_verletzungen += o.v_verletzungen;
        self.a_verletzungen += o.a_verletzungen;
        self.j_verletzungen += o.j_verletzungen;
    }

    fn eingehalten(&self) -> bool {
        self.v_verletzungen == 0 && self.a_verletzungen == 0 && self.j_verletzungen == 0
    }

    fn als_json(&self) -> Value {
        let groesste = |x: &Vec<f64>| x.iter().cloned().fold(0.0f64, f64::max);
        json!({
            "punkte": self.punkte,
            "v_faktor_max": groesste(&self.v),
            "a_faktor_max": groesste(&self.a),
            "j_faktor_max": groesste(&self.j),
            "v_faktor_je_achse": self.v,
            "a_faktor_je_achse": self.a,
            "j_faktor_je_achse": self.j,
            "v_verletzungen": self.v_verletzungen,
            "a_verletzungen": self.a_verletzungen,
            "j_verletzungen": self.j_verletzungen,
            "eingehalten": self.eingehalten(),
        })
    }
}

/// Ergebnis eines Abschnitts, Zeiten ab 0.
pub struct Abschnitt {
    pub punkte: Vec<Punkt>,
    pub dauer: f64,
    pub info: Value,
    pub hinweise: Vec<String>,
    pub proben: Pruefung,
    pub stuetzstellen: Pruefung,
}

fn negiert(x: &[f64]) -> Vec<f64> {
    x.iter().map(|v| -v).collect()
}

fn clarabel_optionen(auftrag: &Auftrag) -> Result<ClarabelOptions, String> {
    let bauer = if auftrag.clarabel_max_iter.is_some() || auftrag.clarabel_zeitgrenze_s.is_some() {
        let mut e = clarabel::solver::DefaultSettings::<f64> {
            verbose: false,
            // wie default_clarabel_settings() der Crate
            equilibrate_max_iter: 20,
            ..Default::default()
        };
        if let Some(m) = auftrag.clarabel_max_iter {
            e.max_iter = m;
        }
        if let Some(z) = auftrag.clarabel_zeitgrenze_s {
            e.time_limit = z;
        }
        ClarabelOptionsBuilder::with_clarabel_setting(e)
    } else {
        ClarabelOptionsBuilder::new()
    };
    // [COPP] AlmostSolved gilt als geloest -- Standard der Crate seit 0.2.0.
    bauer
        .allow_almost_solved(true)
        .build()
        .map_err(|e| format!("Clarabel-Optionen: {e}"))
}

/// Punkt aus Bahnparameter und seinen Zeitableitungen (Kettenregel).
fn punkt_aus(bahn: &Bahn, t: f64, zustand: (f64, f64, f64, f64), w: &mut [Vec<f64>; 4]) -> Punkt {
    let (s, sd, sdd, sddd) = zustand;
    let [q, dq, ddq, dddq] = w;
    bahn.werte(s, q, dq, ddq, dddq);
    let n = bahn.dim;
    let mut p = Punkt { t, q: q.clone(), v: vec![0.0; n], a: vec![0.0; n], j: vec![0.0; n] };
    for i in 0..n {
        p.v[i] = dq[i] * sd;
        p.a[i] = ddq[i] * sd * sd + dq[i] * sdd;
        p.j[i] = dddq[i] * sd * sd * sd + 3.0 * ddq[i] * sd * sdd + dq[i] * sddd;
    }
    p
}

/// Punkt zur Zeit t.
fn punkt(bahn: &Bahn, zg: &Zeitgesetz, t: f64, w: &mut [Vec<f64>; 4]) -> Punkt {
    punkt_aus(bahn, t, zg.zustand(t), w)
}

/// Anteile der Intervalldauer, an denen zwischen den Stuetzstellen geprueft
/// wird. 1.0 ist der linke Grenzwert an der naechsten Stuetzstelle. Acht
/// statt vier: der Ruck verlaeuft im Intervall nicht monoton.
const PRUEF_ANTEILE: [f64; 8] = [0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0];

/// Liegt eine Loesung irgendwo ueber diesem Vielfachen einer Grenze, ist sie
/// keine Bahn, sondern ein numerischer Zusammenbruch (gesehen bei TOPP3-LP
/// nahe dem Stillstand). Sie gilt dann als gescheitert.
const PLAUSIBEL_MAX: f64 = 100.0;

/// Groesste Teilung eines Intervalls in einer Verfeinerungsrunde.
const TEILUNG_MAX: usize = 16;

/// Hoechstens so viele Iterationen in einer Verfeinerungsrunde: sie beginnt
/// beim Profil der vorigen Runde und steht meist nach der ersten.
const ITERATIONEN_VERFEINERT: usize = 2;

/// Startgitter [EIGEN]: gleichabstaendig (abstand_rad, begrenzt auf
/// [min, max]) und in jedem Bogen mindestens je_bogen Intervalle -- im Bogen
/// aendern sich d2q/ds2 und d3q/ds3, auf der Geraden nicht.
fn startgitter(bahn: &Bahn, auftrag: &Auftrag, wo: &str, hinweise: &mut Vec<String>) -> Vec<f64> {
    let wunsch = (bahn.laenge / auftrag.stuetz_abstand).ceil() as usize + 1;
    let n = wunsch.clamp(auftrag.stuetz_min, auftrag.stuetz_max);
    if wunsch > auftrag.stuetz_max {
        hinweise.push(format!(
            "{wo}: {n} gleichabstaendige Stuetzstellen statt {wunsch} (Obergrenze), Abstand {:.4} statt {} rad",
            bahn.laenge / (n - 1) as f64,
            auftrag.stuetz_abstand
        ));
    }
    let abstand = bahn.laenge / (n - 1) as f64;
    let mut s: Vec<f64> = (0..n).map(|k| bahn.laenge * k as f64 / (n - 1) as f64).collect();
    if auftrag.stuetz_je_bogen > 0 {
        for (s0, laenge) in bahn.boegen() {
            let k = auftrag.stuetz_je_bogen;
            if laenge / (k as f64) < abstand {
                s.extend((0..=k).map(|i| s0 + laenge * i as f64 / k as f64));
            }
        }
    }
    gitter_ordnen(s, bahn.laenge)
}

/// Sortieren, auf [0, laenge] klemmen, zu dichte Stellen zusammenlegen.
fn gitter_ordnen(mut s: Vec<f64>, laenge: f64) -> Vec<f64> {
    for x in s.iter_mut() {
        *x = x.clamp(0.0, laenge);
    }
    s.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mindest = 1e-10 * laenge.max(1e-9);
    let mut aus: Vec<f64> = Vec::with_capacity(s.len());
    for x in s {
        if aus.last().is_none_or(|l| x - l > mindest) {
            aus.push(x);
        }
    }
    // Die Enden muessen exakt 0 und laenge sein.
    *aus.first_mut().unwrap() = 0.0;
    if (aus.last().unwrap() - laenge).abs() <= mindest {
        *aus.last_mut().unwrap() = laenge;
    } else {
        aus.push(laenge);
    }
    aus
}

/// Lineare Interpolation von (x, y) an der Stelle t, geklemmt.
fn linear(x: &[f64], y: &[f64], t: f64) -> f64 {
    if t <= x[0] {
        return y[0];
    }
    let n = x.len();
    if t >= x[n - 1] {
        return y[n - 1];
    }
    let i = match x.binary_search_by(|v| v.partial_cmp(&t).unwrap_or(std::cmp::Ordering::Less)) {
        Ok(i) => return y[i],
        Err(i) => i - 1,
    };
    let f = (t - x[i]) / (x[i + 1] - x[i]);
    y[i] + f * (y[i + 1] - y[i])
}

/// Ergebnis einer Loesung auf einem Gitter.
struct Loesung {
    profil: Topp3Profile,
    zg: Zeitgesetz,
    a_ra: Vec<f64>,
    rechenzeit_ra: f64,
    iterationen: Vec<Value>,
    hinweise: Vec<String>,
}

/// TOPP2-RA als Start, dann TOPP3/COPP3 bis zu `iterationen` mal, jede
/// Loesung um das a der vorigen linearisiert. Auf dem Gitter s.
fn loesen(
    auftrag: &Auftrag,
    bahn: &Bahn,
    s: &[f64],
    g: &Grenzwerte,
    optionen: &ClarabelOptions,
    wo: &str,
    vorige: Option<(&[f64], &[f64])>,
) -> Result<Loesung, String> {
    let dim = bahn.dim;
    let n = s.len();
    let mut q = DMatrix::<f64>::zeros(dim, n);
    let mut dq = q.clone();
    let mut ddq = q.clone();
    let mut dddq = q.clone();
    let mut w: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; dim]);
    for k in 0..n {
        let [a0, a1, a2, a3] = &mut w;
        bahn.werte(s[k], a0, a1, a2, a3);
        for j in 0..dim {
            q[(j, k)] = a0[j];
            dq[(j, k)] = a1[j];
            ddq[(j, k)] = a2[j];
            dddq[(j, k)] = a3[j];
        }
    }

    // [COPP] Nebenbedingungen: Achsgeschwindigkeit, -beschleunigung, -ruck.
    let mut robot = Robot::with_capacity(dim, n);
    let aufbau = (|| -> Result<(), CoppError> {
        robot
            .with_s(s)?
            .with_q(&q.as_view(), &dq.as_view(), &ddq.as_view(), Some(&dddq.as_view()), 0)?
            .with_axial_velocity((g.v.as_slice(), n), (negiert(&g.v).as_slice(), n), 0)?
            .with_axial_acceleration((g.a.as_slice(), n), (negiert(&g.a).as_slice(), n), 0)?
            .with_axial_jerk((g.j.as_slice(), n), (negiert(&g.j).as_slice(), n), 0)?;
        Ok(())
    })();
    aufbau.map_err(|e| format!("{wo}: Nebenbedingungen: {e}"))?;

    // [COPP] Startloesung TOPP2-RA (ohne Ruck) als Linearisierungspunkt und
    // als obere Schranke fuer a: mit Ruckgrenze kann a nirgends groesser sein.
    let t_ra = Instant::now();
    let a_ra = Topp2ProblemBuilder::new(&robot, (0, n - 1), (0.0, 0.0))
        .build()
        .and_then(|pr| {
            let o = ReachSet2OptionsBuilder::new().build()?;
            topp2_ra(&pr, &o)
        })
        .map_err(|e| format!("{wo}: TOPP2-RA (Startloesung) fand keine Loesung: {e}"))?;
    let rechenzeit_ra = t_ra.elapsed().as_secs_f64();
    robot
        .constraints
        .amax_substitute(&a_ra, 0)
        .map_err(|e| format!("{wo}: amax_substitute: {e}"))?;

    let norm: Vec<f64> = g.a.iter().map(|x| 1.0 / x).collect();
    let mut ziele = vec![CoppObjective::Time(auftrag.ziele.zeit)];
    if auftrag.ziele.energie > 0.0 {
        ziele.push(CoppObjective::ThermalEnergy(auftrag.ziele.energie, &norm));
    }
    if auftrag.ziele.ruckvariation > 0.0 {
        ziele.push(CoppObjective::TotalVariationTorque(auftrag.ziele.ruckvariation, &norm));
    }

    // [COPP] Folge von Loesungen, jede um das a der vorigen linearisiert.
    // [EIGEN] In einer Verfeinerungsrunde beginnt sie beim Profil der
    // vorigen Runde, linear auf das neue Gitter gebracht und durch a_ra
    // begrenzt: die Linearisierung des Rucks ist fuer jedes a > 0 eine
    // innere Naeherung, der Startpunkt aendert also nur, wie schnell die
    // Folge steht, nicht ob ihre Loesungen zulaessig sind.
    let mut lin = match vorige {
        Some((s_alt, a_alt)) => s
            .iter()
            .zip(&a_ra)
            .map(|(&x, &grenze)| linear(s_alt, a_alt, x).min(grenze).max(0.0))
            .collect(),
        None => a_ra.clone(),
    };
    let mut bestes: Option<(Topp3Profile, Zeitgesetz)> = None;
    let mut iterationen = Vec::new();
    let mut hinweise = Vec::new();
    let iterationen_max = if vorige.is_some() {
        auftrag.iterationen.min(ITERATIONEN_VERFEINERT)
    } else {
        auftrag.iterationen
    };
    for it in 0..iterationen_max {
        let t_it = Instant::now();
        let ergebnis = match auftrag.loeser {
            Loeser::Copp3Socp => Copp3ProblemBuilder::new(&mut robot, &ziele, 0, &lin, (0.0, 0.0), (0.0, 0.0))
                .with_num_stationary_max(STILLSTAND_MAX)
                .with_a_linearization_floor(A_LIN_UNTERGRENZE)
                .build_with_linearization()
                .and_then(|pr| copp3_socp(&pr, optionen)),
            Loeser::Topp3Socp => Topp3ProblemBuilder::new(&mut robot, 0, &lin, (0.0, 0.0), (0.0, 0.0))
                .with_num_stationary_max(STILLSTAND_MAX)
                .with_a_linearization_floor(A_LIN_UNTERGRENZE)
                .build_with_linearization()
                .and_then(|pr| topp3_socp(&pr, optionen)),
            Loeser::Topp3Lp => Topp3ProblemBuilder::new(&mut robot, 0, &lin, (0.0, 0.0), (0.0, 0.0))
                .with_num_stationary_max(STILLSTAND_MAX)
                .with_a_linearization_floor(A_LIN_UNTERGRENZE)
                .build_with_linearization()
                .and_then(|pr| topp3_lp(&pr, optionen)),
        };
        // Ein Loeserfehler oder ein Profil ohne gueltiges Zeitgesetz in
        // einer spaeteren Iteration: die vorige bleibt, gemeldet.
        let geprueft = ergebnis
            .map_err(|e| format!("{} fand keine Loesung: {e}", auftrag.loeser.anzeige()))
            .and_then(|mut profil| match Zeitgesetz::neu(s, &profil.a, &profil.b, profil.num_stationary) {
                Ok(zg) => Ok((profil, zg)),
                Err(e) if e.contains("(ds/dt)^2 < 0") => {
                    // [COPP] force_positive_a: die Hilfsfunktion der Crate
                    // fuer Profile, die zwischen den Stuetzstellen knapp unter
                    // null fallen. Danach wird erneut geprueft, und die
                    // Grenzpruefung unten sieht das geaenderte Profil.
                    force_positive_a(profil.as_parts_mut(), s, 0.0)
                        .map_err(|f| format!("{e}; force_positive_a: {f}"))?;
                    let zg = Zeitgesetz::neu(s, &profil.a, &profil.b, profil.num_stationary)
                        .map_err(|f| format!("{f} (auch nach force_positive_a)"))?;
                    hinweise.push(format!(
                        "{wo}: Profil von {} fiel zwischen den Stuetzstellen unter (ds/dt)^2 = 0; \
                         mit force_positive_a der Crate angehoben",
                        auftrag.loeser.anzeige()
                    ));
                    Ok((profil, zg))
                }
                Err(e) => Err(e),
            });
        let (profil, zg) = match geprueft {
            Ok(x) => x,
            Err(e) if bestes.is_some() => {
                hinweise.push(format!(
                    "{wo}: Iteration {} von {} verworfen ({e}); genommen wird Iteration {it}",
                    it + 1,
                    auftrag.loeser.anzeige()
                ));
                break;
            }
            Err(e) => return Err(format!("{wo}: {e}")),
        };
        let groesste = profil.a.iter().cloned().fold(0.0f64, f64::max).max(1e-300);
        let aenderung = profil
            .a
            .iter()
            .zip(&lin)
            .map(|(x, y)| (x - y).abs())
            .fold(0.0f64, f64::max)
            / groesste;
        iterationen.push(json!({
            "dauer_s": zg.dauer(),
            "rechenzeit_s": t_it.elapsed().as_secs_f64(),
            "aenderung_rel": aenderung,
            "stillstand": [profil.num_stationary.0, profil.num_stationary.1],
        }));
        lin = profil.a.clone();
        bestes = Some((profil, zg));
        if aenderung < auftrag.abbruch_rel {
            break;
        }
    }
    let (profil, zg) = bestes.expect("mindestens eine Iteration");
    Ok(Loesung { profil, zg, a_ra, rechenzeit_ra, iterationen, hinweise })
}

/// Je Intervall die groesste Ueberschreitung einer Grenze (0 = keine),
/// gepruefte zwischen den Stuetzstellen (PRUEF_ANTEILE).
fn ueberschreitungen(bahn: &Bahn, zg: &Zeitgesetz, g: &Grenzwerte) -> Vec<f64> {
    let mut w: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; bahn.dim]);
    (0..zg.intervalle())
        .map(|i| {
            let mut faktor = 0.0f64;
            for anteil in PRUEF_ANTEILE {
                let p = punkt_aus(bahn, 0.0, zg.zustand_im(i, anteil), &mut w);
                for k in 0..bahn.dim {
                    faktor = faktor
                        .max(p.v[k].abs() / g.v[k])
                        .max(p.a[k].abs() / g.a[k])
                        .max(p.j[k].abs() / g.j[k]);
                }
            }
            (faktor - 1.0).max(0.0)
        })
        .collect()
}

/// Intervalle mit Ueberschreitung teilen [EIGEN]. Die Ueberschreitung
/// innerhalb eines Intervalls waechst mit seiner Laenge (die Grenzen gelten
/// nur an den Stuetzstellen); geteilt wird deshalb im Verhaeltnis
/// Ueberschreitung / Ziel, hoechstens in TEILUNG_MAX Stuecke, die
/// schlimmsten zuerst, bis max_n erreicht ist. None: nichts mehr moeglich.
fn verfeinern(s: &[f64], ueber: &[f64], ziel: f64, max_n: usize) -> Option<Vec<f64>> {
    let mut kandidaten: Vec<(usize, f64)> =
        ueber.iter().cloned().enumerate().filter(|(_, e)| *e > ziel).collect();
    kandidaten.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
    let mut budget = max_n.saturating_sub(s.len());
    let mut neu = s.to_vec();
    let mut geteilt = 0;
    for (i, e) in kandidaten {
        let k = ((e / ziel).ceil() as usize).clamp(2, TEILUNG_MAX);
        if k - 1 > budget {
            break;
        }
        budget -= k - 1;
        neu.extend((1..k).map(|j| s[i] + (s[i + 1] - s[i]) * j as f64 / k as f64));
        geteilt += 1;
    }
    if geteilt == 0 {
        return None;
    }
    Some(gitter_ordnen(neu, *s.last().unwrap()))
}

/// Ein Abschnitt: von Stillstand zu Stillstand.
pub fn abschnitt(auftrag: &Auftrag, nr: usize, g: &Grenzwerte) -> Result<Abschnitt, String> {
    let beginn = Instant::now();
    let (von, bis) = auftrag.abschnitte[nr];
    let wo = format!("Abschnitt {} -> {}", auftrag.namen[von], auftrag.namen[bis]);
    let bahn = Bahn::neu(
        &auftrag.wegpunkte[von..=bis],
        &auftrag.ueberschleifen[von..=bis],
        &auftrag.namen[von..=bis],
    )
    .map_err(|e| format!("{wo}: {e}"))?;
    let dim = bahn.dim;
    let mut hinweise = Vec::new();
    let optionen = clarabel_optionen(auftrag)?;

    // [EIGEN] Loesen, zwischen den Stuetzstellen pruefen, wo noetig teilen
    // und neu loesen. Jede Runde ist eine vollstaendige, gueltige Loesung;
    // es gilt die mit der kleinsten Ueberschreitung (meist die letzte).
    let mut s = startgitter(&bahn, auftrag, &wo, &mut hinweise);
    let mut runden = Vec::new();
    let mut ergebnis: Option<(Loesung, Vec<f64>, f64)> = None;
    let mut letzte: Option<(Vec<f64>, Vec<f64>)> = None;
    for runde in 0..=auftrag.verfeinern_runden {
        let t_runde = Instant::now();
        let vorige = letzte.as_ref().map(|(s_alt, a_alt)| (s_alt.as_slice(), a_alt.as_slice()));
        let loesung = match loesen(auftrag, &bahn, &s, g, &optionen, &wo, vorige) {
            Ok(l) => l,
            Err(e) if ergebnis.is_some() => {
                hinweise.push(format!(
                    "{wo}: Verfeinerung Runde {runde} scheiterte ({e}); es gilt die beste fruehere Runde"
                ));
                break;
            }
            Err(e) => return Err(e),
        };
        let ueber = ueberschreitungen(&bahn, &loesung.zg, g);
        let groesste = ueber.iter().cloned().fold(0.0f64, f64::max);
        if !(groesste < PLAUSIBEL_MAX) {
            let e = format!(
                "{wo}: {} lieferte ein unbrauchbares Profil (bis zum {:.3e}-fachen einer Grenze \
                 zwischen den Stuetzstellen); TOPP3-SOCP oder COPP3-SOCP waehlen",
                auftrag.loeser.anzeige(),
                groesste + 1.0
            );
            if ergebnis.is_some() {
                hinweise.push(format!("{e}; es gilt die beste fruehere Runde"));
                break;
            }
            return Err(e);
        }
        runden.push(json!({
            "runde": runde,
            "stuetzstellen": s.len(),
            "dauer_s": loesung.zg.dauer(),
            "ueberschreitung_max": groesste,
            "rechenzeit_s": t_runde.elapsed().as_secs_f64(),
        }));
        let fertig = groesste <= auftrag.verfeinern_ziel || runde == auftrag.verfeinern_runden;
        let naechstes = if fertig { None } else { verfeinern(&s, &ueber, auftrag.verfeinern_ziel, auftrag.verfeinern_max) };
        if !fertig && naechstes.is_none() {
            hinweise.push(format!(
                "{wo}: Verfeinerung an der Grenze von {} Stuetzstellen angehalten",
                auftrag.verfeinern_max
            ));
        }
        // Die naechste Runde startet beim Profil dieser; behalten wird die
        // bessere.
        let besser = ergebnis.as_ref().is_none_or(|(_, _, alt)| groesste <= *alt);
        let warm = (s.clone(), loesung.profil.a.clone());
        if besser {
            ergebnis = Some((loesung, s.clone(), groesste));
        } else {
            hinweise.push(format!(
                "{wo}: Runde {runde} ueberschritt mehr ({:.3} %) als eine fruehere; diese gilt",
                100.0 * groesste
            ));
        }
        letzte = Some(warm);
        match naechstes {
            Some(neu) => s = neu,
            None => break,
        }
    }
    let (loesung, s, ueberschreitung) = ergebnis.expect("mindestens eine Runde");
    hinweise.extend(loesung.hinweise);
    let Loesung { profil, zg, a_ra, rechenzeit_ra, iterationen, .. } = loesung;
    if ueberschreitung > auftrag.verfeinern_ziel {
        hinweise.push(format!(
            "{wo}: zwischen den Stuetzstellen bis {:.3} % ueber einer Grenze (Ziel {:.3} %)",
            100.0 * ueberschreitung,
            100.0 * auftrag.verfeinern_ziel
        ));
    }
    let dauer = zg.dauer();
    let mut w: [Vec<f64>; 4] = std::array::from_fn(|_| vec![0.0; dim]);

    // Abtastung im Takt resample_dt, dazu der Endpunkt.
    let dt = auftrag.resample_dt;
    let anzahl = (dauer / dt).floor() as usize;
    let mut zeiten: Vec<f64> = (0..=anzahl).map(|k| k as f64 * dt).collect();
    // Immer Anfang und Ende, auch bei einem Abschnitt kuerzer als dt; ein
    // letzter Rasterpunkt, der bis auf Rundung auf dem Ende liegt, wird es.
    if zeiten.len() == 1 || dauer - zeiten.last().unwrap() > 1e-9 * dauer.max(1.0) {
        zeiten.push(dauer);
    } else {
        *zeiten.last_mut().unwrap() = dauer;
    }
    let punkte: Vec<Punkt> = zeiten.iter().map(|&t| punkt(&bahn, &zg, t, &mut w)).collect();

    let mut proben = Pruefung::neu(dim);
    for p in &punkte {
        proben.nimm(p, g);
    }
    let mut stuetz = Pruefung::neu(dim);
    for &t in &zg.t {
        stuetz.nimm(&punkt(&bahn, &zg, t, &mut w), g);
    }

    let ecken: Vec<Value> = bahn
        .ecken
        .iter()
        .map(|e| {
            json!({
                "name": auftrag.namen[von + e.index],
                "toleranz_rad": e.toleranz,
                "abweichung_rad": e.abweichung,
                "laenge_rad": e.r,
                "knick_grad": e.knick.to_degrees(),
                "gekappt": e.gekappt,
            })
        })
        .collect();
    for e in bahn.ecken.iter().filter(|e| e.gekappt) {
        hinweise.push(format!(
            "Ueberschleifen an {}: Abweichung {:.4} statt {:.4} rad (Bogen auf die halbe Nachbarstrecke begrenzt)",
            auftrag.namen[von + e.index],
            e.abweichung,
            e.toleranz
        ));
    }

    let mut info = json!({
        "von": von,
        "bis": bis,
        "namen": [auftrag.namen[von], auftrag.namen[bis]],
        "wegpunkte": bis - von + 1,
        "laenge_rad": bahn.laenge,
        "stuetzstellen": s.len(),
        "dauer_s": dauer,
        "stillstand": [profil.num_stationary.0, profil.num_stationary.1],
        "startloesung_rechenzeit_s": rechenzeit_ra,
        "iterationen": iterationen,
        "verfeinerung": runden,
        "ueberschreitung_zwischen_stuetzstellen": ueberschreitung,
        "ecken": ecken,
        "grenzpruefung": proben.als_json(),
        "grenzpruefung_stuetzstellen": stuetz.als_json(),
        "rechenzeit_s": beginn.elapsed().as_secs_f64(),
    });
    if auftrag.roh_ausgeben {
        info["roh"] = json!({"s": s, "a": profil.a, "b": profil.b, "t": zg.t, "a_topp2_ra": a_ra});
    }
    Ok(Abschnitt { punkte, dauer, info, hinweise, proben, stuetzstellen: stuetz })
}

fn prozent_hinweise(wo: &str, p: &Pruefung, gelenke: &[String], hinweise: &mut Vec<String>) {
    for (art, werte) in [("Geschwindigkeit", &p.v), ("Beschleunigung", &p.a), ("Ruck", &p.j)] {
        for (i, x) in werte.iter().enumerate() {
            if *x > 1.0 + HINWEIS_SCHWELLE {
                hinweise.push(format!(
                    "{art} von {} bis {:.4} % der Grenze ({wo})",
                    gelenke[i],
                    100.0 * x
                ));
            }
        }
    }
}

/// Der ganze Auftrag: Abschnitte parallel rechnen, dann verketten wie
/// totg_rechner.verketten (erster Punkt eines Folgeabschnitts entfaellt,
/// seine Zeiten schliessen an das Ende des vorigen an).
pub fn planen(auftrag: &Auftrag) -> Result<Value, String> {
    let beginn = Instant::now();
    let dim = auftrag.gelenke.len();
    let g = Grenzwerte {
        v: auftrag.grenzen.v.iter().map(|x| x * auftrag.v_skalierung).collect(),
        a: auftrag.grenzen.a.iter().map(|x| x * auftrag.a_skalierung).collect(),
        j: auftrag.grenzen.j.iter().map(|x| x * auftrag.j_skalierung).collect(),
    };

    // [EIGEN] Abschnitte sind voneinander unabhaengig: parallel.
    let ergebnisse: Vec<Result<Abschnitt, String>> = (0..auftrag.abschnitte.len())
        .into_par_iter()
        .map(|k| abschnitt(auftrag, k, &g))
        .collect();
    let mut teile = Vec::with_capacity(ergebnisse.len());
    for e in ergebnisse {
        teile.push(e?);
    }

    let mut zeit = Vec::new();
    let mut lagen = Vec::new();
    let mut tempi = Vec::new();
    let mut beschleunigungen = Vec::new();
    let mut rucke = Vec::new();
    let mut teilbahnen = Vec::new();
    let mut infos = Vec::new();
    let mut hinweise = Vec::new();
    let mut proben = Pruefung::neu(dim);
    let mut stuetz = Pruefung::neu(dim);
    let mut versatz = 0.0;
    for (k, teil) in teile.into_iter().enumerate() {
        let ueberspringen = if zeit.is_empty() { 0 } else { 1 };
        let mut zahl = 0usize;
        for p in teil.punkte.into_iter().skip(ueberspringen) {
            zeit.push(p.t + versatz);
            lagen.push(p.q);
            tempi.push(p.v);
            beschleunigungen.push(p.a);
            rucke.push(p.j);
            zahl += 1;
        }
        teilbahnen.push(zahl);
        versatz += teil.dauer;
        if zahl > 0 {
            // Rundung der Summe nicht weitertragen: Ende = Summe der Dauern.
            *zeit.last_mut().unwrap() = versatz;
        }
        let (von, bis) = auftrag.abschnitte[k];
        let wo = format!("{} -> {}", auftrag.namen[von], auftrag.namen[bis]);
        prozent_hinweise(&wo, &teil.proben, &auftrag.gelenke, &mut hinweise);
        hinweise.extend(teil.hinweise);
        proben.vereinen(&teil.proben);
        stuetz.vereinen(&teil.stuetzstellen);
        infos.push(teil.info);
    }

    // Positionen der Abtastung gegen die Grenzen (Boegen liegen in der
    // konvexen Huelle der Wegpunkte, das ist eine Probe, keine Annahme).
    let mut position_verletzungen = 0usize;
    for q in &lagen {
        for j in 0..dim {
            let unten = auftrag.grenzen.pos_min.as_ref().map_or(f64::NEG_INFINITY, |g| g[j]);
            let oben = auftrag.grenzen.pos_max.as_ref().map_or(f64::INFINITY, |g| g[j]);
            if q[j] < unten - crate::auftrag::POSITION_TOLERANZ || q[j] > oben + crate::auftrag::POSITION_TOLERANZ {
                position_verletzungen += 1;
            }
        }
    }
    if position_verletzungen > 0 {
        hinweise.push(format!("{position_verletzungen} Achswerte der Abtastung ausserhalb der Positionsgrenzen"));
    }

    // Kennwerte aus der Abtastung (Punktmasse: Moment = Beschleunigung).
    let mut energie = 0.0;
    let mut variation = 0.0;
    for k in 1..zeit.len() {
        let h = zeit[k] - zeit[k - 1];
        let mut e0 = 0.0;
        let mut e1 = 0.0;
        for j in 0..dim {
            e0 += (beschleunigungen[k - 1][j] / g.a[j]).powi(2);
            e1 += (beschleunigungen[k][j] / g.a[j]).powi(2);
            variation += (beschleunigungen[k][j] - beschleunigungen[k - 1][j]).abs() / g.a[j];
        }
        energie += 0.5 * h * (e0 + e1);
    }
    let dauer = zeit.last().cloned().unwrap_or(0.0);
    let mut kennwerte = json!({
        "dauer_s": dauer,
        "energie_s": energie,
        "ruckvariation": variation,
    });
    if auftrag.loeser == Loeser::Copp3Socp {
        kennwerte["zielwert"] = json!(
            auftrag.ziele.zeit * dauer + auftrag.ziele.energie * energie + auftrag.ziele.ruckvariation * variation
        );
    }

    let punkte: Vec<Value> = zeit
        .iter()
        .zip(&lagen)
        .zip(&tempi)
        .map(|((t, q), v)| json!([t, q, v]))
        .collect();

    let mut vorgaben = json!({
        "loeser": auftrag.loeser.kennung(),
        "max_velocity": g.v,
        "max_acceleration": g.a,
        "max_jerk": g.j,
        "velocity_scaling": auftrag.v_skalierung,
        "acceleration_scaling": auftrag.a_skalierung,
        "jerk_scaling": auftrag.j_skalierung,
        "resample_dt": auftrag.resample_dt,
        "ueberschleifen_rad": auftrag.ueberschleifen,
        "stuetzstellen": {"abstand_rad": auftrag.stuetz_abstand, "min": auftrag.stuetz_min,
                          "max": auftrag.stuetz_max, "je_bogen": auftrag.stuetz_je_bogen},
        "verfeinerung": {"runden": auftrag.verfeinern_runden, "ziel_rel": auftrag.verfeinern_ziel,
                         "max_stuetzstellen": auftrag.verfeinern_max},
        "iterationen": auftrag.iterationen,
        "abbruch_rel": auftrag.abbruch_rel,
    });
    if auftrag.loeser == Loeser::Copp3Socp {
        vorgaben["ziele"] = json!({
            "zeit": auftrag.ziele.zeit,
            "energie": auftrag.ziele.energie,
            "ruckvariation": auftrag.ziele.ruckvariation,
            "normierung": "1/max_acceleration je Achse",
        });
    }
    if let Some(m) = auftrag.clarabel_max_iter {
        vorgaben["clarabel_max_iter"] = json!(m);
    }
    if let Some(z) = auftrag.clarabel_zeitgrenze_s {
        vorgaben["clarabel_zeitgrenze_s"] = json!(z);
    }

    let antwort = json!({
        "ok": true,
        "rechner": "copp_wrapper",
        "stand": STAND,
        "copp_version": COPP_VERSION,
        "loeser": auftrag.loeser.kennung(),
        "loeser_anzeige": auftrag.loeser.anzeige(),
        "gelenke": auftrag.gelenke,
        "punkte": punkte,
        "beschleunigungen": beschleunigungen,
        "rucke": rucke,
        "dauer_s": dauer,
        "teilbahnen": teilbahnen,
        "eingang": auftrag.wegpunkte.len(),
        "abschnitte": infos,
        "grenzpruefung": proben.als_json(),
        "grenzpruefung_stuetzstellen": stuetz.als_json(),
        "position_verletzungen": position_verletzungen,
        "kennwerte": kennwerte,
        "vorgaben": vorgaben,
        "fest": {
            "bahnform": "Geraden im Gelenkraum, Ueberschleifen mit Bezier-Bogen 7. Grades (C3)",
            "toleranz": "groesste Abweichung des Bogens vom Wegpunkt, Euklid-Norm im Gelenkraum",
            "startloesung": "TOPP2-RA, auch als obere Schranke fuer a (amax_substitute)",
            "stillstand_max": STILLSTAND_MAX,
            "a_linearisierung_untergrenze": A_LIN_UNTERGRENZE,
            "zeitgesetz": "geschlossene Loesung je Intervall (eigen), nicht t_to_s_topp3",
            "pruefung_zwischen_stuetzstellen": "je Intervall bei 1/4, 1/2, 3/4 und am rechten Rand (linker Grenzwert)",
            "robotermodell": "Punktmasse (Moment = Beschleunigung)",
            "pruef_toleranz": PRUEF_TOLERANZ,
            "clarabel_almost_solved": true,
        },
        "hinweise": hinweise,
        "rechenzeit_s": beginn.elapsed().as_secs_f64(),
    });
    // NaN oder unendlich darf nicht in die Antwort: JSON kennt es nicht.
    if zeit.iter().any(|x| !x.is_finite())
        || [&lagen, &tempi, &beschleunigungen, &rucke]
            .iter()
            .any(|m| m.iter().flatten().any(|x| !x.is_finite()))
    {
        return Err("Rechnung lieferte NaN oder unendlich".into());
    }
    Ok(antwort)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::auftrag::lesen;

    fn auftrag(loeser: &str) -> Auftrag {
        lesen(&json!({
            "stand": 1, "loeser": loeser, "gelenke": ["a", "b", "c"],
            "wegpunkte": [[0.0, -1.2, 1.4], [0.6, -1.0, 1.2], [1.1, -1.3, 1.6], [1.1, -0.8, 1.0], [0.2, -1.1, 1.3]],
            "namen": ["P0", "P1", "P2", "P3", "P4"],
            "abschnitte": [[0, 2], [2, 4]],
            "ueberschleifen_rad": [0.0, 0.05, 0.0, 0.02, 0.0],
            "grenzen": {"max_velocity": [2.0, 2.0, 2.5], "max_acceleration": [5.0, 5.0, 6.0], "max_jerk": [50.0, 50.0, 60.0],
                        "min_position": [-3.0, -3.0, -3.0], "max_position": [3.0, 3.0, 3.0]},
            "velocity_scaling": 0.8, "acceleration_scaling": 0.9, "jerk_scaling": 0.9,
            "resample_dt": 0.004,
            "stuetzstellen": {"abstand_rad": 0.01, "min": 31, "max": 401},
            "ziele": {"zeit": 1.0, "energie": 0.2, "ruckvariation": 0.01}
        }))
        .unwrap()
    }

    #[test]
    fn alle_loeser_rechnen_und_halten_die_grenzen() {
        for loeser in ["topp3_socp", "topp3_lp", "copp3_socp"] {
            let a = auftrag(loeser);
            let antwort = planen(&a).unwrap();
            let punkte = antwort["punkte"].as_array().unwrap();
            let dauer = antwort["dauer_s"].as_f64().unwrap();
            assert!(dauer > 0.5 && dauer < 10.0, "{loeser}: {dauer}");
            // Anfang und Ende: Wegpunkte, Stillstand
            assert_eq!(punkte[0][1], json!([0.0, -1.2, 1.4]));
            assert_eq!(punkte.last().unwrap()[1], json!([0.2, -1.1, 1.3]));
            assert_eq!(punkte.last().unwrap()[0].as_f64().unwrap(), dauer);
            // Abschnittsgrenze P2 wird im Stillstand erreicht
            let teil = antwort["teilbahnen"].as_array().unwrap();
            let k = teil[0].as_u64().unwrap() as usize - 1;
            assert_eq!(punkte[k][1], json!([1.1, -1.3, 1.6]));
            for x in punkte[k][2].as_array().unwrap() {
                assert!(x.as_f64().unwrap().abs() < 1e-12);
            }
            // Zeiten streng steigend
            for w in punkte.windows(2) {
                assert!(w[1][0].as_f64().unwrap() > w[0][0].as_f64().unwrap());
            }
            // An den Stuetzstellen eingehalten (bis auf Loesergenauigkeit),
            // in der Abtastung hoechstens knapp darueber.
            let st = &antwort["grenzpruefung_stuetzstellen"];
            for f in ["v_faktor_max", "a_faktor_max", "j_faktor_max"] {
                assert!(st[f].as_f64().unwrap() < 1.0 + 1e-4, "{loeser} {f} {}", st[f]);
                assert!(antwort["grenzpruefung"][f].as_f64().unwrap() < 1.02, "{loeser} {f}");
            }
            assert_eq!(antwort["position_verletzungen"], json!(0));
        }
    }

    #[test]
    fn geschwindigkeit_passt_zur_lage() {
        let a = auftrag("topp3_socp");
        let antwort = planen(&a).unwrap();
        let p = antwort["punkte"].as_array().unwrap();
        let acc = antwort["beschleunigungen"].as_array().unwrap();
        let wert = |k: usize, f: usize, j: usize| p[k][f][j].as_f64().unwrap();
        let mut groesste: f64 = 0.0;
        let mut groesste_a: f64 = 0.0;
        for k in 1..p.len() - 1 {
            let h1 = p[k][0].as_f64().unwrap() - p[k - 1][0].as_f64().unwrap();
            let h2 = p[k + 1][0].as_f64().unwrap() - p[k][0].as_f64().unwrap();
            if (h1 - 0.004).abs() > 1e-9 || (h2 - 0.004).abs() > 1e-9 {
                continue;
            }
            for j in 0..3 {
                let fd = (wert(k + 1, 1, j) - wert(k - 1, 1, j)) / (h1 + h2);
                groesste = groesste.max((fd - wert(k, 2, j)).abs());
                let fda = (wert(k + 1, 2, j) - wert(k - 1, 2, j)) / (h1 + h2);
                groesste_a = groesste_a.max((fda - acc[k][j].as_f64().unwrap()).abs());
            }
        }
        // Fehler des Differenzenquotienten ~ h^2/6 * Ruck
        assert!(groesste < 1e-3, "v-Abweichung {groesste}");
        assert!(groesste_a < 0.5, "a-Abweichung {groesste_a}");
    }

    /// Scharfe Ecken, kleine Toleranz, grober Abstand: ohne Verfeinerung
    /// laege der Ruck zwischen den Stuetzstellen deutlich ueber der Grenze.
    #[test]
    fn verfeinerung_haelt_den_ruck_zwischen_den_stuetzstellen() {
        let mut roh = json!({
            "stand": 1, "loeser": "topp3_socp", "gelenke": ["a", "b"],
            "wegpunkte": [[0.0, 0.0], [1.0, 0.1], [1.2, 1.0], [0.1, 1.2], [0.0, 2.0]],
            "ueberschleifen_rad": 0.003,
            "grenzen": {"max_velocity": [1.0, 1.0], "max_acceleration": [2.0, 2.0], "max_jerk": [10.0, 10.0]},
            "stuetzstellen": {"abstand_rad": 0.05, "min": 31, "max": 2001, "je_bogen": 0},
            "verfeinerung": {"runden": 0}
        });
        let ohne = planen(&lesen(&roh).unwrap()).unwrap();
        let j_ohne = ohne["grenzpruefung"]["j_faktor_max"].as_f64().unwrap();
        roh["verfeinerung"] = json!({"runden": 6, "ziel_rel": 0.005});
        roh["stuetzstellen"]["je_bogen"] = json!(16);
        let mit = planen(&lesen(&roh).unwrap()).unwrap();
        let j_mit = mit["grenzpruefung"]["j_faktor_max"].as_f64().unwrap();
        let runden = mit["abschnitte"][0]["verfeinerung"].as_array().unwrap().len();
        assert!(j_ohne > 1.05, "ohne Verfeinerung: {j_ohne}");
        assert!(runden >= 2, "nicht verfeinert");
        assert!(j_mit < 1.01, "mit Verfeinerung: {j_mit} nach {runden} Runden");
        assert!(mit["abschnitte"][0]["ueberschreitung_zwischen_stuetzstellen"].as_f64().unwrap() <= 0.005);
    }

    #[test]
    fn copp3_mit_energie_ist_langsamer_als_topp3() {
        let t = planen(&auftrag("topp3_socp")).unwrap()["dauer_s"].as_f64().unwrap();
        let mut a = auftrag("copp3_socp");
        a.ziele.energie = 5.0;
        let c = planen(&a).unwrap();
        let dauer = c["dauer_s"].as_f64().unwrap();
        assert!(dauer > t, "COPP3 {dauer} TOPP3 {t}");
        assert!(c["kennwerte"]["zielwert"].as_f64().unwrap() > 0.0);
    }
}
