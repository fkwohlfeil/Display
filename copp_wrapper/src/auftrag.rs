//! Auftrag des Wrappers: Einlesen und Pruefen. [EIGEN]
//!
//! Felder (Stand 1; Laengen in rad bzw. m, Zeiten in s):
//!
//!     stand                 Ganzzahl, hoechstens STAND
//!     loeser                "topp3_socp" | "topp3_lp" | "copp3_socp"
//!     gelenke               Namen der Achsen (nur fuer Meldungen und Antwort)
//!     wegpunkte             Liste von Achswerten, je Punkt eine Liste
//!     namen                 optional, je Wegpunkt ein Name (Standard P0, P1 ...)
//!     abschnitte            optional, [[von, bis], ...], lueckenlos: bis
//!                           eines Abschnitts = von des naechsten. Standard:
//!                           ein Abschnitt ueber alle Punkte. Jeder Abschnitt
//!                           beginnt und endet im Stillstand.
//!     ueberschleifen_rad    Zahl oder Liste je Wegpunkt: groesste Abweichung
//!                           des Bogens vom Wegpunkt. An inneren Punkten eines
//!                           Abschnitts > 0; an Abschnittsgrenzen ungelesen.
//!     grenzen               max_velocity, max_acceleration, max_jerk (je
//!                           Achse, > 0), optional min_position, max_position
//!     velocity_scaling      (0, 1], Standard 1
//!     acceleration_scaling  (0, 1], Standard 1
//!     jerk_scaling          (0, 1], Standard 1
//!     resample_dt           Abtastung der Antwort, [1e-4, 1], Standard 0.01
//!     stuetzstellen         optional {abstand_rad, min, max, je_bogen}:
//!                           gleichabstaendig Laenge / abstand_rad + 1, begrenzt
//!                           auf [min, max], dazu je Bogen mindestens je_bogen
//!                           Intervalle. Standard 0.005, 51, 2001, 16.
//!     verfeinerung          optional {runden, ziel_rel, max_stuetzstellen}:
//!                           nach jeder Loesung wird jedes Intervall auch
//!                           zwischen den Stuetzstellen geprueft; wo eine
//!                           Grenze um mehr als ziel_rel ueberschritten ist,
//!                           wird es geteilt und neu geloest. Standard 5,
//!                           0.005, 20001. runden = 0 schaltet sie ab.
//!     iterationen           1 .. 10, Standard 3: Loesungen nacheinander, jede
//!                           um das Profil der vorigen linearisiert (SCP)
//!     abbruch_rel           Standard 1e-4: frueher aufhoeren, wenn sich a
//!                           relativ weniger aendert
//!     ziele                 nur copp3_socp: {zeit, energie, ruckvariation},
//!                           Gewichte >= 0, Standard 1, 0, 0
//!     clarabel              optional {max_iter, zeitgrenze_s} je Loesung
//!     roh_ausgeben          Standard false: Stuetzstellen, a, b und t je
//!                           Abschnitt mit in die Antwort

use serde_json::Value;

/// Stand des Auftrags, den dieser Wrapper versteht.
pub const STAND: i64 = 1;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Loeser {
    Topp3Socp,
    Topp3Lp,
    Copp3Socp,
}

impl Loeser {
    pub fn kennung(self) -> &'static str {
        match self {
            Loeser::Topp3Socp => "topp3_socp",
            Loeser::Topp3Lp => "topp3_lp",
            Loeser::Copp3Socp => "copp3_socp",
        }
    }
    pub fn anzeige(self) -> &'static str {
        match self {
            Loeser::Topp3Socp => "TOPP3-SOCP",
            Loeser::Topp3Lp => "TOPP3-LP",
            Loeser::Copp3Socp => "COPP3-SOCP",
        }
    }
}

pub struct Grenzen {
    pub v: Vec<f64>,
    pub a: Vec<f64>,
    pub j: Vec<f64>,
    pub pos_min: Option<Vec<f64>>,
    pub pos_max: Option<Vec<f64>>,
}

pub struct Ziele {
    pub zeit: f64,
    pub energie: f64,
    pub ruckvariation: f64,
}

pub struct Auftrag {
    pub loeser: Loeser,
    pub gelenke: Vec<String>,
    pub wegpunkte: Vec<Vec<f64>>,
    pub namen: Vec<String>,
    pub abschnitte: Vec<(usize, usize)>,
    pub ueberschleifen: Vec<f64>,
    pub grenzen: Grenzen,
    pub v_skalierung: f64,
    pub a_skalierung: f64,
    pub j_skalierung: f64,
    pub resample_dt: f64,
    pub stuetz_abstand: f64,
    pub stuetz_min: usize,
    pub stuetz_max: usize,
    pub stuetz_je_bogen: usize,
    pub verfeinern_runden: usize,
    pub verfeinern_ziel: f64,
    pub verfeinern_max: usize,
    pub iterationen: usize,
    pub abbruch_rel: f64,
    pub ziele: Ziele,
    pub clarabel_max_iter: Option<u32>,
    pub clarabel_zeitgrenze_s: Option<f64>,
    pub roh_ausgeben: bool,
}

/// Toleranz, mit der ein Wegpunkt noch als in den Positionsgrenzen gilt.
pub const POSITION_TOLERANZ: f64 = 1e-6;

fn feld<'a>(o: &'a Value, name: &str) -> Result<&'a Value, String> {
    o.get(name).ok_or_else(|| format!("Feld \"{name}\" fehlt im Auftrag"))
}

fn zahl(v: &Value, name: &str) -> Result<f64, String> {
    v.as_f64()
        .filter(|x| x.is_finite())
        .ok_or_else(|| format!("\"{name}\" ist keine endliche Zahl: {v}"))
}

fn zahl_oder(o: &Value, name: &str, standard: f64) -> Result<f64, String> {
    match o.get(name) {
        None | Some(Value::Null) => Ok(standard),
        Some(v) => zahl(v, name),
    }
}

fn ganzzahl_oder(o: &Value, name: &str, standard: i64) -> Result<i64, String> {
    match o.get(name) {
        None | Some(Value::Null) => Ok(standard),
        Some(v) => v
            .as_i64()
            .or_else(|| v.as_f64().filter(|x| x.fract() == 0.0 && x.abs() < 1e15).map(|x| x as i64))
            .ok_or_else(|| format!("\"{name}\" ist keine ganze Zahl: {v}")),
    }
}

fn zahlenliste(v: &Value, name: &str) -> Result<Vec<f64>, String> {
    let liste = v.as_array().ok_or_else(|| format!("\"{name}\" ist keine Liste"))?;
    liste
        .iter()
        .enumerate()
        .map(|(i, x)| zahl(x, &format!("{name}[{i}]")))
        .collect()
}

fn textliste(v: &Value, name: &str) -> Result<Vec<String>, String> {
    let liste = v.as_array().ok_or_else(|| format!("\"{name}\" ist keine Liste"))?;
    liste
        .iter()
        .enumerate()
        .map(|(i, x)| {
            x.as_str()
                .map(str::to_owned)
                .ok_or_else(|| format!("\"{name}[{i}]\" ist kein Text"))
        })
        .collect()
}

fn je_achse(o: &Value, name: &str, dim: usize, positiv: bool) -> Result<Vec<f64>, String> {
    let werte = zahlenliste(feld(o, name)?, &format!("grenzen.{name}"))?;
    if werte.len() != dim {
        return Err(format!("grenzen.{name} hat {} Werte, es gibt {dim} Achsen", werte.len()));
    }
    if positiv {
        if let Some((i, x)) = werte.iter().enumerate().find(|(_, x)| !(**x > 0.0)) {
            return Err(format!("grenzen.{name} der Achse {i} muss groesser null sein, ist {x}"));
        }
    }
    Ok(werte)
}

fn skalierung(o: &Value, name: &str) -> Result<f64, String> {
    let x = zahl_oder(o, name, 1.0)?;
    if !(x > 0.0 && x <= 1.0) {
        return Err(format!("\"{name}\" muss in (0, 1] liegen, ist {x}"));
    }
    Ok(x)
}

pub fn lesen(o: &Value) -> Result<Auftrag, String> {
    if !o.is_object() {
        return Err("Auftrag ist kein JSON-Objekt".into());
    }
    let stand = ganzzahl_oder(o, "stand", 1)?;
    if stand > STAND {
        return Err(format!(
            "Auftrag hat Stand {stand}, copp_wrapper kennt nur {STAND}. Wrapper neu bauen."
        ));
    }

    let loeser = match feld(o, "loeser")?.as_str() {
        Some("topp3_socp") => Loeser::Topp3Socp,
        Some("topp3_lp") => Loeser::Topp3Lp,
        Some("copp3_socp") => Loeser::Copp3Socp,
        _ => {
            return Err(format!(
                "Unbekannter loeser: {} (topp3_socp, topp3_lp, copp3_socp)",
                feld(o, "loeser")?
            ));
        }
    };

    let gelenke = textliste(feld(o, "gelenke")?, "gelenke")?;
    let dim = gelenke.len();
    if dim == 0 {
        return Err("\"gelenke\" ist leer".into());
    }
    for (i, g) in gelenke.iter().enumerate() {
        if gelenke[..i].contains(g) {
            return Err(format!("Gelenk {g} steht doppelt in \"gelenke\""));
        }
    }

    let roh = feld(o, "wegpunkte")?
        .as_array()
        .ok_or("\"wegpunkte\" ist keine Liste")?;
    let mut wegpunkte = Vec::with_capacity(roh.len());
    for (i, p) in roh.iter().enumerate() {
        let werte = zahlenliste(p, &format!("wegpunkte[{i}]"))?;
        if werte.len() != dim {
            return Err(format!("wegpunkte[{i}] hat {} Werte, es gibt {dim} Gelenke", werte.len()));
        }
        wegpunkte.push(werte);
    }
    let n = wegpunkte.len();
    if n < 2 {
        return Err("mindestens zwei Wegpunkte noetig".into());
    }

    let namen = match o.get("namen") {
        None | Some(Value::Null) => (0..n).map(|i| format!("P{i}")).collect(),
        Some(v) => textliste(v, "namen")?,
    };
    if namen.len() != n {
        return Err(format!("\"namen\" hat {} Eintraege, es gibt {n} Wegpunkte", namen.len()));
    }

    let abschnitte = match o.get("abschnitte") {
        None | Some(Value::Null) => vec![(0, n - 1)],
        Some(v) => {
            let liste = v.as_array().ok_or("\"abschnitte\" ist keine Liste")?;
            let mut a = Vec::with_capacity(liste.len());
            for (k, paar) in liste.iter().enumerate() {
                let p = paar
                    .as_array()
                    .filter(|p| p.len() == 2)
                    .ok_or_else(|| format!("abschnitte[{k}] ist kein Paar [von, bis]"))?;
                let von = p[0].as_u64().ok_or_else(|| format!("abschnitte[{k}][0] ist kein Index"))? as usize;
                let bis = p[1].as_u64().ok_or_else(|| format!("abschnitte[{k}][1] ist kein Index"))? as usize;
                a.push((von, bis));
            }
            a
        }
    };
    if abschnitte.is_empty() {
        return Err("\"abschnitte\" ist leer".into());
    }
    if abschnitte[0].0 != 0 || abschnitte.last().unwrap().1 != n - 1 {
        return Err(format!(
            "\"abschnitte\" muss bei Wegpunkt 0 beginnen und bei {} enden",
            n - 1
        ));
    }
    for (k, &(von, bis)) in abschnitte.iter().enumerate() {
        if !(von < bis) {
            return Err(format!("abschnitte[{k}] = [{von}, {bis}]: von muss kleiner bis sein"));
        }
        if k > 0 && abschnitte[k - 1].1 != von {
            return Err(format!(
                "abschnitte[{k}] beginnt bei {von}, der vorige endet bei {}; sie muessen sich beruehren",
                abschnitte[k - 1].1
            ));
        }
    }

    let ueberschleifen = match feld(o, "ueberschleifen_rad")? {
        Value::Array(_) => zahlenliste(feld(o, "ueberschleifen_rad")?, "ueberschleifen_rad")?,
        v => vec![zahl(v, "ueberschleifen_rad")?; n],
    };
    if ueberschleifen.len() != n {
        return Err(format!(
            "\"ueberschleifen_rad\" hat {} Werte, es gibt {n} Wegpunkte",
            ueberschleifen.len()
        ));
    }
    if let Some((i, x)) = ueberschleifen.iter().enumerate().find(|(_, x)| **x < 0.0) {
        return Err(format!("ueberschleifen_rad an {} ist negativ: {x}", namen[i]));
    }

    let g = feld(o, "grenzen")?;
    let grenzen = Grenzen {
        v: je_achse(g, "max_velocity", dim, true)?,
        a: je_achse(g, "max_acceleration", dim, true)?,
        j: je_achse(g, "max_jerk", dim, true)?,
        pos_min: match g.get("min_position") {
            None | Some(Value::Null) => None,
            Some(_) => Some(je_achse(g, "min_position", dim, false)?),
        },
        pos_max: match g.get("max_position") {
            None | Some(Value::Null) => None,
            Some(_) => Some(je_achse(g, "max_position", dim, false)?),
        },
    };
    if let (Some(lo), Some(hi)) = (&grenzen.pos_min, &grenzen.pos_max) {
        for j in 0..dim {
            if lo[j] > hi[j] {
                return Err(format!("Positionsgrenzen von {}: min {} > max {}", gelenke[j], lo[j], hi[j]));
            }
        }
    }
    for (i, p) in wegpunkte.iter().enumerate() {
        for j in 0..dim {
            let unten = grenzen.pos_min.as_ref().map_or(f64::NEG_INFINITY, |g| g[j]);
            let oben = grenzen.pos_max.as_ref().map_or(f64::INFINITY, |g| g[j]);
            if p[j] < unten - POSITION_TOLERANZ || p[j] > oben + POSITION_TOLERANZ {
                return Err(format!(
                    "Wegpunkt {} liegt bei {} = {} ausserhalb der Positionsgrenzen [{}, {}]",
                    namen[i], gelenke[j], p[j], unten, oben
                ));
            }
        }
    }

    let resample_dt = zahl_oder(o, "resample_dt", 0.01)?;
    if !(1e-4..=1.0).contains(&resample_dt) {
        return Err(format!("resample_dt muss in [1e-4, 1] liegen, ist {resample_dt}"));
    }

    let st = o.get("stuetzstellen").cloned().unwrap_or(Value::Null);
    let st = if st.is_null() { Value::Object(Default::default()) } else { st };
    if !st.is_object() {
        return Err("\"stuetzstellen\" ist kein Objekt".into());
    }
    let stuetz_abstand = zahl_oder(&st, "abstand_rad", 0.005)?;
    let stuetz_min = ganzzahl_oder(&st, "min", 51)?;
    let stuetz_max = ganzzahl_oder(&st, "max", 2001)?;
    if !(stuetz_abstand > 0.0) {
        return Err(format!("stuetzstellen.abstand_rad muss groesser null sein, ist {stuetz_abstand}"));
    }
    if stuetz_min < 5 || stuetz_max < stuetz_min || stuetz_max > 100_000 {
        return Err(format!(
            "stuetzstellen: 5 <= min <= max <= 100000 verlangt, ist min {stuetz_min}, max {stuetz_max}"
        ));
    }
    let stuetz_je_bogen = ganzzahl_oder(&st, "je_bogen", 16)?;
    if !(0..=1000).contains(&stuetz_je_bogen) {
        return Err(format!("stuetzstellen.je_bogen muss in 0 .. 1000 liegen, ist {stuetz_je_bogen}"));
    }

    let vf = o.get("verfeinerung").cloned().unwrap_or(Value::Null);
    let vf = if vf.is_null() { Value::Object(Default::default()) } else { vf };
    if !vf.is_object() {
        return Err("\"verfeinerung\" ist kein Objekt".into());
    }
    let verfeinern_runden = ganzzahl_oder(&vf, "runden", 5)?;
    let verfeinern_ziel = zahl_oder(&vf, "ziel_rel", 0.005)?;
    let verfeinern_max = ganzzahl_oder(&vf, "max_stuetzstellen", 20_001)?;
    if !(0..=20).contains(&verfeinern_runden) {
        return Err(format!("verfeinerung.runden muss in 0 .. 20 liegen, ist {verfeinern_runden}"));
    }
    if !(verfeinern_ziel > 0.0) {
        return Err(format!("verfeinerung.ziel_rel muss groesser null sein, ist {verfeinern_ziel}"));
    }
    if verfeinern_max < stuetz_max || verfeinern_max > 1_000_000 {
        return Err(format!(
            "verfeinerung.max_stuetzstellen muss in [stuetzstellen.max, 1000000] liegen, ist {verfeinern_max}"
        ));
    }

    let iterationen = ganzzahl_oder(o, "iterationen", 3)?;
    if !(1..=10).contains(&iterationen) {
        return Err(format!("iterationen muss zwischen 1 und 10 liegen, ist {iterationen}"));
    }
    let abbruch_rel = zahl_oder(o, "abbruch_rel", 1e-4)?;
    if !(abbruch_rel >= 0.0) {
        return Err(format!("abbruch_rel darf nicht negativ sein, ist {abbruch_rel}"));
    }

    let z = o.get("ziele").cloned().unwrap_or(Value::Null);
    let z = if z.is_null() { Value::Object(Default::default()) } else { z };
    if !z.is_object() {
        return Err("\"ziele\" ist kein Objekt".into());
    }
    let ziele = Ziele {
        zeit: zahl_oder(&z, "zeit", 1.0)?,
        energie: zahl_oder(&z, "energie", 0.0)?,
        ruckvariation: zahl_oder(&z, "ruckvariation", 0.0)?,
    };
    if ziele.zeit < 0.0 || ziele.energie < 0.0 || ziele.ruckvariation < 0.0 {
        return Err("Gewichte in \"ziele\" duerfen nicht negativ sein".into());
    }
    if loeser == Loeser::Copp3Socp && !(ziele.zeit > 0.0) {
        // Ohne Zeitanteil hat COPP3 kein Mass, das die Fahrt endlich macht:
        // langsamer ist dann immer besser.
        return Err("COPP3 braucht ein Zeitgewicht groesser null (ziele.zeit)".into());
    }

    let c = o.get("clarabel").cloned().unwrap_or(Value::Null);
    let (clarabel_max_iter, clarabel_zeitgrenze_s) = if c.is_null() {
        (None, None)
    } else {
        let mi = match c.get("max_iter") {
            None | Some(Value::Null) => None,
            Some(_) => {
                let x = ganzzahl_oder(&c, "max_iter", 200)?;
                if !(1..=100_000).contains(&x) {
                    return Err(format!("clarabel.max_iter ausserhalb 1 .. 100000: {x}"));
                }
                Some(x as u32)
            }
        };
        let zg = match c.get("zeitgrenze_s") {
            None | Some(Value::Null) => None,
            Some(v) => {
                let x = zahl(v, "clarabel.zeitgrenze_s")?;
                if !(x > 0.0) {
                    return Err(format!("clarabel.zeitgrenze_s muss groesser null sein, ist {x}"));
                }
                Some(x)
            }
        };
        (mi, zg)
    };

    let roh_ausgeben = match o.get("roh_ausgeben") {
        None | Some(Value::Null) => false,
        Some(v) => v.as_bool().ok_or("\"roh_ausgeben\" ist kein Wahrheitswert")?,
    };

    Ok(Auftrag {
        loeser,
        v_skalierung: skalierung(o, "velocity_scaling")?,
        a_skalierung: skalierung(o, "acceleration_scaling")?,
        j_skalierung: skalierung(o, "jerk_scaling")?,
        gelenke,
        wegpunkte,
        namen,
        abschnitte,
        ueberschleifen,
        grenzen,
        resample_dt,
        stuetz_abstand,
        stuetz_min: stuetz_min as usize,
        stuetz_max: stuetz_max as usize,
        stuetz_je_bogen: stuetz_je_bogen as usize,
        verfeinern_runden: verfeinern_runden as usize,
        verfeinern_ziel,
        verfeinern_max: verfeinern_max as usize,
        iterationen: iterationen as usize,
        abbruch_rel,
        ziele,
        clarabel_max_iter,
        clarabel_zeitgrenze_s,
        roh_ausgeben,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn grund() -> Value {
        json!({
            "stand": 1, "loeser": "topp3_socp", "gelenke": ["a", "b"],
            "wegpunkte": [[0.0, 0.0], [1.0, 0.5], [1.5, 1.5]],
            "ueberschleifen_rad": 0.05,
            "grenzen": {"max_velocity": [1, 1], "max_acceleration": [2, 2], "max_jerk": [20, 20]}
        })
    }

    #[test]
    fn standardwerte() {
        let a = lesen(&grund()).unwrap();
        assert_eq!(a.abschnitte, vec![(0, 2)]);
        assert_eq!(a.namen, vec!["P0", "P1", "P2"]);
        assert_eq!(a.ueberschleifen, vec![0.05; 3]);
        assert_eq!((a.stuetz_min, a.stuetz_max, a.iterationen), (51, 2001, 3));
        assert_eq!(a.resample_dt, 0.01);
    }

    #[test]
    fn fehler_werden_benannt() {
        let mut o = grund();
        o["stand"] = json!(2);
        assert!(lesen(&o).err().unwrap().contains("neu bauen"));
        let mut o = grund();
        o["loeser"] = json!("topp2_ra");
        assert!(lesen(&o).err().unwrap().contains("Unbekannter loeser"));
        let mut o = grund();
        o["abschnitte"] = json!([[0, 1], [2, 2]]);
        assert!(lesen(&o).is_err());
        let mut o = grund();
        o["grenzen"]["max_jerk"] = json!([20, 0]);
        assert!(lesen(&o).err().unwrap().contains("max_jerk"));
        let mut o = grund();
        o["grenzen"]["min_position"] = json!([-1, -1]);
        o["grenzen"]["max_position"] = json!([1, 1]);
        assert!(lesen(&o).err().unwrap().contains("ausserhalb der Positionsgrenzen"));
        let mut o = grund();
        o["velocity_scaling"] = json!(1.5);
        assert!(lesen(&o).is_err());
        let mut o = grund();
        o["loeser"] = json!("copp3_socp");
        o["ziele"] = json!({"zeit": 0.0, "energie": 1.0});
        assert!(lesen(&o).err().unwrap().contains("Zeitgewicht"));
    }
}
