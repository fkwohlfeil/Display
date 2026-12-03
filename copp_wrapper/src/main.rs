// copp_wrapper -- eigener Wrapper um TOPP3 und COPP3 aus der Crate copp.
//
// Hilfsprogramm von copp_rechner.py, Gegenstueck zu intrinsic_toppra_wrapper.
//
// Aufruf:
//     copp_wrapper AUFTRAG.json ANTWORT.json
//     copp_wrapper --pruefen
//
// Herkunft des Codes
//
//     Diese Dateien sind vollstaendig selbst geschrieben. Sie enthalten
//     keinen kopierten oder veraenderten Code aus der Crate copp. Aus copp
//     0.2.2 (MIT, github.com/TOPP-THU/copp, docs.rs/crate/copp/0.2.2)
//     werden unveraendert aufgerufen -- jede Aufrufstelle ist mit [COPP]
//     markiert:
//
//       Robot::with_s, with_q, with_axial_velocity, with_axial_acceleration,
//       with_axial_jerk
//           Stuetzstellen, Pfadableitungen und Achsgrenzen
//       Topp2ProblemBuilder, topp2_ra
//           Startloesung (zweite Ordnung, ohne Ruck)
//       Constraints::amax_substitute
//           Startloesung als obere Schranke fuer a = (ds/dt)^2
//       Topp3ProblemBuilder::build_with_linearization, topp3_socp, topp3_lp
//           TOPP3: zeitoptimal mit Ruckgrenzen (SOCP bzw. LP, Clarabel)
//       Copp3ProblemBuilder::build_with_linearization, copp3_socp
//           COPP3: konvexes Ziel aus Zeit, Energie und Momentvariation
//       ClarabelOptionsBuilder
//           Loeseroptionen (AlmostSolved zaehlt als geloest)
//
//     Eigene Anteile, mit [EIGEN] markiert: JSON-Auftrag und -Antwort,
//     Pruefung der Eingaben, der Pfad im Gelenkraum (bahn.rs: Geraden mit
//     C3-stetigen Ueberschleifboegen), das Zeitgesetz s(t) in geschlossener
//     Form (zeitgesetz.rs, statt t_to_s_topp3 -- Begruendung dort),
//     Abtastung, Ableitungen nach der Kettenregel, Grenzpruefung,
//     Kennwerte, Verkettung der Abschnitte wie totg_rechner.verketten.
//
// Was gerechnet wird
//
//     Je Abschnitt (Stillstand bis Stillstand) ein Pfad q(s) durch die
//     Wegpunkte; an jedem inneren Punkt ein Bogen, der hoechstens
//     "ueberschleifen_rad" vom Punkt abweicht. Auf N gleichabstaendigen
//     Stuetzstellen gehen q, dq/ds, d2q/ds2, d3q/ds3 und die Grenzen fuer
//     Geschwindigkeit, Beschleunigung und Ruck je Achse an copp. TOPP2-RA
//     liefert die Startloesung; danach wird TOPP3 bzw. COPP3 bis zu
//     "iterationen" mal geloest, jedes Mal um das a der vorigen Loesung
//     linearisiert (SCP wie in den Beispielen der Crate).
//
// Was nicht passiert
//
//     Keine Kollisionspruefung, keine kartesischen Grenzen, keine Dynamik
//     (Punktmasse: das "Moment" der Ziele ist die Achsbeschleunigung,
//     normiert mit 1/max_acceleration). Nichts wird still nachgebessert: Die
//     Grenzen werden an den Stuetzstellen und an der Abtastung nachgeprueft
//     ("grenzpruefung"); liegt ein Wert darueber, wird er gemeldet, nicht
//     korrigiert. Zwischen den Stuetzstellen ist das Profil nur stueckweise
//     modelliert, dort kann ein Wert knapp ueber der Grenze liegen.
//
// Die Antwort wird erst in eine Nebendatei geschrieben und dann umbenannt.
// Bei einem Fehler steht {"ok": false, "fehler": "..."} darin, und das
// Programm endet mit 1; bei falschem Aufruf mit 2.

mod auftrag;
mod bahn;
mod planung;
mod zeitgesetz;

use serde_json::{Value, json};
use std::io::Write;
use std::path::Path;

/// Fassung der Crate copp, gegen die gebaut wird (Cargo.toml: "=0.2.2").
pub const COPP_VERSION: &str = "0.2.2";

fn rechne(text: &str) -> Result<Value, String> {
    let wert: Value = serde_json::from_str(text).map_err(|e| format!("Auftrag ist kein gueltiges JSON: {e}"))?;
    let auftrag = auftrag::lesen(&wert)?;
    planung::planen(&auftrag)
}

fn schreibe_antwort(pfad: &str, daten: &Value) -> Result<(), String> {
    let ziel = std::path::absolute(Path::new(pfad)).map_err(|e| format!("Antwortpfad {pfad}: {e}"))?;
    let ordner = ziel.parent().unwrap_or(Path::new("."));
    let zwischen = ordner.join(format!(".antwort_{}.tmp", std::process::id()));
    let text = serde_json::to_string(daten).map_err(|e| format!("Antwort nicht darstellbar: {e}"))?;
    {
        let mut datei = std::fs::File::create(&zwischen).map_err(|e| format!("Antwort nicht schreibbar: {pfad}: {e}"))?;
        datei
            .write_all(text.as_bytes())
            .and_then(|_| datei.write_all(b"\n"))
            .and_then(|_| datei.sync_all())
            .map_err(|e| format!("Antwort nicht schreibbar: {pfad}: {e}"))?;
    }
    std::fs::rename(&zwischen, &ziel).map_err(|e| {
        let _ = std::fs::remove_file(&zwischen);
        format!("Antwort nicht umzubenennen: {pfad}: {e}")
    })
}

fn panik_text(fehler: &(dyn std::any::Any + Send)) -> String {
    if let Some(s) = fehler.downcast_ref::<&str>() {
        (*s).to_owned()
    } else if let Some(s) = fehler.downcast_ref::<String>() {
        s.clone()
    } else {
        "unbekannte Ursache".into()
    }
}

/// Kleiner Auftrag mit allen drei Loesern: bestaetigt, dass das Programm
/// auf diesem Rechner laeuft und rechnet (nicht nur startet).
fn pruefen() -> i32 {
    println!("copp_wrapper Stand {}, copp {COPP_VERSION}", auftrag::STAND);
    let mut zeilen = Vec::new();
    for loeser in ["topp3_socp", "topp3_lp", "copp3_socp"] {
        let probe = json!({
            "stand": auftrag::STAND, "loeser": loeser, "gelenke": ["a", "b"],
            "wegpunkte": [[0.0, 0.0], [1.0, 0.5], [1.5, 1.5]],
            "ueberschleifen_rad": 0.05,
            "grenzen": {"max_velocity": [1.0, 1.0], "max_acceleration": [2.0, 2.0], "max_jerk": [20.0, 20.0]},
            "stuetzstellen": {"abstand_rad": 0.05, "min": 31, "max": 101},
            "ziele": {"zeit": 1.0, "energie": 0.1},
        });
        let ergebnis = std::panic::catch_unwind(|| rechne(&probe.to_string()));
        match ergebnis {
            Ok(Ok(antwort)) => {
                zeilen.push(format!("{loeser} {:.3} s", antwort["dauer_s"].as_f64().unwrap_or(f64::NAN)));
            }
            Ok(Err(e)) => {
                println!("Fehler im Selbsttest ({loeser}): {e}");
                return 1;
            }
            Err(p) => {
                println!("Fehler im Selbsttest ({loeser}): interner Fehler: {}", panik_text(&*p));
                return 1;
            }
        }
    }
    println!("Selbsttest {}", zeilen.join(", "));
    println!("ok");
    0
}

fn main() {
    let argumente: Vec<String> = std::env::args().collect();
    if argumente.len() == 2 && argumente[1] == "--pruefen" {
        std::process::exit(pruefen());
    }
    if argumente.len() != 3 {
        eprintln!("Aufruf: copp_wrapper AUFTRAG.json ANTWORT.json");
        eprintln!("        copp_wrapper --pruefen");
        std::process::exit(2);
    }
    let ergebnis = std::panic::catch_unwind(|| {
        let text = std::fs::read_to_string(&argumente[1])
            .map_err(|e| format!("Auftrag fehlt oder ist nicht lesbar: {}: {e}", argumente[1]))?;
        rechne(&text)
    });
    let (antwort, ok) = match ergebnis {
        Ok(Ok(antwort)) => (antwort, true),
        Ok(Err(fehler)) => {
            eprintln!("Fehler: {fehler}");
            (json!({"ok": false, "fehler": fehler, "rechner": "copp_wrapper", "stand": auftrag::STAND}), false)
        }
        Err(p) => {
            let fehler = format!("interner Fehler: {}", panik_text(&*p));
            eprintln!("Fehler: {fehler}");
            (json!({"ok": false, "fehler": fehler, "rechner": "copp_wrapper", "stand": auftrag::STAND}), false)
        }
    };
    if let Err(e) = schreibe_antwort(&argumente[2], &antwort) {
        eprintln!("Fehler beim Schreiben: {e}");
        std::process::exit(1);
    }
    std::process::exit(if ok { 0 } else { 1 });
}
