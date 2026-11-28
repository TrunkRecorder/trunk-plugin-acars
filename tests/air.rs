//! Taps recorded off the air (tests/air: `am.envelope`, 60 s of 130.025, 131.125 and 131.55 MHz
//! near DCA on 2026-11-28, on an RTL-SDR): what decodes of them must not get worse.

use trunk_plugin_acars::{wav, Acars, Message};

fn decode(name: &str) -> Vec<Message> {
    let (rate, pcm) = wav::read(&format!("{}/tests/air/{name}", env!("CARGO_MANIFEST_DIR"))).expect("a 16-bit mono WAV");
    let mut a = Acars::new(rate as f64);
    let mut out = Vec::new();
    let audio: Vec<f32> = pcm.iter().map(|&v| v as f32 / 32768.0).collect();
    a.push(&audio, &mut out);
    a.flush(&mut out);
    out
}

#[test]
fn the_messages_heard_decode() {
    let flight = |name: &str| decode(name).into_iter().map(|m| (m.registration, m.flight, m.label, m.message_no)).collect::<Vec<_>>();
    let one = |r: &str, f: &str, l: &str, n: &str| vec![(r.to_string(), f.to_string(), l.to_string(), n.to_string())];
    assert_eq!(flight("39_130025000-tap_7.am.envelope.wav"), one("N718FR", "F93855", "21", "M39A"));
    assert_eq!(flight("45_130025000-tap_8.am.envelope.wav"), one("N718FR", "F93855", "22", "M40A"));
    assert_eq!(flight("37_131550000-tap_5.am.envelope.wav"), one("N838LJ", "XA0038", "Q0", "M06A"));
    let squitter = decode("13_131550000-tap_2.am.envelope.wav");
    assert_eq!(squitter.iter().map(|m| (m.label.as_str(), m.text.as_str())).collect::<Vec<_>>(), [("SQ", "02XADCAKDCA13851N07703WV136975/ARINC")]);
    assert_eq!(decode("39_130025000-tap_7.am.envelope.wav")[0].text, "POSN 38.397W 75.550, 200,132754,27234,27617,  54,-36,152736,KMCO");
}

fn decode_from(name: &str, skip: usize) -> Vec<Message> {
    let (rate, pcm) = wav::read(&format!("{}/tests/air/{name}", env!("CARGO_MANIFEST_DIR"))).expect("a 16-bit mono WAV");
    let mut a = Acars::new(rate as f64);
    let mut out = Vec::new();
    let audio: Vec<f32> = pcm[skip..].iter().map(|&v| v as f32 / 32768.0).collect();
    a.push(&audio, &mut out);
    a.flush(&mut out);
    out
}

/// A strong burst (17 dB over the noise: Lynx Air, N509AE) that decodes whatever sample
/// the stream starts on.
#[test]
fn a_strong_burst_decodes_whatever_its_start() {
    for skip in 0..12 {
        let out = decode_from("6_131125000-tap_1.am.envelope.wav", skip);
        assert_eq!(out.iter().map(|m| m.registration.as_str()).collect::<Vec<_>>(), ["N509AE"], "start {skip} samples in");
    }
}

/// Two weak blocks from the same flight, a few bits wrong in each as received: only the
/// soft repair (flipping the least reliable bits) gets them.
#[test]
fn weak_blocks_are_repaired() {
    for skip in 0..12 {
        let out = decode_from("30_131125000-tap_4.am.envelope.wav", skip);
        assert_eq!(out.len(), 1, "start {skip} samples in");
        let m = &out[0];
        assert_eq!((m.registration.as_str(), m.label.as_str(), m.message_no.as_str(), m.flight.as_str()), ("N509AE", "5Z", "M36A", "OH5261"));
        assert_eq!(m.text, "/ACKPLS THANKS ");
        assert!(m.errors > 0);
    }
    let out = decode_from("39_131125000-tap_6.am.envelope.wav", 0);
    assert_eq!(out.len(), 1);
    let m = &out[0];
    assert_eq!((m.registration.as_str(), m.label.as_str(), m.message_no.as_str(), m.flight.as_str()), ("N509AE", "5Z", "M37A", "OH5261"));
    assert_eq!(m.text, "/TXT \r\nWILL DO");
    // not at every start, though: 9 of the 12 as measured
    let at = (0..12).filter(|&skip| decode_from("39_131125000-tap_6.am.envelope.wav", skip).len() == 1).count();
    assert!(at >= 9, "decoded from {at} of 12 starts");
}
