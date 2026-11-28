//! Decode ACARS from saved `am.envelope` tap files: `cargo run --release --example decode -- <file.wav>…`
//! (16-bit mono WAV, as the recorder's `taps` setting saves them).

use trunk_plugin_acars::Acars;

fn main() {
    for path in std::env::args().skip(1) {
        let Some((rate, samples)) = trunk_plugin_acars::wav::read(&path) else {
            eprintln!("{path}: not a 16-bit mono WAV");
            continue;
        };
        let mut a = Acars::new(rate as f64);
        let mut out = Vec::new();
        let audio: Vec<f32> = samples.iter().map(|&v| v as f32 / 32768.0).collect();
        a.push(&audio, &mut out);
        a.flush(&mut out);
        println!("{path}: {} message(s)", out.len());
        for m in out {
            println!(
                "  mode {} reg {} flight {} label {} block {:?} ack {:?} msg {} more {}: {:?}",
                m.mode, m.registration, m.flight, m.label, m.block_id, m.ack, m.message_no, m.more, m.text
            );
        }
    }
}
