//! Tests. The synthesizer mirrors the TS one: it inverts the demodulator so the signal
//! it builds is guaranteed to decode, then the decoder is run on that signal at various
//! rates, chunkings and impairments.

use super::*;
use std::f64::consts::PI;

#[derive(Clone)]
pub(crate) struct Fields {
    mode: char,
    reg: &'static str,
    ack: u8,
    label: &'static str,
    bid: char,
    text: &'static str,
    msg_no: &'static str,
    flight: &'static str,
    etb: bool,
}

pub(crate) const MSG: Fields = Fields {
    mode: '2',
    reg: "N817NN",
    ack: 0x15,
    label: "H1",
    bid: '2',
    text: "HELLO FROM ACARS SIM",
    msg_no: "M01A",
    flight: "UAL123",
    etb: false,
};

fn with_odd_parity(v: u8) -> u8 {
    let v = v & 0x7f;
    if parity8(v) { v } else { v | 0x80 }
}

fn encode_frame(f: &Fields, preamble: usize) -> Vec<u8> {
    let mut body: Vec<u8> = Vec::new();
    let pc = |body: &mut Vec<u8>, c: char| body.push(with_odd_parity(c as u8));
    pc(&mut body, f.mode);
    let reg = &f.reg[..f.reg.len().min(7)];
    let padded = format!("{}{}", ".".repeat(7 - reg.len()), reg);
    for c in padded.chars() {
        pc(&mut body, c);
    }
    body.push(with_odd_parity(f.ack));
    let label = format!("{:<2}", f.label);
    for c in label.chars().take(2) {
        pc(&mut body, c);
    }
    pc(&mut body, f.bid);
    body.push(with_odd_parity(STX));
    let down = f.bid.is_ascii_digit();
    let mut region = String::new();
    if down {
        region += &format!("{:<4}", f.msg_no)[..4];
        region += &format!("{:<6}", f.flight)[..6];
    }
    region += f.text;
    for c in region.chars() {
        pc(&mut body, c);
    }
    body.push(if f.etb { ETB } else { ETX });
    let mut crc = 0u16;
    for &b in &body {
        crc = update_crc16(crc, b);
    }
    let mut frame = vec![0xffu8; preamble];
    frame.extend([0x2b | 0x80, 0x2a, SYN, SYN, SOH]);
    frame.extend(body);
    frame.push(crc as u8);
    frame.push((crc >> 8) as u8);
    frame.push(DEL);
    frame
}

fn bits(bytes: &[u8]) -> Vec<u8> {
    bytes.iter().flat_map(|b| (0..8).map(move |i| (b >> i) & 1)).collect()
}

/// Continuous-phase MSK tones as a zero-mean envelope (depth * sin) at `rate`. The
/// phase is evaluated at exact sample times (symbol edges fall between samples).
fn tones_to_envelope(signs: &[i8], rate: f64, depth: f64) -> Vec<f32> {
    let sps = rate / 2400.0;
    let n = (signs.len() as f64 * sps).round() as usize;
    let mut out = Vec::with_capacity(n);
    let mut sym_start_phase = 0.0f64; // phase at the start of symbol `si`
    let mut si = 0usize;
    for k in 0..n {
        let t = k as f64 / sps; // in symbols
        while si + 1 < signs.len() && t >= (si + 1) as f64 {
            sym_start_phase += 2.0 * PI * (MSKFREQCNTR + signs[si] as f64 * 600.0) / 2400.0;
            si += 1;
        }
        let dphi = 2.0 * PI * (MSKFREQCNTR + signs[si] as f64 * 600.0) / 2400.0;
        let ph = sym_start_phase + dphi * (t - si as f64);
        out.push((depth * ph.sin()) as f32);
    }
    out
}

/// Demod bits for a 12 kHz envelope through the same DC blocker the decoder uses.
fn raw_bits(env: &[f32]) -> Vec<u8> {
    let mut ch = Channel::new();
    ch.raw_out = Some(Vec::new());
    let alpha = 1.0 / (DC_TAU * ACARS_INTRATE);
    let mut dc = env.first().copied().unwrap_or(0.0) as f64;
    for &x in env {
        dc += (x as f64 - dc) * alpha;
        ch.demod_sample((x as f64 - dc) as f32);
    }
    ch.raw_out.unwrap()
}

fn synth_signs(f: &Fields, preamble_symbols: usize) -> Vec<i8> {
    let frame_bits = bits(&encode_frame(f, 0));
    let p = preamble_symbols;
    let base = p + 1;
    let mut signs: Vec<i8> = vec![1; p];
    let pre = raw_bits(&tones_to_envelope(&signs, ACARS_INTRATE, 0.9));
    let pol = pre[pre.len() - 6..].iter().map(|&b| b as u32).sum::<u32>() >= 3;
    let target: Vec<u8> = frame_bits.iter().map(|&b| if pol { b } else { 1 - b }).collect();
    for (i, &t) in target.iter().enumerate() {
        let mut ok = false;
        for cand in [1i8, -1] {
            signs.push(cand);
            let mut trial = signs.clone();
            trial.extend([1, 1, 1]);
            let out = raw_bits(&tones_to_envelope(&trial, ACARS_INTRATE, 0.9));
            if out.get(base + i) == Some(&t) {
                ok = true;
                break;
            }
            signs.pop();
        }
        assert!(ok, "synthesis failed at frame bit {i}");
    }
    signs.extend([1i8; 24]);
    signs
}

/// The tone sequence for a message, cached per distinct message text/fields.
pub(crate) fn signs_for(f: &Fields) -> Vec<i8> {
    synth_signs(f, 200)
}

pub(crate) fn envelope_at(signs: &[i8], rate: f64) -> Vec<f32> {
    tones_to_envelope(signs, rate, 0.9)
}

fn decode_all(rate: f64, env: &[f32], chunk: usize) -> Vec<Message> {
    let mut a = Acars::new(rate);
    let mut out = Vec::new();
    for c in env.chunks(chunk) {
        a.push(c, &mut out);
    }
    a.flush(&mut out);
    out
}

fn check_msg(m: &Message) {
    assert_eq!(m.mode, '2');
    assert_eq!(m.registration, "N817NN");
    assert_eq!(m.ack, None);
    assert_eq!(m.label, "H1");
    assert_eq!(m.block_id, Some('2'));
    assert_eq!(m.message_no, "M01A");
    assert_eq!(m.flight, "UAL123");
    assert_eq!(m.text, "HELLO FROM ACARS SIM");
    assert!(!m.more);
    assert_eq!(m.errors, 0);
}

/// Deterministic noise generator (LCG), approx gaussian by summing 12 uniforms.
struct Noise(u64);
impl Noise {
    fn uni(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 33) as f64) / (1u64 << 31) as f64
    }
    fn gauss(&mut self) -> f64 {
        (0..12).map(|_| self.uni()).sum::<f64>() - 6.0
    }
}

#[test]
fn crc_appended_low_byte_first_gives_zero() {
    let data = [0x82u8, 0x2e, 0x4e, 0x38, 0x31];
    let mut crc = 0u16;
    for &b in &data {
        crc = update_crc16(crc, b);
    }
    let mut check = 0u16;
    for &b in &data {
        check = update_crc16(check, b);
    }
    check = update_crc16(check, crc as u8);
    check = update_crc16(check, (crc >> 8) as u8);
    assert_eq!(check, 0);
}

#[test]
fn encoded_frame_crc_self_checks() {
    let mut frame = encode_frame(&MSG, 0);
    assert_eq!(frame.pop(), Some(0x7f));
    let hi = frame.pop().unwrap();
    let lo = frame.pop().unwrap();
    let mut crc = 0u16;
    for &b in &frame[5..] {
        crc = update_crc16(crc, b);
    }
    crc = update_crc16(crc, lo);
    crc = update_crc16(crc, hi);
    assert_eq!(crc, 0);
}

#[test]
fn loopback_12k_exact_fields() {
    let env = envelope_at(&signs_for(&MSG), 12000.0);
    let msgs = decode_all(12000.0, &env, env.len());
    assert_eq!(msgs.len(), 1, "{msgs:?}");
    check_msg(&msgs[0]);
}

#[test]
fn uplink_has_no_flight_split() {
    let up = Fields { mode: '2', reg: "N901XY", ack: b'A', label: "5Z", bid: 'M', text: "UPLINK TEST", msg_no: "", flight: "", etb: false };
    let env = envelope_at(&signs_for(&up), 12000.0);
    let msgs = decode_all(12000.0, &env, env.len());
    assert_eq!(msgs.len(), 1, "{msgs:?}");
    let m = &msgs[0];
    assert_eq!(m.registration, "N901XY");
    assert_eq!(m.text, "UPLINK TEST");
    assert_eq!(m.ack, Some('A'));
    assert_eq!(m.block_id, Some('M'));
    assert_eq!(m.message_no, "");
    assert_eq!(m.flight, "");
}

#[test]
fn etb_sets_more() {
    let f = Fields { etb: true, ..MSG };
    let env = envelope_at(&signs_for(&f), 12000.0);
    let msgs = decode_all(12000.0, &env, env.len());
    assert_eq!(msgs.len(), 1);
    assert!(msgs[0].more);
    assert_eq!(msgs[0].text, "HELLO FROM ACARS SIM");
}

#[test]
fn synthesized_signs_have_constant_mark_preamble() {
    let signs = signs_for(&MSG);
    assert!(signs.len() > 200);
    assert!(signs[..180].iter().all(|&s| s == 1));
}

#[test]
fn input_rates_22050_12000_48000() {
    let signs = signs_for(&MSG);
    for rate in [22050.0, 12000.0, 48000.0] {
        let env = envelope_at(&signs, rate);
        let msgs = decode_all(rate, &env, env.len());
        assert_eq!(msgs.len(), 1, "rate {rate}: {msgs:?}");
        check_msg(&msgs[0]);
    }
}

#[test]
fn small_uneven_chunks_match_one_push() {
    let signs = signs_for(&MSG);
    let env = envelope_at(&signs, 22050.0);
    let whole = decode_all(22050.0, &env, env.len());
    let mut a = Acars::new(22050.0);
    let mut out = Vec::new();
    let mut i = 0;
    let mut n = 0;
    while i < env.len() {
        let len = [137usize, 1, 500, 64, 3][n % 5].min(env.len() - i);
        a.push(&env[i..i + len], &mut out);
        i += len;
        n += 1;
    }
    a.flush(&mut out);
    assert_eq!(out.len(), 1);
    assert_eq!(out, whole);
    // fixed 137-sample chunks too
    assert_eq!(decode_all(22050.0, &env, 137), whole);
}

#[test]
fn two_messages_separated_by_silence() {
    let other = Fields { reg: "N123AB", text: "SECOND MESSAGE", flight: "DAL42", msg_no: "S02B", ..MSG };
    let e1 = envelope_at(&signs_for(&MSG), 22050.0);
    let e2 = envelope_at(&signs_for(&other), 22050.0);

    // with a flush between (carrier dropped)
    let mut a = Acars::new(22050.0);
    let mut out = Vec::new();
    a.push(&e1, &mut out);
    a.flush(&mut out);
    a.push(&e2, &mut out);
    a.flush(&mut out);
    assert_eq!(out.len(), 2, "{out:?}");
    assert_eq!(out[0].registration, "N817NN");
    assert_eq!(out[1].registration, "N123AB");
    assert_eq!(out[1].text, "SECOND MESSAGE");
    assert_eq!(out[1].flight, "DAL42");

    // the same message twice in a row is two messages once flushed between
    let mut a = Acars::new(22050.0);
    let mut out = Vec::new();
    a.push(&e1, &mut out);
    a.flush(&mut out);
    a.push(&e1, &mut out);
    a.flush(&mut out);
    assert_eq!(out.len(), 2);

    // and with only zeros between, no flush
    let mut both = e1.clone();
    both.extend(std::iter::repeat(0.0f32).take(22050 / 2));
    both.extend(&e2);
    let msgs = decode_all(22050.0, &both, 1000);
    assert_eq!(msgs.len(), 2, "{msgs:?}");
    assert_eq!(msgs[1].registration, "N123AB");
}

#[test]
fn moderate_noise() {
    let signs = signs_for(&MSG);
    let mut env = envelope_at(&signs, 22050.0);
    // signal rms = 0.9/sqrt2 ~ 0.64; noise rms 0.15 is about 12.6 dB SNR
    let mut n = Noise(12345);
    for x in env.iter_mut() {
        *x += (n.gauss() * 0.15) as f32;
    }
    let msgs = decode_all(22050.0, &env, 1024);
    assert_eq!(msgs.len(), 1, "{msgs:?}");
    check_msg(&msgs[0]);
}

#[test]
fn dc_offset_and_scale_do_not_matter() {
    let signs = signs_for(&MSG);
    let env = envelope_at(&signs, 22050.0);
    for (gain, dc) in [(0.37f32, 0.2f32), (5.0, -3.0), (0.05, 0.0), (1.0, 1.0)] {
        let v: Vec<f32> = env.iter().map(|&x| x * gain + dc).collect();
        let msgs = decode_all(22050.0, &v, 777);
        assert_eq!(msgs.len(), 1, "gain {gain} dc {dc}: {msgs:?}");
        check_msg(&msgs[0]);
    }
}

#[test]
fn real_capture_if_present() {
    // acarsdec-style recording: mono 16-bit PCM audio (the AM-detected signal).
    // (A capture of your own: TEST_CAPTURES names the folder it is in.)
    let path = format!("{}/acars.wav", std::env::var("TEST_CAPTURES").unwrap_or_default());
    let Ok(data) = std::fs::read(&path) else {
        eprintln!("skipping: no ACARS capture at {path}");
        return;
    };
    assert!(data.len() > 44 && &data[0..4] == b"RIFF");
    let rate = u32::from_le_bytes(data[24..28].try_into().unwrap()) as f64;
    let ch = u16::from_le_bytes(data[22..24].try_into().unwrap()) as usize;
    let samples: Vec<f32> = data[44..]
        .chunks_exact(2 * ch)
        .map(|c| i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0)
        .collect();
    let msgs = decode_all(rate, &samples, 4096);
    assert!(!msgs.is_empty(), "no messages decoded from {path}");
}
