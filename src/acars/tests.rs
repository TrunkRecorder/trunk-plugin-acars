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

/// What check_block is given: the bytes after the header, the CRC bytes and the end mark's place.
fn block_of(f: &Fields) -> (Vec<u8>, usize) {
    let frame = encode_frame(f, 0);
    let body = frame[5..frame.len() - 1].to_vec();
    let end = body.len() - 3;
    (body, end)
}

#[test]
fn a_block_as_received_needs_no_repair() {
    let (body, end) = block_of(&MSG);
    let rel = vec![1.0; body.len() * 8];
    let (raw, errors) = check_block(&body, &rel, end).unwrap();
    assert_eq!((raw, errors), (body[..=end].to_vec(), 0));
}

#[test]
fn acarsdecs_single_bit_fixes() {
    let (body, end) = block_of(&MSG);
    let rel = vec![1.0; body.len() * 8];
    // the bad-parity byte is found and its bit flipped back, wherever the reliability points
    let mut one = body.clone();
    one[20] ^= 0x10;
    assert_eq!(check_block(&one, &rel, end), Some((body[..=end].to_vec(), 1)));
    // three of them
    let mut three = body.clone();
    for (k, b) in [(3, 0x01), (15, 0x40), (30, 0x04)] {
        three[k] ^= b;
    }
    assert_eq!(check_block(&three, &rel, end), Some((body[..=end].to_vec(), 3)));
    // a flipped bit in a CRC byte leaves the text alone
    let mut crc = body.clone();
    crc[end + 1] ^= 0x20;
    assert_eq!(check_block(&crc, &rel, end), Some((body[..=end].to_vec(), 1)));
    // two flips in one byte keep its parity: the CRC alone says so
    let mut two = body.clone();
    two[17] ^= 0x44;
    assert_eq!(check_block(&two, &rel, end), Some((body[..=end].to_vec(), 2)));
}

#[test]
fn the_least_reliable_bits_are_flipped_when_there_are_too_many_to_fix_blindly() {
    let (body, end) = block_of(&MSG);
    let mut rel = vec![1.0; body.len() * 8];
    let mut bad = body.clone();
    for (n, k) in [14usize, 16, 18, 20, 22].into_iter().enumerate() {
        bad[k] ^= 1 << (n + 1);
        rel[8 * k + n + 1] = 0.1; // the demod was unsure of each
    }
    assert_eq!(check_block(&bad, &rel, end), Some((body[..=end].to_vec(), 5)));
    // sure of them all, there is nothing to go on
    assert_eq!(check_block(&bad, &vec![1.0; body.len() * 8], end), None);
}

#[test]
fn a_repair_must_still_look_like_acars() {
    let (mut body, end) = block_of(&MSG);
    // the aircraft address is made of control characters, and a CRC to match
    for k in 1..8 {
        body[k] = with_odd_parity(0x05);
    }
    let mut crc = 0u16;
    for &b in &body[..=end] {
        crc = update_crc16(crc, b);
    }
    body[end + 1] = crc as u8;
    body[end + 2] = (crc >> 8) as u8;
    let rel = vec![1.0; body.len() * 8];
    // as received it passes; with a bit off it is not repaired into that
    assert!(check_block(&body, &rel, end).is_some());
    body[3] ^= 0x01;
    assert_eq!(check_block(&body, &rel, end), None);
}

#[test]
fn noise_gives_no_messages() {
    for (seed, level) in [(1u64, 0.1), (2, 0.3), (3, 1.0), (4, 3.0)] {
        let mut n = Noise(seed);
        let env: Vec<f32> = (0..22050 * 5).map(|_| (n.gauss() * level) as f32).collect();
        let msgs = decode_all(22050.0, &env, 1000);
        assert!(msgs.is_empty(), "noise at {level}: {msgs:?}");
    }
}

#[test]
fn noise_with_an_unmodulated_carrier_gives_no_messages() {
    for (seed, level) in [(5u64, 0.1), (6, 0.3), (7, 1.0)] {
        let mut n = Noise(seed);
        // a steady mark tone (all ones) and a steady space tone, each with noise on it
        for tone in [2400.0, 1200.0] {
            let env: Vec<f32> = (0..22050 * 5)
                .map(|i| (0.9 * (2.0 * PI * tone * i as f64 / 22050.0).sin() + n.gauss() * level) as f32)
                .collect();
            let msgs = decode_all(22050.0, &env, 1000);
            assert!(msgs.is_empty(), "{tone} Hz with noise at {level}: {msgs:?}");
        }
    }
}

/// acarsdec's own sample (four channels of a recording, with what acarsdec printed):
/// TEST_CAPTURES names the folder with acars-test-ch1.wav to ch4.
#[test]
fn acarsdecs_sample_gives_what_acarsdec_gave() {
    let dir = std::env::var("TEST_CAPTURES").unwrap_or_default();
    if !std::path::Path::new(&format!("{dir}/acars-test-ch1.wav")).exists() {
        eprintln!("skipping: no acarsdec sample in {dir:?}");
        return;
    }
    let heard = |ch: u32| -> Vec<(char, String, String, String, Option<char>, String, String)> {
        let data = std::fs::read(format!("{dir}/acars-test-ch{ch}.wav")).unwrap();
        let rate = u32::from_le_bytes(data[24..28].try_into().unwrap()) as f64;
        let samples: Vec<f32> = data[44..].chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0).collect();
        decode_all(rate, &samples, 4096)
            .into_iter()
            .map(|m| (m.mode, m.registration, m.flight, m.label, m.ack, m.message_no, m.text))
            .collect()
    };
    let one = |mode, reg: &str, flight: &str, label: &str, ack, no: &str| (mode, reg.to_string(), flight.to_string(), label.to_string(), ack, no.to_string());
    let strip = |v: Vec<(char, String, String, String, Option<char>, String, String)>| v.into_iter().map(|(a, b, c, d, e, f, _)| (a, b, c, d, e, f)).collect::<Vec<_>>();

    let ch1 = heard(1);
    assert!(ch1[0].6.starts_with("#DFB"), "{:?}", ch1[0].6);
    assert_eq!(strip(ch1), [one('G', "F-GTAE", "AF7728", "H1", None, "D65C"), one('x', "LN-DYY", "", "_d", Some('5'), "")]);
    assert_eq!(strip(heard(2)), [one('E', "PH-BXR", "KL1681", "5V", None, "S53A"), one('E', "LN-DYY", "DY083J", "Q0", None, "S47A")]);
    assert_eq!(strip(heard(3)), [one('2', "G-DBCK", "BA031T", "_d", Some('W'), "S64A"), one('E', "G-DBCK", "BA031T", "Q0", None, "S63A")]);
    assert_eq!(strip(heard(4)), [one('2', "LN-DYY", "DY083J", "Q0", None, "S46A")]);
}
