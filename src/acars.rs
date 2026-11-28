//! ACARS demodulator and decoder, ported from argusrf's `web/src/dsp/acars.ts`, which is
//! itself a port of acarsdec's `msk.c` (MSK demod) and `acars.c` (frame state machine,
//! parity and CRC checks).
//!
//! The signal is AM with a 2400 bit/s MSK subcarrier (1200 Hz space, 2400 Hz mark). The
//! caller supplies the AM detector's envelope; this module resamples it to 12 kHz (the
//! rate acarsdec's constants are tuned for), runs the demod verbatim and checks frames.
//!
//! Streaming: input arrives in chunks. The original tries four sub-sample resampling
//! phases over a whole buffer; here eight demodulators run in parallel, their carrier loops
//! and bit clocks starting an eighth of a turn apart, and a message found by more than one is
//! emitted once. They run from the first sample and the header (with its pre-key) is looked
//! for among the bits, with a few bit errors allowed. A block failing parity or CRC is
//! repaired where it can be (acarsdec's single-bit fixes, then the least reliable bits).

use std::f64::consts::PI;
use std::sync::OnceLock;

/// The rate acarsdec's MSK demod runs at; its constants are tuned for it.
pub const ACARS_INTRATE: f64 = 12000.0;
const MSKFREQMARK: f64 = 2400.0;
const MSKFREQSPACE: f64 = 1200.0;
const MSKFREQCNTR: f64 = (MSKFREQSPACE + MSKFREQMARK) / 2.0;

const BITLEN: usize = 10; // ceil(12000 / 1200)
const MFLTOVER: usize = 240;
const MFLTLEN: usize = BITLEN * MFLTOVER + 1;

const PLLKI: f64 = 71e-7 / BITLEN as f64;
const PLLKP: f64 = 60e-3 / BITLEN as f64;

/// Candidates: carrier loop (and bit clock) starting phases, in eighths of a turn.
const PHASES: usize = 8;
/// Time constant of the DC blocker in front of the resampler, seconds.
const DC_TAU: f64 = 0.05;
/// A message with identical content seen again within this long is a duplicate, seconds.
const DEDUPE_S: f64 = 1.0;

fn matched_filter() -> &'static [f32] {
    static H: OnceLock<Vec<f32>> = OnceLock::new();
    H.get_or_init(|| {
        (0..MFLTLEN)
            .map(|i| (PI * MSKFREQSPACE * i as f64 / ACARS_INTRATE / MFLTOVER as f64).sin() as f32)
            .collect()
    })
}

fn crc_table() -> &'static [u16; 256] {
    static T: OnceLock<[u16; 256]> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = [0u16; 256];
        for (n, e) in t.iter_mut().enumerate() {
            let mut c = n as u16;
            for _ in 0..8 {
                c = if c & 1 != 0 { (c >> 1) ^ 0x8408 } else { c >> 1 };
            }
            *e = c;
        }
        t
    })
}

/// acarsdec `update_crc16`.
pub fn update_crc16(crc: u16, c: u8) -> u16 {
    (crc >> 8) ^ crc_table()[((crc as u8) ^ c) as usize]
}

/// acarsdec `parity8`: true when the byte has odd parity (the valid ACARS state).
fn parity8(x: u8) -> bool {
    x.count_ones() & 1 == 1
}

const SYN: u8 = 0x16;
const SOH: u8 = 0x01;
const STX: u8 = 0x02;
const ETX: u8 = 0x03 | 0x80;
const ETB: u8 = 0x17 | 0x80;
const DEL: u8 = 0x7f;

const TXTMINLEN: usize = 13; // mode + addr[7] + ack + label[2] + bid + sot
const TXTMAXLEN: usize = TXTMINLEN + 224;

/// One decoded ACARS block.
#[derive(Clone, Debug, PartialEq)]
pub struct Message {
    pub mode: char,
    /// Aircraft address, leading `.` padding stripped.
    pub registration: String,
    /// Technical acknowledge; `None` for NAK.
    pub ack: Option<char>,
    pub label: String,
    /// Block id; `None` when the byte was zero.
    pub block_id: Option<char>,
    /// Downlink message number (4 chars), empty for uplinks or when absent.
    pub message_no: String,
    /// Downlink flight id (trimmed), empty for uplinks or when absent.
    pub flight: String,
    pub text: String,
    /// Ended with ETB: more blocks follow.
    pub more: bool,
    /// Bits flipped to make the block pass parity and CRC; 0 when it did as received.
    pub errors: u32,
    /// Added: signal power level from the demod's EMA, dB (relative to the input scale).
    pub level_db: f32,
    /// Added: long-term noise floor outside messages, dB (relative to the input scale).
    pub noise_db: f32,
}

impl Message {
    /// Content equality, ignoring the level/noise readings (which differ per candidate).
    fn same_content(&self, o: &Message) -> bool {
        self.mode == o.mode
            && self.registration == o.registration
            && self.ack == o.ack
            && self.label == o.label
            && self.block_id == o.block_id
            && self.message_no == o.message_no
            && self.flight == o.flight
            && self.text == o.text
            && self.more == o.more
    }
}

/// The 40 bits that open a block, in the order they arrive (each byte least significant bit
/// first): '+'|0x80, '*', SYN, SYN, SOH. The oldest bit is the most significant of 40.
const HEADER: u64 = {
    let bytes = [0x2b | 0x80, 0x2a, SYN, SYN, SOH];
    let mut h = 0u64;
    let mut i = 0;
    while i < 40 {
        h |= (((bytes[i / 8] >> (i % 8)) & 1) as u64) << (39 - i);
        i += 1;
    }
    h
};
const HEADER_MASK: u64 = (1 << 40) - 1;
/// Bit errors tolerated in the header.
const HEADER_ERRORS: u32 = 3;
/// Of the 64 bits before the header (the 0xFF pre-key), this many must be marks.
const PREKEY_MIN: u32 = 56;
/// Bits kept before a header can be recognised: 64 pre-key and the 40 of the header.
const HEADER_SPAN: u64 = 104;

/// Most combinations of bit flips the soft repair tries on a block.
const SOFT_TRIES: usize = 64;
/// Most bytes failing parity that the soft repair takes on.
const SOFT_MAX_BAD: usize = 8;
/// Weakest bits tried in each byte failing parity.
const SOFT_BITS: usize = 2;
/// Weakest bits of the two CRC bytes of which one may be flipped.
const SOFT_CRC_BITS: usize = 4;
/// Most bytes failing parity that acarsdec's hard repair takes on.
const HARD_MAX_BAD: usize = 3;

/// acarsdec's `syndrom`: the CRC residue a single flipped bit leaves, indexed
/// `8 * (bytes after it, CRC included) + bit`; the CRC bytes' own bits come first.
fn syndromes() -> &'static [u16] {
    static T: OnceLock<Vec<u16>> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = vec![0u16; (TXTMAXLEN + 4) * 8];
        for bit in 0..8 {
            t[bit] = update_crc16(0, 1 << bit);
        }
        for pos in 1..TXTMAXLEN + 4 {
            for bit in 0..8 {
                t[pos * 8 + bit] = update_crc16(t[(pos - 1) * 8 + bit], 0);
            }
        }
        t
    })
}

/// Force STX/ETX on the SOT byte (acars.c), then CRC over the text and the two CRC bytes: 0 when good.
fn block_crc(raw: &[u8], crc: [u8; 2]) -> u16 {
    let mut c = 0u16;
    for &b in raw {
        c = update_crc16(c, b);
    }
    update_crc16(update_crc16(c, crc[0]), crc[1])
}

/// acarsdec `fixprerr`: undo single-bit errors in the bytes failing parity, one flip each, so
/// the CRC comes out right (or off by a bit of its own bytes). Flips `raw` when it succeeds.
fn fix_parity(raw: &mut [u8], crc: u16, bad: &[usize]) -> bool {
    let syn = syndromes();
    let Some((&k, rest)) = bad.split_first() else {
        return crc == 0 || syn[..16].contains(&crc);
    };
    for i in 0..8 {
        if fix_parity(raw, crc ^ syn[i + 8 * (raw.len() - k + 1)], rest) {
            raw[k] ^= 1 << i;
            return true;
        }
    }
    false
}

/// acarsdec `fixdberr`: parity is clean but the CRC is not. Either the CRC bytes themselves
/// are off by a bit, or one byte has two flipped bits.
fn fix_double(raw: &mut [u8], crc: u16) -> bool {
    let syn = syndromes();
    if syn[..16].contains(&crc) {
        return true;
    }
    for k in 0..raw.len() {
        let bo = 8 * (raw.len() - k + 1);
        for i in 0..8 {
            for j in 0..8 {
                if i != j && crc ^ syn[i + bo] ^ syn[j + bo] == 0 {
                    raw[k] ^= (1 << i) ^ (1 << j);
                    return true;
                }
            }
        }
    }
    false
}

/// A repaired block must still look like ACARS: a printable mode, an aircraft address of
/// letters, digits, '-' and '.', a label of printable characters (or DEL) and a printable ack.
fn plausible(raw: &[u8]) -> bool {
    let raw: Vec<u8> = raw.iter().take(TXTMINLEN).map(|b| b & 0x7f).collect();
    let printable = |b: u8| (0x20..0x7f).contains(&b);
    printable(raw[0])
        && raw[1..8].iter().all(|&b| b.is_ascii_alphanumeric() || b == b'-' || b == b'.')
        && (printable(raw[8]) || raw[8] == 0x15)
        && printable(raw[9])
        && (printable(raw[10]) || raw[10] == DEL)
        && (printable(raw[11]) || raw[11] == 0)
}

/// Parity of every byte, the SOT byte aside, and the bad ones' positions.
fn parity_errors(raw: &[u8]) -> Vec<usize> {
    (0..raw.len()).filter(|&i| i != 12 && !parity8(raw[i])).collect()
}

fn force_sot(raw: &mut [u8]) {
    raw[12] &= ETX | STX;
    raw[12] |= ETX & STX;
}

/// Parity + CRC check (acars.c blk_thread) with repair. `body` holds the bytes after the
/// header up to the two CRC bytes after the end mark at `end`; `rel` is the reliability of
/// each bit of it (eight per byte). Returns the corrected bytes and how many bits were flipped.
fn check_block(body: &[u8], rel: &[f32], end: usize) -> Option<(Vec<u8>, u32)> {
    let mut raw = body[..=end].to_vec();
    let crc = [body[end + 1], body[end + 2]];
    if raw.len() < TXTMINLEN {
        return None;
    }
    force_sot(&mut raw);
    let bad = parity_errors(&raw);
    let c = block_crc(&raw, crc);
    if bad.is_empty() && c == 0 {
        return Some((raw, 0));
    }

    // acarsdec's repair: one flip in each byte failing parity, or a double flip in one byte
    if bad.len() <= HARD_MAX_BAD {
        let mut fixed = raw.clone();
        let ok = if bad.is_empty() { fix_double(&mut fixed, c) } else { fix_parity(&mut fixed, c, &bad) };
        if ok && parity_errors(&fixed).is_empty() && plausible(&fixed) {
            let flips = fixed.iter().zip(&raw).map(|(a, b)| (a ^ b).count_ones()).sum::<u32>();
            let left = (block_crc(&fixed, crc) != 0) as u32;
            return Some((fixed, flips + left));
        }
    }

    // soft repair: flip the least reliable bits
    if bad.len() > SOFT_MAX_BAD {
        return None;
    }
    let weakest = |k: usize, n: usize| {
        let mut order: Vec<usize> = (0..8).collect();
        order.sort_by(|&a, &b| rel[8 * k + a].total_cmp(&rel[8 * k + b]));
        order.truncate(n);
        order
    };
    let options: Vec<Vec<usize>> = bad.iter().map(|&k| weakest(k, SOFT_BITS)).collect();
    let mut crc_bits: Vec<(usize, usize)> = (end + 1..end + 3).flat_map(|k| (0..8).map(move |b| (k, b))).collect();
    crc_bits.sort_by(|a, b| rel[8 * a.0 + a.1].total_cmp(&rel[8 * b.0 + b.1]));
    crc_bits.truncate(SOFT_CRC_BITS);
    let extras: Vec<Option<(usize, usize)>> = std::iter::once(None).chain(crc_bits.into_iter().map(Some)).collect();

    let mut tries = 0;
    for pick in 0..1usize << bad.len() * (SOFT_BITS - 1) {
        for extra in &extras {
            tries += 1;
            if tries > SOFT_TRIES {
                return None;
            }
            let mut a = raw.clone();
            let mut tail = crc;
            for (n, &k) in bad.iter().enumerate() {
                // first byte failing parity varies slowest
                let shift = (bad.len() - 1 - n) * (SOFT_BITS - 1);
                a[k] ^= 1 << options[n][(pick >> shift) & (SOFT_BITS - 1)];
            }
            let mut flips = bad.len() as u32;
            if let Some((k, b)) = *extra {
                tail[k - end - 1] ^= 1 << b;
                flips += 1;
            }
            if parity_errors(&a).is_empty() && block_crc(&a, tail) == 0 && plausible(&a) {
                return Some((a, flips));
            }
        }
    }
    None
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum State {
    /// Looking for the header.
    Search,
    /// Collecting a block's bytes.
    Body,
}

/// One ACARS channel: the MSK demod state and frame state machine (acarsdec `channel_t`).
struct Channel {
    inb_re: [f32; BITLEN],
    inb_im: [f32; BITLEN],
    idx: usize,
    msk_phi: f64,
    msk_dphi: f64,
    msk_df: f64,
    msk_clk: f64,
    msk_s: u32,
    msk_mag: f64,
    msk_pwr: f64,
    msk_nf: f64,
    /// The last 128 demodulated bits, the newest in the lowest bit, before any inversion.
    hist: u128,
    bits_seen: u64,
    outbits: u8,
    nbits: u32,
    state: State,
    /// The header was heard upside down.
    inverted: bool,
    /// The block's bytes so far (after the header) and the reliability of each of their bits.
    body: Vec<u8>,
    rel: Vec<f32>,
    /// Positions of bytes that could be the block's ETX/ETB, first two only.
    ends: Vec<usize>,
    lvl: f64,
    nf: f64,
    messages: Vec<Message>,
    #[cfg(test)]
    raw_out: Option<Vec<u8>>,
}

impl Channel {
    #[cfg(test)]
    fn new() -> Self {
        Channel::at_phase(0.0)
    }

    /// A channel whose carrier loop and bit clock start at `phase` radians.
    fn at_phase(phase: f64) -> Self {
        Channel {
            inb_re: [0.0; BITLEN],
            inb_im: [0.0; BITLEN],
            idx: 0,
            msk_phi: phase,
            msk_dphi: 0.0,
            msk_df: 0.0,
            msk_clk: phase,
            msk_s: 0,
            msk_mag: 0.0,
            msk_pwr: 0.0,
            msk_nf: 0.0,
            hist: 0,
            bits_seen: 0,
            outbits: 0,
            nbits: 8,
            state: State::Search,
            inverted: false,
            body: Vec::new(),
            rel: Vec::new(),
            ends: Vec::new(),
            lvl: 0.0,
            nf: 0.0,
            messages: Vec::new(),
            #[cfg(test)]
            raw_out: None,
        }
    }

    /// One demodulated bit and how sure the matched filter was of it.
    fn putbit(&mut self, v: f64, rel: f64) {
        #[cfg(test)]
        if let Some(r) = self.raw_out.as_mut() {
            r.push((v > 0.0) as u8);
        }
        let bit = v > 0.0;
        self.hist = (self.hist << 1) | bit as u128;
        self.bits_seen += 1;

        if self.bits_seen % 8 == 0 {
            // power level EMA (last ~16 bytes)
            self.msk_pwr -= (1.0 / 16.0) * (self.msk_pwr - self.msk_mag * self.msk_mag);
            // outside messages: track the long-term noise floor, leaving the pre-key out
            let last = self.hist as u8;
            if self.state == State::Search && last != 0x00 && last != 0xff {
                self.msk_nf -= 1e-4 * (self.msk_nf - self.msk_mag);
            }
        }

        if self.bits_seen >= HEADER_SPAN {
            if let Some(inverted) = self.header_heard() {
                self.start_block(inverted);
                return;
            }
        }

        if self.state == State::Body {
            self.rel.push(rel as f32);
            self.outbits >>= 1;
            if bit != self.inverted {
                self.outbits |= 0x80;
            }
            self.nbits -= 1;
            if self.nbits == 0 {
                self.nbits = 8;
                self.byte(self.outbits);
            }
        }
    }

    /// The header and its pre-key in the recent bits, either way up: which way up it was.
    fn header_heard(&self) -> Option<bool> {
        for inverted in [false, true] {
            let h = if inverted { !self.hist } else { self.hist };
            let errors = ((h as u64 & HEADER_MASK) ^ HEADER).count_ones();
            if errors <= HEADER_ERRORS && ((h >> 40) as u64).count_ones() >= PREKEY_MIN {
                return Some(inverted);
            }
        }
        None
    }

    fn start_block(&mut self, inverted: bool) {
        self.state = State::Body;
        self.inverted = inverted;
        self.body.clear();
        self.rel.clear();
        self.ends.clear();
        self.outbits = 0;
        self.nbits = 8;
        self.lvl = 10.0 * self.msk_pwr.max(1e-12).log10();
        self.nf = 20.0 * self.msk_nf.max(1e-12).log10();
    }

    /// Port of msk.c demodMSK for one envelope sample at 12 kHz.
    fn demod_sample(&mut self, inv: f32) {
        let h = matched_filter();
        let two_pi = 2.0 * PI;
        let three_half_pi = 3.0 * (PI / 2.0);
        let s = two_pi * MSKFREQCNTR / ACARS_INTRATE + self.msk_dphi;

        // bit clock
        self.msk_clk += s;
        if self.msk_clk > three_half_pi {
            self.msk_clk -= three_half_pi;

            // matched filter (complex accumulate over the BITLEN circular buffer)
            let of = (MFLTOVER as f64 * (self.msk_clk / s)).floor();
            let mut o = if of >= 0.0 { of as usize } else { 0 };
            if o > MFLTOVER {
                o = MFLTOVER;
            }
            let mut v_re = 0.0f64;
            let mut v_im = 0.0f64;
            for j in 0..BITLEN {
                let k = (j + self.idx) % BITLEN;
                v_re += (h[o] * self.inb_re[k]) as f64;
                v_im += (h[o] * self.inb_im[k]) as f64;
                o += MFLTOVER;
            }

            // normalize
            let lvl = v_re.hypot(v_im) + 1e-8;
            v_re /= lvl;
            v_im /= lvl;

            // magnitude EMA (last ~8 bits)
            self.msk_mag -= (1.0 / 8.0) * (self.msk_mag - lvl);

            let (vo, dphi);
            if self.msk_s & 1 != 0 {
                // Q rail
                vo = v_im;
                dphi = if vo >= 0.0 { -v_re } else { v_re };
            } else {
                // I rail
                vo = v_re;
                dphi = if vo >= 0.0 { v_im } else { -v_im };
            }

            // how sure the bit is: the amplitude it was read at, before normalising
            self.putbit(if self.msk_s & 2 != 0 { -vo } else { vo }, lvl * vo.abs());
            self.msk_s = self.msk_s.wrapping_add(1);

            // the carrier loop runs from the first sample: the header is found among the bits
            self.msk_df += PLLKI * dphi;
            self.msk_dphi = self.msk_df + PLLKP * dphi;
        }

        // VCO
        let mut p = self.msk_phi + s;
        if p >= two_pi {
            p -= two_pi;
        }
        self.msk_phi = p;

        // mixer: inb[idx] = in * e^{-jp}
        self.inb_re[self.idx] = (inv as f64 * p.cos()) as f32;
        self.inb_im[self.idx] = (-(inv as f64) * p.sin()) as f32;
        self.idx = (self.idx + 1) % BITLEN;
    }

    /// A byte of a block (what acars.c's state machine does after the header). The block ends
    /// at an ETX/ETB (to within a bit error) and the two CRC bytes after it.
    fn byte(&mut self, r: u8) {
        self.body.push(r);
        let n = self.body.len();
        if n > TXTMAXLEN + 3 {
            self.state = State::Search;
            return;
        }
        if (r & 0x7f == ETX & 0x7f || r & 0x7f == ETB & 0x7f) && n > 12 && self.ends.len() < 2 {
            self.ends.push(n - 1);
        }
        let Some(&end) = self.ends.iter().find(|&&e| e + 3 == n) else { return };
        if let Some((raw, errors)) = check_block(&self.body, &self.rel, end) {
            let raw: Vec<u8> = raw.iter().map(|b| b & 0x7f).collect();
            let mut m = format_acars(&raw, self.lvl, self.nf);
            m.errors = errors;
            self.messages.push(m);
            self.state = State::Search;
        } else if self.ends.len() == 2 && Some(&end) == self.ends.last() {
            self.state = State::Search;
        }
    }
}

fn ascii(b: &[u8]) -> String {
    b.iter().map(|&c| c as char).collect()
}

fn format_acars(raw: &[u8], lvl: f64, nf: f64) -> Message {
    let mode = raw[0] as char;

    let mut a = 1;
    while a < 8 && raw[a] == b'.' {
        a += 1;
    }
    let registration = ascii(&raw[a..8]);

    let ack = if raw[8] == 0x15 { None } else { Some(raw[8] as char) };

    let mut label = String::new();
    label.push(raw[9] as char);
    label.push(if raw[10] == 0x7f { 'd' } else { raw[10] as char });
    let bid = raw[11];
    let down = (b'0'..=b'9').contains(&bid);

    let mut text = String::new();
    let mut msg_no = String::new();
    let mut flight = String::new();
    let mut more = false;
    if raw.len() > TXTMINLEN && raw[12] != 0x03 {
        let body = &raw[TXTMINLEN..];
        more = body[body.len() - 1] == 0x17;
        let mut t = &body[..body.len() - 1];
        if down {
            if t.len() >= 4 {
                msg_no = ascii(&t[..4]);
                t = &t[4..];
            }
            if t.len() >= 6 {
                flight = ascii(&t[..6]);
                t = &t[6..];
            }
        }
        text = ascii(t);
    }

    Message {
        mode,
        registration,
        ack,
        label,
        block_id: if bid != 0 { Some(bid as char) } else { None },
        message_no: msg_no,
        flight: flight.trim().to_string(),
        text,
        more,
        errors: 0,
        level_db: lvl as f32,
        noise_db: nf as f32,
    }
}

/// Streaming linear-interpolation resampler to 12 kHz with a sub-sample phase offset
/// (in output samples): output i is taken at input position (i + phase) * step.
struct Resampler {
    step: f64,
    phase: f64,
    k: u64,
    i: u64,
    prev: f32,
}

impl Resampler {
    fn new(sample_rate: f64, phase: f64) -> Self {
        Resampler { step: sample_rate / ACARS_INTRATE, phase, k: 0, i: 0, prev: 0.0 }
    }

    fn push(&mut self, s: f32, mut emit: impl FnMut(f32)) {
        if self.k == 0 {
            self.prev = s;
            self.k = 1;
            return;
        }
        let base = (self.k - 1) as f64;
        loop {
            let x = (self.i as f64 + self.phase) * self.step;
            if x >= self.k as f64 {
                break;
            }
            let frac = (x - base) as f32;
            emit(self.prev + (s - self.prev) * frac);
            self.i += 1;
        }
        self.prev = s;
        self.k += 1;
    }
}

/// Streaming ACARS decoder. Feed it the AM envelope (carrier removed, roughly zero-mean).
pub struct Acars {
    sample_rate: f64,
    rs: Resampler,
    cands: Vec<Channel>,
    dc: f64,
    dc_alpha: f64,
    first: bool,
    total: u64,
    recent: Vec<(u64, Message)>,
}

impl Acars {
    pub fn new(sample_rate: f64) -> Self {
        let mut a = Acars {
            sample_rate,
            rs: Resampler::new(sample_rate, 0.0),
            cands: Vec::new(),
            dc: 0.0,
            dc_alpha: 1.0 / (DC_TAU * sample_rate),
            first: true,
            total: 0,
            recent: Vec::new(),
        };
        a.reset();
        a
    }

    fn reset(&mut self) {
        self.rs = Resampler::new(self.sample_rate, 0.0);
        self.cands = (0..PHASES).map(|k| Channel::at_phase(k as f64 * 2.0 * PI / PHASES as f64)).collect();
        self.first = true;
        self.dc = 0.0;
    }

    /// Feed samples; decoded messages are appended to `out`.
    pub fn push(&mut self, samples: &[f32], out: &mut Vec<Message>) {
        for &x in samples {
            // DC blocker: running mean, seeded with the first sample of a transmission
            if self.first {
                self.dc = x as f64;
                self.first = false;
            }
            self.dc += (x as f64 - self.dc) * self.dc_alpha;
            let v = (x as f64 - self.dc) as f32;
            let cands = &mut self.cands;
            self.rs.push(v, |e| {
                for c in cands.iter_mut() {
                    c.demod_sample(e);
                }
            });
            self.total += 1;
            self.collect(out);
        }
    }

    /// The transmission ended: emit anything pending, reset for the next.
    pub fn flush(&mut self, out: &mut Vec<Message>) {
        self.collect(out);
        self.reset();
        self.recent.clear();
    }

    fn collect(&mut self, out: &mut Vec<Message>) {
        let window = (DEDUPE_S * self.sample_rate) as u64;
        let total = self.total;
        for c in self.cands.iter_mut() {
            if c.messages.is_empty() {
                continue;
            }
            for m in c.messages.drain(..) {
                self.recent.retain(|(t, _)| total - t <= window);
                if self.recent.iter().any(|(_, r)| r.same_content(&m)) {
                    continue;
                }
                self.recent.push((total, m.clone()));
                out.push(m);
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod tests;
