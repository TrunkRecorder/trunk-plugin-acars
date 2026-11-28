//! ACARS demodulator and decoder, ported from argusrf's `web/src/dsp/acars.ts`, which is
//! itself a port of acarsdec's `msk.c` (MSK demod) and `acars.c` (frame state machine,
//! parity and CRC checks).
//!
//! The signal is AM with a 2400 bit/s MSK subcarrier (1200 Hz space, 2400 Hz mark). The
//! caller supplies the AM detector's envelope; this module resamples it to 12 kHz (the
//! rate acarsdec's constants are tuned for), runs the demod verbatim and checks frames.
//!
//! Streaming: input arrives in chunks. The original tries four sub-sample resampling
//! phases (0, 0.5, 0.25, 0.75) over a whole buffer; here the four run in parallel as
//! independent demodulators and a message found by more than one is emitted once.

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

/// Starting phases tried by the original, as parallel candidates.
const PHASES: [f64; 4] = [0.0, 0.5, 0.25, 0.75];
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

/// ffs(): 1-based index of the lowest set bit, 0 when none.
fn ffs(x: u8) -> u32 {
    if x == 0 { 0 } else { x.trailing_zeros() + 1 }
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
    /// Always 0: the original has no error correction, a frame failing parity/CRC is dropped.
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

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum State {
    Prekey,
    Sync,
    Soh1,
    Txt,
    Crc1,
    Crc2,
    End,
}

struct RawBlock {
    raw: Vec<u8>,
    crc: [u8; 2],
    lvl: f64,
    nf: f64,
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
    outbits: u8,
    nbits: u32,
    state: State,
    count: i32,
    blk: Option<RawBlock>,
    messages: Vec<Message>,
    #[cfg(test)]
    raw_out: Option<Vec<u8>>,
}

impl Channel {
    fn new() -> Self {
        Channel {
            inb_re: [0.0; BITLEN],
            inb_im: [0.0; BITLEN],
            idx: 0,
            msk_phi: 0.0,
            msk_dphi: 0.0,
            msk_df: 0.0,
            msk_clk: 0.0,
            msk_s: 0,
            msk_mag: 0.0,
            msk_pwr: 0.0,
            msk_nf: 0.0,
            outbits: 0,
            nbits: 8,
            state: State::Prekey,
            count: 0,
            blk: None,
            messages: Vec::new(),
            #[cfg(test)]
            raw_out: None,
        }
    }

    fn putbit(&mut self, v: f64) {
        #[cfg(test)]
        if let Some(r) = self.raw_out.as_mut() {
            r.push((v > 0.0) as u8);
        }
        self.outbits >>= 1;
        if v > 0.0 {
            self.outbits |= 0x80;
        }
        self.nbits -= 1;
        if self.nbits == 0 {
            self.decode_byte();
        }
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

            self.putbit(if self.msk_s & 2 != 0 { -vo } else { vo });
            self.msk_s = self.msk_s.wrapping_add(1);

            // Lock the PLL only once the ACARS header is being heard.
            if self.state != State::Prekey || self.count != 0 {
                self.msk_df += PLLKI * dphi;
                self.msk_dphi = self.msk_df + PLLKP * dphi;
            } else {
                self.msk_df = 0.0;
                self.msk_dphi = 0.0;
            }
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

    fn reset_acars(&mut self) {
        self.state = State::Prekey;
        self.msk_df = 0.0;
        self.nbits = 8;
        self.count = 0;
    }

    /// Port of acars.c decodeAcars, the frame-alignment state machine.
    fn decode_byte(&mut self) {
        let mag = self.msk_mag;
        let r = self.outbits;

        self.nbits = 8;

        // power level EMA (last ~16 bytes)
        self.msk_pwr -= (1.0 / 16.0) * (self.msk_pwr - mag * mag);

        match self.state {
            State::Prekey => {
                if self.count >= 12 && r != 0xff {
                    // first non-0xFF byte after a run of them: attempt to lock on '+'|0x80
                    let q = !r;
                    let l = ffs(q);
                    self.count = 0;
                    self.state = State::Sync;

                    if l < 3 {
                        // already eaten into the '+': re-align to check '*' next
                        self.nbits = 6 | (r & 0x01) as u32;
                        self.count = 1;
                    } else if l > 3 {
                        self.nbits = l - 3;
                    } else {
                        self.handle_sync(r);
                    }
                    return;
                }
                if r == 0x00 {
                    self.count -= 1;
                    if self.count <= -10 {
                        self.msk_s ^= 2; // inverted polarity
                        self.count = -self.count;
                    }
                } else if r == 0xff {
                    self.count += 1;
                } else {
                    // outside messages: track the long-term noise floor
                    self.msk_nf -= 1e-4 * (self.msk_nf - mag);
                    self.count = 0;
                }
            }
            State::Sync => self.handle_sync(r),
            State::Soh1 => {
                if r == SOH {
                    self.blk = Some(RawBlock {
                        raw: Vec::new(),
                        crc: [0, 0],
                        lvl: 10.0 * self.msk_pwr.max(1e-12).log10(),
                        nf: 20.0 * self.msk_nf.max(1e-12).log10(),
                    });
                    self.state = State::Txt;
                } else {
                    self.reset_acars();
                }
            }
            State::Txt => {
                let blk = self.blk.as_mut().unwrap();
                if blk.raw.len() >= TXTMAXLEN {
                    self.reset_acars();
                    return;
                }
                blk.raw.push(r);
                if r == ETX || r == ETB {
                    self.state = State::Crc1;
                    return;
                }
                if r == DEL && blk.raw.len() >= TXTMINLEN + 3 {
                    // missed the ETX/ETB: the last two stored bytes were actually the CRC
                    let len = blk.raw.len() - 3;
                    blk.crc = [blk.raw[len], blk.raw[len + 1]];
                    blk.raw.truncate(len);
                    self.finish_block();
                }
            }
            State::Crc1 => {
                self.blk.as_mut().unwrap().crc[0] = r;
                self.state = State::Crc2;
            }
            State::Crc2 => {
                self.blk.as_mut().unwrap().crc[1] = r;
                self.state = State::End;
            }
            State::End => self.finish_block(), // r should be DEL; ignored if not
        }
    }

    /// acars.c SYNC state: expect '+' '*' SYN SYN, then SOH.
    fn handle_sync(&mut self, r: u8) {
        match self.count {
            0 => {
                if r != (0x2b | 0x80) {
                    return self.reset_acars();
                }
            }
            1 => {
                if r != 0x2a {
                    return self.reset_acars();
                }
            }
            2 => {
                if r != SYN {
                    return self.reset_acars();
                }
            }
            3 => {
                if r != SYN {
                    return self.reset_acars();
                }
                self.state = State::Soh1;
            }
            _ => return self.reset_acars(),
        }
        self.count += 1;
    }

    /// Parity + CRC check (acars.c blk_thread) and, if good, format the message.
    fn finish_block(&mut self) {
        let blk = self.blk.take();
        self.reset_acars();
        let Some(mut blk) = blk else { return };
        if blk.raw.len() < TXTMINLEN {
            return;
        }

        // force STX/ETX on the SOT byte (acars.c)
        blk.raw[12] &= ETX | STX;
        blk.raw[12] |= ETX & STX;

        let pn = blk.raw.iter().filter(|&&b| !parity8(b)).count();

        let mut crc = 0u16;
        for &b in &blk.raw {
            crc = update_crc16(crc, b);
        }
        crc = update_crc16(crc, blk.crc[0]);
        crc = update_crc16(crc, blk.crc[1]);

        if pn != 0 || crc != 0 {
            return; // no FEC in the original port: reject
        }

        let raw: Vec<u8> = blk.raw.iter().map(|b| b & 0x7f).collect();
        self.messages.push(format_acars(&raw, blk.lvl, blk.nf));
    }

    /// End of transmission: a block waiting only for its trailing DEL is complete.
    fn finish_pending(&mut self) {
        if self.state == State::End {
            self.finish_block();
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

/// One phase candidate: resampler plus demodulator.
struct Candidate {
    rs: Resampler,
    ch: Channel,
}

/// Streaming ACARS decoder. Feed it the AM envelope (carrier removed, roughly zero-mean).
pub struct Acars {
    sample_rate: f64,
    cands: Vec<Candidate>,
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
        self.cands = PHASES
            .iter()
            .map(|&p| Candidate { rs: Resampler::new(self.sample_rate, p), ch: Channel::new() })
            .collect();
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
            for c in self.cands.iter_mut() {
                let Candidate { rs, ch } = c;
                rs.push(v, |e| ch.demod_sample(e));
            }
            self.total += 1;
            self.collect(out);
        }
    }

    /// The transmission ended: emit anything pending, reset for the next.
    pub fn flush(&mut self, out: &mut Vec<Message>) {
        for c in self.cands.iter_mut() {
            c.ch.finish_pending();
        }
        self.collect(out);
        self.reset();
        self.recent.clear();
    }

    fn collect(&mut self, out: &mut Vec<Message>) {
        let window = (DEDUPE_S * self.sample_rate) as u64;
        let total = self.total;
        for c in self.cands.iter_mut() {
            if c.ch.messages.is_empty() {
                continue;
            }
            for m in c.ch.messages.drain(..) {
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
