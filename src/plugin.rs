//! The plugin: tap chunks in, messages out as products of the call on the channel.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use crate::{Acars, Message};
use trunk_recorder_plugin::{AcarsMessage, Host, Manifest, NoConfig, Plugin, Product, Setup, Tap, TapChunk, TapData};

/// A stream nothing came on for this long ended without its last chunk.
const STALE: Duration = Duration::from_secs(120);
/// Messages kept for a stream whose call hasn't been named yet.
const HELD_MOST: usize = 64;

/// One transmission on one channel, being decoded.
struct Stream {
    decoder: Acars,
    /// The call on the channel, once a chunk has named it.
    call_id: Option<u32>,
    /// Decoded before the call was named: (when, message).
    held: Vec<(f64, AcarsMessage)>,
    touched: Instant,
}

pub struct AcarsPlugin {
    host: Host,
    streams: HashMap<u64, Stream>,
}

impl Plugin for AcarsPlugin {
    type Config = NoConfig;
    type SystemConfig = NoConfig;

    fn manifest() -> Manifest {
        Manifest { name: "ACARS".into(), subscribe: vec![Tap::AmEnvelope.topic()], ..trunk_recorder_plugin::manifest!() }
    }

    fn start(host: Host, _setup: Setup<NoConfig, NoConfig>) -> Result<Self, String> {
        Ok(AcarsPlugin { host, streams: HashMap::new() })
    }

    fn tap(&mut self, chunk: TapChunk) {
        if chunk.tap != Tap::AmEnvelope {
            return;
        }
        if chunk.first {
            self.streams.retain(|_, s| s.touched.elapsed() < STALE);
        }
        let TapData::Pcm { rate, samples } = &chunk.data else { return };
        let s = self.streams.entry(chunk.stream).or_insert_with(|| Stream {
            decoder: Acars::new(*rate as f64),
            call_id: None,
            held: Vec::new(),
            touched: Instant::now(),
        });
        s.touched = Instant::now();
        s.call_id = chunk.call_id.or(s.call_id);
        // (Full scale as ±1, as the decoder's levels are.)
        let audio: Vec<f32> = samples.iter().map(|&v| v as f32 / 32768.0).collect();
        let mut out = Vec::new();
        s.decoder.push(&audio, &mut out);
        if chunk.last {
            s.decoder.flush(&mut out);
        }
        s.held.extend(out.into_iter().map(|m| (chunk.time, message(m))));
        if let Some(id) = s.call_id {
            for (time, m) in s.held.drain(..) {
                self.host.product(Product::live(id, time, m));
            }
        } else {
            let over = s.held.len().saturating_sub(HELD_MOST);
            s.held.drain(..over);
        }
        if chunk.last
            && let Some(s) = self.streams.remove(&chunk.stream).filter(|s| !s.held.is_empty())
        {
            self.host.debug(format!("{} {:.4} MHz: {} messages with no call to go with", chunk.short_name, chunk.freq_hz / 1e6, s.held.len()));
        }
    }
}

/// A decoded message as the recorder's `acars` product has it.
fn message(m: Message) -> AcarsMessage {
    let one = |c: Option<char>| c.map(String::from).unwrap_or_default();
    AcarsMessage {
        mode: m.mode.to_string(),
        registration: m.registration,
        flight: m.flight,
        label: m.label,
        block_id: one(m.block_id),
        ack: one(m.ack),
        message_no: m.message_no,
        text: m.text,
        more: m.more,
        errors: m.errors,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::acars::tests::{MSG, envelope_at, signs_for};
    use trunk_recorder_plugin::{HostMessage, ProductData, VoiceMode, testing};

    /// A message on the tap, in chunks at the tap's rate and scale: a product of the call.
    #[test]
    fn a_message_on_the_tap_is_a_product_of_the_call_on_the_channel() {
        let env = envelope_at(&signs_for(&MSG), 22_050.0);
        let top = env.iter().fold(0f32, |a, v| a.max(v.abs())).max(1e-9);
        let pcm: Vec<i16> = env.iter().map(|v| (v / top * 16_000.0) as i16).collect();
        let parts: Vec<&[i16]> = pcm.chunks(2205).collect();
        let dir = testing::temp_dir("acars");
        let mut msgs = vec![HostMessage::Hello(testing::hello(&dir, serde_json::json!({})))];
        msgs.extend(parts.iter().enumerate().map(|(i, p)| {
            HostMessage::Tap(TapChunk {
                tap: Tap::AmEnvelope,
                stream: 3,
                seq: i as u32,
                first: i == 0,
                last: i == parts.len() - 1,
                offset: 0,
                system: 0,
                system_id: 1,
                short_name: "dca".into(),
                freq_hz: 131.55e6,
                slot: 0,
                call_id: Some(12),
                talkgroup: None,
                unit: None,
                voice_mode: Some(VoiceMode::Am),
                decrypted: false,
                time: 500.0,
                data: TapData::Pcm { rate: 22_050, samples: p.to_vec() },
                notes: Vec::new(),
            })
        }));
        let out = testing::run::<AcarsPlugin>(msgs);
        let made = out.products();
        assert_eq!(made.len(), 1, "{made:?}");
        assert_eq!((made[0].call_id, made[0].kind()), (Some(12), "acars"));
        let ProductData::Acars(a) = &made[0].data else { panic!("{:?}", made[0].data) };
        assert_eq!(
            (
                a.mode.as_str(),
                a.registration.as_str(),
                a.flight.as_str(),
                a.label.as_str(),
                a.block_id.as_str(),
                a.message_no.as_str(),
                a.text.as_str(),
                a.more
            ),
            ("2", "N817NN", "UAL123", "H1", "2", "M01A", "HELLO FROM ACARS SIM", false)
        );
    }
}
