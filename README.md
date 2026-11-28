# ACARS

A [Trunk Recorder Pro](https://github.com/TrunkRecorder/trunk-recorder-pro) plugin that decodes
ACARS messages from airband channels and keeps them with the call they were heard on.

It listens to the AM envelope tap (`tap.am.envelope`) of every channel on the systems it's turned
on for, and sends each message back as an `acars` [product](https://github.com/TrunkRecorder/trunk-recorder-pro/blob/main/docs/developer/plugins/events.md#products)
of the call. Set up a conventional system of AM channels on the ACARS frequencies (in the US
129.125, 130.025, 130.450, 131.125, 131.550 MHz) and turn on **Data only** for it in Setup →
Archive: its calls are then kept for their messages alone, without audio, and a call with
nothing decoded isn't kept.

## Status

Needs the recorder with call products (TrunkRecorder/trunk-recorder-pro#283); until an SDK
release has them, this builds against that branch.

Tested on the air near DCA (one RTL-SDR, the four frequencies above): 27 calls in six minutes
were kept with their messages, among them position reports, engine trend reports, and the ground
station's squitter. `tests/air` holds taps from that session.

- On acarsdec's own sample it gives exactly acarsdec's 7 messages. Of the 9 bursts in
  `tests/air` it decodes 7 (acarsdec's method: 4); the other two are about 2 dB over the noise.
- Beyond acarsdec: the header is found bit by bit (a few bits wrong allowed) with the loop
  running from the start, eight demodulators start a phase apart, and a block that fails its
  checks is repaired, first as acarsdec does (1–3 bad bytes, a CRC byte), then by flipping
  its least reliable bits by the matched filter (at most 64 tries, the result must look like
  a message). `errors` is the bits flipped.

## Developing

```bash
cargo test                       # TEST_CAPTURES=<folder> holding acarsdec's test.wav split by channel
cargo run --release --example decode -- tap.am.envelope.wav …   # messages in saved taps
```

Save taps with the recorder's `taps` setting (`am.envelope`). Tests that read a capture of your
own look in the folder `TEST_CAPTURES` names.

The decoder is a Rust port of ArgusRF's `acars.ts`, itself a port of acarsdec's `msk.c` and
`acars.c`: resampled to 12 kHz, so the matched filter and PLL constants carry over.

## Licence

GPL-2.0-or-later (see LICENSE), as [acarsdec](https://github.com/TLeconte/acarsdec) (Thierry
Leconte, GPL-2.0), from which the demodulator, frame decoder and error correction are ported, by
way of ArgusRF's TypeScript port.
