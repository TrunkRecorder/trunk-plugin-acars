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

- Bursts under about 10 dB over the noise mostly don't decode.
- A strong burst can fail by where its stream starts (9 of 12 start offsets decode:
  `a_strong_burst_decodes_whatever_its_start`, ignored).
- No error correction: a block whose parity or CRC fails is dropped, as in acarsdec.

## Developing

```bash
cargo test
cargo run --release --example decode -- tap.am.envelope.wav …   # messages in saved taps
```

Save taps with the recorder's `taps` setting (`am.envelope`). Tests that read a capture of your
own look in the folder `TEST_CAPTURES` names.

The decoder is a Rust port of ArgusRF's `acars.ts`, itself a port of acarsdec's `msk.c` and
`acars.c`: resampled to 12 kHz, so the matched filter and PLL constants carry over.
