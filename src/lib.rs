//! ACARS decoder (AM envelope in, messages out), a port of acarsdec's MSK demodulator
//! and frame decoder via argusrf's `acars.ts`.

// Index loops are how this decoder reads: bit b, byte k of several arrays at once.
#![allow(clippy::needless_range_loop, clippy::type_complexity)]
pub mod acars;
pub mod plugin;
pub mod wav;
pub use acars::{Acars, Message};
