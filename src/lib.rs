//! ACARS decoder (AM envelope in, messages out), a port of acarsdec's MSK demodulator
//! and frame decoder via argusrf's `acars.ts`.
pub mod acars;
pub mod plugin;
pub mod wav;
pub use acars::{Acars, Message};
