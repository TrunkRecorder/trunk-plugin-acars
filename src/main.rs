//! acars — a Trunk Recorder Pro plugin that decodes ACARS messages.
//!
//! It listens to the AM envelope tap (`tap.am.envelope`) of the systems it is on for and
//! sends each message it decodes back as a product of the call on the channel
//! (`call.product`, kind `acars`). Mark the system **Data only** in the recorder and its
//! calls are kept for their messages, without their audio.

fn main() {
    trunk_recorder_plugin::run::<trunk_plugin_acars::plugin::AcarsPlugin>();
}
