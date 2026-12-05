// Re-export of the shared cev-interfaces crate. `zenoh_protobuf` publishes
// these messages; `zenoh_viz --proto` decodes them.

pub use cev_interfaces::*;
pub use prost::Message;

/// Nanoseconds since the epoch from the driver's split (sec, nanosec) stamp.
/// Stamps before 1970 clamp to 0, since `Header.stamp_ns` is unsigned.
pub fn stamp_ns(stamp_sec: i32, stamp_nanosec: u32) -> u64 {
    (stamp_sec as i64 * 1_000_000_000 + stamp_nanosec as i64).max(0) as u64
}

pub fn header(stamp_ns: u64, frame_id: impl Into<String>, seq: u64) -> Header {
    Header {
        stamp_ns,
        frame_id: frame_id.into(),
        seq,
    }
}
