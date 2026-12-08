//! Marker-aware JPEG framing validator and EOI trimmer
//! (pico-camera-demo-design.md#non-blocking-cooperative-capture-state-machine).
//!
//! Unlike a naive byte scan for `0xFF 0xD9` (which can false-match inside
//! length-delimited `APPn`/`DQT`/`DHT`/`COM` segments), this parser:
//!   1. Verifies `SOI` (`0xFF 0xD8`) at byte offset 0.
//!   2. Walks length-delimited JPEG marker segments (`SOFn`, `DQT`, `DHT`,
//!      `APPn`, `COM`, `DRI`, etc.) using their 16-bit big-endian segment
//!      lengths until `SOS` (`0xFF 0xDA`).
//!   3. Scans the entropy-coded stream after `SOS`, properly skipping
//!      byte-stuffed `0xFF 0x00` sequences and restart markers `0xFF 0xD0..0xD7`
//!      (and handling multiple scans for progressive JPEGs), until the true
//!      `EOI` (`0xFF 0xD9`) marker.
//!   4. Returns the exact byte length through `EOI` (trimming any trailing
//!      ArduCam FIFO padding bytes cleanly).

const std = @import("std");

pub const Error = error{
    TooShort,
    MissingSoi,
    InvalidMarker,
    TruncatedSegment,
    MissingSos,
    MissingEoi,
};

/// Validate JPEG framing and return the trimmed slice `buf[0..eoi_end]` ending
/// immediately after the true `EOI` (`0xFF 0xD9`) marker.
pub fn validateAndTrim(buf: []const u8) Error![]const u8 {
    if (buf.len < 4) return error.TooShort;
    if (buf[0] != 0xFF or buf[1] != 0xD8) return error.MissingSoi;

    var pos: usize = 2;
    var saw_sos = false;

    while (pos < buf.len) {
        // Expect marker prefix 0xFF (skip any fill 0xFF bytes per ITU-T T.81 §B.1.1.2).
        if (buf[pos] != 0xFF) return error.InvalidMarker;
        while (pos < buf.len and buf[pos] == 0xFF) : (pos += 1) {}
        if (pos >= buf.len) return error.TruncatedSegment;

        const marker = buf[pos];
        pos += 1;

        // Standalone markers (no 2-byte length field).
        if (marker == 0xD9) {
            // EOI
            if (!saw_sos) return error.MissingSos;
            return buf[0..pos];
        }
        if (marker == 0x01 or (marker >= 0xD0 and marker <= 0xD7)) {
            // TEM (0x01) or RST0..RST7 (0xD0..0xD7)
            continue;
        }
        if (marker == 0x00 or marker == 0xD8) {
            return error.InvalidMarker;
        }

        // All other markers carry a 2-byte big-endian length (inclusive of the 2 length bytes).
        if (pos + 2 > buf.len) return error.TruncatedSegment;
        const seg_len: usize = (@as(usize, buf[pos]) << 8) | buf[pos + 1];
        if (seg_len < 2 or pos + seg_len > buf.len) return error.TruncatedSegment;
        pos += seg_len;

        if (marker == 0xDA) {
            // SOS: scan entropy-coded data until the next non-stuffed, non-RST marker.
            saw_sos = true;
            while (pos < buf.len) {
                if (buf[pos] != 0xFF) {
                    pos += 1;
                    continue;
                }
                // Found 0xFF inside entropy data.
                var next_pos = pos + 1;
                while (next_pos < buf.len and buf[next_pos] == 0xFF) : (next_pos += 1) {}
                if (next_pos >= buf.len) return error.MissingEoi;

                const code = buf[next_pos];
                if (code == 0x00) {
                    // Byte-stuffed literal 0xFF in entropy data.
                    pos = next_pos + 1;
                    continue;
                }
                if (code >= 0xD0 and code <= 0xD7) {
                    // Restart marker inside entropy scan.
                    pos = next_pos + 1;
                    continue;
                }
                if (code == 0xD9) {
                    // True EOI!
                    return buf[0 .. next_pos + 1];
                }
                // Another marker (e.g. progressive JPEG second scan DHT/SOS):
                // rewind `pos` to the 0xFF before `code` and continue outer marker loop.
                pos = next_pos - 1;
                break;
            }
        }
    }

    return if (saw_sos) error.MissingEoi else error.MissingSos;
}
