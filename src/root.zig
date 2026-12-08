const builtin = @import("builtin");

pub const jpeg = @import("jpeg.zig");
pub const arducam_mega = @import("arducam_mega.zig");
pub const synthetic_jpeg = @import("synthetic_jpeg.zig");
pub const rp2350_spi = if (builtin.os.tag == .freestanding) @import("rp2350_spi.zig") else struct {};
