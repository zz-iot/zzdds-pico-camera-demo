const std = @import("std");
const cam_lib = @import("camera_lib");
const jpeg = cam_lib.jpeg;
const arducam = cam_lib.arducam_mega;
const synthetic = cam_lib.synthetic_jpeg;

// ── 1. Marker-aware JPEG validation & EOI trimming tests ──────────────────────

test "jpeg.validateAndTrim validates real synthetic JPEGs and trims trailing FIFO padding" {
    var buf: [30 * 1024]u8 = undefined;
    const base = synthetic.frameForSeq(0);
    @memcpy(buf[0..base.len], base);
    @memset(buf[base.len .. base.len + 17], 0x00);

    const trimmed = try jpeg.validateAndTrim(buf[0 .. base.len + 17]);
    try std.testing.expectEqual(base.len, trimmed.len);
    try std.testing.expectEqualSlices(u8, base, trimmed);

    // Padded 24 KiB JPEG with COM segments also validates cleanly.
    const padded = try synthetic.copyPadded(3, 24 * 1024, &buf);
    try std.testing.expect(padded.len >= 24 * 1024);
    const trimmed_padded = try jpeg.validateAndTrim(padded);
    try std.testing.expectEqual(padded.len, trimmed_padded.len);
}

test "jpeg.validateAndTrim ignores embedded 0xFF 0xD9 inside APP1/COM segments and handles byte stuffing" {
    // Craft a minimal valid JPEG containing:
    //   - SOI (FF D8)
    //   - COM (FF FE) whose payload deliberately contains fake EOI bytes `FF D9`!
    //   - SOS (FF DA) with 2-byte minimal header
    //   - Entropy data containing byte-stuffed `FF 00`, restart marker `FF D0`, then true `FF D9`
    //   - 4 trailing padding bytes (AA BB CC DD)
    const raw = [_]u8{
        0xFF, 0xD8, // SOI
        0xFF, 0xFE, 0x00, 0x06, 0x11, 0xFF, 0xD9, 0x22, // COM (len=6) with embedded FF D9!
        0xFF, 0xDA, 0x00, 0x04, 0x01, 0x00, // SOS (len=4)
        0x12, 0xFF, 0x00, 0x34, 0xFF, 0xD0, 0x56, // entropy: stuffed FF 00 + RST0
        0xFF, 0xD9, // true EOI (offset 25)
        0xAA, 0xBB, 0xCC, 0xDD, // trailing FIFO padding
    };
    const trimmed = try jpeg.validateAndTrim(&raw);
    try std.testing.expectEqual(@as(usize, 25), trimmed.len);
    try std.testing.expectEqual(@as(u8, 0xFF), trimmed[trimmed.len - 2]);
    try std.testing.expectEqual(@as(u8, 0xD9), trimmed[trimmed.len - 1]);
}

test "jpeg.validateAndTrim rejects malformed JPEGs" {
    try std.testing.expectError(error.TooShort, jpeg.validateAndTrim(&.{ 0xFF, 0xD8 }));
    try std.testing.expectError(error.MissingSoi, jpeg.validateAndTrim(&.{ 0x00, 0xD8, 0xFF, 0xD9 }));
    try std.testing.expectError(error.MissingSos, jpeg.validateAndTrim(&.{ 0xFF, 0xD8, 0xFF, 0xD9 }));
    // Truncated segment length
    try std.testing.expectError(error.TruncatedSegment, jpeg.validateAndTrim(&.{ 0xFF, 0xD8, 0xFF, 0xFE, 0x00, 0x20, 0x00 }));
    // SOS without EOI
    try std.testing.expectError(error.MissingEoi, jpeg.validateAndTrim(&.{ 0xFF, 0xD8, 0xFF, 0xDA, 0x00, 0x02, 0x11, 0x22 }));
}

// ── 2. Hardware-accurate Mock ArduCam Mega SPI sensor tests ───────────────────

const MockArduCamSpi = struct {
    const Reg = arducam.Reg;

    sensor_id: u8 = 0x82, // 3MP Mega
    cs_low: bool = false,
    now_us: u64 = 1_000_000,
    polls_until_capture_done: u32 = 2,
    capture_active: bool = false,
    capture_done: bool = false,
    fifo_data: []const u8 = &.{},
    fifo_reported_len: usize = 0,
    fifo_pos: usize = 0,
    /// Exact ArduCam Mega hardware behavior: first burst after capture emits 1 dummy byte;
    /// subsequent bursts of the SAME capture emit NO dummy byte!
    first_burst_pending: bool = false,
    burst_mode: bool = false,
    pending_read_reg: ?u8 = null,
    fifo_resets: u32 = 0,
    burst_count: u32 = 0,
    fail_spi: bool = false,

    pub fn loadCapture(self: *MockArduCamSpi, data: []const u8, reported_len: ?usize) void {
        self.fifo_data = data;
        self.fifo_reported_len = reported_len orelse data.len;
        self.fifo_pos = 0;
        self.first_burst_pending = true;
    }

    pub fn setCs(self: *MockArduCamSpi, selected: bool) void {
        self.cs_low = selected;
        if (!selected) {
            self.burst_mode = false;
            self.pending_read_reg = null;
        }
    }

    pub fn write(self: *MockArduCamSpi, data: []const u8) !void {
        if (self.fail_spi) return error.SpiError;
        if (!self.cs_low or data.len == 0) return error.SpiProtocol;
        const first = data[0];
        if (first == Reg.BURST_FIFO_READ) {
            self.burst_mode = true;
            self.burst_count += 1;
            return;
        }
        if ((first & 0x80) != 0) {
            // Register write
            if (data.len < 2) return error.SpiProtocol;
            const reg = first & 0x7F;
            const val = data[1];
            if (reg == Reg.ARDUCHIP_FIFO) {
                if ((val & Reg.FIFO_CLEAR_ID_MASK) != 0 or (val & Reg.FIFO_CLEAR_MASK) != 0) {
                    self.capture_done = false;
                    self.capture_active = false;
                    self.fifo_pos = 0;
                    self.first_burst_pending = true;
                    self.fifo_resets += 1;
                } else if ((val & Reg.FIFO_START_MASK) != 0) {
                    self.capture_active = true;
                    self.capture_done = false;
                    self.fifo_pos = 0;
                    self.first_burst_pending = true;
                }
            }
            return;
        }
        // Register read command: [reg & 0x7F, 0x00]
        self.pending_read_reg = first & 0x7F;
    }

    pub fn read(self: *MockArduCamSpi, dst: []u8) !void {
        if (self.fail_spi) return error.SpiError;
        if (!self.cs_low) return error.SpiProtocol;
        if (self.burst_mode) {
            var i: usize = 0;
            if (self.first_burst_pending and dst.len > 0) {
                // Hardware emits ONE dummy byte ONLY on the first burst after capture!
                dst[0] = 0x55;
                self.first_burst_pending = false;
                i = 1;
            }
            while (i < dst.len) : (i += 1) {
                if (self.fifo_pos < self.fifo_data.len) {
                    dst[i] = self.fifo_data[self.fifo_pos];
                    self.fifo_pos += 1;
                } else {
                    dst[i] = 0x00;
                }
            }
            return;
        }
        const reg = self.pending_read_reg orelse return error.SpiProtocol;
        self.pending_read_reg = null;
        const val: u8 = switch (reg) {
            Reg.CAM_REG_SENSOR_ID => self.sensor_id,
            Reg.CAM_REG_SENSOR_STATE => blk: {
                var st: u8 = Reg.CAM_REG_SENSOR_STATE_IDLE;
                if (self.capture_active) {
                    if (self.polls_until_capture_done == 0) {
                        self.capture_done = true;
                        self.capture_active = false;
                    } else {
                        self.polls_until_capture_done -= 1;
                    }
                }
                if (self.capture_done) st |= Reg.CAP_DONE_MASK;
                break :blk st;
            },
            Reg.FIFO_SIZE1 => @truncate(self.fifo_reported_len & 0xFF),
            Reg.FIFO_SIZE2 => @truncate((self.fifo_reported_len >> 8) & 0xFF),
            Reg.FIFO_SIZE3 => @truncate((self.fifo_reported_len >> 16) & 0xFF),
            else => 0,
        };
        if (dst.len > 0) dst[0] = val;
    }

    pub fn delayUs(self: *MockArduCamSpi, us: u64) void {
        self.now_us += us;
    }

    pub fn nowUs(self: *const MockArduCamSpi) u64 {
        return self.now_us;
    }
};

var g_test_clock: u64 = 1_000_000;
fn testNowUs() u64 {
    return g_test_clock;
}

test "ArduCamMega multi-chunk 512 B capture matches contiguous JPEG byte-for-byte" {
    const Cam = arducam.ArduCamMega(MockArduCamSpi, .{
        .max_jpeg_bytes = 8192,
        .chunk_bytes = 512,
    });

    var spi: MockArduCamSpi = .{};
    var cam = Cam.init(&spi);
    g_test_clock = 1_000_000;

    const id = try cam.begin(.qvga, .default, testNowUs);
    try std.testing.expectEqual(@as(u8, 0x82), id);

    // Load a 2534-byte real JPEG + 9 bytes of trailing FIFO padding -> requires 5 chunks of 512 B.
    const expected = synthetic.frameForSeq(0);
    var fifo_img: [3000]u8 = undefined;
    @memcpy(fifo_img[0..expected.len], expected);
    @memset(fifo_img[expected.len .. expected.len + 9], 0x00);
    spi.loadCapture(fifo_img[0 .. expected.len + 9], null);
    spi.polls_until_capture_done = 2;

    try cam.startCapture(spi.now_us);
    try std.testing.expect(cam.isBusy());

    var frame_buf: [8192]u8 = undefined;
    var got: ?[]const u8 = null;
    for (0..32) |_| {
        spi.now_us += 2_000;
        if (cam.step(spi.now_us, &frame_buf)) |f| {
            got = f;
            break;
        }
    }
    const frame = got orelse return error.ExpectedFrame;
    try std.testing.expectEqual(expected.len, frame.len);
    try std.testing.expectEqualSlices(u8, expected, frame);
    try std.testing.expectEqual(@as(u32, 1), cam.stats.frames_completed);
    try std.testing.expect(spi.burst_count >= 5);
    try std.testing.expect(!cam.isBusy());
}

test "ArduCamMega handles capture timeout, read timeout, oversize FIFO, and cancellation" {
    const Cam = arducam.ArduCamMega(MockArduCamSpi, .{
        .max_jpeg_bytes = 4096,
        .chunk_bytes = 512,
        .capture_timeout_us = 100_000,
        .read_timeout_us = 100_000,
    });

    var spi: MockArduCamSpi = .{};
    var cam = Cam.init(&spi);
    var frame_buf: [4096]u8 = undefined;

    // 1. Capture timeout when sensor never sets CAP_DONE.
    spi.polls_until_capture_done = 9999;
    try cam.startCapture(1000);
    try std.testing.expect(cam.step(50_000, &frame_buf) == null);
    try std.testing.expect(cam.isBusy());
    try std.testing.expect(cam.step(102_000, &frame_buf) == null);
    try std.testing.expect(!cam.isBusy());
    try std.testing.expectEqual(@as(u32, 1), cam.stats.capture_timeouts);

    // 2. Oversize FIFO (> max_jpeg_bytes) rejected cleanly and FIFO reset.
    spi.loadCapture(synthetic.frameForSeq(0), 50_000);
    spi.polls_until_capture_done = 0;
    try cam.startCapture(200_000);
    try std.testing.expect(cam.step(201_000, &frame_buf) == null);
    try std.testing.expect(!cam.isBusy());
    try std.testing.expectEqual(@as(u32, 1), cam.stats.oversized_frames);

    // 3. Read timeout mid-FIFO drain aborts cleanly.
    spi.loadCapture(synthetic.frameForSeq(0), null);
    spi.polls_until_capture_done = 0;
    try cam.startCapture(300_000);
    try std.testing.expect(cam.step(301_000, &frame_buf) == null); // enters read_fifo_chunks
    try std.testing.expectEqual(arducam.State.read_fifo_chunks, cam.state);
    try std.testing.expect(cam.step(302_000, &frame_buf) == null); // reads chunk 1
    try std.testing.expect(cam.step(405_000, &frame_buf) == null); // exceeds read_deadline
    try std.testing.expect(!cam.isBusy());
    try std.testing.expectEqual(@as(u32, 1), cam.stats.read_timeouts);

    // 4. Mid-read cancellation resets FIFO and returns to idle.
    const resets_before = spi.fifo_resets;
    spi.loadCapture(synthetic.frameForSeq(0), null);
    spi.polls_until_capture_done = 0;
    try cam.startCapture(500_000);
    _ = cam.step(501_000, &frame_buf);
    _ = cam.step(502_000, &frame_buf);
    try std.testing.expectEqual(arducam.State.read_fifo_chunks, cam.state);
    cam.cancel();
    try std.testing.expect(!cam.isBusy());
    try std.testing.expectEqual(@as(u32, 1), cam.stats.cancelled_captures);
    try std.testing.expect(spi.fifo_resets > resets_before);
}
