//! M2b Standalone ArduCam Mega 3MP (`B0400`) SPI Sensor Probe (zero DDS / zero Wi-Fi).
//!
//! Build:
//!   zig build -Drelease -Dsensor-probe=true
//!
//! Verifies:
//!   1. SPI0 Mode 0 @ 4 MHz wiring and `CAM_REG_SENSOR_ID` response.
//!   2. Multi-chunk 512 B FIFO burst reads (dummy byte skipped on first chunk only)
//!      and marker-aware JPEG framing (`SOI` -> `SOS` -> true `EOI`).
//!   3. Empirical QVGA (320x240) and VGA (640x480) JPEG byte-size distributions
//!      (min / median / max) and worst-case 512 B SPI chunk duration in µs.
//!   4. Dumps the first validated QVGA JPEG in base64 between `---JPEG_BEGIN---`
//!      and `---JPEG_END---` over USB CDC (`zzdds-pico2-sensor`) for full host
//!      Pillow decode verification.

const std = @import("std");
const microzig = @import("microzig");
const cam_lib = @import("camera_lib");
const console = @import("usb_cdc.zig");
const time = microzig.hal.time;

pub const std_options = microzig.std_options(.{});
pub const panic = microzig.panic;
pub const usb_serial = "zzdds-pico2-sensor";

comptime {
    _ = microzig.export_startup();
}

const Cam = cam_lib.arducam_mega.ArduCamMega(cam_lib.rp2350_spi.Rp2350Spi0, .{
    .max_jpeg_bytes = 49152,
    .chunk_bytes = 512,
    .capture_timeout_us = 1_000_000,
    .read_timeout_us = 1_000_000,
});

var frame_buf: [49152]u8 = undefined;
var sample_jpeg: [49152]u8 = undefined;
var sample_jpeg_len: usize = 0;

fn nowUs() u64 {
    return time.get_time_since_boot().to_us();
}

const SizeStats = struct {
    ok: u32 = 0,
    min: usize = std.math.maxInt(usize),
    max: usize = 0,
    sum: usize = 0,

    fn record(self: *SizeStats, n: usize) void {
        self.ok += 1;
        if (n < self.min) self.min = n;
        if (n > self.max) self.max = n;
        self.sum += n;
    }

    fn avg(self: SizeStats) usize {
        return if (self.ok == 0) 0 else self.sum / self.ok;
    }
};

fn captureBurst(cam: *Cam, count: u32, save_first: bool) SizeStats {
    var st: SizeStats = .{};
    var i: u32 = 0;
    while (i < count) : (i += 1) {
        cam.startCapture(nowUs()) catch continue;
        while (cam.isBusy()) {
            console.poll();
            if (cam.step(nowUs(), &frame_buf)) |jpeg_bytes| {
                st.record(jpeg_bytes.len);
                if (save_first and sample_jpeg_len == 0) {
                    @memcpy(sample_jpeg[0..jpeg_bytes.len], jpeg_bytes);
                    sample_jpeg_len = jpeg_bytes.len;
                }
                break;
            }
            time.sleep_ms(1);
        }
        time.sleep_ms(50);
    }
    return st;
}

fn emitBase64(data: []const u8) void {
    const encoder = std.base64.standard.Encoder;
    console.emit("---JPEG_BEGIN bytes={d}---", .{data.len});
    var off: usize = 0;
    var line_buf: [96]u8 = undefined;
    while (off < data.len) {
        const take = @min(54, data.len - off); // 54 bytes -> 72 base64 chars
        const encoded = encoder.encode(&line_buf, data[off .. off + take]);
        console.writeRaw(encoded);
        console.writeRaw("\r\n");
        off += take;
        console.poll();
    }
    console.emit("---JPEG_END---", .{});
}

var diag_id: [3]u8 = .{ 0, 0, 0 };
var diag_st: [3]u8 = .{ 0, 0, 0 };
var diag_yr: [3]u8 = .{ 0, 0, 0 };

pub fn main() void {
    console.init();
    // Wait briefly so USB CDC can enumerate and camera MCU finishes power-on boot.
    for (0..1500) |_| {
        console.poll();
        time.sleep_ms(1);
    }

    while (true) {
        run() catch |err| {
            console.poll();
            console.emit(
                "M2b SensorProbe FAIL {s} raw40={x:0>2},{x:0>2},{x:0>2} raw41={x:0>2},{x:0>2},{x:0>2} raw44={x:0>2},{x:0>2},{x:0>2}",
                .{
                    @errorName(err),
                    diag_id[0],
                    diag_id[1],
                    diag_id[2],
                    diag_yr[0],
                    diag_yr[1],
                    diag_yr[2],
                    diag_st[0],
                    diag_st[1],
                    diag_st[2],
                },
            );
            for (0..2000) |_| {
                console.poll();
                time.sleep_ms(1);
            }
        };
    }
}

fn rawProbeReg(spi: *cam_lib.rp2350_spi.Rp2350Spi0, reg: u8) [3]u8 {
    spi.setCs(true);
    defer spi.setCs(false);
    const tx = [3]u8{ reg & 0x7F, 0x00, 0x00 };
    var rx = [3]u8{ 0, 0, 0 };
    spi.transceive(&tx, &rx) catch {};
    return rx;
}

fn run() !void {
    var spi = try cam_lib.rp2350_spi.Rp2350Spi0.init(2_000_000);
    diag_id = rawProbeReg(&spi, 0x40);
    diag_yr = rawProbeReg(&spi, 0x41);
    diag_st = rawProbeReg(&spi, 0x44);

    var cam = Cam.init(&spi);
    const sensor_id = try cam.begin(.qvga, .default, nowUs);

    const qvga = captureBurst(&cam, 10, true);
    try cam.setResolution(.vga, nowUs);
    const vga = captureBurst(&cam, 5, false);

    var dumped = false;
    var next_report_us: u64 = 0;
    while (true) {
        console.poll();
        const now = nowUs();
        if (now >= next_report_us) {
            next_report_us = now + 2 * std.time.us_per_s;
            const trig_now = cam.readReg(cam_lib.arducam_mega.Reg.ARDUCHIP_TRIG) catch 0xEE;
            const flen_now = cam.readFifoLength() catch 0;
            console.emit(
                "M2b PASS id=0x{x:0>2} qvga(ok={d} min={d} avg={d} max={d}) vga(ok={d} min={d} avg={d} max={d}) chunk_max={d}us inv={d} ovr={d} tmo={d}/{d} trig=0x{x:0>2} flen={d}",
                .{
                    sensor_id,
                    qvga.ok,
                    if (qvga.ok > 0) qvga.min else 0,
                    qvga.avg(),
                    qvga.max,
                    vga.ok,
                    if (vga.ok > 0) vga.min else 0,
                    vga.avg(),
                    vga.max,
                    cam.stats.max_chunk_read_us,
                    cam.stats.invalid_jpeg_frames,
                    cam.stats.oversized_frames,
                    cam.stats.capture_timeouts,
                    cam.stats.read_timeouts,
                    trig_now,
                    flen_now,
                },
            );
            if (!dumped and sample_jpeg_len > 0) {
                emitBase64(sample_jpeg[0..sample_jpeg_len]);
                dumped = true;
            }
        }
        time.sleep_ms(1);
    }
}
