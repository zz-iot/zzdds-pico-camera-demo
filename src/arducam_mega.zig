//! Hardware-agnostic ArduCam Mega 3MP (`B0400`) SPI driver and nonblocking
//! cooperative capture state machine (pico-camera-demo-design.md §2).
//!
//! SPI protocol (SPI Mode 0, CPOL=0, CPHA=0, MSB first):
//!   - Register write: CS low -> [reg | 0x80, val] -> CS high
//!   - Register read:  CS low -> [reg & 0x7F, 0x00] -> read 1 byte -> CS high
//!   - FIFO burst read across cooperative ticks (CRITICAL):
//!       * First chunk of a capture: CS low -> [0x3C] -> discard 1 dummy byte -> read <= chunk_bytes -> CS high
//!       * Subsequent chunks of the SAME capture: CS low -> [0x3C] -> NO dummy byte -> read <= chunk_bytes -> CS high
//!
//! Parameterized over a minimal `SpiOps` interface so all framing, timeout,
//! cancellation, and chunk-boundary semantics are unit-tested on the host.

const std = @import("std");
const jpeg = @import("jpeg.zig");

pub const Reg = struct {
    pub const ARDUCHIP_FIFO: u8 = 0x04;
    pub const CAM_REG_SENSOR_RESET: u8 = 0x07;
    pub const CAM_REG_DEBUG_DEVICE_ADDRESS: u8 = 0x0A;
    pub const CAM_REG_FORMAT: u8 = 0x20;
    pub const CAM_REG_CAPTURE_RESOLUTION: u8 = 0x21;
    pub const CAM_REG_IMAGE_QUALITY: u8 = 0x2A;
    pub const BURST_FIFO_READ: u8 = 0x3C;
    pub const SINGLE_FIFO_READ: u8 = 0x3D;
    pub const CAM_REG_SENSOR_ID: u8 = 0x40;
    pub const CAM_REG_SENSOR_STATE: u8 = 0x44;
    pub const ARDUCHIP_TRIG: u8 = 0x44;
    pub const FIFO_SIZE1: u8 = 0x45;
    pub const FIFO_SIZE2: u8 = 0x46;
    pub const FIFO_SIZE3: u8 = 0x47;

    // Bitmasks
    pub const FIFO_CLEAR_ID_MASK: u8 = 0x01;
    pub const FIFO_START_MASK: u8 = 0x02;
    pub const FIFO_CLEAR_MASK: u8 = 0x80;
    pub const CAM_SENSOR_RESET_ENABLE: u8 = 1 << 6;
    pub const CAM_REG_SENSOR_STATE_IDLE: u8 = 1 << 1; // 0x02
    pub const CAP_DONE_MASK: u8 = 0x04;
    pub const CAM_SET_CAPTURE_MODE: u8 = 0 << 7;
};

pub const PixelFormat = enum(u8) {
    jpeg = 0x01,
    rgb565 = 0x02,
    yuv = 0x03,
};

pub const Resolution = enum(u8) {
    qvga = 0x01, // 320x240
    vga = 0x02, // 640x480
    hd = 0x03, // 1280x720
    uxga = 0x04, // 1600x1200
    fhd = 0x05, // 1920x1080
    wqxga2 = 0x06, // 2592x1944
    sq_96 = 0x0A, // 96x96
    sq_128 = 0x0B, // 128x128
    sq_320 = 0x0C, // 320x320

    pub fn dimensions(self: Resolution) struct { width: u16, height: u16 } {
        return switch (self) {
            .qvga => .{ .width = 320, .height = 240 },
            .vga => .{ .width = 640, .height = 480 },
            .hd => .{ .width = 1280, .height = 720 },
            .uxga => .{ .width = 1600, .height = 1200 },
            .fhd => .{ .width = 1920, .height = 1080 },
            .wqxga2 => .{ .width = 2592, .height = 1944 },
            .sq_96 => .{ .width = 96, .height = 96 },
            .sq_128 => .{ .width = 128, .height = 128 },
            .sq_320 => .{ .width = 320, .height = 320 },
        };
    }
};

pub const ImageQuality = enum(u8) {
    high = 0x00,
    default = 0x01,
    low = 0x02,
};

pub const State = enum {
    idle,
    wait_capture_done,
    read_fifo_chunks,
    frame_ready,
};

pub const CaptureConfig = struct {
    max_jpeg_bytes: usize = 49152,
    chunk_bytes: usize = 512,
    capture_timeout_us: u64 = 500_000,
    read_timeout_us: u64 = 500_000,
    sensor_idle_timeout_us: u64 = 1_000_000,
};

pub const CameraStats = struct {
    captures_started: u32 = 0,
    frames_completed: u32 = 0,
    capture_timeouts: u32 = 0,
    read_timeouts: u32 = 0,
    invalid_len_frames: u32 = 0,
    oversized_frames: u32 = 0,
    invalid_jpeg_frames: u32 = 0,
    cancelled_captures: u32 = 0,
    spi_errors: u32 = 0,
    max_chunk_read_us: u64 = 0,
};

pub fn ArduCamMega(comptime SpiOps: type, comptime cfg: CaptureConfig) type {
    comptime {
        if (cfg.chunk_bytes == 0) @compileError("chunk_bytes must be > 0");
        if (cfg.max_jpeg_bytes < 64) @compileError("max_jpeg_bytes must be >= 64");
    }

    return struct {
        const Self = @This();

        spi: *SpiOps,
        state: State = .idle,
        resolution: Resolution = .qvga,
        sensor_id: u8 = 0,
        deadline_us: u64 = 0,
        fifo_len: usize = 0,
        bytes_read: usize = 0,
        first_chunk: bool = true,
        frame_len: usize = 0,
        frame_timestamp_us: u64 = 0,
        stats: CameraStats = .{},

        pub fn init(spi: *SpiOps) Self {
            return .{ .spi = spi };
        }

        // ── Low-level SPI register & FIFO primitives ──────────────────────────

        pub fn writeReg(self: *Self, reg: u8, val: u8) !void {
            self.spi.setCs(true);
            defer self.spi.setCs(false);
            const tx = [2]u8{ reg | 0x80, val };
            try self.spi.write(&tx);
        }

        pub fn readReg(self: *Self, reg: u8) !u8 {
            self.spi.setCs(true);
            defer self.spi.setCs(false);
            if (@hasDecl(SpiOps, "transceive")) {
                const tx = [3]u8{ reg & 0x7F, 0x00, 0x00 };
                var rx = [3]u8{ 0, 0, 0 };
                try self.spi.transceive(&tx, &rx);
                return rx[2];
            }
            const cmd = [2]u8{ reg & 0x7F, 0x00 };
            try self.spi.write(&cmd);
            var rx: [1]u8 = .{0};
            try self.spi.read(&rx);
            return rx[0];
        }

        pub fn waitIdle(self: *Self, now_us_fn: *const fn () u64, poll_delay_us: u64) !void {
            const deadline = now_us_fn() + cfg.sensor_idle_timeout_us;
            while (true) {
                const st = try self.readReg(Reg.CAM_REG_SENSOR_STATE);
                if ((st & 0x03) == Reg.CAM_REG_SENSOR_STATE_IDLE) return;
                if (now_us_fn() >= deadline) return error.SensorIdleTimeout;
                if (poll_delay_us > 0) self.spi.delayUs(poll_delay_us);
            }
        }

        /// Reset camera sensor, verify SPI communication by reading `CAM_REG_SENSOR_ID`,
        /// and configure JPEG format, resolution, and quality.
        pub fn begin(
            self: *Self,
            resolution: Resolution,
            quality: ImageQuality,
            now_us_fn: *const fn () u64,
        ) !u8 {
            // Soft reset sensor and wait for sensor MCU to return to IDLE.
            try self.writeReg(Reg.CAM_REG_SENSOR_RESET, Reg.CAM_SENSOR_RESET_ENABLE);
            try self.waitIdle(now_us_fn, 1000);

            const id = try self.readReg(Reg.CAM_REG_SENSOR_ID);
            if (id == 0x00 or id == 0xFF) return error.SensorNotFound;
            self.sensor_id = id;

            // ArduCam Mega SDK initializes sensor I2C device address register during begin().
            try self.writeReg(Reg.CAM_REG_DEBUG_DEVICE_ADDRESS, 0x78);
            try self.waitIdle(now_us_fn, 1000);

            try self.writeReg(Reg.CAM_REG_FORMAT, @backingInt(PixelFormat.jpeg));
            try self.waitIdle(now_us_fn, 500);

            try self.writeReg(Reg.CAM_REG_IMAGE_QUALITY, @backingInt(quality));
            try self.waitIdle(now_us_fn, 500);

            try self.setResolution(resolution, now_us_fn);
            try self.resetFifo();
            return id;
        }

        pub fn setResolution(self: *Self, resolution: Resolution, now_us_fn: *const fn () u64) !void {
            try self.writeReg(Reg.CAM_REG_CAPTURE_RESOLUTION, Reg.CAM_SET_CAPTURE_MODE | @backingInt(resolution));
            try self.waitIdle(now_us_fn, 500);
            self.resolution = resolution;
        }

        pub fn resetFifo(self: *Self) !void {
            try self.writeReg(Reg.ARDUCHIP_FIFO, Reg.FIFO_CLEAR_ID_MASK);
            try self.writeReg(Reg.ARDUCHIP_FIFO, Reg.FIFO_CLEAR_MASK);
        }

        pub fn readFifoLength(self: *Self) !usize {
            const b1: usize = try self.readReg(Reg.FIFO_SIZE1);
            const b2: usize = try self.readReg(Reg.FIFO_SIZE2);
            const b3: usize = try self.readReg(Reg.FIFO_SIZE3);
            return (b3 << 16) | (b2 << 8) | b1;
        }

        /// Read one burst chunk from FIFO. Discards 1 dummy byte ONLY when
        /// `is_first_chunk == true` (per ArduCam Mega App Note §§3.3–3.4).
        pub fn readFifoBurst(self: *Self, dst: []u8, is_first_chunk: bool) !void {
            self.spi.setCs(true);
            defer self.spi.setCs(false);
            if (@hasDecl(SpiOps, "burstRead")) {
                try self.spi.burstRead(Reg.BURST_FIFO_READ, is_first_chunk, dst);
                return;
            }
            const cmd = [1]u8{Reg.BURST_FIFO_READ};
            try self.spi.write(&cmd);
            if (is_first_chunk) {
                var dummy: [1]u8 = .{0};
                try self.spi.read(&dummy);
            }
            if (dst.len > 0) {
                try self.spi.read(dst);
            }
        }

        // ── Cooperative nonblocking state machine ─────────────────────────────

        pub fn isBusy(self: *const Self) bool {
            return self.state != .idle;
        }

        /// Trigger a new capture from `.idle`. Nonblocking: returns immediately
        /// after issuing FIFO clear + capture start over SPI.
        pub fn startCapture(self: *Self, now_us: u64) !void {
            if (self.state != .idle) return error.CaptureAlreadyActive;
            self.resetFifo() catch |err| {
                self.stats.spi_errors +%= 1;
                return err;
            };
            self.writeReg(Reg.ARDUCHIP_FIFO, Reg.FIFO_START_MASK) catch |err| {
                self.stats.spi_errors +%= 1;
                return err;
            };
            self.state = .wait_capture_done;
            self.deadline_us = now_us + cfg.capture_timeout_us;
            self.fifo_len = 0;
            self.bytes_read = 0;
            self.first_chunk = true;
            self.frame_len = 0;
            self.stats.captures_started +%= 1;
        }

        /// Cancel an in-progress capture/read (e.g., last DDS subscriber left),
        /// reset the camera FIFO, and return cleanly to `.idle`.
        pub fn cancel(self: *Self) void {
            if (self.state == .idle) return;
            self.stats.cancelled_captures +%= 1;
            self.abortToIdle();
        }

        fn abortToIdle(self: *Self) void {
            self.resetFifo() catch {
                self.stats.spi_errors +%= 1;
            };
            self.state = .idle;
            self.fifo_len = 0;
            self.bytes_read = 0;
            self.first_chunk = true;
            self.frame_len = 0;
        }

        /// Advance the capture state machine by one bounded cooperative tick.
        /// Writes JPEG bytes directly into caller-owned `frame_buf` (which must
        /// have length >= `cfg.max_jpeg_bytes`).
        ///
        /// Returns the validated, EOI-trimmed JPEG slice when a frame finishes,
        /// or `null` if still idle / in progress / aborted. Once a frame slice is
        /// returned, state resets to `.idle` automatically.
        pub fn step(self: *Self, now_us: u64, frame_buf: []u8) ?[]const u8 {
            switch (self.state) {
                .idle => return null,
                .wait_capture_done => {
                    if (now_us >= self.deadline_us) {
                        self.stats.capture_timeouts +%= 1;
                        self.abortToIdle();
                        return null;
                    }
                    const trig = self.readReg(Reg.ARDUCHIP_TRIG) catch {
                        self.stats.spi_errors +%= 1;
                        self.abortToIdle();
                        return null;
                    };
                    if ((trig & Reg.CAP_DONE_MASK) == 0) return null;

                    const flen = self.readFifoLength() catch {
                        self.stats.spi_errors +%= 1;
                        self.abortToIdle();
                        return null;
                    };
                    if (flen == 0) {
                        self.stats.invalid_len_frames +%= 1;
                        self.abortToIdle();
                        return null;
                    }
                    const cap = @min(cfg.max_jpeg_bytes, frame_buf.len);
                    if (flen > cap) {
                        self.stats.oversized_frames +%= 1;
                        self.abortToIdle();
                        return null;
                    }

                    self.fifo_len = flen;
                    self.bytes_read = 0;
                    self.first_chunk = true;
                    self.frame_timestamp_us = now_us;
                    self.deadline_us = now_us + cfg.read_timeout_us;
                    self.state = .read_fifo_chunks;
                    return null;
                },
                .read_fifo_chunks => {
                    if (now_us >= self.deadline_us) {
                        self.stats.read_timeouts +%= 1;
                        self.abortToIdle();
                        return null;
                    }
                    const remaining = self.fifo_len - self.bytes_read;
                    const take = @min(remaining, cfg.chunk_bytes);
                    const t0 = self.spi.nowUs();
                    self.readFifoBurst(frame_buf[self.bytes_read .. self.bytes_read + take], self.first_chunk) catch {
                        self.stats.spi_errors +%= 1;
                        self.abortToIdle();
                        return null;
                    };
                    const dt = self.spi.nowUs() -| t0;
                    if (dt > self.stats.max_chunk_read_us) self.stats.max_chunk_read_us = dt;

                    self.first_chunk = false;
                    self.bytes_read += take;
                    if (self.bytes_read < self.fifo_len) return null;

                    // Full FIFO drained: reset FIFO and validate marker-aware JPEG framing.
                    self.resetFifo() catch {
                        self.stats.spi_errors +%= 1;
                    };
                    const raw = frame_buf[0..self.fifo_len];
                    const trimmed = jpeg.validateAndTrim(raw) catch {
                        self.stats.invalid_jpeg_frames +%= 1;
                        self.state = .idle;
                        self.fifo_len = 0;
                        self.bytes_read = 0;
                        return null;
                    };

                    self.frame_len = trimmed.len;
                    self.stats.frames_completed +%= 1;
                    self.state = .idle;
                    return trimmed;
                },
                .frame_ready => {
                    self.state = .idle;
                    return frame_buf[0..self.frame_len];
                },
            }
        }
    };
}
