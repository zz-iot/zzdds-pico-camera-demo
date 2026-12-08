//! Concrete RP2350 `SPI0` backend for `ArduCamMega` (pico-camera-demo-design.md §2).
//!
//! Reference wiring (avoids Pico 2 W CYW43 pins GP23-25 / GP29):
//!   - MISO: GP16 (Pin 21) -> SPI0 RX
//!   - CS:   GP17 (Pin 22) -> Manual GPIO output (active low)
//!   - SCK:  GP18 (Pin 24) -> SPI0 SCK (Mode 0: CPOL=0, CPHA=0, 4 MHz default)
//!   - MOSI: GP19 (Pin 25) -> SPI0 TX

const std = @import("std");
const microzig = @import("microzig");
const rp2xxx = microzig.hal;
const gpio = rp2xxx.gpio;
const spi_mod = rp2xxx.spi;
const time = rp2xxx.time;

pub const Rp2350Spi0 = struct {
    const spi = spi_mod.instance.SPI0;
    const cs_pin = gpio.num(17);

    pub fn init(comptime baud_rate: u32) !Rp2350Spi0 {
        const pin_config = rp2xxx.pins.GlobalConfiguration{
            .GPIO16 = .{ .name = "cam_miso", .function = .SPI0_RX },
            .GPIO17 = .{ .name = "cam_cs", .function = .SIO, .direction = .out },
            .GPIO18 = .{ .name = "cam_sck", .function = .SPI0_SCK },
            .GPIO19 = .{ .name = "cam_mosi", .function = .SPI0_TX },
        };
        _ = pin_config.apply();
        cs_pin.put(1); // Deselect (active low)

        try spi.apply(.{
            .clock_config = rp2xxx.clock_config,
            .data_width = .eight,
            .frame_format = .{ .motorola = .{
                .clock_polarity = .default_low,
                .clock_phase = .first_edge,
            } },
            .baud_rate = baud_rate,
        });
        return .{};
    }

    pub fn setCs(_: *Rp2350Spi0, selected: bool) void {
        cs_pin.put(if (selected) 0 else 1);
    }

    pub fn write(_: *Rp2350Spi0, data: []const u8) !void {
        spi.write_blocking(u8, data);
    }

    pub fn read(_: *Rp2350Spi0, dst: []u8) !void {
        spi.read_blocking(u8, 0x00, dst);
    }

    pub fn transceive(_: *Rp2350Spi0, tx: []const u8, rx: []u8) !void {
        spi.transceive_blocking(u8, tx, rx);
    }

    /// Single unbroken SPI0 burst read (`cmd` + optional dummy byte + `dst`)
    /// without toggling `SSPCR1.SSE` mid-CS.
    pub fn burstRead(_: *Rp2350Spi0, cmd: u8, skip_dummy: bool, dst: []u8) !void {
        const regs = spi.get_regs();
        const skip_bytes: usize = if (skip_dummy) 2 else 1;
        const total = skip_bytes + dst.len;
        var tx_sent: usize = 0;
        var rx_seen: usize = 0;

        // Drain any stale RX FIFO bytes before starting.
        while (spi.is_readable()) {
            _ = regs.SSPDR.read();
        }

        while (rx_seen < total) {
            // Keep at most 4 bytes in flight (< 8-deep PL022 FIFO) to prevent RX overrun.
            if (tx_sent < total and spi.is_writable() and (tx_sent - rx_seen) < 4) {
                const b: u8 = if (tx_sent == 0) cmd else 0x00;
                regs.SSPDR.write_raw(b);
                tx_sent += 1;
            }
            if (spi.is_readable()) {
                const v: u8 = @truncate(regs.SSPDR.read().DATA);
                if (rx_seen >= skip_bytes) {
                    dst[rx_seen - skip_bytes] = v;
                }
                rx_seen += 1;
            }
        }
        while (regs.SSPSR.read().BSY == 1) {}
    }

    pub fn delayUs(_: *Rp2350Spi0, us: u64) void {
        time.sleep_us(us);
    }

    pub fn nowUs(_: *const Rp2350Spi0) u64 {
        return time.get_time_since_boot().to_us();
    }
};
