const std = @import("std");
const microzig = @import("microzig");
const usb = microzig.core.usb;
const Device = microzig.hal.usb.Polled(.{});

var device: Device = undefined;
var controller: usb.DeviceController(.{
    .bcd_usb = Device.max_supported_bcd_usb,
    .device_triple = .unspecified,
    .vendor = Device.default_vendor_id,
    .product = Device.default_product_id,
    .bcd_device = .v1_00,
    .serial = if (@hasDecl(@import("root"), "usb_serial")) @import("root").usb_serial else "zzdds-pico2-camera",
    .max_supported_packet_size = Device.max_supported_packet_size,
    .configurations = &.{.{
        .attributes = .{ .self_powered = false },
        .max_current_ma = 50,
        .Drivers = struct {
            serial: usb.drivers.CDC,
        },
    }},
}, .{.{ .serial = .{
    .itf_notifi = "zzdds Pico Camera CDC",
    .itf_data = "zzdds Pico Camera CDC Data",
} }}) = .init;

var initialized: bool = false;

pub fn init() void {
    if (initialized) return;
    device = .init();
    initialized = true;
}

pub fn ensureInit() void {
    init();
}

const bootsel_cmd = "BOOTSEL\n";
var bootsel_match: usize = 0;

pub fn poll() void {
    device.poll(&controller);
    if (controller.drivers()) |drivers| {
        var rx: [16]u8 = undefined;
        const n = drivers.serial.read(&rx);
        for (rx[0..n]) |b| {
            if (b == bootsel_cmd[bootsel_match]) {
                bootsel_match += 1;
                if (bootsel_match == bootsel_cmd.len) {
                    microzig.hal.rom.reset_to_usb_boot();
                }
            } else {
                bootsel_match = if (b == bootsel_cmd[0]) 1 else 0;
            }
        }
    }
}

pub fn emit(comptime format: []const u8, args: anytype) void {
    if (controller.drivers()) |drivers| {
        var buffer: [256]u8 = undefined;
        const line = std.fmt.bufPrint(&buffer, format ++ "\r\n", args) catch return;
        write(&drivers.serial, line);
    }
}

pub fn writeRaw(bytes: []const u8) void {
    if (controller.drivers()) |drivers| {
        write(&drivers.serial, bytes);
    }
}

fn write(serial: *usb.drivers.CDC, bytes: []const u8) void {
    var remaining = bytes;
    var stalls: u32 = 0;
    while (remaining.len != 0) {
        const sent = serial.write(remaining);
        if (sent == 0) {
            stalls += 1;
            if (stalls > 200) return;
            _ = serial.flush();
            poll();
            continue;
        }
        stalls = 0;
        remaining = remaining[sent..];
        poll();
    }
    _ = serial.flush();
    poll();
}
