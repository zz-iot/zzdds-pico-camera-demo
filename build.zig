const std = @import("std");
const microzig = @import("microzig");
const zzdds_microzig = @import("zzdds_microzig");
const MicroBuild = microzig.MicroBuild(.{ .rp2xxx = true });

fn topicGenerator(b: *std.Build, dds: *std.Build.Dependency) *std.Build.Step.Run {
    const gen = b.addRunArtifact(dds.artifact("zidl"));
    gen.addArgs(&.{ "-b", "zig", "--plugin", "zzdds", "--plugin-path" });
    gen.addPrefixedFileArg("zzdds=", dds.artifact("zidl-gen-zzdds").getEmittedBin());
    return gen;
}

pub fn build(b: *std.Build) void {
    const optimize = b.standardOptimizeOption(.{ .preferred_optimize_mode = .ReleaseSmall });
    const host_target = b.standardTargetOptions(.{});

    // ── Host unit tests (JPEG validator, ArduCam Mega SPI state machine) ──────
    const test_step = b.step("test", "Run host unit tests for JPEG validator and ArduCam Mega driver");
    const cam_lib_host = b.createModule(.{
        .root_source_file = b.path("src/root.zig"),
        .target = host_target,
        .optimize = .Debug,
    });
    const cam_tests = b.addTest(.{
        .root_module = b.createModule(.{
            .root_source_file = b.path("test/camera_test.zig"),
            .target = host_target,
            .optimize = .Debug,
            .imports = &.{
                .{ .name = "camera_lib", .module = cam_lib_host },
            },
        }),
    });
    test_step.dependOn(&b.addRunArtifact(cam_tests).step);

    // ── Host synthetic publisher (for host-only Zig -> Python viewer interop) ─
    const host_dds = b.dependency("zzdds", .{
        .target = host_target,
        .optimize = .Debug,
        .@"constrained-profile" = true,
    });
    const host_gen = topicGenerator(b, host_dds);
    host_gen.addArgs(&.{ "--no-typeobject-support", "--single-file", "-o" });
    const host_gen_dir = host_gen.addOutputDirectoryArg("host-camera-generated");
    host_gen.addFileArg(b.path("idl/camera_frame.idl"));
    const host_cam_types = b.createModule(.{
        .root_source_file = host_gen_dir.path(b, "camera_frame_zzdds.zig"),
        .target = host_target,
        .optimize = .Debug,
        .imports = &.{
            .{ .name = "zzdds", .module = host_dds.module("zzdds") },
            .{ .name = "zidl_cdr", .module = host_dds.module("zidl_cdr") },
            .{ .name = "zidl_bindings", .module = host_dds.module("zidl_bindings") },
        },
    });
    const host_pub_exe = b.addExecutable(.{
        .name = "host_synthetic_pub",
        .root_module = b.createModule(.{
            .root_source_file = b.path("viewer/host_synthetic_pub.zig"),
            .target = host_target,
            .optimize = .Debug,
            .imports = &.{
                .{ .name = "zzdds", .module = host_dds.module("zzdds") },
                .{ .name = "zzdds_generated", .module = host_dds.module("zzdds_generated") },
                .{ .name = "zzdds_ext_generated", .module = host_dds.module("zzdds_ext_generated") },
                .{ .name = "camera_frame", .module = host_cam_types },
                .{ .name = "camera_lib", .module = cam_lib_host },
            },
        }),
    });
    host_pub_exe.root_module.link_libc = true;
    const install_host_pub = b.step("build-host-pub", "Build host synthetic CameraFrame publisher for viewer testing");
    install_host_pub.dependOn(&b.addInstallArtifact(host_pub_exe, .{}).step);

    // ── Pico 2 W firmware targets ─────────────────────────────────────────────
    const sensor_probe = b.option(bool, "sensor-probe", "Build M2b standalone ArduCam Mega SPI probe (no DDS)") orelse false;
    const wifi_config_path = b.option([]const u8, "wifi-config", "Absolute path to a local Zig Wi-Fi config");
    const multicast = b.option(bool, "multicast", "Enable SPDP multicast discovery (default true)") orelse true;
    const peer_ip = b.option([]const u8, "peer-ip", "Optional host viewer IPv4 address for unicast SPDP") orelse "";
    const peer_port = b.option(u16, "peer-port", "Host viewer metatraffic unicast port") orelse 7410;
    const domain_id = b.option(u32, "domain-id", "DDS domain ID") orelse 0;
    const synthetic_camera = b.option(bool, "synthetic-camera", "Publish valid synthetic QVGA JPEGs instead of SPI sensor") orelse false;
    const synthetic_min_bytes = b.option(usize, "synthetic-min-bytes", "Minimum padded JPEG byte size in synthetic mode (0 = raw ~2.5 KiB)") orelse 0;
    const target_fps = b.option(u32, "fps", "Target capture cadence in frames per second (0 = uncapped)") orelse 2;
    const resolution = b.option([]const u8, "resolution", "Capture resolution: qvga (320x240) or vga (640x480)") orelse "qvga";
    const spi_mhz = b.option(u32, "spi-mhz", "SPI0 clock in MHz (default 4, max 8 for ArduCam Mega)") orelse 4;

    const mb = MicroBuild.init(b, b.dependency("microzig", .{})) orelse return;
    const board = mb.ports.rp2xxx.boards.raspberrypi.pico2_arm;
    const pico_target = b.resolveTargetQuery(board.zig_target);

    if (sensor_probe) {
        const fw = mb.add_firmware(.{
            .name = "zzdds_pico2_sensor_probe",
            .target = board,
            .optimize = optimize,
            .root_source_file = b.path("firmware/sensor_probe.zig"),
        });
        const mz_mod = fw.exe.root_module.import_table.get("microzig").?;
        const pico_cam_lib = b.createModule(.{
            .root_source_file = b.path("src/root.zig"),
            .target = pico_target,
            .optimize = optimize,
            .imports = &.{.{ .name = "microzig", .module = mz_mod }},
        });
        fw.exe.root_module.addImport("camera_lib", pico_cam_lib);
        mb.install_firmware(fw, .{ .format = .elf });
        mb.install_firmware(fw, .{});
        return;
    }

    if (wifi_config_path) |config_path| {
        const fw = mb.add_firmware(.{
            .name = "zzdds_pico2_camera",
            .target = board,
            .optimize = optimize,
            .root_source_file = b.path("firmware/camera_publisher.zig"),
        });
        const net = b.dependency("net", .{
            .target = pico_target,
            .optimize = optimize,
            .mtu = 1500,
            .pbuf_length = 1540,
            .pbuf_header_length = 22,
            .udp_pcb_count = 8,
        }).module("net");
        const dds = b.dependency("zzdds", .{
            .target = pico_target,
            .optimize = optimize,
        });
        const dds_module = dds.module("zzdds");
        const mz_mod = fw.exe.root_module.import_table.get("microzig").?;
        const adapter_dep = b.dependency("zzdds_microzig", .{});
        const adapter_mod = zzdds_microzig.createPicoAdapterModule(
            b,
            adapter_dep,
            pico_target,
            optimize,
            dds_module,
            mz_mod,
            net,
        );
        const config_mod = b.createModule(.{
            .root_source_file = .{ .cwd_relative = config_path },
            .target = pico_target,
            .optimize = optimize,
            .imports = &.{
                .{ .name = "microzig", .module = mz_mod },
                .{ .name = "net", .module = net },
            },
        });
        const generate = topicGenerator(b, dds);
        generate.addArgs(&.{ "--no-typeobject-support", "--single-file", "-o" });
        const generated = generate.addOutputDirectoryArg("camera-generated");
        generate.addFileArg(b.path("idl/camera_frame.idl"));
        const types = b.createModule(.{
            .root_source_file = generated.path(b, "camera_frame_zzdds.zig"),
            .target = pico_target,
            .optimize = optimize,
            .imports = &.{
                .{ .name = "zzdds", .module = dds_module },
                .{ .name = "zidl_cdr", .module = dds.module("zidl_cdr") },
                .{ .name = "zidl_bindings", .module = dds.module("zidl_bindings") },
            },
        });
        const pico_cam_lib = b.createModule(.{
            .root_source_file = b.path("src/root.zig"),
            .target = pico_target,
            .optimize = optimize,
            .imports = &.{.{ .name = "microzig", .module = mz_mod }},
        });

        const demo_opts = b.addOptions();
        demo_opts.addOption(bool, "multicast", multicast);
        demo_opts.addOption([]const u8, "peer_ip", peer_ip);
        demo_opts.addOption(u16, "peer_port", peer_port);
        demo_opts.addOption(u32, "domain_id", domain_id);
        demo_opts.addOption(bool, "synthetic_camera", synthetic_camera);
        demo_opts.addOption(usize, "synthetic_min_bytes", synthetic_min_bytes);
        demo_opts.addOption(u32, "target_fps", target_fps);
        demo_opts.addOption([]const u8, "resolution", resolution);
        demo_opts.addOption(u32, "spi_mhz", @max(1, @min(8, spi_mhz)));

        fw.exe.root_module.addImport("zzdds_microzig", adapter_mod);
        fw.exe.root_module.addImport("zzdds", dds_module);
        fw.exe.root_module.addImport("zidl_cdr", dds.module("zidl_cdr"));
        fw.exe.root_module.addImport("net", net);
        fw.exe.root_module.addImport("wifi_config", config_mod);
        fw.exe.root_module.addImport("camera_frame", types);
        fw.exe.root_module.addImport("camera_lib", pico_cam_lib);
        fw.exe.root_module.addOptions("demo_options", demo_opts);
        mb.install_firmware(fw, .{ .format = .elf });
        mb.install_firmware(fw, .{});
    }
}
