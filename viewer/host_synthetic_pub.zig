//! Host synthetic Zig CameraFrame publisher (built with `--no-typeobject-support`,
//! `rtps.fragment_size = 1280`, pure UDP) for automated host-side validation of
//! `viewer/camera_viewer.py` Pillow JPEG decoding and demand-gating.

const std = @import("std");
const dds = @import("zzdds");
const DDS = @import("zzdds_generated").DDS;
const ZZDDS = @import("zzdds_ext_generated").zzdds;
const cam_types = @import("camera_frame");
const cam_lib = @import("camera_lib");

fn monoNs(io: std.Io) i64 {
    return @intCast(std.Io.Clock.awake.now(io).nanoseconds);
}

fn sleepNs(io: std.Io, ns: u64) void {
    (std.Io.Clock.Duration{ .raw = .{ .nanoseconds = @intCast(ns) }, .clock = .awake }).sleep(io) catch {};
}

pub fn main(init: std.process.Init) !void {
    var args = try std.process.Args.Iterator.initAllocator(init.minimal.args, init.arena.allocator());
    defer args.deinit();
    _ = args.skip();

    var domain_id: u32 = 81;
    var count: u32 = 4;
    var min_bytes: usize = 24 * 1024;
    while (args.next()) |arg| {
        if (std.mem.eql(u8, arg, "--domain")) {
            if (args.next()) |v| domain_id = std.fmt.parseInt(u32, v, 10) catch 81;
        } else if (std.mem.eql(u8, arg, "--count")) {
            if (args.next()) |v| count = std.fmt.parseInt(u32, v, 10) catch 4;
        } else if (std.mem.eql(u8, arg, "--min-bytes")) {
            if (args.next()) |v| min_bytes = std.fmt.parseInt(usize, v, 10) catch (24 * 1024);
        }
    }

    const io = init.io;
    var gpa = std.heap.DebugAllocator(.{}){};
    defer _ = gpa.deinit();
    const alloc = gpa.allocator();

    var factory = try dds.createFactory();
    defer factory.deinit();

    var cfg: ZZDDS.DomainParticipantConfig = .{};
    cfg.participant.name = "host-synthetic-camera";
    cfg.rtps.fragment_size = 1280;
    cfg.transport.shmem.enabled = false;

    const dp = factory.toZZDDSFactory().create_participant_ex(domain_id, DDS.DomainParticipantQos{}, null, 0, cfg);
    if (dp.ptr == dds.dcps.NIL_PTR) return error.CreateParticipantFailed;
    defer {
        _ = dp.delete_contained_entities();
        _ = factory.toDDSFactory().delete_participant(dp);
    }

    if (!cam_types.zzdds_demo.CameraFrameTypeSupport.register(dp, "zzdds_demo::CameraFrame", alloc)) {
        return error.RegisterTypeFailed;
    }

    const topic = dp.create_topic("CameraFrame", "zzdds_demo::CameraFrame", .{}, null, 0);
    const pub_h = dp.create_publisher(.{}, null, 0);

    var wqos: DDS.DataWriterQos = .{};
    wqos.reliability.kind = .RELIABLE_RELIABILITY_QOS;
    wqos.history.kind = .KEEP_LAST_HISTORY_QOS;
    wqos.history.depth = 1;
    const dw_h = pub_h.create_datawriter(topic, wqos, null, 0);
    const writer = cam_types.zzdds_demo.CameraFrameDataWriter.init(dw_h, alloc);

    const frame = try alloc.create(cam_types.zzdds_demo.CameraFrame);
    defer alloc.destroy(frame);

    const deadline = monoNs(io) + 15 * std.time.ns_per_s;
    while (monoNs(io) < deadline) {
        var pm: DDS.PublicationMatchedStatus = .{};
        _ = dw_h.get_publication_matched_status(&pm);
        if (pm.current_count > 0) break;
        sleepNs(io, 20 * std.time.ns_per_ms);
    }

    var seq: u32 = 1;
    while (seq <= count) : (seq += 1) {
        frame.* = .{
            .camera_id = 0xCAFEBABE,
            .frame_seq = seq,
            .timestamp_us = @intCast(@divTrunc(monoNs(io), 1000)),
            .width = cam_lib.synthetic_jpeg.width,
            .height = cam_lib.synthetic_jpeg.height,
            .encoding = .ENCODING_JPEG,
        };
        const slice = try cam_lib.synthetic_jpeg.copyPadded(seq, min_bytes, &frame.jpeg_data.buf);
        frame.jpeg_data.len = slice.len;
        try writer.write(frame.*, DDS.HANDLE_NIL);
        sleepNs(io, 200 * std.time.ns_per_ms);
    }

    // Wait briefly for viewer to disconnect after receiving `count` frames.
    const drain = monoNs(io) + 5 * std.time.ns_per_s;
    while (monoNs(io) < drain) {
        var pm: DDS.PublicationMatchedStatus = .{};
        _ = dw_h.get_publication_matched_status(&pm);
        if (pm.current_count == 0) break;
        sleepNs(io, 20 * std.time.ns_per_ms);
    }
}
