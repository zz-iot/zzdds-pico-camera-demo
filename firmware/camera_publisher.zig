//! Pico 2 W Native `zzdds` Camera Publisher Firmware (M3 unicast + M4 multicast/rejoin).
//!
//! Streams `zzdds_demo::CameraFrame` JPEGs over native RTPS (`RELIABLE` with
//! `max_blocking_time = 0`, `KEEP_LAST(1)`, `VOLATILE`, `fragment_size = 1280`,
//! `reassembly_max_bytes = 8192`) to any connected DDS subscriber.
//!
//! Demand-gated: captures ONLY while `publication_matched.current_count > 0`,
//! cancels mid-capture/mid-read immediately when the last viewer disconnects,
//! and tracks full inter-`drive()` p50/p95/max latency, SPI chunk max time,
//! reclaiming-allocator high-water, and Cortex-M33 watermarked peak stack.

const std = @import("std");
const microzig = @import("microzig");
const net = @import("net");
const config = @import("wifi_config");
const demo_options = @import("demo_options");
const console = @import("usb_cdc.zig");
const adapter = @import("zzdds_microzig");
const dds = @import("zzdds");
const zidl_cdr = @import("zidl_cdr");
const cam_types = @import("camera_frame");
const cam_lib = @import("camera_lib");
const time = microzig.hal.time;

pub const std_options = microzig.std_options(.{});
pub const panic = microzig.panic;
pub const usb_serial = "zzdds-pico2-camera";

comptime {
    _ = microzig.export_startup();
    adapter.pico_platform.exportLwipSyms();
}

const TransportCfg: adapter.TransportConfig = .{
    .max_ports = 4,
    .max_handlers_per_port = 8,
    .rx_ring_slots = 8,
    .rx_slot_bytes = 1500,
    .max_udp_payload = 1472,
    .pbuf_payload_bytes = 1472,
    .min_rx_pbufs = 8,
    .chained_mode = .drop,
    .max_multicast_groups = 4,
    .multicast_capable = demo_options.multicast,
};

const LwipTransport = adapter.LwipUdpTransport(TransportCfg);
const ProgressBackend = adapter.MicroZigProgressBackend(TransportCfg);

const ArduCam = cam_lib.arducam_mega.ArduCamMega(cam_lib.rp2350_spi.Rp2350Spi0, .{
    .max_jpeg_bytes = cam_types.zzdds_demo.MAX_JPEG_BYTES,
    .chunk_bytes = if (demo_options.spi_mhz >= 8) 1024 else 512,
    .capture_timeout_us = 1_500_000,
    .read_timeout_us = 1_000_000,
});

// Static reclaiming arena + static transport + static JPEG staging buffer.
// Serializing directly into `dds.loanRaw` avoids placing a 48 KiB CameraFrame
// struct on the Cortex-M33 stack!
var arena_storage: [192 * 1024]u8 align(16) = undefined;
var free_list: adapter.BoundedFreeList = undefined;
var udp_transport: LwipTransport = undefined;
var jpeg_staging_buf: [cam_types.zzdds_demo.MAX_JPEG_BYTES]u8 = undefined;

fn nowUs() u64 {
    return time.get_time_since_boot().to_us();
}

/// FNV-1a 32-bit hash of the CYW43 6-byte MAC address (`camera_id` key).
fn computeU32KeyHashFromCdr(_: *anyopaque, payload: []const u8) [16]u8 {
    var kh: [16]u8 = @splat(0);
    var r = zidl_cdr.CdrReader.init(payload) catch return kh;
    const key = r.readU32() catch return kh;
    std.mem.writeInt(u32, kh[0..4], key, .big);
    return kh;
}

fn fnv1a32(bytes: []const u8) u32 {
    var h: u32 = 2166136261;
    for (bytes) |b| {
        h ^= b;
        h *%= 16777619;
    }
    return h;
}

/// Rolling 64-sample inter-`drive()` interval tracker (end of drive N to start of drive N+1).
const GapTracker = struct {
    samples: [64]u32 = @splat(0),
    idx: usize = 0,
    filled: usize = 0,
    overall_max_us: u32 = 0,

    fn record(self: *GapTracker, us: u64) void {
        const clamped: u32 = @intCast(@min(us, std.math.maxInt(u32)));
        self.samples[self.idx] = clamped;
        self.idx = (self.idx + 1) % self.samples.len;
        if (self.filled < self.samples.len) self.filled += 1;
        if (clamped > self.overall_max_us) self.overall_max_us = clamped;
    }

    fn quantiles(self: *const GapTracker) struct { p50: u32, p95: u32, max: u32 } {
        if (self.filled == 0) return .{ .p50 = 0, .p95 = 0, .max = self.overall_max_us };
        var tmp: [64]u32 = undefined;
        @memcpy(tmp[0..self.filled], self.samples[0..self.filled]);
        std.mem.sort(u32, tmp[0..self.filled], {}, std.sort.asc(u32));
        const p50 = tmp[(self.filled - 1) / 2];
        const p95 = tmp[((self.filled - 1) * 95) / 100];
        return .{ .p50 = p50, .p95 = p95, .max = self.overall_max_us };
    }
};

pub fn main() void {
    adapter.stack_watermark.paint(512);
    run() catch |err| {
        console.ensureInit();
        while (true) {
            console.poll();
            console.emit("CameraPub FAIL {s}", .{@errorName(err)});
            for (0..1000) |_| {
                console.poll();
                time.sleep_ms(1);
            }
        }
    };
}

fn run() !void {
    free_list = adapter.BoundedFreeList.init(&arena_storage);
    const alloc = free_list.allocator();
    adapter.pico_platform.configureZzdds(alloc);

    // Optional physical ArduCam Mega SPI initialization (before USB pull-up so
    // Linux USB enumeration is never starved during blocking SPI/CYW43 boot).
    var spi: cam_lib.rp2350_spi.Rp2350Spi0 = undefined;
    var cam: ArduCam = undefined;
    var sensor_id: u8 = 0;
    if (!demo_options.synthetic_camera) {
        spi = try cam_lib.rp2350_spi.Rp2350Spi0.init(demo_options.spi_mhz * 1_000_000);
        cam = ArduCam.init(&spi);
        const res: cam_lib.arducam_mega.Resolution = if (std.mem.eql(u8, demo_options.resolution, "vga")) .vga else .qvga;
        sensor_id = try cam.begin(res, .default, nowUs);
    }

    // Bring up CYW43439 Wi-Fi (with retry on transient auth/AP session errors) and lwIP.
    var driver: microzig.hal.drivers.WiFi = .{};
    const wifi = try driver.init(.{});
    const camera_id = fnv1a32(&wifi.mac);

    // Initialize USB CDC now that blocking sensor + CYW43 firmware load are done,
    // and pump poll() briefly so the host completes USB enumeration cleanly.
    console.ensureInit();
    for (0..300) |_| {
        console.poll();
        time.sleep_ms(1);
    }

    var join_attempt: u32 = 0;
    while (true) {
        join_attempt += 1;
        var opt = config.join_opt;
        opt.preserve_auto_reconnect = join_attempt > 1;
        var join = wifi.join(config.ssid, config.password, opt) catch |err| {
            console.emit("CameraPub join start err={s} (attempt {d})", .{ @errorName(err), join_attempt });
            for (0..1500) |_| {
                console.poll();
                time.sleep_ms(1);
            }
            continue;
        };
        var ok = true;
        while (true) {
            const still = join.poll() catch |err| {
                console.emit("CameraPub join poll err={s} (attempt {d})", .{ @errorName(err), join_attempt });
                ok = false;
                break;
            };
            if (!still) break;
            console.poll();
            time.sleep_ms(10);
        }
        if (ok) break;
        for (0..1500) |_| {
            console.poll();
            time.sleep_ms(1);
        }
    }

    var nic: net.Interface = .{ .link = wifi.link() };
    try nic.init(wifi.mac, try config.nic_options());

    var wait_report_us: u64 = 0;
    while (!nic.ready()) {
        console.poll();
        _ = nic.pollMax(6) catch {};
        const now = nowUs();
        if (now >= wait_report_us) {
            wait_report_us = now + std.time.us_per_s;
            console.emit("CameraPub waiting for Wi-Fi/DHCP (cam_id=0x{x:0>8})...", .{camera_id});
        }
        time.sleep_ms(2);
    }

    var lwip_ops = try adapter.LwipOps.init(&nic);
    defer lwip_ops.deinit();

    var mcast_hook = adapter.Cyw43McastHook.init(wifi);
    if (demo_options.multicast) {
        lwip_ops.setMacFilterHook(&mcast_hook, adapter.Cyw43McastHook.setMacFilter);
    }

    // Constrained publisher-only profile (`reassembly_max_bytes = 8192`).
    var dds_cfg = dds.config.Config.constrainedDefaults();
    dds_cfg.participant.name = "pico2w-camera";
    dds_cfg.participant.lease_duration_ms = 5000;
    dds_cfg.participant.announcement_period_ms = 1000;
    dds_cfg.discovery.multicast_enabled = demo_options.multicast;
    dds_cfg.rtps.fragment_size = 1280;
    dds_cfg.rtps.reassembly_max_bytes = 8192;

    var peer_buf: [32]u8 = undefined;
    var peer_list: [1][]const u8 = undefined;
    if (demo_options.peer_ip.len > 0) {
        const peer_str = try std.fmt.bufPrint(&peer_buf, "{s}:{d}", .{
            demo_options.peer_ip,
            demo_options.peer_port,
        });
        peer_list[0] = peer_str;
        dds_cfg.discovery.initial_peers = &peer_list;
    }

    const domain_id = demo_options.domain_id;
    const meta_port = dds.config.metatrafficUnicastPort(&dds_cfg.transport.udp, domain_id, 0);
    udp_transport = LwipTransport.init(&lwip_ops, meta_port);
    defer udp_transport.transport().close();

    var progress = ProgressBackend.init(&udp_transport, &lwip_ops, 6);
    progress.bindTransportWake();

    var rt = dds.runtime.Runtime.init(
        adapter.pico_platform.monotonicClock(),
        progress.progressBackend(),
        .{ .mode = .manual },
    );
    defer rt.deinit();
    defer rt.releaseOwner();

    const discovery = try dds.combined_discovery.SpdpSedpDiscovery.init(
        alloc,
        udp_transport.transport(),
        domain_id,
        dds_cfg.participant.announcement_period_ms,
    );
    defer discovery.deinit();

    const factory = try dds.dcps.DomainParticipantFactoryImpl.init(
        alloc,
        udp_transport.transport(),
        discovery.toDiscovery(),
        .{},
        .spec_random,
        .{},
    );
    defer factory.deinit();
    try factory.selectRuntime(&rt);

    const dp_impl = factory.createParticipantWithConfigOwned(domain_id, &.{}, null, 0, dds_cfg, null) orelse
        return error.ParticipantCreationFailed;
    const dp = dp_impl.toDDSParticipant();
    defer {
        _ = dp.delete_contained_entities();
        _ = factory.toDDSFactory().delete_participant(dp);
    }

    if (!dds.registerTypeSupport(dp, "zzdds_demo::CameraFrame", .{
        .ctx = @ptrCast(&free_list),
        .compute_key_hash = computeU32KeyHashFromCdr,
        .compute_key_hash_key_only = computeU32KeyHashFromCdr,
        .has_key = true,
    })) {
        return error.TypeSupportRegistrationFailed;
    }

    const topic = dp.create_topic("CameraFrame", "zzdds_demo::CameraFrame", .{}, null, 0);
    if (topic.ptr == dds.dcps.nil_topic.ptr) return error.TopicCreationFailed;

    const pub_h = dp.create_publisher(.{}, null, 0);
    if (pub_h.ptr == dds.dcps.nil_publisher.ptr) return error.PublisherCreationFailed;

    var wqos: dds.DDS.DataWriterQos = .{};
    wqos.reliability.kind = .RELIABLE_RELIABILITY_QOS;
    wqos.reliability.max_blocking_time = .{ .sec = 0, .nanosec = 0 };
    wqos.history.kind = .KEEP_LAST_HISTORY_QOS;
    wqos.history.depth = 1;
    wqos.durability.kind = .VOLATILE_DURABILITY_QOS;
    wqos.resource_limits.max_samples = 2;
    wqos.resource_limits.max_instances = 1;

    const dw_h = pub_h.create_datawriter(topic, wqos, null, 0);
    if (dw_h.ptr == dds.dcps.nil_datawriter.ptr) return error.WriterCreationFailed;

    const frame_interval_us: u64 = if (demo_options.target_fps == 0) 0 else std.time.us_per_s / demo_options.target_fps;
    var frame_seq: u32 = 0;
    var frames_published: u32 = 0;
    var publish_backpressure_drops: u32 = 0;
    var publish_oom_drops: u32 = 0;
    var publish_err_drops: u32 = 0;
    var last_frame_bytes: usize = 0;
    var cap_start_us: u64 = 0;
    var last_cap_ms: u32 = 0;
    var prev_matched: i32 = 0;
    var idle_transition_us: u64 = 0;
    var next_capture_us: u64 = 0;
    var next_report_us: u64 = nowUs() + std.time.us_per_s;

    var rejoins: u32 = 0;
    var was_ready: bool = true;
    var active_rejoin: ?@TypeOf(wifi.join(config.ssid, config.password, config.join_opt) catch unreachable) = null;
    var next_rejoin_try_us: u64 = 0;

    var gap_tracker: GapTracker = .{};
    var last_drive_end_us: ?u64 = null;

    while (true) {
        console.poll();

        // Nonblocking Wi-Fi rejoin monitor (excluded from normal streaming gap metric).
        var rejoining_now = false;
        const loop_us = nowUs();
        if (active_rejoin) |*poller| {
            rejoining_now = true;
            const still = poller.poll() catch blk: {
                active_rejoin = null;
                next_rejoin_try_us = loop_us + 2 * std.time.us_per_s;
                break :blk true;
            };
            if (!still) {
                active_rejoin = null;
                rejoins +%= 1;
            }
        } else if (!nic.ready()) {
            rejoining_now = true;
            if (was_ready) {
                was_ready = false;
                next_rejoin_try_us = loop_us + 1 * std.time.us_per_s;
            }
            if (loop_us >= next_rejoin_try_us) {
                var opt = config.join_opt;
                opt.preserve_auto_reconnect = true;
                active_rejoin = wifi.join(config.ssid, config.password, opt) catch null;
                next_rejoin_try_us = loop_us + 3 * std.time.us_per_s;
            }
        } else if (!was_ready) {
            was_ready = true;
            rejoining_now = true;
            if (demo_options.multicast) {
                udp_transport.refreshMulticastAfterRejoin() catch {};
            }
            _ = udp_transport.checkLocatorChange();
            last_drive_end_us = null; // Exclude rejoin transition from streaming gap bound
        }

        // Measure end-of-previous-drive to start-of-current-drive interval.
        const drive_start_us = nowUs();
        if (!rejoining_now) {
            if (last_drive_end_us) |prev_end| {
                gap_tracker.record(drive_start_us -| prev_end);
            }
        }
        _ = rt.drive(16, 0) catch {};
        last_drive_end_us = nowUs();

        // Demand-gating check.
        var pm: dds.DDS.PublicationMatchedStatus = .{};
        _ = dw_h.get_publication_matched_status(&pm);
        const matched = pm.current_count;

        if (matched <= 0) {
            if (prev_matched > 0) {
                idle_transition_us = nowUs();
                if (!demo_options.synthetic_camera) cam.cancel();
                console.emit("CameraPub IDLE transition at t={d}ms (last viewer disconnected)", .{
                    idle_transition_us / 1000,
                });
            }
            prev_matched = 0;
        } else {
            if (prev_matched <= 0) {
                next_capture_us = nowUs();
                console.emit("CameraPub ACTIVE matched={d} at t={d}ms", .{ matched, next_capture_us / 1000 });
            }
            prev_matched = matched;

            const cap_now = nowUs();
            if (demo_options.synthetic_camera) {
                if (cap_now >= next_capture_us) {
                    next_capture_us = cap_now + frame_interval_us;
                    frame_seq +%= 1;
                    const jpeg_slice = cam_lib.synthetic_jpeg.copyPadded(
                        frame_seq,
                        demo_options.synthetic_min_bytes,
                        &jpeg_staging_buf,
                    ) catch &.{};
                    if (jpeg_slice.len > 0) {
                        publishFrameLoaned(
                            dw_h,
                            camera_id,
                            frame_seq,
                            cap_now,
                            cam_lib.synthetic_jpeg.width,
                            cam_lib.synthetic_jpeg.height,
                            jpeg_slice,
                            &frames_published,
                            &last_frame_bytes,
                            &publish_backpressure_drops,
                            &publish_oom_drops,
                            &publish_err_drops,
                        );
                    }
                }
            } else {
                if (!cam.isBusy() and cap_now >= next_capture_us) {
                    cam.startCapture(cap_now) catch {};
                    cap_start_us = cap_now;
                    next_capture_us = cap_now + frame_interval_us;
                }
                if (cam.step(nowUs(), &jpeg_staging_buf)) |jpeg_slice| {
                    last_cap_ms = @intCast((nowUs() -| cap_start_us) / 1000);
                    frame_seq +%= 1;
                    const dims = cam.resolution.dimensions();
                    publishFrameLoaned(
                        dw_h,
                        camera_id,
                        frame_seq,
                        cam.frame_timestamp_us,
                        dims.width,
                        dims.height,
                        jpeg_slice,
                        &frames_published,
                        &last_frame_bytes,
                        &publish_backpressure_drops,
                        &publish_oom_drops,
                        &publish_err_drops,
                    );
                }
            }
        }

        const rep_now = nowUs();
        if (rep_now >= next_report_us) {
            next_report_us = rep_now + std.time.us_per_s;
            const ip = lwip_ops.localIp4() orelse [4]u8{ 0, 0, 0, 0 };
            const astat = free_list.stats();
            const rstat = udp_transport.rxStats();
            const tstat = udp_transport.txStats();
            const stk = adapter.stack_watermark.measure();
            const q = gap_tracker.quantiles();
            const chunk_max: u64 = if (demo_options.synthetic_camera) 0 else cam.stats.max_chunk_read_us;
            const cap_tmo: u32 = if (demo_options.synthetic_camera) 0 else cam.stats.capture_timeouts;

            console.emit(
                "Cam ip={d}.{d}.{d}.{d} id=0x{x:0>8} sid=0x{x:0>2} mc={} m={d} tx={d} len={d} drp={d}/{d}/{d} ctmo={d} cap={d}ms mem={d}/{d} stk={d} pbuf={d} rxhw={d} wb={d} ld={d} rj={d} gap={d}/{d}/{d}us spi={d}us",
                .{
                    ip[0],
                    ip[1],
                    ip[2],
                    ip[3],
                    camera_id,
                    sensor_id,
                    @intFromBool(demo_options.multicast),
                    matched,
                    frames_published,
                    last_frame_bytes,
                    publish_backpressure_drops,
                    publish_oom_drops,
                    publish_err_drops,
                    cap_tmo,
                    last_cap_ms,
                    astat.live_bytes,
                    astat.high_water_bytes,
                    stk.peak_used_bytes,
                    lwip_ops.pbufPoolMax(),
                    rstat.rx_ring_high_water,
                    tstat.tx_would_block,
                    tstat.tx_link_down_errors,
                    rejoins,
                    q.p50,
                    q.p95,
                    q.max,
                    chunk_max,
                },
            );
        }

        const draining_fifo = !demo_options.synthetic_camera and cam.state == .read_fifo_chunks;
        if (!progress.hasPendingRx() and !draining_fifo) {
            time.sleep_ms(1);
        }
    }
}

fn writeCameraFrameLoaned(
    dw: dds.DDS.DataWriter,
    camera_id: u32,
    frame_seq: u32,
    timestamp_us: u64,
    width: u16,
    height: u16,
    jpeg_bytes: []const u8,
) !void {
    const fast: zidl_cdr.FastSet = .{ .xcdr2_le = true };
    // Exact XCDR2 LE size for @final zzdds_demo::CameraFrame:
    //   4 (encap) + 4 (camera_id) + 4 (frame_seq) + 8 (timestamp_us)
    //   + 2 (width) + 2 (height) + 4 (encoding) + 4 (seq_len) + jpeg_bytes.len
    const total_len: usize = 32 + jpeg_bytes.len;
    var loan = try dds.loanRaw(dw, total_len);
    var w = zidl_cdr.WriterFor(fast, .xcdr2, .little, .fixed).initFixed(loan.data[0..total_len], .xcdr2, .little);
    errdefer dds.returnLoanRaw(dw, &loan);
    try w.writeEncapHeader();
    try w.writeU32(camera_id);
    try w.writeU32(frame_seq);
    try w.writeU64(timestamp_us);
    try w.writeU16(width);
    try w.writeU16(height);
    try w.writeU32(@backingInt(cam_types.zzdds_demo.ImageEncoding.ENCODING_JPEG));
    try w.writeU32(@intCast(jpeg_bytes.len));
    try w.writePrimitiveArray(u8, jpeg_bytes);

    var key_hash: [16]u8 = @splat(0);
    std.mem.writeInt(u32, key_hash[0..4], camera_id, .big);
    try dds.publishLoanRaw(dw, &loan, w.len, .alive, key_hash);
}

fn publishFrameLoaned(
    dw: dds.DDS.DataWriter,
    camera_id: u32,
    frame_seq: u32,
    timestamp_us: u64,
    width: u16,
    height: u16,
    jpeg_bytes: []const u8,
    frames_published: *u32,
    last_frame_bytes: *usize,
    backpressure_drops: *u32,
    oom_drops: *u32,
    err_drops: *u32,
) void {
    writeCameraFrameLoaned(dw, camera_id, frame_seq, timestamp_us, width, height, jpeg_bytes) catch |err| {
        const ae: anyerror = err;
        switch (ae) {
            error.OutOfMemory => oom_drops.* +%= 1,
            error.Timeout, error.OutOfResources => backpressure_drops.* +%= 1,
            else => err_drops.* +%= 1,
        }
        return;
    };
    frames_published.* +%= 1;
    last_frame_bytes.* = jpeg_bytes.len;
}
