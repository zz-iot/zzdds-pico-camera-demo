# Pico 2 W Camera Demo Architecture (`zzdds-pico-camera-demo`)

**Target hardware:** Raspberry Pi Pico 2 W (RP2350 Cortex-M33, 4 MiB flash, 512 KiB SRAM, CYW43439 Wi-Fi) + **ArduCam Mega 3MP SPI** fixed-focus camera module (Arducam SKU **`B0400`** — verify physical silkscreen/label against `B0400` / `80400` before wiring).
**Companion specs:**
- `zzdds/docs/design/platform-abstraction.md` (Platform Primitive Contract & Constrained Profile)
- `zzdds/docs/design/concurrency/mcu-adapter.md` (MCU Progress Backend & lwIP UDP Transport Adapter)

---

## 1. Repository Topology

| Repository | Role | Dependencies |
| --- | --- | --- |
| `zzdds` | Pure-Zig DDS/RTPS core + platform primitive contract + linked freestanding CI gates | `zidl` only |
| `zzdds-microzig` | Reusable MicroZig MCU adapter (`MicroZigProgressBackend`, `LwipUdpTransport`, multicast IGMP + CYW43 `mcast_list`, RP2350 clock/TRNG/lwIP hooks, bring-up probes) | `zzdds`, `microzig` (`modules/network`) |
| `zzdds-pico-camera-demo` | ArduCam Mega 3MP SPI driver, `CameraFrame` IDL, Pico 2 W publisher firmware, and reference Linux host viewer | `zzdds-microzig` (firmware), `zzdds` (host viewer) |

---

## 2. ArduCam Mega 3MP SPI (`B0400`) Hardware & Cooperative Capture

### Wiring & SPI Bus Configuration (SPI Mode 0)

Verify module pinout against the physical ArduCam Mega 3MP (`B0400`) header. Reference
RP2350 `SPI0` wiring (avoids Pico 2 W CYW43 pins GP23–25 / GP29):

| ArduCam Mega Pin | Pico 2 W Pin | RP2350 Function | Notes |
| --- | --- | --- | --- |
| `VCC` | `3V3(OUT)` (Pin 36) | 3.3 V power | Confirm module is 3.3 V tolerant (ArduCam Mega accepts 3.3 V / 5 V) |
| `GND` | `GND` (Pin 38) | Ground | Common ground |
| `CS` | `GP17` (Pin 22) | GPIO output (manual CS) | Active low; manual GPIO gives exact control across burst reads |
| `SCK` | `GP18` (Pin 24) | `SPI0 SCK` | SPI Mode 0 (`CPOL = 0, CPHA = 0`), start at **4 MHz** (optional 8 MHz after validation) |
| `MOSI` | `GP19` (Pin 25) | `SPI0 TX` | Master out |
| `MISO` | `GP16` (Pin 21) | `SPI0 RX` | Master in |

### Wire Timing & Chunk Sizing

* At **4 MHz**, 2 KiB takes **4.096 ms** on the wire (at 8 MHz, 2 KiB takes **2.048 ms**).
* To keep **SPI chunk read time** well below 2 ms (leaving margin for other superloop
  steps), start with **`512 B` burst chunks at 4 MHz** (`1.024 ms` wire time per chunk) and
  measure the full inter-`drive()` interval on hardware before raising SPI clock or chunk
  size (see explicit superloop pass criteria in §7).

### SPI Protocol & Burst Semantics (per ArduCam Mega Application Note §§3.3–3.4)

* **SPI Mode 0** (`CPOL = 0`, `CPHA = 0`), MSB first.
* **Register write**: assert CS → send `(reg | 0x80)`, `val` → deassert CS.
* **Register read**: assert CS → send `(reg & 0x7F)`, `0x00` (dummy), read `val` → deassert CS.
* **FIFO burst read across cooperative ticks (CRITICAL — first burst vs. subsequent bursts)**:
  * **First chunk of a capture**: assert CS → send burst command `0x3C` → read and discard
    **1 leading dummy byte** → read up to `CHUNK_BYTES` (512 B) → deassert CS.
  * **Subsequent chunks of the same capture**: assert CS → send burst command `0x3C` →
    **do NOT discard a dummy byte**; the very first data byte returned after `0x3C` is
    valid JPEG data! Discarding a byte at each chunk boundary silently corrupts the JPEG
    payload while often leaving `SOI`/`EOI` markers intact.
  * **Verification in M2b**: Validate multi-chunk capture by decoding the **entire JPEG
    frame** on the host (not merely checking `SOI`/`EOI`), and where the probe can re-read
    the same FIFO contents, compare chunked (512 B) vs. contiguous bytes for exact equality.

### Non-Blocking Cooperative Capture State Machine

```
IDLE ──(subscribers > 0 & interval elapsed)──> TRIGGER_CAPTURE (reset FIFO + start capture, arm capture_deadline)
  ^                                                   │
  │                                                   v
  │                                            WAIT_CAPTURE_DONE (poll capture-done bit between rt.drive() ticks)
  │                                                   │  ├── timeout / SPI error / subscribers == 0 → abort & reset FIFO → IDLE
  │                                                   v
  │                                            READ_FIFO_LEN     (read 24-bit FIFO length; reject 0 or > MAX_JPEG_BYTES)
  │                                                   │
  │                                                   v
  │                                            READ_FIFO_CHUNKS  (512 B/tick; first chunk skips 1 dummy byte, subsequent chunks do not)
  │                                                   │  ├── timeout / SPI error / invalid JPEG framing / subscribers == 0 → abort & reset FIFO → IDLE
  │                                                   v
  └─────────(valid JPEG: publish via writer)── PUBLISH_FRAME
```

* **Mandatory error & cancellation paths**:
  * `capture_deadline` (e.g., 500 ms) — aborts stuck capture and resets camera FIFO.
  * `read_deadline` (e.g., 500 ms) — aborts stuck FIFO drain and resets FIFO.
  * Invalid FIFO length (`0` or `> MAX_JPEG_BYTES`) — increments `oversized_frames` / `invalid_len_frames`, resets FIFO, returns to `IDLE`.
  * Last subscriber lost mid-capture or mid-read (`current_count == 0`) — cancels cleanly, resets FIFO, returns to `IDLE`.
  * **Marker-aware JPEG validation (not a bare byte scan)**: A naive scan for `0xFF 0xD9` can match marker-like bytes inside length-delimited JPEG segments (`APPn`/`DQT`/`DHT`/`COM`). Validate `SOI` (`0xFF 0xD8`) at offset 0, walk length-delimited markers until `SOS` (`0xFF 0xDA`), scan entropy-coded data (respecting `0xFF 0x00` byte-stuffing) for `EOI` (`0xFF 0xD9`) — or validate against the reported FIFO length and confirm clean host-side JPEG decode in **M2b** — trimming any trailing FIFO padding only after the true `EOI`.
* **Empirical characterization (M2b)**: Record observed JPEG size distribution (min/p50/p95/max) and oversized-frame rate on the actual `B0400` module at `QVGA` (`320×240`) and `VGA` (`640×480`) across simple and complex scenes before finalizing `MAX_JPEG_BYTES`.

---

## 3. IDL Data Model & Reproducible Interop Settings

`idl/camera_frame.idl`:

```idl
module zzdds_demo {
    const unsigned long MAX_JPEG_BYTES = 49152; // 48 KiB initial cap; adjust from M3 size distribution

    enum ImageEncoding {
        ENCODING_JPEG
    };

    @final
    struct CameraFrame {
        @key unsigned long camera_id;
        unsigned long frame_seq;
        unsigned long long timestamp_us; // Device-monotonic microseconds since Pico boot (no RTC)
        unsigned short width;
        unsigned short height;
        ImageEncoding encoding;
        sequence<octet, MAX_JPEG_BYTES> jpeg_data;
    };
};
```

### Pinned Interop Parameters (Firmware ↔ Host Viewer)

| Parameter | Value | Notes |
| --- | --- | --- |
| **Domain ID** | `0` | Standard default domain |
| **Topic name** | `"CameraFrame"` | Exact string on both ends |
| **Registered type name** | `"zzdds_demo::CameraFrame"` | Matches `zidl` generated type name |
| **Data representation** | **XCDR2 Little-Endian** (`CDR2_LE`, `zidl` default for `@final` structs in both Zig and Python backends) | Pin one representation explicitly for first interop gate |
| **TypeObject discovery** | Disabled on firmware (`--no-typeobject-support`) | Host viewer matches by type name without remote `TypeObject` (verified in host smoke test) |
| **RTPS `INFO_TS`** | Invalidated (`I=1`, no RTC on Pico) | `CameraFrame.timestamp_us` carries device-monotonic microseconds since boot |
| **Key (`camera_id`)** | FNV-1a 32-bit hash of CYW43 6-byte MAC | Compact demo key (acknowledges theoretical 32-bit hash collision possibility) |
| **Firmware codegen** | `zidl -b zig --generate-zzdds-wrappers --no-typeobject-support -o <out> idl/camera_frame.idl` | Pure Zig, zero `c_allocator` |
| **Reference host viewer** | **Python** (`zzdds` built with `-Dpython-binding=true`) | Verified command (per `zzdds/examples/_common.py:114-124`): `zig-out/bin/zidl -b python --generate-zzdds-wrappers -o <gen_dir> idl/camera_frame.idl`; run with `PYTHONPATH=<zzdds>/zig-out/python:<gen_dir>` and `LD_LIBRARY_PATH=<zzdds>/zig-out/lib`. Must pass a host Zig-pub (`--no-typeobject-support`) → Python-sub typed smoke test **before** M3 depends on it. |

---

## 4. QoS, Frame Completion, Pacing & Demand Gating

### QoS & RTPS Configuration

| Setting | Value | Rationale |
| --- | --- | --- |
| `Reliability` | `RELIABLE`, **`max_blocking_time = 0` (nonblocking admission in v1)** | Pull-based `frag 1 + HEARTBEAT_FRAG` → `NACK_FRAG` paces Wi-Fi TX. Setting `max_blocking_time = 0` prevents synchronous ACK waits from stalling camera/USB polling; on `Timeout`/`OutOfResources` backpressure, v1 drops the frame cleanly (or retries once on the next tick) and increments `publish_backpressure_drops` (alongside `publish_oom_drops` / `publish_err_drops`). Instrument the **entire** interval between successive `rt.drive()` calls (including publish serialization, NIC poll/timeouts, camera chunk, USB CDC, and reconnect recovery) against the explicit pass criteria in §7. |
| `History` | `KEEP_LAST(depth = 1)` | Keeps latest frame; superseded frames are skipped via `GAP`. |
| `Durability` | `VOLATILE` | Late-joining viewers receive the next fresh frame. |
| `ResourceLimits` | `max_samples = 2`, `max_instances = 1` | Bounds retained history + replacement overlap. |
| `rtps.fragment_size` | **`1280`** B | Single Wi-Fi/Ethernet MTU and single lwIP `pbuf`. Note: a 48 KiB JPEG + CDR header/fields (~49,200 B serialized) requires **39 `DATA_FRAG` datagrams** before RTPS `HEARTBEAT_FRAG`/`NACK_FRAG`/retries. |
| `rtps.reassembly_max_bytes` | `8192` B *(camera publisher profile only)* | Publisher-only Pico only receives small SEDP/control messages. (**Gate C** bidirectional 48 KiB round-trip uses a separate test config with `rtps.reassembly_max_bytes >= 64 KiB`.) |
| **Viewer lease & announce** (`participant.lease_duration_ms`, `participant.announcement_period_ms`) | **Host viewer:** `lease_duration_ms = 5000`, `announcement_period_ms = 1000` (set via `ext.DomainParticipantConfig` on the Python viewer) | The Pico expires a vanished viewer at **`last_accepted_viewer_spdp_ts + 5000 ms`** (+ lease-timer scheduling delay). Measured from viewer kill time, remaining time to expiry is approximately **`5000 ms - age_of_last_announcement_at_loss`** (+ scheduling delay; note an in-flight SPDP packet accepted right after kill refreshes the timestamp). Verify in the M0 smoke test that the Python viewer applies both fields via `set_default_participant_config` and reads them back. |

### Frame Completion vs. Replacement Hazard

`RELIABLE` + `KEEP_LAST(1)` can still starve a slow or lossy viewer if the publisher writes
a new frame before all 39 fragments of the previous frame finish NACK recovery (evicting the
in-flight frame via `GAP`).

* **Initial cadence**: Start with **1 viewer** and a conservative **`QVGA` (`320×240`) @ 1–2 FPS** cadence.
* **Measured tuning before raising FPS**: Record decoded **complete frames/sec**, sequence
  gaps, and recovery latency under induced Wi-Fi/fragment loss and a throttled viewer.
  Based on those measurements, choose whether to pace the next capture on previous-sample
  acknowledgment (`wait_for_acknowledgments` with a bounded check / non-blocking ack poll)
  or fixed inter-frame interval.

### Demand-Gating Acceptance Criteria
* **Graceful disconnect**: Viewer cleanly deletes its `DataReader`/`DomainParticipant` → SEDP disposal arrives → `current_count` drops to `0` → Pico enters `IDLE` within **<= 1 s**.
* **Abrupt loss**: Viewer process killed (`SIGKILL`) or disconnected from Wi-Fi → Pico logs both `last_accepted_viewer_spdp_ts` and `idle_transition_ts`; expiry occurs at `last_accepted_viewer_spdp_ts + viewer.participant.lease_duration_ms` (`5000 ms`) + lease-timer scheduling delay (so elapsed time from kill is ~`5000 ms - age_at_loss` + scheduling delay, <= `6.0 s` worst case unless a late in-flight SPDP packet refreshed the lease).
* **Reconnect**: Viewer rejoins → `current_count` rises `0 -> 1` → first valid decoded JPEG arrives at viewer within **<= 5 s** (unicast/multicast normal LAN).

---

## 5. Writer API, Reclaiming Allocator & Planning Memory Budget

### Writer API Progression
* **Version 1 (baseline)**: Use standard generated typed writes (`CameraFrameDataWriter.write(&frame, 0)`)
  backed by a **reclaiming bounded allocator** over a fixed static SRAM pool (NOT a bump
  `FixedBufferAllocator`). Measure peak allocated bytes and fragmentation with a near-cap
  48 KiB frame during replacement overlap before optimizing.
* **Version 2 (optional zero-copy optimization)**: Prototype the generated
  **`loan_builder` / `publish_builder` / `cancel_builder`** workflow
  (`zzdds/docs/design/loaned-builders.md`) — NOT raw internal `HistoryCache.loanPayload`,
  which requires manual CDR encapsulation, keyed metadata, and sequence length encoding.
  Before counting RAM savings, verify trimmed-length handling (since actual JPEG byte
  length after EOI trimming may be smaller than the reserved FIFO length), ownership across
  cooperative ticks, and `cancel_builder` on SPI error or last-reader loss.

### Planning Memory Estimate (Pico 2 W: 512 KiB SRAM / 4 MiB Flash)

> **Planning estimate only** — the 47.9 KiB probe in `zzdds-microzig` used in-process
> discovery and tiny 8-byte samples. Real measurements must report every row independently
> (matching `zzdds/docs/design/concurrency/architecture.md#required-footprint-worksheet`).

| Component | Flash (est.) | SRAM (est.) | Notes |
| --- | ---: | ---: | --- |
| CYW43439 firmware + driver + lwIP (`32 × 1540 B` pbufs + 16 KiB heap) + USB CDC | ~321 KiB | ~75 KiB | Measured in `udp_probe.zig` (320,764 B flash / 74,132 B RAM) |
| `zzdds` core + SPDP/SEDP + 1 participant + 1 writer + per-reader state | ~300 KiB | ~45–60 KiB | To be measured on real SPDP/SEDP build |
| Adapter static RX ring (`8 × 1500 B`) | ~8 KiB | 12 KiB | Static; separate from `QueuedReceive` |
| `zzdds` `QueuedReceive` ingress budget | — | 12 KiB | Dynamic from reclaiming arena; separate from RX ring |
| Camera staging (`48 KiB`) + CDR serialization temp (`48 KiB`) + `KEEP_LAST(1)` history & replacement overlap (`2 × 48 KiB`) | ~8 KiB | **~192 KiB** (v1 typed write) | Drops by ~48–96 KiB if v2 `loan_builder` works cleanly, or lower if QVGA cap is 24–32 KiB |
| Main stack (watermarked) | — | ~16 KiB | After Phase 1 stack reductions; must be measured via stack painting |
| **Estimated Total (v1, 48 KiB cap)** | **~637 KiB** | **~352–367 KiB** | **~16% of 4 MiB flash; ~70% of 512 KiB SRAM (~145 KiB headroom)** |

*(Note: If M3 empirical QVGA JPEG sizes stay comfortably under 24–32 KiB, reducing `MAX_JPEG_BYTES` to `32768` immediately frees ~64 KiB of SRAM!)*

---

## 6. Reference Host Viewer (`viewer/`)

* **Language / binding**: **Python** using `zzdds`'s Python binding + `zidl`-generated `CameraFrame` wrapper.
* **Stream model (v1)**: Follows one selected `camera_id` (`--camera-id <hex>`, or locks onto the first discovered camera by default; logs any additional discovered camera IDs).
* **Output & Decoded FPS Observation**:
  * Validates and **decodes** every received JPEG in Python (e.g., via `Pillow` `Image.open(BytesIO(jpeg)).load()`) before forwarding it to the local HTTP MJPEG stream (`http://127.0.0.1:8080/`). Only frames that decode cleanly without JPEG errors increment `decoded_frames` / **decoded FPS**; corrupt frames increment `decode_errors` and are dropped before MJPEG relay.
  * Prints 1 Hz metrics: `decoded_fps`, `forwarded_fps`, `decode_errors`, frame byte size, sequence gaps, and connected `camera_id`.
  * CLI flags: default SPDP multicast discovery with `participant.lease_duration_ms = 5000` and `participant.announcement_period_ms = 1000`; optional `--peer <pico-ip>:7410 --no-multicast` for Gate A unicast testing.

---

## 7. Revised Implementation & Acceptance Order

Following an isolated, step-by-step bring-up so SPI framing, radio, and discovery issues are never conflated:

1. **M0 (`zzdds` Phase 0 & 1)**: Forward-port and harden commit `ae53e3f4c54f267d8439be4e49ee9457cfea58a4` (tree `591c58a701699c78b8b856cbad1bad92e2eb0adf`, base `af905366d76501fb207d9609b0c8c99aeab185df`, currently `stash@{0}`) onto `zzdds/main`; land `platform-abstraction.md` (reclaiming allocator readiness, `MessageBuilder` overflow checks, `INFO_TS(I=1)`, guard-only `WaitSet` `RETCODE_UNSUPPORTED`, mandatory entropy, constrained stack/byte/entity limits, unicast gate + `handleHeartbeatFrag` fix) and the **linked freestanding ELF CI gate**. Also run the host Zig (`--no-typeobject-support`) → Python typed `CameraFrame` smoke test (verifying XCDR2 LE wire interop, TypeObject-free matching, and `participant.lease_duration_ms` / `announcement_period_ms` application).
2. **M1 (`zzdds-microzig` Unicast RTPS — Gate A)**: Apply local MicroZig bounded NIC poll patch (`Interface.pollMax`), then build on `udp_probe.zig` to implement `MicroZigProgressBackend` (`drive(turns, 0)`) + `LwipUdpTransport` (`send_gather` with lwIP stats `PBUF_POOL` RX reserve, pbuf-chain drop mode, `unlisten` invalidation); pass bidirectional typed `ProbeSample` exchange with Linux `zzdds` (**multicast disabled on both ends**).
3. **M2 (Isolated Parallel Verification)**:
   * **M2a (`zzdds-microzig` Gate C — Fragmented RTPS)**: Separate bidirectional test profile (`rtps.reassembly_max_bytes >= 64 KiB` on Pico) round-tripping a near-cap **48 KiB** typed payload over unicast Wi-Fi with byte equality (`fragment_size = 1280`, `RELIABLE`, `KEEP_LAST(1)`), testing nonblocking `max_blocking_time = 0` backpressure and forced `PBUF_POOL` pressure on fragment 1 and `HEARTBEAT_FRAG`.
   * **M2b (`zzdds-pico-camera-demo` Standalone Sensor Probe)**: Bring up the ArduCam Mega `B0400` on `SPI0` (512 B chunks @ 4 MHz, Mode 0, dummy byte on first burst only) without DDS; verify sensor ID, chunked vs. contiguous FIFO byte equality, marker-aware JPEG framing + full host JPEG decode, capture/read timeouts, and empirical QVGA/VGA JPEG size distribution.
4. **M3 (First End-to-End Live Stream over Proven Unicast)**: Combine M2a + M2b with the Python MJPEG host viewer (with Pillow JPEG decode verification) over unicast SPDP. Pass criteria (QVGA `320×240` @ `2 FPS` target cadence, 1 viewer, clean LAN):
   * **Decoded delivery**: **>= 1.5 decoded FPS** (>= 75% frame-delivery ratio) and **0 corrupt/undecodable JPEGs** (`decode_errors == 0`).
   * **Inter-`drive()` interval** (measured consistently from end of one `rt.drive()` call to start of the next): **p95 <= 5 ms**, **normal streaming max <= 15 ms** (accounting for CDR serialization/copying + 512 B SPI chunk + USB CDC; SPI chunk alone <= 2 ms), **ingress-pressure max <= 30 ms**; record actual p50/p95/max and `publish_backpressure_drops`.
   * **Demand gating**: graceful disconnect-to-idle <= 1 s; abrupt disconnect-to-idle matches `last_accepted_viewer_spdp_ts + 5000 ms` (+ scheduling delay); reconnect-to-first-valid-JPEG <= 5 s.
5. **M4 (Multicast SPDP, Live IP-Change Reconnect & Combined Soak — Gate B + Soak)**:
   * Add local MicroZig patches for multicast & reconnect (`MEMP_NUM_UDP_PCB >= 8`, `lwip/igmp.h`, Wi-Fi rejoin recovery) + refcounted L3 IGMP / L2 CYW43 `mcast_list`.
   * **Gate B pass criteria**: zero-config multicast auto-discovery <= 5 s; Wi-Fi disconnect/rejoin (same IP and changed IP) resumes valid decoded JPEG delivery within **<= 15 s** of link-up with zero leaked IGMP refs. Explicitly record whether changed-IP passed as **Gate B-Live** (preferred: live match, stable GUID, before lease expiry) or **Gate B-Rebuild** (bounded participant rebuild fallback; qualifies the camera demo while filing a `zzdds` core issue, never reported as live migration) along with exact interruption duration. Rejoin/DHCP transitions are excluded from the normal-streaming inter-`drive()` bound and reported separately.
   * **10-minute measurable soak pass criteria**: QVGA `320×240` JPEG (or synthetic 24–32 KiB frames if testing constant-size load) @ `2 FPS` over Wi-Fi, including at least 1 induced Wi-Fi drop/rejoin or 2% simulated packet loss; **>= 1.0 decoded FPS** average (>= 50% delivery under loss, >= 75% clean), `decode_errors == 0`, zero monotonic reclaiming-allocator drift between minutes 2 and 10, and complete footprint worksheet (flash, static RAM, reclaiming-allocator high-water, watermarked peak stack, inter-`drive()` p95/max).
6. **M5 (MicroZig Upstream Pass)**: Pause for a human-led codebase walkthrough of all local MicroZig patches (Wi-Fi rejoin, `pollMax`, `MEMP_NUM_UDP_PCB`, `lwip/igmp.h` / `igmp_mac_filter`) so every upstream MicroZig PR is written and submitted by hand under MicroZig's no-LLM policy.

---

## 8. Future Second-Board Path (Deferred)

Once M0–M5 are complete, reuse `CameraFrame.idl`, the QoS profile, and the Python viewer to validate **Tier 3 (Multi-threaded 32-bit RTOS + Vendor C-SDK)** — starting with Pico 2 W + Raspberry Pi Pico C SDK + FreeRTOS, or a RISC-V ESP32 (ESP32-C6 / ESP32-P4) + ESP-IDF.
