# ouster_sim_core

Plain-CMake, simulator-neutral infrastructure for Ouster lidar simulation.

The canonical repository is
[github.com/jcfurey/ouster_sim_core](https://github.com/jcfurey/ouster_sim_core).
Simulator repositories embed and pin it as a Git submodule; it is deliberately
not a ROS package and contains no `package.xml`. Its `COLCON_IGNORE` marker
prevents a recursive ROS workspace scan from misclassifying the embedded
plain-CMake project as an independently buildable colcon package.

## Responsibilities

The core currently owns:

- calibrated half-open firing geometry and physics-step-independent scheduling;
- immutable revolution, measurement, ring, return, linear, and timing identity;
- Ouster SDK-backed metadata parsing and validation;
- Gen1 through Gen4 product/revision physics resolution without simulator
  dependencies;
- a normalized optical-return contract with separate physical path length and
  reported Ouster range;
- deterministic scalar detection, range-noise, signal, reflectivity, near-IR,
  dropout, and false-alarm behavior;
- complete raw-revolution validation, identity canonicalization, and
  neighborhood-derived depth-edge suppression;
- stateless random draws keyed by sensor, epoch, firing identity, and effect;
- strict, transactional assembly of source returns across arbitrary batch
  segmentation;
- exact integer range/channel handoff and all-zero preservation for true
  misses;
- row-major Ouster image layout conversion and validated borrowed channel spans;
- synchronous standard packet encoding, including headers and modern CRC;
- a pure, clock-injected packet-pacing policy; and
- simulator-neutral identity and full packet round-trip tests.

It never includes Gazebo, Ogre, AGX, CUDA, or simulator-specific types.
Publication lifecycle, clocks, threads, transport, and conversion from
simulator-native material/intensity outputs remain responsibilities of the
embedding package.

## Integration contract

The parent discovers a compatible Ouster SDK provider, creates a CMake target,
and names it in `OUSTER_SIM_CORE_OUSTER_SDK_TARGET` before adding this
directory:

```cmake
add_library(my_ouster_sdk INTERFACE)
target_link_libraries(my_ouster_sdk INTERFACE
  OusterSDK::ouster_client)

set(OUSTER_SIM_CORE_OUSTER_SDK_TARGET my_ouster_sdk)
add_subdirectory(third_party/ouster_sim_core)

target_link_libraries(my_simulator_target PRIVATE
  ouster_sim_core::ouster_sim_core)
```

The core target is static and position-independent. An embedding ROS package
owns dependency declarations, installation, and any parent-scoped shared
facade. Parents should not install an unscoped
`libouster_sim_core.so` into a merged workspace.

Public core headers hide Ouster SDK types. The SDK target is still required to
compile and link the implementation.

## Standalone test superproject

A small superproject can use an installed static Ouster SDK:

```cmake
cmake_minimum_required(VERSION 3.16)
project(ouster_sim_core_checks LANGUAGES CXX)

find_package(OusterSDK REQUIRED COMPONENTS Static)
set(OUSTER_SIM_CORE_OUSTER_SDK_TARGET OusterSDK::ouster_client)
set(OUSTER_SIM_CORE_BUILD_TESTING ON)
add_subdirectory(path/to/ouster_sim_core)
```

Then configure, build, and run `ctest --output-on-failure`.

`test/standalone/CMakeLists.txt` is a ready-made superproject that builds the
SDK client from a source checkout instead:

```bash
cmake -S test/standalone -B build -DCMAKE_BUILD_TYPE=Release \
  -DOUSTER_SDK_SOURCE_DIR=/path/to/ouster-sdk \
  -DOUSTER_SIM_CORE_SDK_TEST_DATA_DIR=/path/to/ouster-sdk/tests
cmake --build build
ctest --test-dir build/core --output-on-failure
build/core/ouster_sim_core_bench_packet_encoder
```

[CI](.github/workflows/ci.yaml) builds both SDK APIs in Release and with
AddressSanitizer and UndefinedBehaviorSanitizer. Each job uses the physical
sensor captures from its own SDK checkout.

| Ouster SDK | Source revision | API |
| --- | --- | --- |
| 1.0.1 | `31b497438530ce37a6d9e33f7b6b4c705e2310b4` | PacketFormat, LidarFrame and FrameBatcher |
| 0.16.2 | `358c256d93592b9002d26315873269a2d4523c5d` | PacketWriter, LidarScan and ScanBatcher |

UBSan's alignment check is disabled because the SDK's packet field
accessors intentionally perform unaligned 64-bit loads.

## Data contract

Dispatch order is column-major:

```text
linear_index = measurement_id * pixels_per_column + ring_id
```

Packet image storage is row-major:

```text
image_index = ring_id * columns_per_frame + measurement_id
```

The assembler performs this conversion only after validating the exact source
identity stream. It rejects gaps, duplicates, reordering, changed time offsets,
secondary returns in a primary-only stream, zero-range hits, and nonzero miss
fields. Channel outputs already carry exact integer `range_mm`; the assembler
does not perform a second floating-point conversion.

The optical channel model accepts explicit presence for apparent 865 nm
reflectance and passive near-IR. A present zero is a real black response, not a
request for fallback material behavior. Its stateless random key includes the
seed, sensor stream, epoch, revolution, measurement, ring, return, effect, and
subdraw, so call order and physics-batch partitioning cannot change a sample.
Physical `path_length_m` drives received-signal attenuation, while
`reported_range_m` drives detection, noise, quantization, and the packet range.
They may differ even for a direct return when the simulator casts from the
translated beam origin but Ouster's packet convention reports the
lidar-origin-equivalent range; transmitted and ghost paths may separate them
further.

Rev7 OS0 and OS1 profiles carry a measured SIGNAL response
(`signal_response.hpp`) fitted to Ouster's public sample recordings: the linear
signal of a 100% diffuse target against range, the L3 detector's saturation
near 5,700, and shot noise with a 1.34 excess factor plus a 0.8% relative floor.
`opticalChannelModelConfigFromProfile()` copies it with the active mode's
shots-per-measurement gain, and the channel model scales it by
`base_signal / kReferenceBaseSignal`. Products without recordings keep the
inverse-square `base_signal * reflectance / path_length^2` with Poisson noise.

Reflectivity follows Ouster's calibrated scale (`quantizeOusterReflectivity()`):
apparent reflectance 0-1 maps linearly to bytes 0-100, and a log2 band for
retroreflectors reaches 255 at 864 times a 100% diffuse target, about 15.9
bytes per doubling.

The integer mixer and open-interval uniform mapping are bit-exact contract
surfaces. Gaussian and noisy-channel goldens are frozen for the supported
toolchain; different `libm` implementations are compared with documented
numeric tolerances. Optional incident angle is retained for later calibration
without applying incidence twice.

`OpticalChannelModel::processRevolution()` is the authoritative spatial stage.
It accepts one complete revolution in arbitrary order, rejects missing,
duplicate, mixed-revolution, or firing-table-inconsistent identities, and
returns canonical measurement-major output. Its edge topology intentionally
matches standalone `gz_sensors_ouster`: existing cardinal neighbors only,
no first/last-column wrap, a neighboring miss or raw reported-range jump above
the configured threshold marks an edge, and the 50% edge gate precedes normal
dropout and channel noise. A return of kind `kMedium` (smoke, dust, fog) is
outside that topology: it is never on an edge, and a medium neighbor does not
put a surface return on one, since its range is scattered per firing by the
medium rather than set by geometry. The shared contract uses the firing-keyed
`kEdgeSuppression` random lane instead of Gazebo's mutable backend generator,
which makes output independent of worker completion and input ordering. Scalar
processing rejects calls when edge suppression is enabled so an embedding
cannot silently bypass the required frame context. The generic product-profile
factory leaves the simulator policy disabled; AGX currently selects the
Gazebo-reference 0.15 m threshold explicitly.

Metadata exposes the active UDP lidar profile, return count, and exact RANGE
value mask without exposing SDK types. The current encoder rejects dual-return
profiles at construction and rejects any range that the selected wire layout
cannot represent exactly. In particular, RNG15 values must be no greater than
262,136 mm and aligned to 8 mm, preventing the SDK writer from silently masking
an excessive range into a plausible near hit.

For modern IMU packets, `OusterImuPacketPipeline` assigns one sample to the
last lidar column in each group. For example, 64 samples over 2,048 columns
use measurement IDs 31, 63, …, 2,047. To align frame zero with a lidar sweep
starting at `start_ns`, call
`setFirstSampleTimestamp(start_ns + contract().sample_period.count())`
before the first `ingest()` and again after each `reset()`. Otherwise the
first state defines sample zero. A late start or skipped sample preserves
the original frame numbering and drops any partial packet. Legacy packets
carry a single sample at 100 Hz.

The packet-pacing policy computes absolute delivery deadlines from an injected
monotonic clock. It follows 80% of the observed producer cadence, falls back to
the nominal period after startup/pause/reset, and shifts deadlines after resume
without owning a thread or publishing API.
Queued adapters can pass the interval between consecutive produced frames to
`beginFrame()`. Measure it before frames can be overwritten: inferring cadence
from delivered frames after a backlog would stretch packet spacing further.

`OusterMetadata::sourceJson()` preserves the input bytes for audit.
`publishedJson()` normally returns the same JSON; when a modern packet
profile contains the WINDOW field but legacy firmware text would make the
supported decoder discard it, only the published firmware advertisement is
raised to the layout-compatible minimum.

Metadata also exposes the inclusive `column_window`. Like a sensor, the
encoder emits only packets that contain at least one in-window column
(`lidarPacketsPerFrame()`), in measurement order. Out-of-window columns inside
an emitted packet keep their measurement ID and timestamp, carry status 0 and
zeroed channel data. A window may wrap through measurement 0. The SDK
validator replaces an out-of-bounds window with the full default.

Legacy-profile packets repeat the frame ID in every column header, report the
90,112-count angle encoder (`measurement_id * 90112 / columns_per_frame`), and
mark valid columns with status `0xffffffff`, matching captured sensor packets.
Channel fields narrower than their source type saturate rather than wrap: the
low-data `NIR8` slot stores `NEAR_IR >> 4`, so values above 4080 encode as
4080 instead of aliasing to an unrelated dim value.

The product catalog covers OS0, OS1, OS2, OSDome, and OS1 MAX across Gen1
through Gen4. The current packet conformance fixture is still calibrated
OS1-64 metadata with a 1024 x 64 frame and 16 columns per packet.

`test/test_real_capture_conformance.cpp` additionally checks the encoder
against packets captured from physical sensors that ship with the Ouster SDK
source tree, when `OUSTER_SIM_CORE_SDK_TEST_DATA_DIR` names its `tests/`
directory. Each case decodes one complete captured frame, re-encodes the
decoded fields and column timestamps, and requires byte-identical packet and
column headers, documented packet sizes, identical packet topology, identical
decoded channel values, and identical `ScanBatcher` scans:

| Capture | Firmware | Profile | Frame |
| --- | --- | --- | --- |
| OS-2-32-U0 | 2.0.0 | `LEGACY` | 1024 x 32 |
| OS-1-32-G | 2.1.1 | `LEGACY` | 1024 x 32 |
| OS-2-128-U1 | 2.3.0 | `RNG19_RFL8_SIG16_NIR16` | 1024 x 128 |
| OS-0-128-U1 | 2.3.0 | `RNG15_RFL8_NIR8` | 1024 x 128 |
| OS-0-128 | 2.3.0 | `RNG15_RFL8_NIR8`, window [1, 256] | 512 x 128 |

The same suite places simulated hits through each capture's calibration and
the SDK XYZ lookup table (within the 0.5 mm integer-range quantization), and
round-trips the captured legacy IMU packets' g and deg/s units through the IMU
pipeline. Captured range flags and firmware footer debug words are not
modelled and are excluded. Dual-return captures are rejected at construction,
as the frame contract is primary-return-only.

`ouster_sim_core_bench_packet_encoder` reports encode latency per profile and
mode. On a 4-core x86-64 CI-class VM, a Release build encodes a 2048 x 64
`RNG19_RFL8_SIG16_NIR16` frame in about 5 ms (p99 under 6% of a 10 Hz frame
budget) and every other tested mode in under 3 ms.

## Cross-simulator conformance (0.4.0)

AGX and Gazebo embed the same core revision. `OusterScanFrameView` accepts
existing producer buffers without copying them. The reusable-output encoder
validates the complete frame before changing packet storage, retaining the
owning-frame API for assemblers. `optical_value.hpp` provides a device-compatible
presence rule: zero is supplied data, while absent/invalid dense-buffer input
is resolved by the adapter before entering the strict typed optical model.

`test/support/conformance_v1.hpp` contains common metadata/profile, complete
frame, and exact noiseless optical fixtures. A fixture version describes its
inputs and expected outputs independently of an engine. Both parents must run
them against their production adapters and SDK providers when moving the pin.
The optional `test/support/run_zenoh_packet_burst.py` owns an isolated ROS test
router; it does not introduce a ROS dependency into the core library.

Shared packet bytes and deterministic channel fixtures do not establish equal
rendered scenes or equal random samples across GPU/CPU implementations. Keep
physical path, reported range, return kind, material presence and random-key
version explicit when moving additional optics into this core.
