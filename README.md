<!-- Copyright 2026 Jeff Long; SPDX-License-Identifier: MIT -->
# gr4-uhd

USRP blocks for GNU Radio 4 over UHD. The package builds a block library that
GNU Radio 4 loads as a plugin, with two blocks:

- `capture::uhd::Source<T>` receives complex samples from a USRP.
- `capture::uhd::Sink` transmits complex samples through a USRP.

The source comes in two sample types:

- `capture::uhd::Source<complex<float32>>`, full scale 1.0
- `capture::uhd::Source<complex<int16>>`, full scale 32768

A graph file always names the sample type; `capture::uhd::Source` alone names
no block. A C++ program writes `capture::uhd::Source<std::complex<float>>` or
`capture::uhd::Source<std::complex<std::int16_t>>`. `uhd/README.md` states
what each holds.

It also builds a small discovery library that lists the attached USRPs and
states the control surface of one of them, for a program that holds no block
type.

A copy script produces this tree from libcapture. `uhd/` holds the blocks,
their registration header, their cases and their `CMakeLists.txt`. `common/`
holds the headers the blocks build on, the discovery library's source, the
case support and `cmake/capture.cmake`, the build logic `uhd/CMakeLists.txt`
calls. `extract/uhd.imported` lists every file the copy placed and names the
libcapture change the copy was taken at; a change to one of them is made in
libcapture.

## Building

The build needs a C++23 compiler, CMake 3.28 or later, UHD 4.0 or later, and a
GNU Radio 4 installation with its block-library CMake package. Point
`CMAKE_PREFIX_PATH` at the GNU Radio 4 prefix and install into the same
prefix:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH=/opt/gnuradio4 \
      -DCMAKE_INSTALL_PREFIX=/opt/gnuradio4
cmake --build build
cmake --install build
```

The block library must be built against the GNU Radio 4 it is loaded into.

The cases need Boost.UT, a single header. `GR4UHD_UT_INCLUDE_DIR` names the
directory that holds `boost/ut.hpp`. The offline cases ask no device:

```sh
ctest --test-dir build -LE hardware
```

ctest sets `GNURADIO4_PLUGIN_DIRECTORIES` to `build/lib/gnuradio-4/plugins` for
every case. A case that builds a graph loads block libraries from there and
none from a prefix.

`-DGR4UHD_ENABLE_HARDWARE_TESTS=ON` adds the cases that open a USRP, labeled
`hardware`. `CAPTURE_HW_UHD_ARGS` in the environment selects the unit.

## Loading the blocks

`cmake --install` puts `libgr4-uhd-blocks.so` in the prefix's
`lib64/gnuradio-4/plugins` (the prefix's library directory), where the GNU
Radio 4 tools of that prefix look. A build tree is loaded by naming its plugin
directory:

```sh
grinfo blocks --plugin-dir build/lib/gnuradio-4/plugins
grinfo block 'capture::uhd::Source<complex<float32>>' \
       --plugin-dir build/lib/gnuradio-4/plugins
```

`GNURADIO4_PLUGIN_DIRECTORIES` names the same directory for every tool. The
tools of a prefix outside the system library path also need that prefix's
library directory on `LD_LIBRARY_PATH`.

The block library also registers the USRP family's listing when it loads, and
`grinfo` lists the attached USRPs by label and selector:

```sh
grinfo devices --plugin-dir build/lib/gnuradio-4/plugins
```

The listing opens no unit, and it broadcasts on every interface UHD reaches.

A receive graph for `rungraph`:

```yaml
blocks:
  - id: capture::uhd::Source<complex<float32>>
    parameters:
      name: src
      device_parameter: addr=192.168.10.2
      sample_rate: 1000000.0
      frequency: [915000000.0]
      input: [RX2]
  - id: gr::blocks::basic::NullSink<complex<float32>>
    parameters:
      name: sink
connections:
  - [src, out, sink, in]
```

## The device selector

Each block's `device_parameter` setting takes UHD device arguments:
`addr=192.168.10.2`, `type=b200,serial=31A4F21`, and so on. An empty value
lets UHD take the first device it finds. The `device` string a discovery
listing gives for a unit is a valid `device_parameter`.

## The LO offset

Each block's `lo_offset` setting, in hertz, one entry per listed channel and
one on a B2xx, tunes the RF frontend that far from `frequency`, and the
digital converter shifts the band back. A positive
offset puts the frontend above the center. The LO leakage of the sink, or the
DC spur of the source, then sits off the center by the offset. Zero, the
default, lets UHD place the frontend. Each tune bounds the offset to half the
sample rate in force either side. The analog filter the start sets from the
rate widens by twice the offset in force. A center whose frontend would land
outside the frontend's own coverage is refused, and a start that meets the
refusal fails. A later tune the coverage refuses keeps the earlier offset in
force, and the setting keeps the request. A change reaches a running stream
as a retune. The source's `LO_OFFSET` control names the `lo_offset` setting.

## Settings, the controls property and the readings

A program writes every value through the block's settings, `set()` or a
settings message, and reads the device's readings through `get()` of the
block's `Status` values. Each block answers the `controls` property by message
while it runs: a program writes a message to the scheduler's message input
with the block's unique name as the service and the property as the endpoint,
and the reply arrives on the scheduler's message output under the same
endpoint and client request id.

- `controls` answers Get with `{controls: [descriptor, ...]}`, the control
  surface of the open device at the rate and frequency in force. Subscribe
  sends the same body again each time the surface changes. Each descriptor
  names the setting a program writes for it, in the setting's own unit.
- The readings: `stream_state`; on the source
  `dropped_samples`, the samples the radio shed as the stream's stamps
  measure them, `dropped_markers`, the tags the output port had no room
  for, `overflows`, `sequence_errors` and `current_bandwidth`, the
  analog filter in force in hertz; on the sink the underruns, the lost and
  late packets and the queue; and the unit's sensors under their own keys,
  the locks as `locked`, `unlocked` or `unread`, the temperature, the PPS
  time and the GPS servo's fields as numbers, the GPSDO's records as text,
  `lo_locked` as a list of those words with one entry per running channel;
  and the unit's model, serial, versions, frontend and link speed, each a
  reading of its own.

The source puts `gr:rx_overflow` on the first block after a gap, with
`rx_overflow_cause` naming it: `overflow`, `lost packet`, `retune` or
`missing samples`. Where the block's stamp measures the gap, the tag also
carries `gr:n_dropped_samples`, the samples the radio shed since the block
before it. The counts sum to `dropped_samples`. The first block of a
stream, the first after a rate change and a block measured across a
device-clock set carry no count.

A source whose frontend carries an automatic gain control states `GAIN_MODE`,
a toggle whose `setting` is `gain_mode`, one entry per listed channel.

A block whose unit names more than one connector states `ANTENNA`, an
enumeration of the unit's connectors whose `choices` are the names
`input` on the source and `output` on the sink take. The source
refuses an `input` name the unit does not list and keeps the connector
in force.

A descriptor carries `id`, `label`, `unit`, `kind`, `min`, `max`, `step`,
`default`, `options`, `is_gain`, `applies_at`, `setting`, `element` and
`choices` among its keys.
`applies_at` is `runtime` for a write the running stream takes and `start`
for one the device takes at the next start: `SAMPLE_RATE` on both blocks and
the source's `WIRE_FORMAT`, `CLOCK_SOURCE`, `TIME_SOURCE` and `MASTER_CLOCK`,
whose settings change only while the block is stopped. `capture/common/Properties.hpp` holds the
functions that read and write these maps.

## The discovery library

`capture/common/DiscoveryLibrary.hpp` declares three functions in
`capture::discovery`, and `libgr4-uhd-discovery.so` defines them over the
USRP family:

- `families()` names the families the library carries, here `uhd` with its
  receive and transmit blocks. It asks no device.
- `listDevices()` lists each attached USRP with its family, its label and
  its `device` selector. The listing broadcasts on every interface UHD
  reaches, with the empty hint: a radio reached only through DPDK is not
  listed.
- `probeControls(family, transmit, ctx)` opens the device `ctx.deviceParams`
  names, at `ctx.sampleRate`, and returns the control surface a running
  block states on its `controls` property, or an error that names the
  cause. A device a running block holds is asked through that block's
  `controls` property instead.

```cmake
find_package(gr4-uhd CONFIG REQUIRED)
target_link_libraries(myprogram PRIVATE gr4-uhd::discovery)
```

`find_package(gr4-uhd)` gives three targets:

- `gr4-uhd::headers` carries the installed include directory, C++23, Threads
  and the definition `CAPTURE_DEVICE_LISTINGS`, and neither GNU Radio 4 nor
  UHD: a program that compiles the block headers links those two itself.
- `gr4-uhd::blocks`, the block library, carries GNU Radio 4 and
  `gr4-uhd::headers` and links UHD privately.
- `gr4-uhd::discovery`, the discovery library, carries `gr4-uhd::headers` and
  links UHD and GNU Radio 4 privately.

```cpp
#include <capture/common/DiscoveryLibrary.hpp>

for (const auto& unit : capture::discovery::listDevices()) {
    std::println("{}  {}", unit.label, unit.device);
}
const auto surface = capture::discovery::probeControls(
    "uhd", false, {.deviceParams = "addr=192.168.10.2",
                   .sampleRate = 1.0e6, .centerFreq = 915.0e6});
```

## License

gr4-uhd is licensed under the MIT license. Each file carries its own copyright
line and SPDX-License-Identifier header, and `LICENSE` carries the license text.

gr4-uhd links libuhd. libuhd's own license, GPL-3.0-or-later, governs the
distribution of a binary that includes it, and a packager accounts for that
when shipping such a binary. The source files here stay MIT.
