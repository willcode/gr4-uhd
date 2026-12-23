<!-- Copyright 2026 Jeff Long; SPDX-License-Identifier: MIT -->
# uhd: the USRP source and sink

`capture::uhd::Source<T>` receives from a USRP and `capture::uhd::Sink`
transmits to one, through libuhd's `multi_usrp` interface. Both are GNU Radio
4 blocks. The sink takes complex float samples. The family word is `uhd`.

## Sample type

The source's `T` is the sample type of `out` and `out2`:

| `T` | Registry name | Full scale |
|---|---|---|
| `std::complex<float>` | `capture::uhd::Source<complex<float32>>` | 1.0 |
| `std::complex<std::int16_t>` | `capture::uhd::Source<complex<int16>>` | 32768 |

The 16-bit form holds the codes the radio sent over an `sc16` wire, unchanged.
Over an `sc8` wire each code is times 256, the level of `sc16`. libuhd forms
the float samples as the code over 32767, so a 16-bit part over 32768 reads
0.0003 dB below the float part. On a USRP1 over `sc8` it is 0.07 dB. Settings,
readings, controls and tags are the same in both forms.

Two limits hold for the 16-bit form on an N200, N210, USRP2 or B100:

- Over `sc16` it is 6 dB low at some decimations, among them 7, 14, 23, 28, 56
  and 112. The radio halves its samples there, and libuhd doubles them again
  in the float form.
- Over `sc8` a part at full scale can wrap to the other sign: libuhd
  multiplies by slightly more than 256, and by twice that at those decimations.
  Use the `sc16` wire or the float form.

## Selecting a unit

`device_parameter` takes every address key libuhd accepts, comma-separated:

```
serial=30D3AB9
type=b200
addr=192.168.10.2
```

An empty selector opens the first unit libuhd finds.

The device list asks libuhd with the empty hint, so a radio reached only
through DPDK is not listed. A selector that carries `use_dpdk=1` opens such a
radio: the open passes every key of `device_parameter` to libuhd.

## Channels

The source's `channels` setting lists the device channels it streams, `[0]`
by default. `out` carries the first and `out2` the second. `out2` may stay
unconnected, and a graph that names `out` alone streams the first channel.
`[1]` puts the second channel of the subdevice spec in force on `out`; on a
B210 that is side B. The source refuses a list of three channels, a channel listed twice,
a connected `out2` with one channel listed, and a channel the device does not
offer. Two channels start together at one device time. Both ports carry the
same count and the same tags at the same samples.

`frequency`, `gains` and `input` hold one entry per listed channel,
in the same order, and each entry is written to its channel; the check refuses
a list of any other length but none, so a host changing `channels` sets the
three lists in the same call. On a B210 the two chains share one local
oscillator, so the tune of the second channel can move the first, and
`frequency` states what each channel reads back. `out2`'s `gr:frequency` is
the second channel's. The rate, the element gains and the gain mode apply to
every listed channel alike. With two channels the rate list shares the link
between them, and a B2xx tops out at 30.72 MS/s per channel.

After any gain write either block assigns both gain settings, the overall
gains and the element map, from what the device reads back: UHD moves the
overall gain with an element and the elements with the overall gain. An
overall gain set after an element write is written even where it equals the
one set before it, and a gain write a later channel refuses is written back
on every channel.
`device_parameter`, `subdev`, the transport sizes, the sink's queue sizes and
the thread placement change only while the block is stopped. A stop clears
what the open read of the unit, so a stopped block retargeted at another unit
is checked by that unit's rules once it opens. The sink refuses a connector the
unit does not list, as the source does. A source batch carrying a gain, the
gain mode, a connector, the filter or a correction waits behind a tune in
flight, about 100 ms on a B205mini, and the receive waits with it.

The sink's `channels` setting lists the device channels it transmits on, `[0]`
by default. `in` feeds the first and `in2` the second, and `in2` is connected
exactly when two channels are listed. One send carries both channels, and a
burst tag on either input marks the burst on both. The sink refuses a list of
three channels, a channel listed twice and a channel the device does not
offer.

## Settings, controls and readings

Every value a host sets is a setting of the block, written through `set()` or a
settings message. Each control descriptor names the setting it writes, in the
setting's own unit, and an enumeration's options carry the words the setting
takes:

| Control        | Source                  | Sink            | Unit or words   |
|----------------|-------------------------|-----------------|-----------------|
| a gain element | `gain_elements`         | `gain_elements` | dB, by name     |
| `ANTENNA`      | `input`                 | `output`        | connector names |
| `BANDWIDTH`    | `bandwidth`             | `bandwidth`     | Hz, 0: the rate |
| `LO_OFFSET`    | `lo_offset`             |                 | Hz              |
| `DC_CORR`      | `dc_offset_correction`  |                 | on or off       |
| `IQ_CORR`      | `iq_balance_correction` |                 | on or off       |
| `DEVICE_TIME`  | `device_time`           |                 | on or off       |
| `GAIN_MODE`    | `gain_mode`             |                 | on or off       |
| `WIRE_FORMAT`  | `wire_format`           |                 | `sc16`, `sc8`   |
| `CLOCK_SOURCE` | `clock_source`          |                 | the unit's      |
| `TIME_SOURCE`  | `time_source`           |                 | the unit's      |
| `MASTER_CLOCK` | `master_clock_rate`     |                 | Hz, 0: UHD's    |

`sample_rate`, `master_clock_rate`, `clock_source`, `time_source`,
`wire_format` and `channels` change only while the block is stopped, in both
blocks: the core refuses a write of any of them while the block runs, and the
next start applies a write made while it is stopped. The descriptors of
`SAMPLE_RATE`, `WIRE_FORMAT`, `CLOCK_SOURCE`, `TIME_SOURCE` and
`MASTER_CLOCK` state `applies_at` `start`. Every other descriptor states
`runtime`. A list control whose entries are separate points takes an entry
alone.

Once an open has read the unit, the check refuses a value the unit does not
take before any device call: an element or a connector it does not name, a
width outside the filter range it states or any width on a fixed filter, an
automatic gain mode on a frontend without one, and a frequency outside the
coverage at the rate in force under the LO offset. A key the device refuses
fails at the `set()` that wrote it, and the keys the same call wrote before it
are written back. The source posts each tune to its control thread and does
not wait; that thread states the frequency and the LO offset the tuner holds
in `current_frequency` and `current_lo_offset`, with a refused tune's reason
where it refused one, while the settings keep the values set. The offset is
the RF LO's distance from the center that UHD's tune result gives. Each of
these readings and `current_sample_rate` carries the device's own figure, and
a tune or rate reason only where that figure lies further than
`kReadingToleranceHz` (0.5 Hz) from the value set. A value the device substitutes
is assigned and read back by `get()`: a gain held inside its range, the width
the filter settled on and, on the sink, the connector `chooseAntenna` picks.

The readings are `Status` values a host reads by `get()`: the source's
`stream_state`, `dropped_samples`, `dropped_markers`, `overflows`,
`sequence_errors`, `edge_waits`, `edge_wait_time`, `edge_wait_longest`,
`overflows_after_wait`, `transport_depth`, `socket_buffer` and
`current_bandwidth`, and the sink's `stream_state`, `underrun_events`,
`sequence_errors`, `late_packets`, `burst_acks`, `unsent_at_stop`,
`queued_samples`, `transport_depth`, `socket_buffer` and `current_bandwidth`.
Both state the unit's facts, each a reading of its own: `device_model`, the
motherboard's name, `serial`, `firmware_version`, `fpga_version`, `frontend`
and `link_speed`. Beside them each block reports the unit's sensors under their
own keys: the locks as `locked`, `unlocked` or `unread`, `gpsdo` as `present`,
`absent` or `unread`, `gps_time`, `time_last_pps`, `temp` and the GPS servo's
fields as numbers, the GPSDO's records as text, and `lo_locked`, with `rssi` on
the source, as a list with one entry per running channel. After an open the
description lists a sensor only where the unit lists it, on its motherboard or
on the frontend of the first running channel: a unit with no GPSDO lists none
of the GPSDO's readings, and one with no temperature sensor no `temp`. On a
frontend that lists no `rssi`, or no `lo_locked`, that list is empty. Before
an open the description lists every sensor a USRP may state. A sensor the unit
does not state reads `unread`, NaN or an empty text, and so does every sensor,
with `transport_depth`, `socket_buffer` and `current_bandwidth`, before the
first start, from the entry of a start until the stream states it and from a
stop on. `link_speed` reads NaN until an open has read a unit that states it. `lo_locked` and
`rssi` are empty lists from the entry of a start until the open has read the
unit, and from a stop on. Every
other sensor goes into `board_sensors`, each a map of its value and its unit.
The description states the type of each, and a number's unit and resolution. A thread of the block sweeps the cheap sensors each
second and every sensor each tenth second. `radio` holds the block's static
description: the widest values of every USRP before an open, and the unit's
own once a start has read it, until the stop gives the unit up.

`SAMPLE_RATE` states the rate ladder at the master clock and the wire format in
force, and takes any rate in its range where the clock is programmable.
`MASTER_CLOCK` offers the separate clocks a radio states, or on a clock span
the picks inside it, 5 MHz to 61.44 MHz and the X3xx, N300 or N310 and N320
clocks, up to 250 MHz.
`FREQUENCY` states the tuner's coverage. A source that has not started states
the ladder of the `wire_format` it holds set, so the sc8 rates appear when sc8
is set for the next start.

UHD 4.9 states the clock range of an X3xx, an N3xx or an X4xx as the one
clock it was opened at. On such a radio `MASTER_CLOCK` offers the clocks UHD
4.9's manual states for the product, for every FPGA image that takes the clock
in force. The manual does not name the NI-2974; UHD's X3xx driver runs it as
an X310 motherboard, and it takes the X3xx clocks. The label names the clock
in force.

| Product             | Clocks, MHz                                |
|---------------------|--------------------------------------------|
| X300, X310, NI-2974 | 184.32, 200; 200 alone with a TwinRX       |
| N300, N310          | 122.88, 125, 153.6                         |
| N320, N321          | 200, 245.76, 250                           |
| X410, 200 MHz FPGA  | 245.76, 250                                |
| X410, 400 MHz FPGA  | 491.52, 500                                |
| X440                | 125, 307.2, 327.68, 360, 368.64, 400, 500, |
|                     | and 1000, 2000 on an xx_1600 image         |

A pick there applies at the next open alone, through `master_clock_rate`, and
the rate list shows the new clock's rates after that start. Any open that
fails while it carries a pick from this list drops the pick and names it in
its message, and the start after it opens with the `master_clock_rate`
setting. A clock a running device already took on a span radio stays pinned
through a failed open. When the device runs another clock than the pick, the
source says so and names one cause: an open that finds the device already open
in the same process keeps the clock of the first open. The table copies UHD's
facts and drifts where a later UHD changes them. A product outside the table,
or a clock in force that the table does not hold for the product, gets no
`MASTER_CLOCK`.

`ANTENNA` lists the connectors the unit names and appears where the unit
names more than one. The source's default is the connector in force, and the
sink's is the connector the open found. `GAIN_MODE` appears where the frontend
carries an automatic gain control, at the `gain_mode` the source holds.
`current_bandwidth` states the analog filter the device settled on in hertz,
the fixed filter of a frontend with no `BANDWIDTH` control included.

## The transport and the threads

The source passes `recv_frame_size`, `num_recv_frames` and `recv_buff_size`
to libuhd as the caller gives them, as settings or as device-string keys.
The sink does the same with its `send_` settings, and opens a B2xx with the
send side of the rule: the same 20 ms under the same 4 MiB, in UHD's own
frame of 2040 samples unless `send_frame_size` is given, since UHD sizes every transmit packet of a process from its first transmit
stream's frame. The frames hold
`num_recv_frames` times the streamer's frame over the rate. UHD 4.9's
default on a B2xx is 16 frames of 2040 samples in sc16, 0.53 ms at
61.44 MS/s. The source opens a B2xx with the B2xx rule when every unit the
address names is a B2xx and the caller gives no count: 20 ms of frames of a
millisecond, never less than UHD's own depth and never more than 4 MiB of
frames, which shortens the depth above about 52 MS/s, and the frame size too
where the caller gives none. A count the caller gives leaves the frame to
UHD; a frame size the caller gives is the frame the count is sized for:

| Rate       | B2xx rule                          | UHD's default |
|------------|------------------------------------|---------------|
| 250 kS/s   | 131 frames of 250 samples          | 131 ms        |
| 2 MS/s     | 20 frames of 2000 samples          | 16 ms         |
| 44 MS/s    | 216 frames of 4086 samples         | 0.74 ms       |
| 61.44 MS/s | 256 frames of 4086 samples (17 ms) | 0.53 ms       |

Every other unit keeps libuhd's own sizes where the caller gives none.

An N2xx takes 32 frames and a socket buffer of `recv_buff_size` bytes. UHD
asks for 50e6 bytes on Linux: 0.5 s at 25 MS/s in sc16. The source's reading
`transport_depth`, beside `overflows`, states the samples of one channel the
frames hold and `socket_buffer` the socket buffer's bytes; the sink states its
own the same way.

`thread_priority` and `cpu` place the source's receive thread and the sink's
transmit thread. A priority above 0 and at most 1 asks for the real-time
round-robin class at that fraction of its range; 0 leaves the thread as the
system starts it. A `cpu` of 0 or more pins the thread to that processor; -1
leaves it. The start reads both. A placement the system refuses is a line on
standard error, and the stream starts anyway. The real-time class needs
`CAP_SYS_NICE` or an `RLIMIT_RTPRIO` above zero.

A stop stops the stream and drains it. The drain ends on the
stream's end-of-burst marker, on a receive that finds nothing, or after
0.3 s, whichever comes first.

## Bursts

The sink reads three tags on its input:

| Tag          | Type                   | Effect                               |
|--------------|------------------------|--------------------------------------|
| `gr:tx_sob`  | any                    | none                                 |
| `gr:tx_eob`  | `bool`                 | the send ends at this sample         |
| `gr:tx_time` | integer, 0 to 2^63 - 1 | the send starts at this sample, time |

A send ends at a sample tagged `gr:tx_eob = true` and carries `end_of_burst`.
The first send after an end carries `start_of_burst`. A send starts at a
sample tagged `gr:tx_time` and carries that time as its `time_spec`. The time
counts nanoseconds on the device clock. The sink sets no device clock, so
the epoch is the one the device holds. A source started on the same unit sets
that clock to UTC: from the host clock, or on a pulse-per-second source from
the GPS second where the oscillator has a fix. A send never runs past a
burst's last sample or into a timed sample after its first.

A `gr:tx_eob = true` can also arrive with the end of the stream, at the
end-of-stream index one past the last sample. It ends the burst at the last
sample the sink staged. Where the device has already taken that sample, the
sink sends one zero sample that carries `end_of_burst`. Under a stop request
the end of the stream ends no burst, and the stop ends the burst itself.

The sink ignores a `gr:tx_eob` that is not a `bool` and a `gr:tx_time` outside the
table's range. It reports the first such tag of a run on its message port
and ignores every other tag.

## What it needs

- libuhd 4.0 or later, with its headers.
- GNU Radio 4 core; the block library also needs its block-library macros,
  `GnuRadioBlockLib`.

The family needs libuhd 4.0 or later at the configure. With it, the build
makes the family's block library and adds the cases in `test/`. The cases open
no device. `CAPTURE_HW_UHD=ON` adds the cases that open a radio, labeled
`hardware`; `CAPTURE_HW_UHD_ARGS` in the environment selects the unit they
open.
The switch also builds `probe_uhd`, which prints what the unit does in one
mode per run and registers no case.
