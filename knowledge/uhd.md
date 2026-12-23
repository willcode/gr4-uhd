<!-- Copyright 2026 Jeff Long; SPDX-License-Identifier: MIT -->
# capture/uhd — the USRP source and sink

The family contracts are in `knowledge/common.md`. This file holds the USRP's own facts.

**purpose**
`capture::uhd::Source<T>` and `capture::uhd::Sink` drive a USRP through UHD 4's `multi_usrp`
interface, its property tree and its metadata error codes. The two are peers.
`capture::uhd::Device.hpp` holds, once, every body the two share and every body that
describes the device rather than one direction, each taking a `Direction` where the two
halves differ: the truth record and the one reader that fills it, the probe that opens a unit
to run that reader, the device listing and the device-string test, the address-key writer,
the reference and timing writes, the subdevice-spec write, the unchanged-write test, the
wire-format list, the read-back carrier and the tune test, the master-clock read taken as two
calls, the clock a device fixed at the open, the rate ladder and the link-rate readers, the
test whether a rate write settled the rate and whether the filter follows it, the
gain-element and filter descriptors with the element-name check, the gain bound, the filter
and coverage appliers, the test for a stop that arrived during the open, the reference-lock
wait with the live predicate the waits default to, and the sensor sweep. A name a consumer
calls on a block — `sampleRates`, `sampleRatesFor`, `optionIndexFor`, `probeTruth`,
`enumerateDevices`, `describeControls`, `SensorSweep` — stays on it and forwards to the
shared body.

**sample type**
T, the sample of `out` and `out2`, is `std::complex<float>` or `std::complex<std::int16_t>`, and
it chooses the host format of the streamer: `fc32` or `sc16`. libuhd writes either into the output
edge in place. Its converters set the scale, read in libuhd 4.9.0.1:

| wire → host | what the converter does |
|---|---|
| `sc16` → `fc32` | the code times the streamer's scalar, 1/32767 |
| `sc16` → `sc16` | the code, copied; the scalar is not applied |
| `sc8` → `fc32` | the code times 256/32767 and the DSP correction below; on a USRP1 1/127 |
| `sc8` → `sc16` | the code times 256 and the DSP correction below, from a table, cast with no limit |
| `sc8` → `sc16`, USRP1 | the code, copied; `hostShiftFor` gives the 8 bits the source shifts it by |

The RFNoC radios (X3xx, N3xx, E3xx, X4xx) have no converter from `sc8` to either host format, so
an `sc8` stream of theirs fails in both forms.

The DSP core of the N200, N210, USRP2 and B100 (`rx_dsp_core_200`) halves its output where the
CORDIC and CIC gain leaves no headroom, and libuhd doubles the samples back through the
streamer's scalar. The `sc16` to `sc16` converter applies no scalar, so the 16-bit form of an
`sc16` stream is 6.02 dB low at those decimations: 7, 14, 23, 27, 28, 33, 39, 46, 47, 54, 55, 56, 65
to 67, 77 to 79, 91 to 94, 108 to 112 and more up to 512, worked out from the core's formula and
not measured on a radio. libuhd offers no read of the factor. The core of a B2xx
(`rx_dsp_core_3000`) has no such step.

Over `sc8` those four radios wrap in the 16-bit form. Their streamer's scalar holds the DSP
correction, about 1.001, and twice that at the decimations above; the table of `sc8` to `sc16` casts
the product to 16 bits with no limit. Through libuhd 4.9.0.1's own converter code -128 reads +32736
at decimation 4 and +32730 at 100, and code 70 reads -29739 at 28. The float form reads -1.001
at the first. An `sc8` stream that may reach full scale takes the float form on these radios, or
the `sc16` wire.

**algorithm**
The sink's drain is the block's own thread, blocking in `send()` at the sample rate, and what
it places is a `tx_streamer` burst of CF32. The work call clips each sample into the queue in
one pass, the only pass before the send, through the span form of `clipUnit`, and a send reads the queue in place: the whole
contiguous span it holds, never across its end and at most 10 ms of samples at the rate in
force in whole frames, one frame at the least. UHD cuts the span into frames itself. A send
also ends at a sample tagged `gr:tx_eob = true` and stops short of a sample tagged `gr:tx_time`; the
work call marks those samples by queue index before it publishes them, and the drain reads
the marks for each send. The
queue stays because `send()` blocks while the device's buffers are full, and the work call
runs on the scheduler's thread with the other blocks of its job. The drain's one timed wait
is the send's own timeout: on an empty queue or a park it waits on a doorbell the work call
rings after each write and a pause, a resume and a stop ring after they change
its state. The SAMPLE_RATE descriptor of either block is the ladder of the master clock and the
wire format the block holds, anyInRange where the clock is programmable, and FREQUENCY is the
tuner coverage the truth states. An unstarted block's controls property probes the unit, which
opens it for the length of the probe. The transmit control surface is probed from the
device, as the receive one is, by the one reader both blocks call with their own direction.
Every value a host sets is a member of the block's Settings, written through `set()` or a
settings message, and every descriptor names its setting in the setting's unit: a gain element
`gain_elements` under its own name, `ANTENNA` `input` on the source or `output` on the sink
with the connector names as its choices, `BANDWIDTH` `bandwidth` in hertz, and on
the source `LO_OFFSET` `lo_offset` and `MASTER_CLOCK` `master_clock_rate` in hertz, `DC_CORR`
`dc_offset_correction`, `IQ_CORR` `iq_balance_correction`, `DEVICE_TIME` `device_time`, and
`WIRE_FORMAT`, `CLOCK_SOURCE` and `TIME_SOURCE` their settings with the option names as choices.
The readings are Status members a host reads by `get()`, published and never assigned: the
stream state, the loss counts, the transport, the filter as `current_bandwidth`, the unit's
facts each under its own key (`device_model`, the motherboard's name alone, `serial`, the two
versions, `frontend` and `link_speed`), and each device sensor under its own key (`ref_locked`,
`gps_locked` and the other unit sensors, and per channel `lo_locked` and on the source `rssi`, a
list in channel order, and every other sensor of the unit in one map, `board_sensors`, each entry
its value and the unit UHD states beside it), each one fact: a lock a word of `locked`,
`unlocked` and `unread`, `gpsdo` a word of `present`, `absent` and `unread`, a quantity a number
in the unit its description states, a record the GPSDO gives as text. A sensor the unit does not
state reads `unread`, NaN or an empty text, before the first sweep and on a unit that lacks it
(`sink.uhd-a-sensor-the-unit-lacks-reads-unread`). A block never started reads every number of
the unit NaN, `link_speed` among them, each word `unread` and both lists empty
(`controls.uhd-a-block-never-started-reads-not-stated`,
`sink.uhd-a-block-never-started-reads-not-stated`). UHD states each sensor's
type, value and unit apart. A number goes out as a number. A sensor named only at run time
carries its unit beside its number in `board_sensors`. Each reading holds the newest sweep: the
cheap sensors each second, every sensor each tenth second. A start publishes every one as not
stated at its entry, right behind its write of `starting` to `stream_state` and before the
open, `lo_locked`
and `rssi` the empty list and `board_sensors` empty, with `transport_depth`, `socket_buffer`
and `current_bandwidth` NaN: a host that reads a block whose open waits or has failed reads
NaN for each number, and a block started on another unit holds no reading of the
unit before (`controls.uhd-a-start-that-fails-at-its-open-reads-not-stated`,
`sink.uhd-a-start-that-fails-at-its-open-reads-not-stated`). Once the open has read the unit
the start publishes `lo_locked` `unread` and `rssi` NaN for each running channel, until the
first sweep: right behind the read in both blocks, the sink's ahead of its reference wait,
so the publish precedes the sensor thread and writes over no sweep. The record an open reads holds the two lists the
sweep enumerates, the motherboard's sensor names and those of the frontend of the first
running channel (`mboardSensors`, `frontendSensors`, read under one guard in
`readTruthInto()`, both empty where the unit refuses either), and whether the EEPROM names a
GPSDO (`gpsdoNamed`). The description of that unit lists a sensor only where a list names it
(`listsUnitSensor()` and `channelSensors()` in `Radio.hpp`): the two locks, `temp` and the
GPSDO's five sensors by name, the four readings taken from the servo record with
`gps_servo`, `gpsdo` where the motherboard lists a `gps_` sensor or the EEPROM names a
GPSDO, and per channel `lo_locked` and `rssi` by the frontend's list. `time_last_pps` and
`board_sensors` are always listed. Where the frontend lists no `rssi` (a WBX or an SBX lists
its LO lock alone) or no `lo_locked` (a frontend with no sensor), the start, each sweep and
the stop publish that key as the empty list (`ListedChannelSensors`, the blocks'
`_rssiStated` and `_loLockStated`). Every other sensor the text leaves out reads its
not-stated value from the start on, as every sweep publishes each key
(`controls.uhd-a-unit-states-the-sensors-it-lists`, `sink.uhd-a-unit-states-the-sensors-it-lists`,
`controls.uhd-a-frontend-without-rssi-states-and-reads-none`).
Before an open the description lists every sensor a USRP may state, and a unit that lists
them all reads the same text (`controls.uhd-an-unknown-model-keeps-the-familys-sensors`).
The model says only what the list cannot (`modelSensors()` in `Radio.hpp`): `rssi` at a
resolution of 0.25 dB on an AD936x, the five B2xx models, the B206mini among them under
the name UHD gives it, and the frontend UHD names E3xx, since UHD names an E31x's
motherboard after its host name, 1 dB elsewhere; and `temp` named the transceiver's on a
B2xx (`controls.uhd-a-b2xx-states-the-sensors-of-its-model`,
`sink.uhd-a-b2xx-states-the-sensors-of-its-model`). `rssi` and `lo_locked` are lists, and the details of each say that the list is empty until
a start has read the unit and from a stop on, those of `rssi` that NaN in an entry is a
channel not stated as well
(`controls.uhd-a-frontend-without-rssi-states-and-reads-none`). A stop publishes what the entry of a start does, through the
same function, `publishNotStated()`, which clears `_rssiStated` and `_loLockStated`: both
lists are empty behind a run, behind a failed start and at a second stop; the
source's accessor `analogBandwidthHz()` still answers the last width, for the surface of a
stopped radio. The stream state, the counts and the unit's facts keep their values
(`controls.uhd-a-stop-reads-not-stated`, `sink.uhd-a-stop-reads-not-stated`). Once an open has read
the unit the check refuses what that unit does not take, from a domain the block keeps under a
mutex of its own: an element or a source connector it does not name, a width off its filter
range, an automatic gain mode on a frontend without one and a frequency outside its coverage
under the LO offset, each in a call that changes it. Either block states its connector control where the unit names more than one connector,
one option per name. The source's default is the connector in force, and a landed write moves it
and sends the moved surface to the controls subscribers from the control thread; the sink's
default is the connector the open found, and the hook assigns the connector `chooseAntenna`
picks. Where the unit states a list, the source refuses an `input` name outside it before
any device call and the connector stays, and once an open has read the list the sink's check
refuses an `output` name outside it alike; a unit that states no list has the name written. Every read the shared reader makes but the
firmware and FPGA version pair is guarded alone, so a model that refuses one still states the
rest: the range of the master clock and the clock in force, a filter range and the width in
force, a list of sources and the source in force, and each gain element apart from the others.
Both records state the subdevice spec of the first channel the block streams, as "A:B", and the
name UHD gives that frontend, and the line naming the unit names both. Either block's `subdev` setting is written
by the start after the reference and timing writes and before the surface is read and the
streamer is built, so every control call and the streamer reach the frontend it names; an
empty setting leaves the device's own spec, and a spec the device refuses fails the start.
On a B210, which opens on "A:A A:B", "A:A" is the frontend UHD names "FE-RX2" on receive and
"FE-TX2" on transmit, and "A:B" is "FE-RX1" and "FE-TX1".
The source's `channels` setting lists one or two device channels of the spec in force. One
streamer carries them: the first on `out` and the second on `out2`, an optional port that may
stay unconnected. Both writers take every receive, so the two ports carry equal counts, and every
tag the source places goes on both at the same sample. One channel starts at once; two start at
one device time 0.1 s ahead, or 0.1 s past the whole second a pending pulse latch sets, because
the device clock jumps to that second at the edge. `frequency`, `gains`, `input`, `gain_mode`,
`lo_offset`, `bandwidth` and the two corrections hold no entry or one per listed channel, each
written to its channel, each element of `gain_elements` holds such a list, and the check refuses
any other length; an empty list keeps the value held. The description states them inside each
channel group, except on a read B200, B210, B200mini, B205mini or B206mini, where `frequency`,
`lo_offset`, `bandwidth` and the two corrections stand under common and hold one entry, which
every channel takes (`controls.uhd-a-b2xx-holds-one-filter-and-correction-for-the-direction`,
`controls.uhd-a-b2xx-holds-one-lo-for-the-direction`). A B210's two receive chains share one
local oscillator and one converter clock, so a tune of one moves the other. UHD's AD936x driver
(its device source in UHD 4.11) sets the gain and the automatic gain per chain and the filter
and the DC offset and IQ balance tracking per direction, which is why those take one entry
there. On such a unit the check refuses a list of two or more entries in a call that changes
it, and a start refuses a held list whose entries differ. Each channel's frequency and filter
are read back and stated. The rate, `frequency_correction` and the clocks apply to the
unit. `out2`'s `gr:frequency` tags carry the second channel's frequency.
The first channel answers the surface, the truth record, the coverage and the sensors. A start refuses before the open a list
of none or of three, a channel listed twice, and a connected `out2` with one channel listed, and
after the open a channel the spec does not offer. The ladder for two channels shares the link
between them and, on a radio with one continuous clock range, halves the top of that range:
UHD's `b200_impl.cpp` refuses a master clock above 30.72 MHz with two channels in use. The sink's
`channels` setting takes the same lists, `in` feeding the first channel and `in2`, an optional
port, the second. `in2` is connected exactly when two channels are listed: a start refuses a
connected `in2` with one channel and two channels with `in2` unconnected. One streamer carries
both, every send taking the same samples of each from two queues that share their indices, and
the queue byte bound is split between them. A burst tag on either input marks the burst on both
channels. `frequency`, `gains`, `output`, `lo_offset`, `bandwidth` and each element of
`gain_elements` hold one entry per channel as on the source, `bandwidth` one entry under
common on a read B2xx (`sink.uhd-a-b2xx-holds-one-lo-and-one-filter-for-the-direction`), and the rate goes
to the unit. Each transmit chain acknowledges an end of burst on its own, and the
asynchronous message names the chain, so with two channels an end counts as acknowledged once
both chains have acknowledged it. Each chain also reports its own gaps, so a gap of a
two-channel stream counts once per chain.
UHD 4.9's B2xx takes a rate written before any streamer exists for one channel, so a streamer
of two channels moves its automatic clock, 32 to 16 MHz at 2 MS/s, and the radio leaves the
center the earlier tune set while the tuner reads back a hertz low. The same clock change sets
the converter's analog filter to the converter's own width and its gain control to manual, while
UHD's reads of the bandwidth and the gain control still state the values written. Each block
writes its tune, its analog filter and, on a receiver, its gain control again where building
its streamer moved the clock. The device counts its time in ticks of the clock, so a time set
before the move reads scaled by the ratio of the clocks after it; the source sets the device
time once its streamer exists. A B210 runs one receive and one transmit
chain, or two of each: UHD refuses the streamer that would leave three running, so a sink of two
channels beside a source needs a source of two.
Both records state the link rate UHD gives, one link carrying both directions; the
receive record carries three fields more, the three optional frontend corrections, which the
receive frontend alone states. The link rate is the double UHD keeps at
`/mboards/0/link_max_rate`, and the ceiling it sets is that figure over the wire bytes per
sample, the comparison UHD's own `multi_usrp` makes when it builds a streamer, with nothing
taken off. UHD 4.9 creates the node as a double for a USRP1, a B100, a B2xx and an N2xx, from
each driver's own constant. An X3xx creates none. A device an MPM daemon runs creates it as a
`size_t` holding 125 MB/s whatever its link, an X4xx on a 100 Gbit link included, and no check
of UHD's reads it. Neither states a link here: the ceiling is the radio's own fastest rate,
and the line naming the unit says the link rate is unknown and names that ceiling. A unit
whose link UHD states carries the figure in the same line. The selector, its address and the
transport it names decide nothing.

The source's consumer thread applies the settings, receives and publishes. Its settings hook
writes the connector, the automatic gain mode, the gains, the filter, the corrections and the
device time under the control mutex, assigns what the device took, and fails a key the device
refuses once it has written the batch's earlier keys back; a batch of tune keys alone takes no
lock. It posts each tune to the control thread and does not wait, and that thread publishes the
frequency the tuner holds where it differs from the newest request, a refusal as the reason. Each receive
lands in a reservation on the output edge and asks for whole frames of the streamer's own size,
on a B205mini 2000 samples at 2 MS/s and 4086 from 4.087 MS/s up under the B2xx rule and 2040
under UHD's own frame, and 363 on an N210: the room the edge has, capped at a quarter of the
edge and at 20 ms of the rate in force, and never below one frame. Below one frame of room the
thread waits on the graph's progress counter, which the reader moves when it takes samples, for
at most the time the stream takes to fill half the edge and at most 0.1 s; it then applies
pending settings and asks again. Once the room under one frame has stood unchanged for that long,
the thread asks for the room the edge has, up to the end of the frame, until a whole frame fits
again. A reader that waits for the whole edge would otherwise get nothing, with no message, and so
would any reader of an edge shorter than a frame. A receive of whole frames ends on a frame boundary, so each
receive carries the stamp of its own first sample. The cap at a quarter of the edge lets receives
land while the reader takes the rest, and the thread then seldom waits for room. A receive of the
whole edge leaves no room for the next until the reader has taken everything, and on a B205mini
at 8 MS/s into a 64 Ki-sample edge the transport then overflows and loses more than half the
stream. At 61.44 MS/s into a 64 Ki-sample edge a quarter-edge receive waited for room 0 times a
second against 160 for a half-edge receive; the overflows of the two differ by less than their
spread from run to run. A fixed sleep in place of the wait moves at most one edge per sleep once
the edge fills: at 61.44 MS/s into a 4 Ki-sample edge a 200 µs sleep lost 6 to 11 percent of the
stream, and the wait 0.1 to 0.2 percent. The samples of a receive reach the edge when the reservation's span is
released at the end of the pass, and the next pass moves the progress counter, so a reader it
wakes finds them. On an edge whose size the framework did not round to a page, the release also
copies the receive into the buffer's mirror: 0.43 to 0.66 ms for a 375,000-sample receive into a
1,500,000-sample edge at 30 MS/s. In ten 20 s runs at 30 MS/s with UHD's default transport, no
pass spent 1 ms outside the receive and the wait, and none overflowed. Each receive does no locked operation that its case does not need: the
shed count is added only when it is not zero,
the shortfall test reads the clock only once the stream has delivered what its window holds at
the rate or after a gap, and the time of the first sample, with its device-stamp conversion, is
read only when the block emits timing tags; the wall clock is read only for a block with no
device time. The setting keeps the frequency set, and `current_frequency` states the tune a
landed tune holds. While the
stream runs, a frequency, a gain, an automatic gain mode and an antenna reach the device on a
control thread of the block's own, one write at a time in the order given, the last write of
a key replacing one not yet begun. The drain of the stopped stream at a stop ends on the stream's end-of-burst marker, on a receive that waits 50 ms and finds nothing,
or after 0.3 s. Both bounds are durations, so a drain at 2 GS/s takes what the transport holds as
one at 250 kS/s does; a count of receives stops at the same number of samples at every rate. A
teardown drained 9,305 samples on a B205mini and 3,092 on an N210, each ended by the marker.

The source's receive thread and the sink's transmit thread take `thread_priority` and `cpu` where
the caller sets them, at the thread's start: a priority above 0 and at most 1 asks for the
real-time round-robin class at that fraction of its range, and a cpu of 0 or more pins the thread
to that processor. Unset, the thread keeps the class and the processors the system gave it. The system refuses the real-time class without
`CAP_SYS_NICE` or an `RLIMIT_RTPRIO` above zero, and a processor outside the process's set; a
refusal is a line on standard error and the start goes on. The control threads and the sink's
asynchronous thread keep what the system gives them.

The blocks pass `num_recv_frames`, `recv_buff_size` and the frame sizes through where the caller
gives them, as a setting above zero or a key in the device string, each key on its own. Where the
caller gives no `num_recv_frames`, the source asks UHD which units the address names before it
opens one, and where every unit found is a B2xx (UHD's find answers `type=b200`) it adds the
count from the B2xx rule, and the frame size too where the caller gives none; a count the caller
gives leaves the frame to UHD (`b2xxRecvTransportFor` in `Device.hpp`). The kind comes from the
unit and never from the text of the address: a serial alone, an empty string and a string a
person typed all name a B2xx without a type key. Where the rule adds its keys it adds
`type=b200` to an address that names no type, so the find UHD's open makes asks the B2xx driver
alone: about 10 ms against 0.5 s for a serial alone on a B205mini, and the first sample of a
source on a serial alone arrives 1.94 to 2.00 s after the start against 2.79 to 2.94 s. The rule
holds 20 ms of every channel the stream carries, never fewer samples than UHD's own 16 frames of
2040 in sc16 (4080 in sc8), in frames of a millisecond of samples up to the largest frame,
16360 bytes; a frame size is a multiple of 8 and not of 512 bytes, so UHD takes it uncoerced on
USB 2 and USB 3 alike. At 250 kS/s that is 131 frames of 250 samples, 131 ms; at 2 MS/s 20 frames
of 2000; at 44 MS/s 216 frames of 4086. A given frame size keeps its size and the count holds
20 ms of it. The frames never exceed 4 MiB, count times whole frame bytes, the count rounded down
to fit (`kB2xxFramesMaxBytes`): above about 52 MS/s of samples in sc16 the depth is shorter than
20 ms, 256 frames of 4086 samples, 17 ms, at 61.44 MS/s, and the reading states that depth. The
frames come out of the Linux USB memory pool, `usbfs_memory_mb`, 16 MiB by default and shared by
every device and process; 4 MiB a direction leaves one unit used in both directions at half the
pool. An open the pool cannot hold fails as an open fails, where UHD's own 131 KB would open. A
count the caller gives is not limited. A unit another block
of the process opened first runs on that block's transport, and `transport_depth` then reads
0. A B2xx frame carries one channel, so two channels share the frames.
UHD's own 16 frames of 2040 samples hold 0.74 ms at 44 MS/s, and on a B205mini over USB 3 that
transport shed samples in half of the minute runs at 44 MS/s and up while the receive loop never
waited for room; 20 ms shed nothing. Every other unit keeps UHD's transport.
The source's reading `transport_depth`, beside `overflows`, states the samples of one channel
the frames in use hold: the open address's count or UHD 4.9's default for the kind the root of
the property tree names (16 on a B2xx or a B100, 32 on an N2xx) times the streamer's frame.
`socket_buffer` states the socket buffer UHD asks for on an N2xx, 50e6 bytes on Linux. It reads
0 on a B2xx or a B100, whose USB transport has none, and NaN on a network unit whose buffer the
block does not know, an X3xx or an MPM device. The time
the frames hold is `transport_depth` over the rate in force, and the time the socket buffer
holds is `socket_buffer` over the rate times the bytes a sample takes in the wire format. A host
knows the rate and the wire format. The B2xx rule's 216 frames of 4086 samples hold 20.1 ms at
44 MS/s on a B205mini, and an N210's 32 frames of 363 samples 0.465 ms at 25 MS/s beside a
socket buffer of 500 ms in sc16, 4 bytes a sample. An X3xx or an MPM device sizes its frames
from the link and the socket buffer, and `transport_depth` then reads NaN.

The sink opens a B2xx with the send side of the same rule (`withB2xxTransport` with the
transmit direction): where no `num_send_frames` is given, as a setting or a device-string
key, it asks UHD which units the address names, and where every one is a B2xx it adds the count
of `kB2xxSendDepthSeconds`, the receive rule's 20 ms, and, without a given `send_frame_size`,
UHD's own frame of 8176 bytes, 2040 samples in sc16, under the same 4 MiB: 513 frames, 17 ms, at
61.44 MS/s. UHD opens a given `send_frame_size` uncoerced, so the count is sized from that frame,
never under UHD's own 16 frames of it unless 4 MiB holds fewer: 64 frames of 65536 bytes at
61.44 MS/s. The receive keys
decide nothing for the send, and a given key wins key by key as on the receive side. The frame
stays UHD's because UHD 4.9 sizes the packets of every B2xx transmit stream of a process from
the frame of the first, and a later frame smaller than that one overruns its buffers: the
receive rule's 2 MS/s frame did so and corrupted the heap. A caller who gives a frame smaller
than an earlier transmit stream's in the same process meets the same overrun. UHD's own send
transport, 16 frames of 2040 samples, underran a B205mini 1 to 3 times a minute at 48 to
61.44 MS/s with the sink's queue full; 64 frames of 4086 samples (4.3 ms) and 320 (21 ms)
underran in no run from 44 to 61.44 MS/s, nor 128 frames of 2040 at 61.44 MS/s. The send count
draws on the same `usbfs_memory_mb` pool as the receive count: 513 frames of 8176 bytes are
4 MiB at 61.44 MS/s. The sink's
readings `transport_depth` and `socket_buffer`, beside `underrun_events`, state its frames as
the source's do, with UHD 4.9's 16 or 32 frames and an N2xx's 1 MiB
send buffer as the defaults. A source and a sink sharing one unit run on the transport of
whichever opened it first, so the other direction of that unit keeps UHD's own sizes: a source
opened first leaves the sink 16 frames of 2040 samples, 0.53 ms at 61.44 MS/s, and the underruns
those bring; a sink opened first leaves the source UHD's receive transport and the samples it
sheds. Which block opens first follows the start order. The first opener adds no keys for the
other direction, because they would take up to 4 MiB more of the USB memory pool from every user
who only receives; a caller who uses one unit both ways gives the other direction's
`num_recv_frames` or `num_send_frames` in the device string of the block that opens first.

The reading `edge_waits` counts the receive loop's waits for room on the output edge since
the start, `edge_wait_time` and `edge_wait_longest` the seconds they took and the longest, and
`overflows_after_wait` the overflow reports that came after a wait.
UHD returns an overflow report behind the frames it buffered before it, on the receive after the
one that reached it, and a receive takes at most 20 ms of the rate, so the report a wait caused
comes one or more receives late: it counts as after the wait while the receives since the wait
have taken no more than twice what the transport's frames hold of one channel and one receive
more. The socket buffer of a unit that has one is not counted, so the count there is a lower
bound. The window is a span and not a cause. The device buffers samples of its own beyond the
host's frames: on a B205mini at 61.44 MS/s under num_recv_frames=301 of 4086 samples a 1 s
stall's report came 1247899 samples after the last wait in one run, 18013 past the frames. A
stalled reader shows the waits and that count above zero; an overflow with no wait inside that
window came while the edge had room.

**guarantees**
- The source and the sink each publish `radio`, their description, from the tables their check
  and their hook read. The text changes only where an open reads a unit: a stop keeps the text
  of the last unit read, and so does a start that fails before its read. The check and the
  stopped hook keep that unit too, stopped-only keys included (channel count, master clock,
  clock and time sources), and the hook lands snap values on it. The check tests a value against
  that unit only in a call that changes it from what the hook last left, so a value held from
  before the read stands beside calls on other keys; the start tests every held value against
  the stated frequency range and the filter range UHD states, before it tunes
  (`heldValuesRefusal()` in `Radio.hpp`,
  `controls.uhd-a-held-value-is-tested-only-where-a-call-changes-it`). Every limit a read unit
  states is the one UHD reports for it; no published figure cuts it. The stated `frequency`
  range is the RF frontend's own (`statedFrequencyRanges()` in `Device.hpp`), and the check and
  the start test the frontend's frequency, `frequency` plus the bounded `lo_offset`, against it
  (`frontendRefusal()`, `controls.uhd-a-b205mini-states-and-takes-the-range-uhd-reports`).
  A call that changes `subdev` is not held to the channel count of the old spec. Before any read
  the text states no domain on `frequency`, `sample_rate`, `bandwidth` and `channels`, two channel
  groups, and the check takes any value of the right type. After a `device_parameter` change the
  check tests no unit at once, and the text follows at the next start, since core refuses a
  publish from the settings hook. A filter write on a running block refreshes the coverage the
  check tests.
  The clock and time source in force are not published again: `clock_source` and
  `time_source` state what was asked, and the lock sensors (`ref_locked`, `mimo_locked`,
  `gps_locked`) state the result. The frequency's domain
  is the coverage at the rate in force, scaled by the correction and cut by the LO offset.
- A retune never stops the receive, whether or not a program subscribes to `controls`: the
  consumer thread reads the control surface without waiting for the tune. A B205mini tune
  takes about 100 ms, which the device cannot buffer at 2 MS/s. The frequency tag goes on the
  first sample stamped at or after the device clock read once the tune returned, at its offset
  inside the receive that holds it, and never on a sample taken before the tune. The setting is written back from the newest request alone and
  reaches the parameter map at once. An overflow while a tune is open carries the cause
  `retune`.
- The source measures a shed as the difference between the stamp a block arrived at and the
  stamp expected of it, in the nearest whole number of samples at the rate in force. A B2xx can
  take its samples a fraction of a sample off that rate's grid, half a sample at 8 MS/s from
  32 MHz, and that fraction is no shed. A shed the stamps measure that no overflow or lost
  packet recorded is marked with the cause `missing samples`, or `retune` while a tune is open.
- A USRP has no register for a frequency correction, so the block pre-compensates one on
  transmit as well as on receive. The correction scales the tune and does not correct the
  sample rate. On a running source or sink, a correction change beside an empty `frequency`
  retunes the tune in force.
- Opening a USRP raises whenever no unit answers the address, and so does parsing an address a
  device string cannot hold, so a start whose open failed is the ordinary start of a transmit
  graph with no radio attached.
- A USRP states one overall gain range and distributes it across the elements itself, and an
  element write moves the overall gain: on a B2xx, whose chain has one element, the two are one
  value. Either block bounds each gain to its range, and after any gain write of its hook
  assigns both `gains` and the element map from what the device reads back; at the open the
  settings keep the values set. The write-back of a failed batch assigns both their values from old and
  publishes nothing, so `get()` after it answers the gains before the batch. A block holding
  no device keeps the bounded values. An element write leaves no overall gain in force, so the
  same overall gain asked after one is written again, and a gain write refused on a later
  channel is written back on every channel.
- A start on a clock source other than internal waits up to 1.5 s for the reference to lock
  before the stream begins, in either direction, and says whether it locked; a reference that
  never locks costs the whole wait and the stream starts anyway. A stop made during the sink's
  wait ends it within one poll, the start then builds no streamer and starts no thread. The
  source's start keeps the handle `multi_usrp::make` returns in a local, takes `_startMutex`,
  tests for a stop (`stopArrivedInStart()`) and only then stores the handle in `_usrp` under
  `_ctrlMutex`; a stop ahead of the test has the start release the handle it opened and write
  `stopped`. The start holds the mutex through its write of `streaming`; `stop()` raises
  `_stopping` and passes the mutex ahead of its teardown (`passStartInItsLastSteps()`), so a
  stop from the open on waits for the start and writes the last word, and a stop inside the
  source's reference wait ends it within one poll. No device-free case runs the start's hold,
  since the open is UHD's own (`controls.uhd-a-stop-waits-for-a-start-behind-its-open` holds
  the stop's side).
  The source takes `_startMutex` ahead of `_teardownMutex`, `_sensorMutex` and `_ctrlMutex`.
  The sink's teardown takes `_startMutex` under `_teardownMutex`, and its start takes it
  twice, around the reference wait and in `stateStreaming()` around its write of `streaming`.
- A stop hands the streamer and the device to a releasing thread and returns without waiting
  for the release, which costs 1147 ms on an N210 and 16 ms on a B205mini. A source start that
  fails after its open, a thread the system refuses included, joins its control thread and
  hands the device over the same way before it throws. Every open in the
  process waits for the releases in flight first, the probe's included, because a unit is
  exclusive. A block's destructor does not wait, so a caller that destroys the block at every
  stop stops as fast as one that keeps it; a caller that states the device free waits through
  `Sink::awaitReleases()` first. Every such wait returns only once each release handed off
  before it has ended, one another caller is joining included. The process joins what is left
  at exit, ahead of the vendor library's own teardown. A source and a sink sharing one unit each hand their references
  over, and the unit is released once, after both.
- Both blocks read the device's own sensors through one sweep: the motherboard's under the
  names the unit gives them, and their own frontend's, each block its own
  direction's alone, because the two frontends of one unit name their synthesizer locks alike. A graph that
  transmits alone sees the reference lock and the transmit `lo_locked`. A lock reading counts as failed
  only where the selection in force uses it: `ref_locked` on a clock source other than
  internal, `mimo_locked` on a MIMO clock or time source. A reading that does not apply is
  published as the device states it, marked good and kept off the glance rows. The lock
  readings and the temperature carry a person's label in place of the unit's terse name, and
  the clock and time selections the controls state are no glance rows. Each block reads every sensor once to
  find the cheap ones, about 1 s on an N210 with a GPSDO, whose `gps_time` waits for the next
  time sentence: the receive block in its start on an idle device, keeping a read of up to
  5 ms, and the sink at its first sweep, outside its control mutex and beside a streaming
  drain, keeping a read of up to 50 ms, on its sensor thread. A transmit start costs the reference wait where one
  applies and nothing for the sensors.
- A GPSDO that publishes a `gps_servo` record has four readings parsed from it beside the
  record in a whole sweep: `gps_servo_state`, the servo state, and `gps_servo_health`, the
  health word, both good where the health word is zero and both numbers with no unit, the
  eighth and ninth field of the record as UHD passes it on; `gps_phase_offset` in ns; and `gps_servo_tracking` in seconds. A
  record that is not nine fields led by a date adds none. `gps_locked` reads true within
  seconds of the oscillator's boot, so these say whether its warm-up is over: the B210's
  LC_XO reads state 0 and health 0x28 for tens of seconds after a boot, state 2 and 0x8 as it
  begins tracking, and state 6 and 0x0 once disciplined. With `time_source` `gpsdo` and a
  disciplined servo, the device-time set latches the GPS second on the next pulse, and
  `get_time_last_pps` reads the second `gps_time` names after each of three consecutive edges.
- UHD looks for an N-series GPSDO at the open only while the unit's firmware does not hold its
  do-not-look mark, and UHD writes that mark itself after an open that found no GPSDO or could
  not identify the unit. The mark stays until the unit is power-cycled, and every open until
  then publishes no GPS sensor and offers `gpsdo` as neither a clock nor a time source. Where
  the enumeration succeeds, the unit's EEPROM names a GPSDO and the open published no `gps_`
  sensor, the enumeration says so on standard error and both blocks publish `gpsdo` `absent`,
  marked failed, in both sweeps, whose id a caller looking for `gps_` readings does not take for a
  GPS sensor. The same state follows a search the GPSDO did not answer and an EEPROM naming a
  GPSDO the unit does not carry, and the line and the reading name the power cycle only for
  an open at which UHD logged no GPSDO detection.
- The transmit rate is chosen as the receive rate is. A fixed clock is divided by a whole
  number in either direction and an odd one runs the CIC alone, so the sink snaps a request to
  the nearest even interpolation the link carries in the wire format in force, and states the
  rate it chose: an N210 asked for 8 MS/s runs 8.333 MS/s, interpolation 12, rather than
  7.692 MS/s on the CIC alone, and one asked for 30.72 MS/s runs 25 MS/s, the highest even
  interpolation under the 31.25 MS/s that UHD's 125 MB/s for the link carries in sc16. A fixed clock is a radio that states exactly one master-clock rate;
  an X4xx under UHD 4.9.0 states the one it was opened at and keeps it while it runs. A
  radio that states several is a variable clock, as a programmable one is. A radio whose
  clock is programmable takes the request as it stands up to the link ceiling UHD states in
  the wire format in force, and the ceiling above it, the snap named on standard error,
  except where the clock is fixed: UHD 4.9's B200 turns its automatic clock off for as long as
  the device stays open wherever the open address carries `master_clock_rate`, and still
  states its whole clock range, so both blocks take the clock the device reads at the open as
  fixed and cut the ladder from it. The device's own `auto_tick_rate` node says whether the
  clock is fixed where the tree carries one, a B2xx doing so, and the open address says it
  otherwise.
- The rate and the analog filter are read back after the write, UHD coercing a request to the
  nearest valid value. A filter write the device refuses leaves the width the block states at
  none until a write lands, in both directions. A rate write whose read-back fails is not
  taken as written: the block states no rate and moves no filter, and the next replay writes
  the rate and reads it again.
- A USRP's analog filter sits ahead of a digital converter that filters to the rate in either
  direction, so the images of the rate never reach it. The block offers the filter across the
  whole range the frontend states at any rate, and the rate applier asks for the rate clamped
  into that range, which is wider than the rate below the range's bottom, 200 kHz on a
  B205mini. A WBX's filter is 40 MHz at every rate and takes no write.
- A USRP states its coverage as the tuner's range widened by half the analog filter, within the
  digital converter's reach, and UHD clips a request outside it to the nearest edge. A B205mini's
  tuner stops at 50 MHz, and at 2 MS/s it reaches 49 MHz on the 2 MHz filter a block writes and
  34 MHz on the 56 MHz filter it comes up with. The coverage follows the rate and the filter, so
  the description, the surface, the check and the start state the frontend's own range, 50 MHz
  to 6 GHz on a B205mini, which does not; the appliers still test a tune against the coverage. Both blocks test a tune against the coverage read
  at the rate and the filter in force, read it again after a filter write, and state it in the
  truth record; the probe writes the rate and the filter the block will write before it reads.
- Each block's `lo_offset` setting, in hertz, tunes the RF frontend that far from the center
  with `tune_request_t(f, offset)`, and the digital converter shifts the band back. A positive
  offset puts the frontend above the center. An offset of zero tunes with `tune_request_t(f)`,
  and UHD places the frontend. Every tune bounds the offset to half the rate in force either
  side, through `boundedLoOffsetHz()` in `Device.hpp`. It tests the center against the coverage
  and the center plus the bounded offset against the frontend's own coverage, which the truth
  record reads from `get_fe_rx_freq_range` or `get_fe_tx_freq_range`. The overall coverage
  reaches past the frontend's, and UHD holds a frontend asked past its end at that end: a
  B205mini at 2 MS/s asked for 5999.5 MHz under a 1 MHz offset holds its frontend at 6 GHz.
- The analog filter a start sets from the rate is the rate plus twice the bounded `lo_offset`
  (`offsetBandwidthFor()` in `Device.hpp`), inside the stated range. A tune that moves the
  offset writes the filter for the new offset, until a `BANDWIDTH` write takes the filter over
  for the rest of the run. The filter is centered on the frontend: on a B205mini at 2 MS/s
  under a 1 MHz offset, a 2 MHz filter takes up to 9 dB off the half band away from the
  frontend, and a 4 MHz filter holds it within 1.2 dB outside the two bins beside the center.
- A running block refuses a rate write, and its start bounds the offset after the rate write.
  A start whose tune the coverage or the device refuses fails, on either block. A change of
  `lo_offset` retunes a running block: the sink in its settings hook, the source on its control
  thread. Each source retune carries the setting's offset with the center. A tune the coverage
  or the device refuses leaves the offset in force where it was, and a refused source retune
  leaves the request the control paths retune from where it was and states the values in
  force in `current_frequency` and `current_lo_offset` with the refusal as the reason; a
  retune taken states them with the tune in force as the reason where the figure the device
  gives lies further than `kReadingToleranceHz` (0.5 Hz) from the request. The source's
  `current_lo_offset` is the RF LO's distance from the center: the tune result's
  `actual_rf_freq` minus `get_rx_freq`, per channel. UHD lands the frontend on its
  synthesizer's grid and the DSP makes up the rest. On a B205mini at 433,920,123 Hz the
  distance is -0.16 Hz with no offset set and 499,999.66 Hz with 500 kHz set, and the rate held
  for 2.4, 3.2 and 3.333 MS/s lies 7.5 mHz to 0.32 Hz from the rate set; within the tolerance
  none of them carries a reason. The source's `LO_OFFSET`
  descriptor defaults to the offset in force and names `lo_offset` in hertz. A tune the sink's
  hook cannot make fails the key that moved it.
- The transmit queue's floor is the larger of eight of the streamer's own maximum send and
  4096 samples. The floor binds at and below four times that floor, which is 65280 S/s for a
  B205mini's 2040 samples and 16384 S/s for a streamer whose eight sends stay under 4096; a
  USRP runs down to a fifth of a megasample, above both crossings, so the quarter-second window
  holds at every rate one of these radios runs. 2^19 samples would be 2.6 s of queue at that
  fifth of a megasample, and every wait the block makes is sized from the queue.
- The sink's `queue_duration` and `queue_max_bytes` state the queue's bound, a quarter of a
  second and 4 GiB by default. The start reads them and sizes the queue outside the control
  mutex, before the drain runs. The rate is fixed while the block runs, so the queue keeps
  that size for the run.
- A play-out waits for the queue at the rate in force, which is under 750 ms for a full queue
  at every rate a USRP runs.
- The transmit queue is CF32, eight bytes a sample: 128 MiB at 61.44 MS/s and 4 MiB at 2 MS/s.
  A resize writes no element of it. Sizing 128 MiB takes about 0.02 ms on the bench host,
  and a zero-fill took 75 ms.
- The drain places the queue itself, so a stop waits for the queue alone and a stop asked for
  while the carrier is held ends at once, the parked drain taking nothing out of the queue.
- A send that ends at a sample tagged `gr:tx_eob = true` carries `end_of_burst` and counts as an
  end placed, so the stop's wait for its own acknowledgment counts it too. The next send
  opens a burst. A send that starts at a sample tagged `gr:tx_time` carries that count of
  nanoseconds as its `time_spec` on the device clock, which the sink never sets; a later
  piece of a send UHD returned short carries neither the start nor the time. A `gr:tx_eob` at the
  end-of-stream index, read from the input's tag ring in the epilogue, marks the last sample
  queued, or has the drain place an end of burst of one zero sample where that sample has
  gone. The epilogue reads the drain's tail under the mutex the drain moves it under, and a
  mark that arrives after its send was formed has the drain place that end straight after the
  send. The start's resize of the queue drops the marks with the samples, and a stop request makes the
  epilogue end nothing.
- A pause ends the burst, which keys the radio down, and keeps the queue. It throws nothing
  away and the count of what a pause discarded stays at zero; a stop after one counts what is
  left as unsent. The block goes on consuming under a pause: a work call stages into the
  queue until it is full, and the resume sends what the queue holds.
- A hole in a burst keys the radio down: the device transmits nothing and reports an event
  carrying no length, so the block counts the events rather than samples. The device's codes
  are bit flags, one message carrying several, and each is tested alone. A packet lost on the
  link is counted apart from a host that stopped feeding the radio, as on receive, and a packet
  that arrived after the time it carried is counted as late.
- One thread sends at a time on a streamer, and the thread reading the device's asynchronous
  channel is started after the streamer and joined before it goes. An end of burst the
  streamer did not place leaves the burst flag up and says so, because the radio stays keyed.
- A stop waits for the device to acknowledge the end of burst it placed, because the
  acknowledgment is the one statement that the tail left the radio. The device acknowledges
  the ends in the order they were placed, so the stop waits for the count of acknowledgments
  to reach the count of ends placed in the run: a pause's acknowledgment
  arriving during the stop answers for that earlier burst alone. The wait is bounded by the
  play-out of what the device can hold: the `send_buff_size` the open address states, which
  an N-series takes as its flow-control window, and 1 MiB where it states none, about a second
  at 250 kS/s in sc16, plus the host's send frames where the address the device was opened
  with states their count and size, as the B2xx rule does: 4 MiB at 61.44 MS/s. UHD states no device transmit buffer in its property tree or on a
  streamer. The block states whether the acknowledgment came or the end could not be
  placed at all, and a stop that gave up or left the carrier up states what the device can
  still hold as a bound beside the counts.
- `device_parameter`, `sample_rate`, `master_clock_rate`, `clock_source`, `time_source`,
  `wire_format`, `channels`, `subdev`, the transport sizes, the thread placement and the sink's
  queue sizes carry `gr::StoppedOnly` in both blocks, so the core refuses a write of any of them
  while the block runs, and a write while it is stopped applies at the next start. A stop clears
  the unit's domain the check reads, which the next open reads again. A source batch carrying a
  gain, the gain mode, a connector, the filter or a correction waits on the consumer thread
  behind a tune in flight, about 100 ms on a B205mini.
  `SAMPLE_RATE` on either block and the source's `WIRE_FORMAT`, `CLOCK_SOURCE`, `TIME_SOURCE`
  and `MASTER_CLOCK` state that they apply at the start. Every other descriptor of either block
  states `runtime`.
- A start writes every setting, publishes each value the device took that differs from the
  value set (the rate, the tune, a bounded gain, the filter width, the sink's connector pick),
  and fails with the reason for a value the device refuses: a connector off the unit's list, a
  tune outside the coverage, an automatic gain mode on a frontend without one.
- Each start compares what the device runs, once the streamer exists, with what the block
  asked for: the clock source, the time source, the master clock and the rate. A value other
  than the one asked fails the start, with one message naming each such setting, the value
  asked, the value in force and the likely cause, and leaves `sample_rate` on the request. A
  rate or a clock is met within 1 Hz, the difference at which UHD warns of a rate it did not
  meet; a rate the block snapped to an entry of the clock's ladder is not met. An empty
  selection and a zero clock ask for nothing, and the start names the values the device runs
  for them.
- The truth records whether the master clock range UHD states is one continuous span: a
  single sub-range whose start is below its stop. On such a radio `MASTER_CLOCK` is
  `anyInRange`, with `min` and `max` the span in hertz, and a host writes any clock inside the
  span as it stands, above the last entry included. Separate clocks or one sub-range of a
  single point leave it false, and `min` and `max` are then the ends of the list, inside which
  a host writes a clock as it stands.
- A radio that states separate clocks is offered those clocks, and each joins the rate offer as
  the rate it reaches at decimation 1, cut at a link ceiling UHD states. A span is offered the
  picks inside it: 5 to 61.44 MHz for a B2xx or an E3xx converter, and above that the clocks UHD
  4.9's X3xx clock driver has a mode for (120, 184.32 and 200 MHz, `x300_clock_ctrl.cpp`), the
  clocks an N300 or N310 takes (122.88, 125 and 153.6 MHz, `MAGNESIUM_RADIO_RATES`) and those an
  N320 takes (200, 245.76 and 250 MHz, `RHODIUM_RADIO_RATES`).
- UHD 4.9's own X3xx, N3xx and X4xx radios state the one clock they were opened at, so each is a
  fixed clock. Its rate offer climbs past the last static pick, 25 MS/s, by the decimations of a
  power of two up to the ladder's top: 50, 100 and 200 MS/s on a 200 MHz clock UHD states no link
  for. An X3xx and an X4xx keep that clock for the whole session; an N3xx can change it while
  open, but still states the one clock.
- A table keyed by the name `get_mboard_name` returns gives the clocks such a radio takes at the
  open, one set per kind of FPGA image, from the UHD 4.9.0.1 manual: 184.32 and 200 MHz for an
  X300, an X310 or an NI-2974, which `x300_mboard_type.cpp` classes as an X310 motherboard;
  122.88, 125 and 153.6 MHz for an `n300` or `n310`; 200, 245.76 and 250 MHz for an `n320`,
  which an N321 also states; 245.76 and 250 MHz, or 491.52 and 500 MHz, for an `x410` by image;
  and for an `x440` the validated clocks of its xx_200, xx_400 and xx_1600 images.
  `MASTER_CLOCK` offers every clock of the sets that hold the clock in force, after the
  automatic entry, and its label names the clock in force. An X440 at 125 MHz, a clock every
  image takes, is offered the clocks of all three. An X3xx whose frontend UHD names as a TwinRX
  is offered 200 MHz alone: the manual allows no other clock with it, and at 184.32 MHz the
  daughterboard clock is not one the TwinRX takes.
- A pick on such a radio is an entry of that list, which a caller writes as
  `master_clock_rate` for the next open. The rate offer stays the ladder of the clock in force
  until that open, because UHD states a fixed clock's rates for the clock it runs alone. A
  radio stating one clock that the table does not hold for its product is offered no clock
  control.
- A source and a sink holding one radio share its device-wide values, and no block tells the
  other anything. UHD hands the second open in one process the device the first opened, with
  the first open's keys, so a `master_clock_rate` named by the second block is not applied. On
  a B2xx a block whose handle shares its device with another handle writes no clock or time
  source. The block reads that from the owner count of UHD's device object, which reads two
  for a lone handle on a B210, and reads the count on a B2xx alone. On a B2xx the block
  started second therefore fails its start wherever its clock source, time source or master
  clock differs from what the first runs, in either order, and the first streams on.
- On a B2xx whose automatic clock another handle shares, every rate write moves the clock to
  UHD's choice for all the rates set, and a move resets the tune, the filter and the gain
  control of the block running on it. The block started second checks, before each channel's
  write, that UHD's choice is the clock in force for its write and for the streamer it builds
  after, and fails its start with one message where the clock would move or its rate is not
  met. The block cannot read the other block's streamer channel count, and takes the count
  whose choice for the rates set is the clock in force. Which block fails depends on the start
  order: a source at 2 MS/s runs 32 MHz, and a sink at 3 MS/s would move it to 48 MHz and
  fails; the sink first runs 48 MHz, which meets 2 MS/s, and both run.
- UHD 4.9's B2xx automatic clock takes the least common multiple of every rate set, in 32 bits,
  when a rate is written and when a streamer is built, and a library built with assertions
  aborts the process where it overflows. 7.68 MS/s beside a 2 MS/s request does: the write
  passes and coerces the request to 1.981935 MS/s, and the multiple of that rate with
  7.68 MS/s overflows at the streamer. On a B2xx whose automatic clock another handle shares,
  a block reads every rate set from the property tree and computes the multiple in 64 bits,
  before its rate write with the rate it is about to write and before its streamer with the
  rate it read back. Where the multiple passes 32 bits the start fails with one message
  naming the block's rate and the others, and UHD is not asked. A block of two channels writes
  them one at a time, and the check runs before each write with the rates the tree holds then,
  so a channel written a moment before counts at the rate it landed on.
- The block reads whether another handle holds the device once, right after its open. Two
  graphs that start at once in one process are not checked against each other: the block that
  opened first reads itself alone and writes unchecked, and the other block's checks can run
  before that write. Inside one graph the scheduler starts the blocks one at a time.
- A probe of the control surface holds its own handle on the device for the length of its open,
  and writes a rate. The owner count does not tell that handle from a block's, so a block that
  opens during a probe reads the device as shared: it writes no clock or time source, checks
  its rate against the probe's, and names another block as the cause of a miss.
- On every other radio the block does not read the owner count, because an RFNoC radio (an
  X3xx, an N3xx or an X4xx) may hold more owners on a lone handle. A second block on such a
  radio is not detected. It writes its own clock and time source over the first block's, its
  start finds the device on its own request and passes, and the first block runs on a
  selection it did not ask for without being told. A master clock or a rate the device does
  not run still fails the second start, named as the device's own limit.
- The table leaves out 120 MHz on an X3xx: UHD 4.9.0.1's device arguments take 184.32 to 200
  MHz and refuse it at the open. It leaves out the X410 clocks MPM's clock policy takes beyond
  the manual's: 122.88 and 125 MHz and a 200 MHz legacy clock. A TwinRX behind a channel other
  than the one read is not seen. The table is a copy of UHD's facts and drifts where a later UHD
  changes them; a clock it offers that the UHD in use refuses fails the next open.
- The device list asks libuhd with the empty hint. UHD 4.9.0 starts DPDK for an MPM device or
  an X3xx over Ethernet only for a hint that carries `use_dpdk`, so a radio reached only through
  DPDK is not listed. A `device_parameter` that carries `use_dpdk=1` opens such a radio: the
  open passes every key to libuhd.

**fails**
UHD's transport teardown raises `uhd::exception` for a device that has gone. The teardown
guard catches it, so a destroyed block leaks the handle and the process goes on.

**domain**
Two USRPs share a vendor library and nothing else: one names a single gain element and the
other three, one has an automatic gain loop and the other none, one programs its converter
clock per rate and the other divides a fixed clock, one carries a filter from 200 kHz to
56 MHz and the other a fixed 40 MHz, and one keeps its correction enables under the
daughterboard while the other keeps them under the converter core.

A full sensor sweep waits on a disciplined oscillator's serial link for most of a second. The
scheduler answers a property message on the worker that runs the block, between two of its work
calls, so a sweep made there stops delivery for its length: on an N210 with a GPSDO at 10 MS/s,
0.1 to 0.8 s per full sweep, with no sample lost. Each block therefore sweeps on a thread of
its own, which its streaming thread asks for a brief sweep each second and a full one each tenth
second. Every sweep merges into one held set by id, so the sensor keys carry the
newest lock readings a brief sweep brought beside the epoch time the last full sweep read. With the
readings asked every second and a full sweep every fourth request, the stream kept
every sample, and no delivery gap reached 5 ms (`uhd.sensor-sweep-beside-a-stream`). The transmit
queue at 61.44 MS/s is 128 MiB of CF32, and a start at a lower rate replaces the storage,
which gives that memory back.

The USRP families UHD 4.9.0.1 builds support for, the links each offers, the fastest rate per
channel, the channel count, and the link rate UHD states in `/mboards/0/link_max_rate`. A
letter names the source below the table.

| family | links | fastest rate per channel | channels | `link_max_rate` |
|---|---|---|---|---|
| USRP1 | USB 2 | 64 MHz fixed clock (a); 8 MS/s sc16, 16 MS/s sc8 (a) | 2 RX, 2 TX; 4 RX image (a) | double, 32 MB/s (h) |
| B100 | USB 2 | 32 to 64 MHz clock (b); 8 MS/s sc16, 16 MS/s sc8 (b) | 1 RX, 1 TX (b) | double, 32 MB/s (h) |
| B200, B210, B200mini, B205mini, B206mini | USB 3 or USB 2 (c) | 61.44 MS/s on one channel, 30.72 on two (c, i) | 1x1; B210 2x2 (c) | double, 500 MB/s on USB 3, 53.248 MB/s on USB 2 (h) |
| E310, E312, E313 | on-device DMA; 1 GbE RJ-45 at 4.4 MS/s (d) | 61.44 MS/s clock (d, j) | 2 (d) | size_t 125 MB/s for every unit, never compared (h) |
| E320 | SFP+ 1 or 10 GbE; 1 GbE RJ-45 at 6.4 MS/s (d) | 61.44 MS/s clock (d, j) | 2 (d) | size_t 125 MB/s, never compared (h) |
| N200, N210, USRP2 | 1 GbE only (e) | 100 MHz fixed clock; 25 MHz sc16, 50 MHz sc8 (e) | 2 RX DDC, 1 TX DUC (e) | double, 125 MB/s (h) |
| N300, N310 | 2 SFP+, 1 or 10 GbE (f) | 122.88, 125 or 153.6 MHz clock (f, j) | N300 2, N310 4 (f) | size_t 125 MB/s, never compared (h) |
| N320, N321 | 2 SFP+, 1 or 10 GbE; QSFP+ 2x 10 GbE (f) | 200, 245.76 or 250 MHz clock; up to 250 MS/s (f, j) | 2 (f) | size_t 125 MB/s, never compared (h) |
| X300, X310 | 2 SFP+, 1 or 10 GbE; PCIe gen1 x4 over MXI (g) | 200 or 184.32 MHz clock; 200 MS/s over 10 GbE (g) | 2 (g) | none (h) |
| X410 | 2 QSFP28, 4x 10 GbE or 100 GbE; 1 GbE RJ-45 (k) | 245.76 or 250 MHz clock on the 200 images, 491.52 or 500 on the 400 image (k) | 4 (k) | size_t 125 MB/s, never compared (h) |
| X440 | as X410 (k) | 125 MS/s to 2.048 GS/s by image; 500 MS/s on the 400 images, 2.048 GS/s on the 1600 images (k) | 8; 2 on the 1600 images (k) | size_t 125 MB/s, never compared (h) |

Sources, all at UHD tag v4.9.0.1: (a) `host/docs/usrp1.dox`; (b) `host/docs/usrp_b100.dox`;
(c) `host/docs/usrp_b200.dox`; (d) `host/docs/usrp_e3xx.dox`; (e) `host/docs/usrp2.dox`;
(f) `host/docs/usrp_n3xx.dox`; (g) `host/docs/usrp_x3x0.dox`; (h) the node's creator in
`host/lib/usrp`: `usrp1/usrp1_impl.cpp`, `b100/b100_impl.cpp`, `b200/b200_impl.cpp`,
`usrp2/usrp2_impl.cpp` and `mpmd/mpmd_prop_tree.cpp`, and no creator under `x300/`;
(i) `b200/b200_impl.cpp`, the master clock limit halved for two channels; (j) the MPM
daughterboard managers `mpm/python/usrp_mpm/dboard_manager/ad936x_db.py` (220 kHz to
61.44 MHz), `magnesium.py` and `rhodium.py` (the clock rates each accepts); (k)
`host/docs/usrp_x4xx.dox`. The component list in `host/lib/CMakeLists.txt` names every family
above.

The four kinds that create the node as a double are the four whose streamer compares it: the
USRP1, the B100, the B2xx and the N2xx. Each figure is the line's own rate. UHD keeps per-link
figures for the other kinds inside the transport and puts none of them in the tree: an X3xx's
Ethernet manager holds a 1 and a 10 GbE figure for buffer sizes, and an MPM link reports its
own `link_rate`, 1 GbE where it states none.

A B205mini at 61.44 MS/s fed at the wall clock's pace in 16384-sample chunks took 30,100 sends
a second one frame at a time and 140 to 620 over the span. The drain's CPU time held at 4.0 to
4.2 ms per million samples either way: UHD's conversion and its transport cost that, not the
block. The device reported 14 to 61 underruns in 20 s in both arms, following the feed's own
stalls.

**rejected**
Leaving the transmit bound to the device library. UHD's `fc32` to `sc16` conversion saturates
on the SSE path and casts on the generic one.
