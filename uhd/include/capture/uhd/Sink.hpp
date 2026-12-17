/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <gnuradio-4.0/Block.hpp>
#ifdef CAPTURE_BLOCK_LABELS
#include <gnuradio-4.0/BlockAttributes.hpp>
#endif

#include <capture/common/Device.hpp>
#include <capture/common/OnReturn.hpp>
#include <capture/common/Sink.hpp>
#include <capture/common/ControlDesc.hpp>
#include <capture/common/Properties.hpp>
#include <capture/uhd/Device.hpp>
#include <capture/uhd/Radio.hpp>

#include <uhd/device.hpp>
#include <uhd/exception.hpp>
#include <uhd/stream.hpp>
#include <uhd/types/device_addr.hpp>
#include <uhd/types/time_spec.hpp>
#include <uhd/types/tune_request.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <format>
#include <limits>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace capture::uhd {

/*| role: the transmit block for Ettus USRP radios over libuhd, at the end of a chain. It
        feeds one or two device channels and states a control surface read from the open unit.
    contract: in feeds the first channel the channels setting lists and in2 the second. The
        work call stages samples in a queue, and the block's drain thread hands them to the
        streamer at the rate. The Description states the burst tags.
    contract: the settings carry the source's names, with tx_ where a transmitter has the
        thing, and a host writes them through set() or a settings message. frequency,
        frequency_correction, lo_offset, gains, gain_elements, output and bandwidth
        reach the device live, from the settings hook on the work call's worker. The keys the
        source holds fixed while it runs carry gr::StoppedOnly here as well, and so do the
        queue sizes; start() alone reads them. frequency, gains, output, lo_offset and
        bandwidth hold no entry or one entry per listed channel, each written to its channel,
        and each element of gain_elements holds such a list; on a read B200, B210, B200mini, B205mini or
        B206mini bandwidth holds one entry, which every channel takes. After any gain
        write the hook assigns gains and gain_elements from what the device holds. The
        readings are members of Status, published and never assigned.
    contract: a second thread reads the device's asynchronous channel and counts what it
        reports: underrunEvents(), sequenceErrors(), latePackets() and burstAcks().
        unsentAtStopSamples() counts what the last stop could not get out.
    contract: a key the device refuses fails at the set() that wrote it and the stream goes
        on; a start failure ends the run. frequency_correction scales the tune through
        capture::correctedTuneHz, and a positive setting says the reference runs fast.
    trap: a drain that has ended ends the block with an error.
    invariant: the asynchronous thread is started after the streamer and joined before it goes.
    invariant: one thread sends at a time. The drain snapshots the streamer once and sends
        under _sendMutex, and a burst ended from a settings change or a teardown takes the same
        mutex.
    frame: the vendor header states the serialization rule for send() alone and says nothing
        on send() beside recv_async_msg() on the same streamer. The block serializes its sends
        with _sendMutex and reads the asynchronous channel without it.
*/
struct Sink : gr::Block<Sink> {
    using Description = gr::Doc<R"(USRP sink via libuhd.
fc32 host samples over the sc16 or sc8 wire format, clipped to full scale 1.0 before they
reach the wire. The setting names are the USRP source's, with the tx_ prefix where a
transmitter carries the thing, so one caller drives both directions identically. in feeds the
first device channel the channels setting lists, and in2 the second where it lists two; in2 is
connected exactly when two channels are listed. The device list asks libuhd with the empty
hint; a radio reached only through DPDK is not listed.

Three tags on the input mark transmit bursts. A send ends at a sample tagged gr:tx_eob = true
and carries end_of_burst. The first send after an end carries start_of_burst, and gr:tx_sob asks
for nothing more. A send starts at a sample tagged gr:tx_time and carries that time as its
time_spec: a count of nanoseconds on the device clock, any integer type. The block sets no
device clock. A gr:tx_eob = true can also arrive with the end of the stream, one past its last
sample. It ends the burst at the last sample the block staged. When the device has already
taken that sample, a send of one zero sample carries end_of_burst. Under a stop request the
end of the stream ends no burst, and the stop ends the burst itself. The block ignores a
gr:tx_eob that is not a bool and a gr:tx_time that is not an integer from 0 to 2^63 - 1. It
reports the first such tag of a run on its message port. Other tags are ignored. With two
channels one send carries both, so a burst tag on either input marks the burst on both.)">;

    gr::PortIn<std::complex<float>>               in;
    gr::PortIn<std::complex<float>, gr::Optional> in2;

    static constexpr const char* kDevice = "uhd"; // the family name a device listing and a probe carry
    static constexpr std::string_view kTxEob  = gr::tag::TX_EOB.key();  // the burst ends at this sample
    static constexpr std::string_view kTxTime = gr::tag::TX_TIME.key(); // the send starts at this sample, at this time
    static constexpr bool        kListingOpens = false; // the listing asks libuhd, which opens no unit
    static constexpr double      kDefaultRateHz      = 2'000'000.0;
    static constexpr double      kDefaultFrequencyHz = 100'000'000.0;
    /*| why: ingests/time, for the reference and PPS inputs, as on the source. */
#ifdef CAPTURE_BLOCK_LABELS
    static constexpr auto attributes = gr::block::describe(1U, gr::block::labels::family(kDevice, "USRP radios driven through libuhd."),
        gr::block::labels::role::sink, gr::block::labels::holds::device, gr::block::labels::emits::rf, gr::block::labels::ingests::time);
#endif
    struct Settings {
        gr::Annotated<std::string, gr::Visible, gr::StoppedOnly, gr::Doc<"UHD addr kwargs; serial=<s>,type=b200">> device_parameter;
        gr::Annotated<double, gr::Unit<"Hz">, gr::Visible, gr::StoppedOnly, gr::Doc<"transmit sample rate">> sample_rate = kDefaultRateHz;
        gr::Annotated<std::vector<double>, gr::Unit<"Hz">, gr::Visible, gr::Doc<"transmit center frequency, per channel or one on a B2xx">> frequency = std::vector<double>{kDefaultFrequencyHz};
        gr::Annotated<std::vector<double>, gr::Unit<"dB">, gr::Visible, gr::Doc<"overall transmit gain per listed channel">> gains  = std::vector<double>{0.0};
        /*| contract: as the source's gain_elements: one gain per element of the open unit, a
                list of one entry per listed channel, written after the overall gain, bounded to
                the element's range and assigned from the device after any gain write.
            verified-by: sink.uhd-a-control-writes-through-its-setting
        */
        gr::Annotated<gr::property_map, gr::Doc<"per-element transmit gain per listed channel, dB">> gain_elements;
        gr::Annotated<double, gr::Unit<"ppm">, gr::Doc<"reference error in parts per million">>             frequency_correction = 0.0;
        /*| contract: the distance of the RF frontend from the center. The digital converter
                moves the band back onto the center, and the LO leakage leaves the device that far
                off it. A positive offset puts the frontend above the center. Zero lets UHD place
                the frontend. Each tune bounds the offset to half the rate in force either side.
                The analog filter the start sets from the rate widens by twice the offset in force.
                A change retunes the running stream. A tune the coverage refuses fails the start,
                and at a set() fails the key, the tuner keeping the tune before it.
            verified-by: sink.uhd-tunes-with-the-lo-offset
            verified-by: uhd.tx-lo-offset-setting-moves-the-transmit-frontend
        */
        gr::Annotated<std::vector<double>, gr::Unit<"Hz">, gr::Doc<"transmit frontend offset, per channel or one on a B2xx">> lo_offset = std::vector<double>{0.0};
        gr::Annotated<std::vector<std::string>, gr::Doc<"transmit connector per listed channel">> output;
        /*| contract: the analog filter width of each listed channel, zero following the rate and
                that channel's LO offset, as on the source.
        */
        gr::Annotated<std::vector<double>, gr::Unit<"Hz">, gr::Doc<"transmit filter width; one entry on a B2xx; 0 follows the rate">> bandwidth = std::vector<double>{0.0};
        /*| contract: start() writes it before it reads the transmit surface and builds the
                streamer.
            verified-by: uhd.transmit-side
        */
        gr::Annotated<std::string, gr::StoppedOnly, gr::Doc<"transmit frontend as a subdevice spec, 'A:A'; empty keeps the device's">> subdev;
        /*| contract: one streamer carries the device channels listed, the first fed from in and
                the second from in2. The check refuses a list of no channel or of three and a
                channel listed twice; a start refuses a connected in2 with one channel listed and
                two channels with in2 unconnected, and after the open a channel the device does not
                offer under the subdevice spec in force, before any stream is built.
            contract: frequency, gains and output hold one entry per listed channel in
                the same order, as on the source, and each entry is written to its channel. On a
                read B200, B210, B200mini, B205mini or B206mini, frequency, lo_offset and bandwidth hold one
                entry, which every channel takes. The sample rate applies to every listed channel
                alike, and the first channel answers the surface.
            trap: a B210's two transmit chains share one local oscillator and one converter
                clock, as its two receive chains do. frequency states what each channel reads
                back.
            verified-by: sink.uhd-feeds-one-or-two-channels
            verified-by: sink.uhd-two-channels-send-together
            verified-by: uhd.tx-two-channels
        */
        gr::Annotated<std::vector<gr::Size_t>, gr::StoppedOnly, gr::Doc<"device channels fed from in and in2">> channels = std::vector<gr::Size_t>{0U};
        gr::Annotated<std::string, gr::StoppedOnly, gr::Doc<"'sc16' or 'sc8'">>                             wire_format  = std::string("sc16");
        gr::Annotated<std::string, gr::StoppedOnly, gr::Doc<"reference the device is disciplined by">>      clock_source;
        gr::Annotated<std::string, gr::StoppedOnly, gr::Doc<"source of the timing edge">>                   time_source;
        gr::Annotated<double, gr::Unit<"Hz">, gr::StoppedOnly, gr::Doc<"converter clock; 0 lets UHD choose">> master_clock_rate = 0.0;
        /*| contract: on a B2xx with no num_send_frames, as a setting or a device-string key, the
                sink opens 20 ms of frames at the rate asked for, at most 4 MiB of them (17 ms at
                61.44 MS/s), in UHD's own frame of 8176 bytes, 2040 samples in sc16, unless
                send_frame_size is given; every other unit keeps UHD's sizes. A count given leaves
                the frame to UHD; a frame given gets a count of 20 ms of it, at least 16 frames,
                under the same 4 MiB. transport_depth states the frames in use.
            trap: UHD sizes every B2xx transmit packet of the process from the first transmit
                stream's frame. A later send_frame_size smaller than that frame overruns UHD's
                buffers. Keep one send frame on every B2xx of a process.
            trap: UHD's own 16 frames on a B2xx cover 0.53 ms at 61.44 MS/s.
            verified-by: uhd.a-b2xx-sink-opens-with-the-transport-of-the-rule
        */
        gr::Annotated<double, gr::Unit<"B">, gr::StoppedOnly, gr::Doc<"send frame bytes; 0: the B2xx rule or UHD's">>       send_frame_size = 0.0;
        gr::Annotated<double, gr::StoppedOnly, gr::Doc<"send frames; 0: the B2xx rule or UHD's (N2xx 32)">>                  num_send_frames = 0.0;
        gr::Annotated<double, gr::Unit<"B">, gr::StoppedOnly, gr::Doc<"socket buffer bytes; 0 lets UHD choose">>             send_buff_size  = 0.0;
        gr::Annotated<double, gr::Unit<"s">, gr::StoppedOnly, gr::Doc<"transmit queue length in time">>                      queue_duration  = QueueBound{}.seconds;
        gr::Annotated<double, gr::Unit<"B">, gr::StoppedOnly, gr::Doc<"most bytes the transmit queue takes">>                queue_max_bytes = QueueBound{}.maxBytes;
        /*| contract: where the drain thread runs, as on the source: priority 0 to 1 and a
                processor.
        */
        gr::Annotated<double, gr::StoppedOnly, gr::Doc<"transmit thread real-time priority, 0 to 1; 0 keeps the system's">>  thread_priority = 0.0;
        gr::Annotated<double, gr::StoppedOnly, gr::Doc<"transmit thread's processor; -1 keeps the system's choice">>         cpu             = -1.0;

        GR_MAKE_REFLECTABLE(Settings, device_parameter, sample_rate, frequency, gains, gain_elements, frequency_correction, lo_offset, output, bandwidth, subdev, channels, wire_format,
                            clock_source, time_source, master_clock_rate, send_frame_size, num_send_frames, send_buff_size, queue_duration, queue_max_bytes, thread_priority, cpu);
    } settings;

    /*| contract: the readings a host reads through get(): stream_state, a word of
            stream_state; the gaps the radio reported, the packets the link lost, the packets
            that arrived late, the bursts acknowledged and what the last stop could not get out,
            each from the start of the run; the queue in front of the radio, the send transport,
            the analog filter the device settled on, NaN before a read. transport_depth holds
            the samples of one channel the send frames hold and socket_buffer the socket
            buffer's bytes, as TransportDepth's framesReading() and bufferReading() state them.
            publishUnitFacts states the unit's facts. Each device sensor of kUnitSensorIds holds
            the newest reading of the unit as publishSensorReadings types it, lo_locked a list
            of lock words, one per running channel in order, the empty list on a frontend
            that lists no such sensor, and board_sensors every other
            reading of the unit by its id. A reading the unit did not state reads NaN, unread
            or empty. Each of them, the transport and the filter read so before the first
            start, from the entry of a start until the stream states them and from a stop on,
            and lo_locked the empty list from the entry of a start until the open has read
            the unit and from a stop on, as publishNotStated() leaves them. link_speed reads
            NaN until an open has read a unit that states it. current_sample_rate and
            current_frequency state the rate and the tune the device holds while the block
            runs, the tune one entry per listed channel, with the reason where it lies further
            than kReadingToleranceHz from the value set; each reads not stated from the entry
            of a start to the open and from a stop on. radio is the block's static
            description, a YAML text.
        frame: start() and stop() publish the stream state and the model, the work call the
            counts once a second and the current_ readings behind the apply of a batch, whether
            or not samples wait, and the sensor thread the device sensors after each sweep.
            start() publishes the current_ readings, and radio as publishRadio() states.
        trap: no thread assigns a member here; every value goes out by publish().
        verified-by: sink.uhd-a-stop-reads-not-stated, sink.uhd-states-the-rate-in-force
    */
    struct Status {
        std::string      stream_state = std::string(stream_state::kStopped);
        std::uint64_t    underrun_events = 0U;
        std::uint64_t    sequence_errors = 0U;
        std::uint64_t    late_packets    = 0U;
        std::uint64_t    burst_acks      = 0U;
        std::uint64_t    unsent_at_stop  = 0U;
        std::uint64_t    queued_samples  = 0U;
        double           transport_depth = description::kNotRead, socket_buffer = description::kNotRead;
        double           current_bandwidth = description::kNotRead;
        std::string      device_model, serial, firmware_version, fpga_version, frontend;
        double           link_speed = description::kNotRead;
        std::string      ref_locked = std::string(description::kUnread), mimo_locked = std::string(description::kUnread), gps_locked = std::string(description::kUnread),
                         gpsdo = std::string(description::kUnread);
        double           gps_time = description::kNotRead, gps_servo_state = description::kNotRead, gps_servo_health = description::kNotRead, gps_servo_tracking = description::kNotRead;
        double           gps_phase_offset = description::kNotRead, time_last_pps = description::kNotRead, temp = description::kNotRead;
        std::string      gps_servo, gps_gpgga, gps_gprmc;
        std::vector<std::string> lo_locked;
        gr::property_map board_sensors;
        double              current_sample_rate = description::kNotRead;
        std::vector<double> current_frequency;
        std::string      radio = closedRadio();

        GR_MAKE_REFLECTABLE(Status, stream_state, underrun_events, sequence_errors, late_packets, burst_acks, unsent_at_stop, queued_samples, transport_depth, socket_buffer, current_bandwidth,
                            device_model, serial, firmware_version, fpga_version, frontend, link_speed, ref_locked, mimo_locked, gps_locked, gpsdo, gps_time, gps_servo_state, gps_servo_health,
                            gps_servo_tracking, gps_phase_offset, time_last_pps, temp, gps_servo, gps_gpgga, gps_gprmc, lo_locked, board_sensors, current_sample_rate, current_frequency, radio);
    } status;

    GR_MAKE_REFLECTABLE(Sink, in, in2, settings, status);

    // The longest one send may block. It is longer than any chunk the drain hands over, so a
    // send that reaches it has met a device that stopped consuming.
    static constexpr double kSendTimeoutS = 3.0;

    ::uhd::usrp::multi_usrp::sptr _usrp;
    ::uhd::tx_streamer::sptr      _stream;
    mutable std::mutex          _ctrlMutex;     // serializes every UHD control call
    std::mutex                  _sendMutex;     // one sender at a time on the streamer
    std::mutex                  _teardownMutex; // one hardwareTeardown() owner at a time
    mutable std::mutex          _sensorMutex;   // one sensor sweep at a time, and the lifetime bound on the handle a sweep snapshots
    std::mutex                  _startMutex;    // held by a start while its reference wait holds a handle, and again across its write of streaming
    std::atomic<bool>           _stopping{false}; // raised by a teardown, lowered by the next start
    std::atomic<bool>           _deviceUp{false};
    bool                        _hookSetUp = false; // the hook's alone, which core serializes
    std::atomic<bool>           _drainDead{false}; // the drain met a send it could not place
    std::atomic<bool>           _bursting{false};  // a burst is open on the streamer
    std::atomic<bool>           _held{false};      // a pause ended the burst
    /*| role: the drain's answer that it has ended the burst for a pause and stands off the
            ring.
        why: the end of burst is a send, and against a device that stopped consuming it runs
            kSendTimeoutS. The flag keeps the parked drain from attempting it on every pass.
    */
    std::atomic<bool> _drainParked{false};
    /*| role: the drain's one wait between sends. The work call rings it after each write
            into the queue, and every writer of the pause and the drain's stop flag rings it
            after the write.
    */
    RingDoorbell _drainBell;
    /*| role: the most samples one send carries at the rate in force, published beside the ring
            for the drain to read once per send. sendCapSamples states the rule.
    */
    std::atomic<std::size_t> _sendCapSamples{1UZ};
    TxCounters        _counters;

    // What the device said about the end of burst the last stop placed.
    enum class BurstEnd { NoneOpen, Acknowledged, Unconfirmed, NotPlaced };
    // The answer of one attempt to end a burst: no burst was open, the end was placed, or the
    // send placed nothing and the carrier stays up.
    enum class EndOfBurst { NoneOpen, Placed, NotPlaced };
    /*| role: what the device's asynchronous channel carried beside the gaps, counted since the
            run started: burst acknowledgments, packets lost on the link and packets that
            arrived late.
        frame: the acknowledgments are counted by the radio chain the message names, the
            channel field of the message. A B2xx fills it with the index of the transmit chain
            that sent it, whatever the streamer's own channel order is.
    */
    std::array<std::atomic<std::uint64_t>, kMaxChannels> _burstAcksOn{};
    std::atomic<std::uint64_t> _sequenceErrors{0};
    std::atomic<std::uint64_t> _latePackets{0};
    std::atomic<std::uint64_t> _endsPlaced{0};       // ends of burst placed since the run started
    std::atomic<std::uint64_t> _unconfirmedBound{0}; // what the last stop left undecided, in samples
    std::atomic<BurstEnd>      _stopBurstEnd{BurstEnd::NoneOpen};

    // What the open device said about itself, and what each applier last put on it. Guarded
    // by _ctrlMutex. Every write of _openTruth, _rateActualHz or _bwCurHz is followed by
    // publishSurfaceLocked() under the same lock.
    DeviceTruth _openTruth;
    double         _rateActualHz  = 0.0;
    double         _clockInForceHz = 0.0; // the clock the open address fixed, zero where UHD chooses
    /*| frame: the rate the start was asked for, whether another handle in this process held the
            device at the open, and the settings the run holds fixed, copied when the start has
            finished and empty before the first. Written by start() before the device is marked
            up.
    */
    double                              _askedRateHz = 0.0;
    bool                                _joined      = false;
    double                              _sendFramesAsked  = 0.0;   // num_send_frames in the open address, zero for UHD's own; guarded by _ctrlMutex
    bool                                _sendFramesByRule = false; // the B2xx rule put num_send_frames in the open address; guarded by _ctrlMutex
    double                              _sendBuffAsked    = 0.0;   // send_buff_size in the open address, zero for UHD's own; guarded by _ctrlMutex
    /*| role: the unit the sink's last open read, which its check and its description share,
            as on the source: the truth record, the coverage at the rate in force
            and that rate. Guarded by _probedMutex. A stop keeps it; under another
            device_parameter the check tests no unit, and the next start forgets it.
        verified-by: sink.uhd-a-stop-keeps-the-unit-read-until-the-device-changes
    */
    struct ProbedDomain {
        bool                                   probed = false;
        DeviceTruth                            truth;
        std::vector<std::pair<double, double>> coverage;
        double                                 rateHz = 0.0;
        std::size_t                            channels = 0UZ; // the transmit channels the unit offers
        std::string                            deviceParameter{}; // the device_parameter the open read it under
    };
    ProbedDomain                        _probed;
    Settings                            _heldSettings{}; // the settings as the hook last left them, as Source::_heldSettings
    mutable std::mutex                  _probedMutex; // guards _probed and _heldSettings, so the check never waits on a device call
    std::string                         _servedRadio = closedRadio(); // the description radio holds, publishRadio()'s alone
    double         _appliedFreqHz = 0.0;
    /*| invariant: the caller's own request, beside the frequency the tuner reached. The
            commanded value is the request scaled by the reference correction, and at 100 ppm
            and 1 GHz the two are 100 kHz apart, so a caller writing the stated value back
            would have the correction applied twice.
    */
    double                                 _appliedRequestHz = 0.0;
    double                                 _actualGainDb     = 0.0;
    double                                 _bwCurHz = 0.0, _bwMinHz = 0.0, _bwMaxHz = 0.0;
    bool                                   _filterFollowsRate = false; // the start set the filter from the rate
    std::vector<double>                    _bwEachHz;  // what each listed channel's filter holds
    std::vector<double>                    _bwAskedHz; // the bandwidth entry of each listed channel in force, 0 where it follows the rate
    std::string                            _actualAntenna;
    std::string                            _wireFormat = "sc16";
    std::vector<std::pair<double, double>> _freqRanges;
    std::size_t                            _maxSendSamples = 0UZ;
    std::size_t                            _deviceHeldBytes = kDeviceHeldBytes; // deviceHeldBytesFor the address the device was opened with
    QueueBound                             _queueBound;                         // queue_duration and queue_max_bytes as the last sizing read them
    mutable SensorNames                    _sensorNames;              // timed at the first sweep of a run
    mutable bool                           _sensorNamesTaken = false; // whether that sweep has kept them
    /*| frame: whether the frontend of the unit this start read lists lo_locked, as the
            record's listsChannelSensor() answers. publishNotStated() clears it, at the entry
            of a start and at a stop, and start() sets it from the read.
    */
    std::atomic<bool>                      _loLockStated{false};
    std::vector<std::size_t>               _channels{0UZ};          // the device channels in and in2 feed, written by start() before the device opens
    std::atomic<std::size_t>               _channelCount{1UZ};      // their count, for a reader on another thread
    std::optional<double>                  _freqWrittenHz, _rateWrittenHz;
    std::optional<std::vector<double>>     _loOffsetWrittenHz; // per listed channel, bounded
    std::vector<std::optional<double>>     _bwWrittenHz;       // per listed channel
    std::vector<double>                    _freqWrittenOthersHz; // the tune of each listed channel past the first
    GainsWritten                           _gainsWritten;        // the overall gains in force
    std::vector<double>                    _appliedOthersRequestHz; // what each listed channel past the first holds, in the frame the caller asks in
    std::optional<std::vector<std::string>> _antennaWritten;
    /*| frame: what the sink's device sensors hold, and the thread that sweeps the device for
            them, from the start that armed the device to the teardown.
    */
    SensorCache                             _sensorCache;
    std::chrono::steady_clock::time_point   _readingsAt{}; // when the work call next publishes the readings; the work call's alone
    std::uint64_t                           _sweepsMade = 0U; // the work call's alone

    /*| invariant: the ring is declared before the threads that index it. Members are
            destroyed in reverse declaration order, so a buffer declared after a ConsumerThread
            is freed before its destructor joins the thread, and a teardown that raised — which
            the guard swallows — leaves the drain reading storage that has gone.
    */
    SpscRing<std::complex<float>> _ring{1UZ << 19};
    /*| role: the second channel's samples, at the ring indices of the first channel's.
        invariant: with two channels listed, its storage is the size of the ring's own and is
            resized with it, and the ring's head and tail index both. The work call writes a
            span here before it publishes the head that covers the span. With one channel it
            holds a single element no one reads.
    */
    SpscRing<std::complex<float>> _ring2{1UZ};
    /*| invariant: the ring's capacity, published where a reader can see it. A start
            replaces the ring's storage, so a reading taken on a third thread asks this rather
            than asking the vector being reassigned how large it is.
    */
    std::atomic<std::size_t>         _ringCapacity{1UZ << 19};
    /*| role: a queued sample that carries a burst tag, by its ring index, and what one send
            takes from the queue and carries.
        frame: a ring index counts from the last time the queue was sized, as the ring's own
            head and tail do, so every resize of the queue drops the marks with the samples.
    */
    struct BurstMark {
        std::size_t                 position  = 0UZ;
        bool                        endsBurst = false;
        std::optional<std::int64_t> timeNs;
    };
    struct BurstSend {
        std::size_t                 n         = 0UZ;
        bool                        endsBurst = false;
        std::optional<std::int64_t> timeNs;
    };
    /*| invariant: the work call adds marks in ring order before it publishes their samples, and
            the drain takes them off once their send has returned. The drain moves the ring's
            tail under _burstMutex, so the epilogue reads a tail and places its mark or its owed
            end against the same state the drain retires from.
    */
    std::mutex            _burstMutex;
    std::deque<BurstMark> _burstMarks;
    std::atomic<bool>     _endOwed{false};          // the device took the stream's last sample without an end of burst
    bool                  _burstTagReported = false; // a mistyped burst tag was reported this run; the work call's alone
    ConsumerThread                   _drain;          // the ring into the streamer
    ConsumerThread                   _async;          // the device's asynchronous channel
    CurrentValues                    _current;
    ControlProperties     _controlProperties{this};
    Snapshot<SurfaceValues>       _surfaceValues; // what controlSurface() reads, published by publishSurfaceLocked()
    TeardownGuard<Sink>           _teardown{this}; // the last member, so its teardown runs first

    std::optional<gr::Message> controlProperty(std::string_view name, gr::Message message) { return answerControlProperty(*this, name, std::move(message)); }

    std::vector<ControlDesc> controlSurface() {
        const SurfaceValues v = _surfaceValues.read();
        return describeControls(v.truth, {.deviceParams = {}, .sampleRate = v.rateHz, .centerFreq = 0.0}, v.filterHz, v.clockHz, v.wireFormat, v.channelCount);
    }

    void publishSurfaceLocked() { _surfaceValues.publish({.truth = _openTruth, .rateHz = _rateActualHz, .filterHz = _bwCurHz, .clockHz = _clockInForceHz, .wireFormat = _wireFormat, .channelCount = _channels.size()}); }

    // ---- discovery and the control surface ----------------------------------------------

    // (label, device string) pairs for a caller's device list, the pairs Source offers.
    static std::vector<std::pair<std::string, std::string>> enumerateDevices() { return deviceList(); }

    // The record probeTruth fills and describeControls reads, for a caller that names neither.
    using Truth = DeviceTruth;

    /*| contract: return once every device this process's USRP blocks handed off at a stop is
            released. A stop returns before the release, and so does the block's destructor; a
            caller that states the device free waits here first.
    */
    static void awaitReleases() { capture::uhd::awaitReleases(); }

    /*| contract: open the device briefly, while the graph is stopped, and read the transmit
            control surface into truth. False when the device cannot be opened. See the trap on
            the shared body for what the rate argument buys.
    */
    static bool probeTruth(const std::string& kwargs, double sampleRateHz, DeviceTruth& truth) { return capture::uhd::probeTruth(kwargs, sampleRateHz, truth, Direction::Transmit, "uhd::Sink"); }

    /*| contract: take the device channels the channels setting lists as the ones in and in2
            feed, or answer why the list is refused and keep the channels in force. Called by
            start() before the open. channelsRefusal states the lists it takes, and two channels
            with in2 unconnected are refused as well: the second channel has no samples to send.
        verified-by: sink.uhd-feeds-one-or-two-channels
    */
    std::string takeChannelSetting() {
        const auto& channels = settings.channels;
        if (const auto refusal = channelsRefusal(channels.value, in2.isConnected(), "in2"); refusal.has_value()) {
            return *refusal;
        }
        if (channels->size() > 1UZ && !in2.isConnected()) {
            return text::channelsForPort("in2", false, channels->size());
        }
        _channels.assign(channels->begin(), channels->end());
        _channelCount.store(_channels.size(), std::memory_order_release);
        return {};
    }

    // Read one open device's transmit surface into truth, replacing it.
    static void readTruthInto(::uhd::usrp::multi_usrp& usrp, DeviceTruth& truth, std::size_t channel = 0UZ) { capture::uhd::readTruthInto(usrp, truth, Direction::Transmit, channel); }

    /*| contract: the transmit control surface from probed truth — the gain elements, the
            connector and the analog filter. Gain elements, ranges and bandwidth differ per USRP
            model and daughterboard, so there is no static table.
        frame: heldBandwidthHz above zero carries the width the analog filter holds on a running
            block and becomes the filter control's default there. Zero leaves the default at the
            rate-derived value the rate applier programs, the only value a caller drawing a
            surface for a stopped device has.
        frame: clockInForceHz is the master clock a running block holds, zero where UHD
            chooses. Without it the clock is the one an open with ctx.deviceParams fixes.
            wireFormat is the packing the ladder is cut for: the format a running block holds,
            or where empty ctx.wireFormat, the one an unstarted block holds staged or set.
    */
    static std::vector<ControlDesc> describeControls(const DeviceTruth& t, const TruthContext& ctx, double heldBandwidthHz = 0.0, std::optional<double> clockInForceHz = std::nullopt,
                                                     std::string_view wireFormat = {}, std::size_t channelCount = 1UZ) {
        std::vector<ControlDesc> out = gainElementControls(t, "gain_elements");
        /*| frame: the connector, as an index into the device's own list. A model with one port
                states one entry, which a caller draws as a single choice rather than as a
                control it can move. A host writes the name of the option, which choices
                carries, into output.
        */
        if (t.antennas.size() > 1UZ) {
            ControlDesc c;
            c.id          = "ANTENNA";
            c.label       = "TX connector";
            c.kind        = 3;
            c.min         = 0.0;
            c.max         = static_cast<double>(t.antennas.size() - 1UZ);
            c.step        = 1.0;
            c.options     = t.antennas;
            const auto it = std::ranges::find(t.antennas, chooseAntenna(t.antennas, t.antenna));
            c.defValue    = it == t.antennas.end() ? 0.0 : static_cast<double>(std::distance(t.antennas.begin(), it));
            c.isGain      = false;
            c.setting     = "output";
            c.choices     = t.antennas;
            out.push_back(std::move(c));
        }
        if (auto bandwidth = bandwidthControl(t, ctx, heldBandwidthHz); bandwidth.has_value()) {
            out.push_back(std::move(*bandwidth));
        }
        appendLadderAndCoverage(out, t, clockInForceHz.value_or(clockInForceAtOpen(::uhd::device_addr_t(ctx.deviceParams), t)), validWireFormat(std::string(wireFormat.empty() ? std::string_view(ctx.wireFormat) : wireFormat)), kDefaultRateHz, kDefaultFrequencyHz,
                                channelCount);
        return out;
    }

    /*| contract: the connector to ask the device for: the one named where the device offers
            it, TX/RX where it does not and the device offers TX/RX, and the device's first
            entry otherwise. Empty where the device offers nothing, which leaves the connector
            where it is.
        why: TX/RX rather than whatever the device came up on, because it is the port a B2xx
            transmits from. A model whose ports are named otherwise would transmit from its
            default port with the name written in, which on a multi-port model is a different
            connector than the one the cable is on.
        verified-by: sink.uhd-antenna-and-bandwidth
    */
    static std::string chooseAntenna(const std::vector<std::string>& offered, const std::string& wanted) {
        if (offered.empty()) {
            return {};
        }
        if (std::ranges::find(offered, wanted) != offered.end()) {
            return wanted;
        }
        if (std::ranges::find(offered, std::string("TX/RX")) != offered.end()) {
            return "TX/RX";
        }
        return offered.front();
    }

    /*| contract: the smallest transmit queue this block is driven through, in samples: eight of
            the streamer's own maximum send, and 4096 samples where the streamer states a
            smaller one or none at all.
        why: the queue is a quarter of a second at the rate in force, and at a low rate that is
            fewer samples than a handful of sends place. Eight sends leaves the drain whole
            chunks to hand over on every pass.
        frame: it is not 2^19 samples. That floor is a quarter of a second at 2 MS/s and 2.62 s
            at the 250 kS/s a B205mini also runs, and every wait this block makes is sized from
            the queue. A B205mini's streamer states 2040 samples over USB and an N210's 363 over
            the network.
        verified-by: sink.uhd-the-queue-follows-the-rate
    */
    static std::size_t ringFloorSamples(std::size_t maxSendSamples) {
        constexpr std::size_t kSendsHeld    = 8UZ;
        constexpr std::size_t kLeastSamples = 4096UZ;
        return std::max(kLeastSamples, kSendsHeld * maxSendSamples);
    }

    /*| contract: the most samples one send carries: 10 ms at rateHz, rounded down to whole
            frames of maxSendSamples, at least one frame. One frame where rateHz is at or below
            zero, or NaN.
        why: the drain hands the streamer the whole contiguous span the queue holds, and UHD
            cuts it into frames. The block's own work runs once per send. The cap bounds how
            long one send keeps the drain from a pause or a stop. Whole frames leave at most
            one short packet per send.
        verified-by: sink.uhd-a-send-takes-the-span-up-to-the-cap
    */
    static std::size_t sendCapSamples(double rateHz, std::size_t maxSendSamples) {
        constexpr double  kSendSeconds = 0.010;
        const std::size_t frame        = std::max<std::size_t>(maxSendSamples, 1UZ);
        if (!(rateHz > 0.0)) {
            return frame;
        }
        const auto samples = static_cast<std::size_t>(std::min(rateHz * kSendSeconds, 1.0e15));
        return std::max(frame, samples / frame * frame);
    }

    /*| contract: the bytes the open device can hold between the host and the air, as the
            address the device was opened with states them: the send_buff_size it states, or
            kDeviceHeldBytes where it states none or a value that fails to parse, is below one
            or is infinite; plus num_send_frames frames of send_frame_size where it states both
            above zero.
        frame: send_buff_size in the open address is the one figure for the device's transmit
            buffer that UHD gives the host. An N-series takes it as the window its flow control
            lets the host run ahead of the transmit DSP. With none stated, that window is the
            unit's SRAM. A network device's host socket holds that many bytes ahead of the
            device.
        frame: the send frames are the host's transport, filled before the device takes them.
            At 61.44 MS/s the B2xx rule states 513 frames of 8176 bytes, 4 MiB, four times the
            1 MiB assumed for the device itself.
        verified-by: sink.uhd-the-stop-bound-reads-the-stated-buffer
    */
    static std::size_t deviceHeldBytesFor(const ::uhd::device_addr_t& address) {
        const double frames     = addressNumber(address, "num_send_frames");
        const double frameBytes = addressNumber(address, "send_frame_size");
        const double hostBytes  = frames >= 1.0 && frameBytes >= 1.0 && std::isfinite(frames * frameBytes) ? std::min(frames * frameBytes, 1.0e15) : 0.0;
        double       bytes      = addressNumber(address, "send_buff_size");
        if (!(bytes >= 1.0) || !std::isfinite(bytes)) {
            bytes = static_cast<double>(kDeviceHeldBytes);
        }
        return static_cast<std::size_t>(std::min(bytes, 1.0e15) + hostBytes);
    }

    /*| contract: why this block cannot start at rateHz, or an empty string where it can. The
            device states its own rate set and UHD coerces inside it, so the one refusal this
            block can make without the device is a rate that is not a positive number.
        trap: a rate that is not positive asks the rate applier for nothing, and the applier is
            the only body that reads the device's coverage. Left to run, the block transmits at
            whatever rate and frequency the previous program left the radio on.
        verified-by: sink.uhd-refuses-a-rate-that-is-not-a-positive-number
    */
    static std::string startRefusal(double rateHz) {
        if (!(rateHz > 0.0)) {
            return text::notPositive(rateHz, "Hz");
        }
        return {};
    }

    // ---- counters and status --------------------------------------------------------------

    bool deviceUp() const { return _deviceUp.load(std::memory_order_acquire); }

    // The widest correction the check takes, in ppm either way, as the source's.
    static constexpr double kMaxCorrectionPpm = 1000.0;

    /*| contract: refuse what no USRP transmits on, whatever unit the sink opens: a frequency
            that is not a finite number.
        verified-by: sink.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
    */
    static std::optional<gr::Refused> widestRefusal(const Settings& s) {
        if (std::ranges::any_of(s.frequency.value, [](double hz) { return !std::isfinite(hz); })) {
            return gr::Refused(s.frequency, text::kNotFinite);
        }
        return std::nullopt;
    }

    // A copy of what the check reads of the open unit, taken under _probedMutex.
    ProbedDomain probedDomain() const {
        std::lock_guard lock(_probedMutex);
        return _probed;
    }

    /*| contract: the static description of the transmit side of the unit a domain describes,
            from the tables the check and the hook read, as the source's states. For a domain no
            open read, each domain is the widest of the family, or no bound where no figure covers every model. The gains carry a caution, since the
            sink radiates. The text depends on the domain alone, never on the settings.
        verified-by: sink.uhd-describes-the-model-it-drives,
            sink.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
    */
    static description::Document descriptionFor(const ProbedDomain& probed) {
        using description::Domain;
        const Settings      defaults{};
        const DescribedUnit u{.probed = probed.probed, .truth = &probed.truth, .coverage = probed.coverage, .rateHz = probed.rateHz, .channels = probed.channels};
        const std::string   snap  = u.probed ? std::string("nearest") : std::string{};
        const std::string   power = "Radiates the input at the gain set. A transmission needs a license or a shielded load.";

        description::Document doc;
        doc.direction = std::string(description::kOut);
        doc.title     = titleOf(u, "transmitter");
        doc.comments  = {"gains is the overall gain of each channel. UHD spreads it over the elements, and gain_elements then states each element.",
             "A stream of two channels feeds the second listed channel from in2."};
        doc.whole = {
            {.key = "device_parameter", .details = "The value is a UHD device address, such as serial=<serial> or type=b200. An empty value opens the first unit found.", .takes = Domain::text(),
             .change = radio::changeOf(defaults.device_parameter), .defaultValue = radio::defaultOf(defaults.device_parameter.value)},
            {.key = "sample_rate", .details = "A rate that no master clock of the unit reaches fails the start.", .unit = "S/s", .takes = rateDomain(u), .shared = true,
             .change = radio::changeOf(defaults.sample_rate), .snap = "nearest", .affects = {"frequency", "lo_offset", "bandwidth"}, .defaultValue = radio::defaultOf(defaults.sample_rate.value)},
            {.key = "frequency_correction", .details = "The correction scales the tune and leaves the sample rate as it is. A positive value states a reference that runs fast.", .unit = "ppm",
             .takes = Domain::rangeOf(-kMaxCorrectionPpm, kMaxCorrectionPpm), .defaultValue = radio::defaultOf(defaults.frequency_correction.value)},
            {.key = "subdev", .description = "Chooses which frontends of the unit transmit, in channel order.", .details = "The form is slot:frontend, such as A:A. An empty value keeps the unit's own.", .takes = Domain::text(),
             .change = radio::changeOf(defaults.subdev), .affects = {"channels"}, .defaultValue = radio::defaultOf(defaults.subdev.value)},
            {.key = "channels", .description = "Picks the device channels the block feeds from in and in2.", .details = "The list holds one or two channels, none twice.",
             .takes = channelsDomain(u), .change = radio::changeOf(defaults.channels), .defaultValue = radio::defaultOf(defaults.channels.value)},
            {.key = "wire_format", .description = "Chooses the sample format on the link, sc16 or sc8.", .details = "The value sc8 carries twice the rate of sc16 at half the resolution.", .takes = Domain::namesOf(wireFormats()),
             .change = radio::changeOf(defaults.wire_format), .defaultValue = radio::defaultOf(defaults.wire_format.value)},
            {.key = "clock_source", .description = "Decides which 10 MHz reference the unit follows.", .details = "An empty value keeps the unit's own selection.",
             .takes = sourcesDomain(u, probed.truth.clockSources), .shared = true, .change = radio::changeOf(defaults.clock_source), .defaultValue = radio::defaultOf(defaults.clock_source.value)},
            {.key = "time_source", .description = "Decides where the PPS edge the device time latches on comes from.", .details = "An empty value keeps the unit's own selection.",
             .takes = sourcesDomain(u, probed.truth.timeSources), .shared = true, .change = radio::changeOf(defaults.time_source), .defaultValue = radio::defaultOf(defaults.time_source.value)},
            {.key = "master_clock_rate", .description = "Fixes the converter clock the sample rates divide.", .details = "A value of 0 lets UHD choose the clock for the sample rate.", .unit = "Hz",
             .takes = clockDomain(u), .shared = true, .change = radio::changeOf(defaults.master_clock_rate), .affects = {"sample_rate"}, .defaultValue = radio::defaultOf(defaults.master_clock_rate.value)},
            {.key = "send_frame_size", .description = "Fixes the bytes of one send frame on the link.", .details = "A value of 0 gives a B2xx frames of 1 ms, and leaves other units to UHD.", .unit = "B",
             .takes = Domain::rangeOf(std::nullopt, std::nullopt), .change = radio::changeOf(defaults.send_frame_size), .defaultValue = radio::defaultOf(defaults.send_frame_size.value)},
            {.key = "num_send_frames", .description = "Fixes how many send frames the transport holds.", .details = "A value of 0 gives a B2xx 20 ms of frames, and leaves other units to UHD.",
             .takes = Domain::rangeOf(std::nullopt, std::nullopt), .change = radio::changeOf(defaults.num_send_frames), .defaultValue = radio::defaultOf(defaults.num_send_frames.value)},
            {.key = "send_buff_size", .description = "Fixes the bytes of the send socket buffer.", .details = "A value of 0 lets UHD choose.", .unit = "B", .takes = Domain::rangeOf(std::nullopt, std::nullopt),
             .change = radio::changeOf(defaults.send_buff_size), .defaultValue = radio::defaultOf(defaults.send_buff_size.value)},
            {.key = "queue_duration", .description = "Bounds how much time the queue in front of the radio holds.", .unit = "s", .takes = Domain::rangeOf(std::nullopt, std::nullopt),
             .change = radio::changeOf(defaults.queue_duration), .defaultValue = radio::defaultOf(defaults.queue_duration.value)},
            {.key = "queue_max_bytes", .description = "Bounds the bytes the queue in front of the radio holds.", .unit = "B", .takes = Domain::rangeOf(std::nullopt, std::nullopt),
             .change = radio::changeOf(defaults.queue_max_bytes), .defaultValue = radio::defaultOf(defaults.queue_max_bytes.value)},
            {.key = "thread_priority", .description = "Raises the transmit thread to a real-time priority.", .details = "The scale runs from 0 to 1. A value of 0 keeps the priority the system gives.",
             .takes = Domain::rangeOf(std::nullopt, std::nullopt), .change = radio::changeOf(defaults.thread_priority), .defaultValue = radio::defaultOf(defaults.thread_priority.value)},
            {.key = "cpu", .description = "Pins the transmit thread to one processor.", .details = "A value of -1 keeps the system's choice.", .takes = Domain::rangeOf(std::nullopt, std::nullopt),
             .change = radio::changeOf(defaults.cpu), .defaultValue = radio::defaultOf(defaults.cpu.value)},
        };
        // The LO and the filter, under common where the unit holds one for the direction, as on the source.
        const bool                        oneFrontend = u.probed && holdsOneFrontendPerDirection(probed.truth);
        std::vector<description::Setting> frontend{
            {.key = "frequency", .details = u.probed ? "The coverage is the unit's at the rate in force. An LO offset narrows it where the frontend cannot reach the center plus the offset."
                                                     : "On a B200-series unit both channels share one LO, and the list takes one entry once the unit is read.",
             .unit = "Hz", .takes = frequencyDomain(u), .defaultValue = radio::defaultOf(defaults.frequency.value)},
            {.key = "lo_offset", .description = "Moves the RF frontend and its LO leakage off the center.", .details = "A value of 0 lets UHD place the frontend. Each tune bounds it to half the rate either side. The setting keeps the value asked.",
             .unit = "Hz", .takes = loOffsetDomain(u), .snap = snap, .affects = {"frequency", "bandwidth"}, .defaultValue = radio::defaultOf(defaults.lo_offset.value)},
            {.key = "bandwidth", .description = "Narrows or widens the analog filter after the converter.", .details = "A value of 0 lets the filter follow the rate and twice the LO offset.", .unit = "Hz",
             .takes = bandwidthDomain(u), .defaultValue = radio::defaultOf(defaults.bandwidth.value)},
        };
        if (oneFrontend) {
            for (description::Setting& f : frontend) {
                f.details += " The unit holds one for both channels, and the list takes one entry.";
                f.shared = true;
            }
        }
        for (std::size_t i = 0; i < describedChannels(u); ++i) {
            doc.channel.push_back({.name = std::to_string(i),
                .settings = {
                    {.key = "gains", .details = "UHD spreads the value over the elements of the chain.", .unit = "dB", .takes = gainDomain(u), .snap = snap, .affects = {"gain_elements"}, .caution = power,
                     .defaultValue = radio::defaultOf(defaults.gains.value)},
                    {.key = "output", .description = "Chooses the connector the channel transmits on.", .details = "An empty list keeps the unit's own connector.", .takes = pathDomain(u, "output"),
                     .defaultValue = radio::defaultOf(defaults.output.value)},
                    {.key = "gain_elements", .details = "A write moves `gains`, which then states the overall gain.", .unit = "dB", .takes = elementsDomain(u), .snap = snap, .affects = {"gains"}, .caution = power,
                     .defaultValue = radio::defaultOf(defaults.gain_elements.value)},
                },
                .sensors = channelSensors(false, u)});
            if (!oneFrontend) {
                doc.channel.back().settings.insert(doc.channel.back().settings.end(), frontend.begin(), frontend.end());
            }
            doc.channel.back().sensors.push_back(description::currentFrequencySensor()); // one entry per listed channel, whether or not the frontend is shared
        }
        if (oneFrontend) {
            doc.whole.insert(doc.whole.end(), frontend.begin(), frontend.end());
        }
        using ST    = description::SensorType;
        doc.sensors = description::txStreamSensors<Status>("The name of the motherboard, as UHD states it.");
        doc.sensors.insert(doc.sensors.end(), {
            {.key = "underrun_events", .description = "Counts the gaps in the transmission the unit reported since the start.", .unit = "events", .type = ST::integer},
            {.key = "sequence_errors", .description = "Counts the packets the link lost since the start.", .unit = "packets", .type = ST::integer},
            {.key = "late_packets", .description = "Counts the packets that reached the unit after their time.", .unit = "packets", .type = ST::integer},
            {.key = "burst_acks", .description = "Counts the bursts the unit acknowledged since the start.", .unit = "events", .type = ST::integer},
            {.key = "unsent_at_stop", .description = "Counts the samples the last stop left unsent.", .unit = "samples", .type = ST::integer},
            {.key = "queued_samples", .description = "Counts the samples waiting in front of the radio.", .unit = "samples", .type = ST::integer},
        });
        std::ranges::move(transportSensors(false), std::back_inserter(doc.sensors));
        doc.sensors.push_back({.key = "current_bandwidth", .description = "Reports the width the analog filter settled on.", .details = std::string(description::kNotStatedNumber), .unit = "Hz", .type = ST::number, .resolution = 1000.0});
        std::ranges::move(unitFactSensors(), std::back_inserter(doc.sensors));
        std::ranges::move(unitSensors(u), std::back_inserter(doc.sensors));
        return doc;
    }

    // The sink's description before any open, defined after the class, which it needs whole.
    static std::string closedRadio();

    /*| contract: as Source::publishRadio(): the sink's description goes out where its text
            moved, from start(): at its entry where forgetOtherUnit() forgets the unit, and right
            after the open read the unit. A stop keeps the text of the last unit read.
        verified-by: sink.uhd-describes-the-model-it-drives
    */
    void publishRadio() {
        std::string text = description::render(radioDescription());
        if (text != _servedRadio) {
            _servedRadio = text;
            this->publish(description::kStatusKey, std::move(text));
        }
    }

    // The hook leaves its settings in _heldSettings at each return.
    struct HeldKept {
        Sink&           block;
        const Settings& s;
        HeldKept(Sink& owner, const Settings& settings) : block(owner), s(settings) {}
        HeldKept(const HeldKept&)            = delete;
        HeldKept& operator=(const HeldKept&) = delete;
        ~HeldKept() {
            std::lock_guard lock(block._probedMutex);
            block._heldSettings = s;
        }
    };

    // As Source::forgetOtherUnit(), at the entry of start().
    void forgetOtherUnit() {
        {
            std::lock_guard lock(_probedMutex);
            if (!_probed.probed || _probed.deviceParameter == settings.device_parameter.value) {
                return;
            }
            _probed = {};
        }
        publishRadio();
    }

    // The description the sink serves: of the last unit an open read, or the widest.
    description::Document radioDescription() const {
        std::lock_guard lock(_probedMutex);
        return descriptionFor(_probed);
    }

    /*| contract: always zero for this family.
        why: a USRP keys down for a gap and reports it as an event with no length.
            underrunEvents() counts the gaps.
    */
    std::uint64_t underrunSamples() const { return _counters.underrunSamples.load(std::memory_order_relaxed); }

    /*| contract: transmit gaps the device itself reported since the run started: one per event
            the radio raised, and not a count of samples.
        frame: the events counted are a starved transmitter and a packet that ran out mid-way. A
            packet the link lost is counted by sequenceErrors() instead.
    */
    std::uint64_t underrunEvents() const { return _counters.underrunEvents.load(std::memory_order_relaxed); }

    /*| contract: packets the device reported lost on the link from the host since the run
            started, one per message carrying a sequence error in or out of a burst.
        why: a host that stopped feeding the radio and a link that dropped a packet have
            different answers. An N210's Ethernet link moves this count.
        verified-by: sink.uhd-counts-transmit-events-by-bit
    */
    std::uint64_t sequenceErrors() const { return _sequenceErrors.load(std::memory_order_relaxed); }

    /*| contract: packets the device reported as arriving after the time they carried, since the
            run started. A send carries a time only from a tx_time tag.
        verified-by: sink.uhd-counts-transmit-events-by-bit
    */
    std::uint64_t latePackets() const { return _latePackets.load(std::memory_order_relaxed); }

    /*| contract: always zero for this family.
        why: a pause ends the burst and keeps the queue, and the samples it holds go out when
            the block resumes.
    */
    std::uint64_t discardedAtHoldSamples() const { return _counters.discardedAtHold.load(std::memory_order_relaxed); }

    /*| contract: samples the last stop could not get out, from the queue it was still holding
            when its deadline expired. Zero for a stop that played the queue out.
        why: a burst that ended early and one that played whole leave the same silence behind
            them, so nothing else can tell them apart.
    */
    std::uint64_t unsentAtStopSamples() const { return _counters.unsentAtStop.load(std::memory_order_relaxed); }

    /*| contract: ends of burst the device acknowledged since the run started: one per burst whose
            last sample left the radio, a pause and a stop each ending one. With
            two channels an end counts once both chains have acknowledged it, and with one
            channel every acknowledgment counts, whichever chain it names.
        why: each transmit chain of a stream acknowledges an end of burst on its own.
        verified-by: sink.uhd-counts-transmit-events-by-bit
        verified-by: sink.uhd-two-channels-send-together
    */
    std::uint64_t burstAcks() const {
        const std::uint64_t first  = _burstAcksOn[0].load(std::memory_order_acquire);
        const std::uint64_t second = _burstAcksOn[1].load(std::memory_order_acquire);
        return _channelCount.load(std::memory_order_acquire) > 1UZ ? std::min(first, second) : first + second;
    }

    /*| contract: what the device said about the end of burst the last stop placed: NoneOpen where
            no burst was open at the stop, Acknowledged where the stop's own acknowledgment
            arrived inside burstAckBoundMs, Unconfirmed where it did not, and NotPlaced where the
            send placed no end and the carrier stayed up. A start sets it back to NoneOpen.
        why: the acknowledgment is the one statement that the tail of a burst left the radio.
            unsentAtStopSamples() counts the queue alone, and a stop that releases the device
            without the acknowledgment cannot tell a tail that went out from one still in the
            device's own buffer.
        verified-by: sink.uhd-a-stop-waits-for-its-own-acknowledgment
    */
    BurstEnd stopBurstEnd() const { return _stopBurstEnd.load(std::memory_order_acquire); }

    /*| contract: a bound and not a count: the samples the device can still hold, where the last
            stop gave up its wait for the acknowledgment or could not place its end of burst,
            and zero where the device acknowledged the end or no burst was open. A start sets it
            back to zero.
        frame: deviceHeldBytesFor the address the device was opened with, over the bytes one
            sample takes in the wire format in force. With no send buffer and no send frames
            stated that is kDeviceHeldBytes, 262144 samples in sc16 and 524288 in sc8; the B2xx
            rule's frames at 61.44 MS/s add 1048572 in sc16.
        why: every count this block states measures samples the block itself held, and a caller
            moving a stream position back by the counts moves back over no air. What the device
            holds is a debt no reading of this block can measure, so it is stated as a bound
            beside the counts and added to none of them.
        verified-by: sink.uhd-a-stop-waits-for-its-own-acknowledgment
    */
    std::uint64_t unconfirmedByFlushBoundSamples() const { return _unconfirmedBound.load(std::memory_order_acquire); }

    // Samples the queue in front of the streamer still holds.
    std::uint64_t queuedSamples() const { return static_cast<std::uint64_t>(ringElements()); }

    // The queue's own fill, bounded by the capacity published beside the ring rather than by
    // the storage a start replaces.
    std::size_t ringElements() const { return ringFillBounded(_ring, _ringCapacity.load(std::memory_order_acquire)); }

    // Whether a pause has ended the burst and no resume has followed it.
    bool carrierHeld() const { return _held.load(std::memory_order_acquire); }

    /*| frame: the status readers below take the control mutex with this deadline and answer the
            block-is-down value where they cannot get it. The blocking form waits for whatever
            the mutex is held for, and a device call holds it for as long as the device takes
            to answer: a window that stops for that long is worse than a reading that did not
            arrive.
        contract: an empty answer means the reading did not arrive and is asked for again. It
            does not say the device has gone; deviceUp() says that, and it takes no lock.
        verified-by: ctrlguard.a-bounded-wait-gives-up-and-holds-no-lock
    */
    static constexpr std::chrono::milliseconds kStatusWait{2};

    /*| contract: what the device said about itself when this block opened it, with the tuner
            coverage the rate and the filter in force give, as the peer source states it. An
            empty record while the block is down or the control mutex is busy.
        verified-by: controls.uhd-the-stated-coverage-is-the-coverage-in-force
    */
    DeviceTruth deviceTruth() const {
        CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
        if (!guard) {
            return {};
        }
        DeviceTruth t = _openTruth;
        if (!_freqRanges.empty()) {
            t.freqRanges = _freqRanges;
        }
        return t;
    }

    // The analog filter width the device settled on, in Hz, read from it after every write.
    double analogBandwidthHz() const {
        CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
        return guard ? _bwCurHz : 0.0;
    }

    /*| contract: the center frequency the last accepted tune was made for, in the caller's own
            frame, and zero while the block is down.
        why: the tuner is commanded the request scaled by the reference correction, and the
            read-back is carried back out of that scale, so a caller can write the stated value
            back and reach the same frequency.
    */
    double tunedRfHz() const {
        CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
        return guard ? _appliedRequestHz : 0.0;
    }

    // The wire format the running streamer was built with. A setting's change reaches the
    // streamer at the next start, so between the two they differ.
    std::string wireFormatInForce() const {
        CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
        return guard ? _wireFormat : std::string{};
    }

    /*| contract: what a status line calls this sink, naming what the device accepted. One line,
            no trailing period, and empty while the block is down or the control mutex is busy.
        trap: every number here is a mirror the appliers left under the control mutex and not a
            settings member.
    */
    std::string describe() const {
        CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
        if (!guard) {
            return {};
        }
        if (_actualAntenna.empty()) {
            return std::format("usrp {:.6f} MHz, gain {:.1f} dB", _appliedRequestHz / 1.0e6, _actualGainDb);
        }
        if (_bwCurHz > 0.0) {
            return std::format("usrp {:.6f} MHz, gain {:.1f} dB, {}, filter {:.3f} MHz", _appliedRequestHz / 1.0e6, _actualGainDb, _actualAntenna, _bwCurHz / 1.0e6);
        }
        return std::format("usrp {:.6f} MHz, gain {:.1f} dB, {}", _appliedRequestHz / 1.0e6, _actualGainDb, _actualAntenna);
    }

    /*| contract: the send transport in use: the frames and socket buffer the open address asked
            for, by the caller or by the B2xx rule, or UHD's defaults for the kind, the frame the
            streamer chose, and the rate in force. No frame before the streamer exists or after
            it has gone. A unit another block of the process opened first runs on that block's
            transport: the reading says so and gives no frame count.
        verified-by: controls.uhd-the-send-depth-is-stated-in-time
    */
    TransportDepth sendDepth() const {
        std::lock_guard lock(_ctrlMutex);
        return sendDepthFor(_sendFramesAsked, _sendBuffAsked, _openTruth.deviceKind, _maxSendSamples, _rateActualHz, _wireFormat, _sendFramesByRule, _channels.size(), _joined);
    }

    // The one line a log gives the unit the sink opened, from the record of its open.
    std::string identity() const {
        CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
        return guard ? _openTruth.describe() : std::string{};
    }

    // The sink publishes the facts of the unit it opened, each a reading, from the same record.
    void publishUnit() {
        DeviceTruth truth;
        {
            CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
            if (!guard) {
                return;
            }
            truth = _openTruth;
        }
        publishUnitFacts(truth, [this](std::string_view key, gr::pmt::Value value) { this->publish(key, std::move(value)); });
    }

    // Whether a start's reference wait may go on: false from a teardown's first step until the
    // next start.
    bool referenceWaitLive() const { return !_stopping.load(std::memory_order_acquire); }

    // The sweep kinds, named on the block the way a caller asks for them.
    using SensorSweep = capture::uhd::SensorSweep;

    /*| contract: one sweep of the device's own sensors, read through the sweep both blocks
            share — the motherboard's, the transmit frontend's of each running channel with
            lo_locked among them, and the reference and timing selections. False, reading nothing, while
            the device is down, while the control mutex is busy, or where the device goes down
            mid-sweep. Full is every sensor; Brief is the ones the first sweep of the run
            measured as cheap. It runs on the sensor thread.
        why: a graph that transmits alone has no receive block beside it to read the device,
            and the reference lock and the transmit synthesizer's lock are the readings that
            say a burst is on frequency.
        trap: the control mutex is held only to snapshot the handle, and every device read runs
            outside it, as in the receive block: a GPSDO's full sweep takes the better part of a
            second. _sensorMutex bounds the life of the snapshot, the teardown taking it before
            it releases the device, and the cleared _deviceUp aborts a sweep between two reads.
    */
    bool sweepDevice(std::vector<SensorReading>& out, SensorSweep sweepKind) const {
        out.clear();
        std::lock_guard               sweep(_sensorMutex);
        ::uhd::usrp::multi_usrp::sptr usrp;
        {
            CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
            if (!guard) {
                return false;
            }
            usrp = _usrp; // shared: the device outlives a teardown that races this sweep
        }
        return usrp != nullptr && sweepDeviceSensors(out, *usrp, sweepKind);
    }

    /*| contract: publish this block's own counts, its queue and its send transport as the
            Status values a host reads.
        verified-by: sink.uhd-a-stop-reads-not-stated
    */
    void publishReadings() {
        this->publish("underrun_events", underrunEvents());
        this->publish("sequence_errors", sequenceErrors());
        this->publish("late_packets", latePackets());
        this->publish("burst_acks", burstAcks());
        this->publish("unsent_at_stop", static_cast<std::uint64_t>(unsentAtStopSamples()));
        this->publish("queued_samples", static_cast<std::uint64_t>(queuedSamples()));
        const TransportDepth depth = sendDepth();
        this->publish("transport_depth", depth.framesReading());
        this->publish("socket_buffer", depth.bufferReading());
        this->publish("current_bandwidth", analogBandwidthHz() > 0.0 ? analogBandwidthHz() : description::kNotRead);
    }

    /*| contract: the sink's held device readings, each under its own status key, from the
            sensor thread. lo_locked is a list of one word per channel of _channels where the
            frontend of the unit this start read lists the sensor, and the empty list where it
            lists none, before the open has read a unit and from a stop on. start() calls it
            with no reading once the open has read the unit, ahead of the reference wait and
            of the sensor thread: a channel whose lock the frontend lists reads unread until
            the first sweep, and no sweep is written over.
        verified-by: sink.uhd-a-unit-states-the-sensors-it-lists
    */
    void publishSensors(std::span<const SensorReading> held) {
        publishSensorReadings(held, _channels, Direction::Transmit, {.loLocked = _loLockStated.load(std::memory_order_acquire)}, [this](std::string_view key, gr::pmt::Value value) { this->publish(key, std::move(value)); });
    }

    /*| contract: publish each reading the unit states while the sink sends as not stated: every
            device sensor unread, NaN or empty as publishSensorReadings leaves an empty set,
            lo_locked the empty list, and transport_depth, socket_buffer and current_bandwidth
            NaN. It clears _loLockStated: the block holds no unit whose frontend lists the lock.
            start() calls it at its entry, right behind its write of starting and before the
            open, and stop() once the unit is released, behind its state word. A stopped block
            reads what a starting one does, behind a run, behind a failed start and at a second
            stop alike. The stream state, the counts and the unit's facts are not touched.
        frame: start()'s and stop()'s threads, each after the teardown has joined the sensor
            thread.
        why: a host reads the block while the open waits. The start states each reading itself
            and rests on no stop before it. Under streaming a device sensor still reads not
            stated until the sensor thread's first sweep.
        trap: the case of a start that fails at its open holds the publish ahead of the open and
            behind the state word, on a block that reads streaming at the entry. The lifecycle
            enters a start at stopped or failed.
        verified-by: sink.uhd-a-stop-reads-not-stated,
            sink.uhd-a-start-that-fails-at-its-open-reads-not-stated
    */
    void publishNotStated() {
        _loLockStated.store(false, std::memory_order_release);
        publishSensors({});
        this->publish("transport_depth", description::kNotRead);
        this->publish("socket_buffer", description::kNotRead);
        this->publish("current_bandwidth", description::kNotRead);
        _current.close(*this, {{kCurrentSampleRateSensor, description::kNotRead}, {kCurrentFrequencySensor, std::vector<double>{}}});
    }

    void currentIs(std::string_view key, const gr::pmt::Value& value, std::string_view reason) { this->publish(key, value, reason); }

    /*| contract: the transmit chain's rate and tune as the current_ readings, each
            with its reason where it lies further than kReadingToleranceHz from the value
            set: kept for the work call from the settings hook, published at once from the
            start. The caller holds _ctrlMutex.
    */
    void stateCurrentLocked(const Settings& set, bool fromHook) {
        if (_rateActualHz > 0.0) {
            _current.report(*this, fromHook, kCurrentSampleRateSensor, _rateActualHz, holdsAsSet(_rateActualHz, set.sample_rate.value) ? std::string_view{} : text::kNearestRate);
        }
        if (_appliedRequestHz > 0.0) {
            const std::vector<double> held = heldEachLocked();
            _current.report(*this, fromHook, kCurrentFrequencySensor, held, !eachHoldsAsSet(held, set.frequency.value) ? text::kTuneInForce : std::string_view{});
        }
    }

    // The stream state a host reads moves to word, by a publish alone.
    void streamStateIs(std::string_view word, std::string_view reason = {}) { this->publish(kStreamStateSensor, std::string(word), reason); }

    /*| contract: the readings are due once a second on the work call's thread, which publishes
            them and asks the sensor thread for a brief sweep, and for a whole sweep every tenth
            time. It waits on nothing.
    */
    void readingsDue() {
        const auto now = std::chrono::steady_clock::now();
        if (now < _readingsAt) {
            return;
        }
        _readingsAt = now + std::chrono::seconds(1);
        publishReadings();
        _sensorCache.request(++_sweepsMade % 10U == 0U ? SensorSweep::Full : SensorSweep::Brief);
    }

    /*| frame: how long one sensor read may take at the first sweep of a run and still belong in
            the brief set, in milliseconds. That sweep runs beside a streaming drain, where a read
            of ref_locked or lo_locked waits behind the samples on the link or behind other
            threads on a loaded host. A GPSDO's records take about 180 ms each and stay out.
        why: a name the timing drops stays out of every brief sweep of the run, and the lock
            readings are the ones a brief sweep exists for.
    */
    static constexpr double kFirstSweepSensorLimitMs = 50.0;

    /*| contract: the device's part of a sweep on usrp. The first sweep of a run times the sensor
            names outside _ctrlMutex and keeps them, and every sweep reads the names kept. False
            with nothing kept where the device goes down meanwhile or the control mutex stays
            busy. The caller holds _sensorMutex.
        why: timing the names is one read of every sensor, about 700 ms on an N210 with a GPSDO.
            Made in the start under the control mutex, it lengthened every transmit start and
            held a stop behind it, for readings a transmit caller may never ask for.
    */
    template <typename Usrp>
    bool sweepDeviceSensors(std::vector<SensorReading>& out, Usrp& usrp, SensorSweep sweepKind) const {
        const auto  live = [this] { return _deviceUp.load(std::memory_order_acquire); };
        SensorNames names;
        bool        named = false;
        {
            CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
            if (!guard) {
                return false;
            }
            names = _sensorNames;
            named = _sensorNamesTaken;
        }
        if (!named) {
            names        = sensorNamesOf(usrp, Direction::Transmit, "uhd::Sink", kFirstSweepSensorLimitMs, live, _channels.front());
            names.others = {std::next(_channels.begin()), _channels.end()};
            CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
            if (!guard) {
                return false;
            }
            _sensorNames      = names;
            _sensorNamesTaken = true;
        }
        return readDeviceSensors(out, usrp, names, Direction::Transmit, sweepKind, live);
    }

    // ---- lifecycle --------------------------------------------------------------------------

    // The address this block opens the device with, the settings folded into the selector.
    ::uhd::device_addr_t openAddress() const {
        return ::uhd::device_addr_t(withDeviceArgs(settings.device_parameter.value, settings.master_clock_rate, Direction::Transmit, settings.send_frame_size, settings.num_send_frames, settings.send_buff_size));
    }

    /*| contract: open the device, put it on the rate, the center, the gain, the connector and
            the filter the settings ask for, build the streamer and start the drain. A failure
            releases the device and throws its reason. Each value the device took that differs
            from the value set is published beside it, with the reason.
        frame: core applies the values set while stopped on this thread before start(), and
            start() reads the Settings member before the drain exists.
    */
    void start() {
        const Settings& cfg = settings;
        std::ignore         = hardwareTeardown();
        streamStateIs(stream_state::kStarting); // ahead of each value put back
        publishNotStated();
        forgetOtherUnit();
        _stopping.store(false, std::memory_order_release);
        _counters.reset();
        _drainDead.store(false, std::memory_order_release);
        _bursting.store(false, std::memory_order_release);
        dropBurstMarks();
        _burstTagReported = false;
        _held.store(false, std::memory_order_release);
        _drainParked.store(false, std::memory_order_release);
        for (auto& acks : _burstAcksOn) {
            acks.store(0, std::memory_order_release);
        }
        _sequenceErrors.store(0, std::memory_order_relaxed);
        _latePackets.store(0, std::memory_order_relaxed);
        _endsPlaced.store(0, std::memory_order_release);
        _unconfirmedBound.store(0, std::memory_order_release);
        _stopBurstEnd.store(BurstEnd::NoneOpen, std::memory_order_release);
        {
            std::lock_guard lock(_ctrlMutex);
            // A fresh multi_usrp holds none of the previous device's state.
            _freqWrittenHz.reset();
            _freqWrittenOthersHz.clear();
            _appliedOthersRequestHz.clear();
            _loOffsetWrittenHz.reset();
            _rateWrittenHz.reset();
            _gainsWritten.forget();
            _bwWrittenHz.clear();
            _bwEachHz.clear();
            _bwAskedHz.clear();
            _antennaWritten.reset();
            _rateActualHz     = 0.0;
            _clockInForceHz   = 0.0;
            _appliedFreqHz    = 0.0;
            _appliedRequestHz = 0.0;
            _actualGainDb     = 0.0;
            _bwCurHz          = 0.0;
            _filterFollowsRate = false;
            _maxSendSamples   = 0UZ;
            _actualAntenna.clear();
            _freqRanges.clear();
            publishSurfaceLocked();
            _sensorNames      = {};
            _sensorNamesTaken = false;
            _wireFormat = validWireFormat(cfg.wire_format.value);
            _askedRateHz = cfg.sample_rate.value;
        }

        if (const std::string why = startRefusal(cfg.sample_rate); !why.empty()) {
            throwStartFailure("uhd::Sink", why);
        }
        if (const std::string why = takeChannelSetting(); !why.empty()) {
            throwStartFailure("uhd::Sink", why);
        }

        awaitReleases();
        try {
            const TransportChoice transport = withB2xxTransport(Direction::Transmit, openAddress().to_string(), cfg.sample_rate.value, _wireFormat, _channels.size(), findUnitsFor);
            // The address parsed for the open, so it parses for the keys read after it.
            const ::uhd::device_addr_t address(transport.kwargs);
            std::lock_guard            lock(_ctrlMutex);
            _usrp             = ::uhd::usrp::multi_usrp::make(address);
            _joined           = heldElsewhere(*_usrp);
            _sendFramesAsked  = addressNumber(address, "num_send_frames");
            _sendFramesByRule = transport.framesByRule;
            _sendBuffAsked    = addressNumber(address, "send_buff_size");
            _deviceHeldBytes  = deviceHeldBytesFor(address);
        } catch (const std::exception& e) {
            {
                std::lock_guard lock(_ctrlMutex);
                _usrp.reset();
            }
            throwStartFailure("uhd::Sink", text::callFailed(std::format("multi_usrp::make {}", cfg.device_parameter.value), e.what()));
        }

        if (stopArrivedDuringOpen(this->state())) {
            std::lock_guard lock(_ctrlMutex);
            _usrp.reset();
            streamStateIs(stream_state::kStopped);
            return;
        }

        std::string failure;
        {
            std::lock_guard lock(_ctrlMutex);
            if (_usrp == nullptr) {
                return; // a stop took the handle between the state read and this mutex
            }
            applyReferenceSourcesLocked();
            failure = applySubdevSpec(*_usrp, Direction::Transmit, cfg.subdev.value);
            try {
                if (failure.empty()) {
                    failure = channelsRefusal(cfg.channels.value, in2.isConnected(), "in2", _usrp->get_tx_num_channels()).value_or(std::string{});
                }
                if (failure.empty()) {
                    readTruthInto(*_usrp, _openTruth, _channels.front());
                }
            } catch (const std::exception& e) {
                /*| invariant: the device is released and the record cleared before the start
                        throws.
                */
                failure    = text::callFailed("control surface read", e.what());
                _openTruth = {};
            }
            _loLockStated.store(failure.empty() && _openTruth.listsChannelSensor("lo_locked"), std::memory_order_release);
            if (failure.empty()) {
                publishSensors({}); // until the first sweep: unread for each channel of a list the frontend lists
            }
            publishSurfaceLocked();
            if (failure.empty()) {
                takeClockInForceLocked();
                std::string refusal;
                failure = configureOpenDeviceLocked(cfg, [this, &refusal](double hz) {
                    RateWrite written = writeRate(*_usrp, Direction::Transmit, hz, "uhd::Sink", _channels,
                                                  [this](std::size_t at, double r) { return _joined ? autoClockRefusalOf(*_usrp, _askedRateHz, r, Direction::Transmit, _channels, at) : std::string{}; });
                    refusal = written.refusal;
                    return written;
                });
                if (!refusal.empty()) {
                    failure = refusal;
                }
            }
        }
        if (!failure.empty()) {
            std::ignore = hardwareTeardown();
            throwStartFailure("uhd::Sink", failure);
        }

        /*| invariant: the start waits for the reference before it builds the streamer, and the
                wait holds neither the control mutex nor the teardown's, so a status reader or a
                stop request made meanwhile is not held behind it. The start holds _startMutex
                from the wait through the thread starts, and the wait polls referenceWaitLive().
                A stop lowers that answer before anything else and then takes _startMutex, so it
                meets the start either inside its wait, which ends within one poll and arms
                nothing, or with the threads running, which the stop joins. The stop hands the
                device to the releasing thread, and the next open waits for that release.
            trap: _startMutex is let go before the failure branch below, whose teardown takes it.
                stateStreaming() takes it again for the start's last step.
            verified-by: sink.uhd-a-stop-ends-the-reference-wait
        */
        {
            std::lock_guard               startLock(_startMutex);
            ::uhd::usrp::multi_usrp::sptr usrp;
            {
                std::lock_guard lock(_ctrlMutex);
                usrp = _usrp;
            }
            if (usrp == nullptr) {
                return; // a stop took the handle while the device was being configured
            }
            std::ignore = waitForReference(*usrp, "uhd::Sink", kRefLockLimitMs, 25.0, [this] { return referenceWaitLive(); });
            usrp.reset();
            failure = armAfterReferenceWait([this](const ::uhd::stream_args_t& args) -> ::uhd::tx_streamer::sptr { return _usrp == nullptr ? nullptr : _usrp->get_tx_stream(args); });
        }
        if (!failure.empty()) {
            std::ignore = hardwareTeardown();
            throwStartFailure("uhd::Sink", failure);
        }
        stateStreaming(cfg);
        offerControlProperties(*this);
    }

    /*| contract: a start's last step: publish what the open device took, the unit and the
            readings, and write streaming, where the device is up and no stop arrived. A
            start a stop ended writes nothing here: the stop's word stands.
        invariant: the test and the writes run under _startMutex. A teardown raises _stopping
            and then passes that mutex, so a stop either shows in the test or waits for the
            write of streaming and writes the last word behind it. The order is the one the
            reference wait keeps: _teardownMutex, then _startMutex, then _ctrlMutex.
        why: a stop between the test and the write leaves streaming as the last word, over the
            values the stop put back and a device handed to the releasing thread.
    */
    void stateStreaming(const Settings& cfg) {
        std::lock_guard startLock(_startMutex);
        if (!referenceWaitLive() || stopArrivedDuringOpen(this->state()) || !deviceUp()) {
            return;
        }
        publishTakenAtOpen(cfg);
        publishUnit();
        publishReadings();
        streamStateIs(stream_state::kStreaming);
    }

    /*| contract: state the rate and the tune the open device holds as the current_ readings,
            and keep the unit's domain for the check. The filter the device settled on goes out
            as current_bandwidth.
    */
    void publishTakenAtOpen(const Settings& cfg) {
        std::lock_guard lock(_ctrlMutex);
        _current.open();
        stateCurrentLocked(cfg, false);
        std::size_t channels = 0UZ;
        try {
            channels = _usrp == nullptr ? 0UZ : _usrp->get_tx_num_channels();
        } catch (const std::exception&) { // the description then states the widest count
        }
        std::lock_guard probed(_probedMutex);
        _probed = {.probed = true, .truth = _openTruth, .coverage = statedFrequencyRanges(_openTruth, _freqRanges), .rateHz = _rateActualHz, .channels = channels, .deviceParameter = cfg.device_parameter.value};
    }

    /*| contract: the start's steps behind the reference wait, the caller holding _startMutex:
            nothing where a stop ended the wait or took the handle, the check of
            autoClockOverflowLocked on the rate in force, and otherwise the streamer
            makeStream builds under _ctrlMutex, the tune and the analog filter written again
            where the build moved the master clock as streamMovedClock states, the comparison of runCheckLocked, the queue sized for its
            maximum send, the settings the run holds fixed copied, deviceUp() raised,
            and the asynchronous thread and the drain started. makeStream answers no
            streamer where the block holds no handle. Answers a rate pair UHD's automatic
            clock cannot take, the failure the streamer build met or the value the device does
            not run, or an empty string.
        why: a stop that ended the wait has lowered referenceWaitLive() and waits on _startMutex
            behind this call. A start that went on would build a streamer and start two threads
            after that stop's joins, and they would run on a snapshot of the streamer, holding
            the transport open, until the next start or the block's end.
        invariant: the asynchronous thread is started after the streamer and joined before it
            goes, so it never reads a streamer that has been released.
    */
    template <typename MakeStream>
    std::string armAfterReferenceWait(MakeStream&& makeStream) {
        if (!referenceWaitLive()) {
            return {};
        }
        std::size_t want = 0UZ;
        try {
            std::lock_guard      lock(_ctrlMutex);
            if (const std::string overflow = autoClockOverflowLocked(_rateActualHz); !overflow.empty()) {
                return overflow;
            }
            ::uhd::stream_args_t args("fc32", _wireFormat);
            args.channels      = _channels;
            const double clock = _usrp == nullptr ? 0.0 : masterClockOf(*_usrp);
            _stream            = makeStream(args);
            if (_stream == nullptr) {
                return {};
            }
            if (_usrp != nullptr && streamMovedClock(clock, masterClockOf(*_usrp))) {
                // What a clock change resets on the converter, as the source states.
                _freqWrittenHz.reset();
                std::ignore = applyFrequencyLocked(settings.frequency.value, settings.frequency_correction, settings.lo_offset.value);
                if (std::ranges::any_of(_bwWrittenHz, [](const std::optional<double>& w) { return w.has_value(); })) {
                    std::vector<double> widths;
                    for (std::size_t i = 0UZ; i < _bwWrittenHz.size(); ++i) {
                        widths.push_back(_bwWrittenHz[i].value_or(_bwEachHz[i]));
                    }
                    std::ranges::fill(_bwWrittenHz, std::nullopt);
                    std::ignore = applyBandwidthLocked(widths);
                }
            }
            if (const std::string conflict = _usrp == nullptr ? std::string{} : runCheckLocked(); !conflict.empty()) {
                return conflict;
            }
            _maxSendSamples  = _stream->get_max_num_samps();
            takeQueueBoundLocked();
            want             = ringWantSamplesLocked();
            publishSendCapLocked();
        } catch (const std::exception& e) {
            return text::callFailed("get_tx_stream", e.what());
        }
        /*| invariant: the queue is sized outside _ctrlMutex. Neither thread that indexes it runs
                yet, and the work call leaves the queue alone until deviceUp() rises below.
        */
        try {
            resizeRing(_ring, want);
            resizeRing(_ring2, secondQueueSamples(want));
        } catch (const std::exception& e) {
            return text::callFailed(std::format("transmit queue of {} samples", want), e.what());
        }
        _ringCapacity.store(_ring.buf.size(), std::memory_order_release);
        _deviceUp.store(true, std::memory_order_release);
        publishRadio(); // the open unit's description, before the sink's threads run
        _readingsAt = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        _sweepsMade = 0U;
        _sensorCache.start(
            this->name.value, [this](std::vector<SensorReading>& out, SensorSweep kind) { return sweepDevice(out, kind); }, [this](const std::vector<SensorReading>& held) { publishSensors(held); });
        _async.start([this] {
            nameStreamingThread("uhdtxev", this->name.value);
            asyncLoop();
        });
        _drain.start([this, priority = settings.thread_priority.value, processor = settings.cpu.value] {
            nameStreamingThread("uhdtx", this->name.value);
            std::ignore = placeStreamingThread("uhd::Sink", "transmit", priority, processor);
            drainLoop();
        });
        return {};
    }

    /*| contract: compare what the device runs, once the streamer exists, with what this block
            asked for, and answer why the start fails, or an empty string. The record takes the
            clock the device runs, and the values left automatic are named on standard error.
            The caller holds _ctrlMutex and a live handle.
        verified-by: uhd.device-settings-across-two-blocks
    */
    std::string runCheckLocked() {
        const RunValues asked{.clockSource = settings.clock_source.value, .timeSource = settings.time_source.value, .masterClockHz = settings.master_clock_rate.value, .rateHz = _askedRateHz};
        const RunValues running = runValuesOf(*_usrp, Direction::Transmit, _channels.front());
        if (running.masterClockHz > 0.0) {
            _openTruth.mclkHz = running.masterClockHz;
            publishSurfaceLocked();
        }
        std::string conflict = runConflict(asked, running, _joined);
        if (const std::string line = automaticInForceLine(asked, running, "uhd::Sink"); conflict.empty() && !line.empty()) {
            std::fprintf(stderr, "%s\n", line.c_str());
        }
        return conflict;
    }

    /*| contract: why the rate hz would overflow UHD's automatic master clock beside the rates
            another handle set on the shared device, as autoClockOverflow states, or an empty
            string. The start asks with the rate the device read back, before the streamer is
            built; the write itself is checked channel by channel, as autoClockRefusal states.
            A device no other handle holds is not asked. The caller holds _ctrlMutex.
    */
    std::string autoClockOverflowLocked(double hz) {
        if (!_joined || _usrp == nullptr) {
            return {};
        }
        return autoClockOverflow(_askedRateHz, hz, Direction::Transmit, _channels, autoClockRates(*_usrp));
    }

    /*| contract: release the device and state the stream stopped, or failed where the drain
            gave up during this start, with the counts the run reached and each reading of the
            stream not stated. A stop behind a failed start and a second stop publish the
            same.
        invariant: the state word is written ahead of the counts and of each not-stated value.
            One get() of the word and the readings that reads streaming holds no value the stop
            put back; a host that reads key by key reads the word again behind the readings. The
            counts are final once stop() returns.
        verified-by: sink.uhd-a-stop-reads-not-stated
    */
    void stop() {
        std::ignore = hardwareTeardown();
        if (_drainDead.load(std::memory_order_acquire)) {
            streamStateIs(stream_state::kFailed, text::kStreamingStopped);
        } else {
            streamStateIs(stream_state::kStopped);
        }
        publishReadings();
        publishNotStated();
    }

    /*| contract: end the burst and stop sending, without giving up the device. The queue stays
            where it is, so a resume sends what was already handed over.
        frame: the drain ends the burst rather than the thread that asked for the pause, because
            two sends on one streamer are not safe together and the drain may have one in
            flight.
    */
    void pause() {
        _held.store(true, std::memory_order_release);
        wakeDrain();
    }

    // The block sends again, and the next samples open a fresh burst.
    void resume() {
        _held.store(false, std::memory_order_release);
        wakeDrain();
    }

    // Ends the drain's wait, for a caller that has just changed what the drain waits on.
    void wakeDrain() noexcept { _drainBell.ring(); }

    /*| contract: ends the transmit and releases the device. It runs once per open device and
            is safe to call twice: it returns true to the caller that released the device and
            false after. The samples that work() staged go out before the streamer is
            released, within the time the queue takes to play out. A stop made while the
            carrier is held waits for nothing, and the queue it holds counts as unsent.
    */
    bool hardwareTeardown() {
        std::lock_guard teardown(_teardownMutex);
        /*| invariant: the reference wait's answer falls first, and the start mutex is taken behind
                it, so a start inside its wait lets go of its snapshot of the handle within one
                poll and the release below is the device's last.
            verified-by: sink.uhd-a-stop-ends-the-reference-wait
        */
        _stopping.store(true, std::memory_order_release);
        {
            std::lock_guard startLock(_startMutex);
        }
        bool hadDevice = false;
        {
            std::lock_guard lock(_ctrlMutex);
            hadDevice = _usrp != nullptr;
        }
        if (hadDevice) {
            playOut();
        }
        _drain.requestStop();
        wakeDrain();
        _drain.joinIfRunning();
        if (hadDevice) {
            _counters.unsentAtStop.store(static_cast<std::uint64_t>(ringElements()), std::memory_order_relaxed);
            /*| invariant: the burst is ended before the streamer goes, so the radio stops keying
                    rather than being left holding the last sample, and the device's
                    acknowledgment of that end is waited for before the streamer and the device
                    are released. The asynchronous thread still reads the channel here, and it is
                    the thread that counts the acknowledgment.
            */
            double      rateHz = 0.0;
            std::string wireFormat;
            std::size_t heldBytes = kDeviceHeldBytes;
            {
                std::lock_guard lock(_ctrlMutex);
                rateHz     = _rateActualHz;
                wireFormat = _wireFormat;
                heldBytes  = _deviceHeldBytes;
            }
            endBurstAtStop(streamerSnapshot(), rateHz, wireFormat, heldBytes);
        }
        _deviceUp.store(false, std::memory_order_release);
        _sensorCache.stop(); // a sweep in flight aborts at its next read
        _async.requestStop();
        _async.joinIfRunning();
        /*| invariant: a sensor sweep is waited out before the device is released, so the handle
                it snapshotted does not outlive this call and the next start does not find the
                device still open. _deviceUp is already false, so the sweep aborts at its next
                read and this waits for one sensor rather than a whole sweep.
        */
        std::lock_guard sensors(_sensorMutex);
        std::lock_guard lock(_ctrlMutex);
        releaseLater(std::move(_stream), std::move(_usrp));
        _openTruth        = {};
        _sensorNames      = {};
        _sensorNamesTaken = false;
        _maxSendSamples   = 0UZ;
        _deviceHeldBytes  = kDeviceHeldBytes;
        publishSurfaceLocked();
        return hadDevice; // _probed stays, as on the source
    }

    /*| contract: a drain that has ended ends the block, the way a source's liveness check ends
            one whose stream has gone.
    */
    gr::work::Result work(std::size_t requestedWork = std::numeric_limits<std::size_t>::max()) noexcept {
        if (!gr::lifecycle::isActive(this->state())) {
            return {requestedWork, 0UZ, gr::work::Status::DONE};
        }
        if (_deviceUp.load(std::memory_order_acquire) && _drainDead.load(std::memory_order_acquire)) {
            this->emitErrorMessage("work()", text::kStreamingStopped);
            this->requestStop();
            return {requestedWork, 0UZ, gr::work::Status::DONE};
        }
        const gr::work::Result result = gr::Block<Sink>::work(requestedWork);
        _current.publishHeld(*this); // the apply inside ran the hook, also where no sample waited
        return result;
    }

    /*| contract: stage what the ring has room for and consume exactly that. A full ring
            consumes nothing and reports it, so the scheduler offers the same samples again;
            nothing here waits on the device.
        invariant: every sample goes through clipUnit before it reaches the ring, in its span
            form. UHD's fc32 to
            sc16 conversion saturates on its SSE path and casts on its generic one, and a part
            past full scale cast into an integer format comes out with its sign turned over, so
            the bound is applied on this side rather than left to whichever path a build
            selected.
        measured: a scratch unit over uhd::convert on UHD 4.9.0.1 saturated: +1.5 and +2.0 both
            converted to 32767 and -1.5 to -32768. Which path a build selects still decides it,
            so the clip stands.
        why: the queue stands between this call and the device because send() blocks for as
            long as the device's buffers are full. This call runs on the scheduler's thread,
            which runs the other blocks of its job, and a send made here would hold all of
            them at the device's pace. The clip and the copy into the queue are one pass, the
            only one the block makes over the samples before send() reads the queue in place.
    */
    gr::work::Status processBulk(gr::InputSpanLike auto& input, gr::InputSpanLike auto& input2) noexcept {
        _current.publishHeld(*this); // the work call's apply ran before this
        if (input2.isConnected) {
            return stageBulk(input, input2);
        }
        return stageBulk(input);
    }

    /*| contract: the work call's body over in's span and, with two channels, in2's: stage the
            samples both spans hold that the ring has room for, the second span's into the second
            channel's queue at the same indices, and consume that many from each.
    */
    gr::work::Status stageBulk(gr::InputSpanLike auto& input, gr::InputSpanLike auto&... second) noexcept {
        if (!_deviceUp.load(std::memory_order_acquire)) {
            std::ignore = input.consume(input.size()); // no streamer behind the ring
            ((std::ignore = second.consume(second.size())), ...);
            return gr::work::Status::OK;
        }
        readingsDue();
        const std::size_t want = std::min({input.size(), second.size()...});
        if (want == 0UZ) {
            return gr::work::Status::INSUFFICIENT_INPUT_ITEMS;
        }
        const std::size_t room = std::min(want, ringRoom(_ring));
        markBurstTags(room, input, second...);
        std::size_t take = 0UZ;
        if constexpr (sizeof...(second) == 0UZ) {
            take = stage(input.data(), room);
        } else {
            take = stage(input.data(), room, second.data()...);
        }
        std::ignore = input.consume(take);
        ((std::ignore = second.consume(take)), ...);
        return take == 0UZ ? gr::work::Status::INSUFFICIENT_OUTPUT_ITEMS : gr::work::Status::OK;
    }

    /*| contract: a tx_eob = true at or past the first sample the block did not consume, on in or
            on in2, ends the burst at the last sample staged, as endBurstAtStreamEnd states. Only
            an input's tag ring holds such a tag: it sits at the end-of-stream index, one past
            the last sample, and no input span reaches it.
    */
    gr::work::Status processEpilogue(gr::InputSpanLike auto& input, gr::InputSpanLike auto& input2) noexcept {
        std::ignore = endBurstAtStreamEnd(in, input.streamIndex);
        std::ignore = endBurstAtStreamEnd(in2, input2.streamIndex);
        return gr::work::Status::OK;
    }

    /*| contract: read the tag ring of port from the stream index from on, and where a tag there
            holds tx_eob = true, end the burst at the last sample staged: a mark on that sample
            where the drain has yet to send it, and an owed end of burst the drain places alone
            where it has. Nothing under a stop request, with no device up or with the port not
            connected. Answers whether it ended the burst. The tags stay in the ring.
        why: a stop ends the burst itself through the teardown, whatever the tags say.
        verified-by: sink.uhd-a-stream-end-tag-ends-the-burst-at-the-last-sample
        verified-by: sink.uhd-a-stream-end-tag-after-the-last-send-ends-the-burst-alone
    */
    template <typename Port>
    bool endBurstAtStreamEnd(Port& port, std::size_t from) {
        if (gr::lifecycle::isShuttingDown(this->state()) || !_deviceUp.load(std::memory_order_acquire) || !port.isConnected()) {
            return false;
        }
        bool endsBurst = false;
        auto tags      = port.tagReader().get();
        for (const gr::Tag& tag : tags) {
            if (tag.index >= from) {
                endsBurst = tagEndsBurst(tag.map, tag.index) || endsBurst;
            }
        }
        std::ignore = tags.consume(0UZ);
        if (endsBurst) {
            endBurstAtLastStagedSample();
        }
        return endsBurst;
    }

    /*| contract: end the burst at the last sample staged since the queue was sized. The caller
            is the queue's one producer.
    */
    void endBurstAtLastStagedSample() {
        const std::size_t head = _ring.head.load(std::memory_order_relaxed);
        if (head == 0UZ) {
            return;
        }
        {
            std::lock_guard lock(_burstMutex);
            if (_ring.tail.load(std::memory_order_acquire) < head) {
                holdBurstMark(BurstMark{.position = head - 1UZ, .endsBurst = true, .timeNs = std::nullopt});
            } else {
                _endOwed.store(true, std::memory_order_release);
            }
        }
        wakeDrain();
    }

    /*| contract: mark the burst tags on the first nStaged samples of each span, which the
            caller stages behind this call at the ring's head. The spans are one per channel and
            share their sample indices, so a mark from either span applies to the send that
            carries both. A tag the span hands back at a negative index was read by an earlier
            call and is skipped.
        verified-by: sink.uhd-a-timed-burst-starts-at-its-time
        verified-by: sink.uhd-two-channels-send-together
    */
    void markBurstTags(std::size_t nStaged, gr::InputSpanLike auto&... spans) {
        const std::size_t      head = _ring.head.load(std::memory_order_relaxed);
        std::vector<BurstMark> marks;
        const auto             collect = [&](auto& span) {
            for (const auto& [relIndex, tagMap] : span.tags(nStaged)) {
                if (relIndex >= 0) {
                    const auto offset = static_cast<std::size_t>(relIndex);
                    if (const auto mark = burstMarkOf(head + offset, span.streamIndex + offset, tagMap.get()); mark.has_value()) {
                        marks.push_back(*mark);
                    }
                }
            }
        };
        (collect(spans), ...);
        if (marks.empty()) {
            return;
        }
        std::ranges::stable_sort(marks, {}, &BurstMark::position);
        std::lock_guard lock(_burstMutex);
        for (const BurstMark& mark : marks) {
            holdBurstMark(mark);
        }
    }

    // True where the tag holds tx_eob = true. A tx_eob that is not a bool is reported and ignored.
    bool tagEndsBurst(const gr::property_map& tagMap, std::size_t streamIndex) {
        const gr::pmt::Value* value = detail::field(tagMap, kTxEob);
        if (value == nullptr) {
            return false;
        }
        if (const bool* endsBurst = value->get_if<bool>(); endsBurst != nullptr) {
            return *endsBurst;
        }
        reportIgnoredBurstTag(kTxEob, streamIndex, "bool");
        return false;
    }

    // The mark a tag at the ring index position puts on its sample, or nothing for a tag that
    // carries no burst key the block takes.
    std::optional<BurstMark> burstMarkOf(std::size_t position, std::size_t streamIndex, const gr::property_map& tagMap) {
        BurstMark mark{.position = position, .endsBurst = tagEndsBurst(tagMap, streamIndex), .timeNs = std::nullopt};
        if (const gr::pmt::Value* value = detail::field(tagMap, kTxTime); value != nullptr) {
            mark.timeNs = deviceTimeNs<std::int64_t, std::uint64_t, std::int32_t, std::uint32_t, std::int16_t, std::uint16_t, std::int8_t, std::uint8_t>(*value);
            if (!mark.timeNs.has_value()) {
                reportIgnoredBurstTag(kTxTime, streamIndex, "0 to 2^63 - 1");
            }
        }
        if (!mark.endsBurst && !mark.timeNs.has_value()) {
            return std::nullopt;
        }
        return mark;
    }

    // Add a mark at the back, or merge it into the mark its sample already holds. Marks arrive
    // in ring order, and a time on the later of two merged marks is the one kept. The caller
    // holds _burstMutex.
    void holdBurstMark(const BurstMark& mark) {
        if (_burstMarks.empty() || _burstMarks.back().position != mark.position) {
            _burstMarks.push_back(mark);
            return;
        }
        BurstMark& held = _burstMarks.back();
        held.endsBurst  = held.endsBurst || mark.endsBurst;
        if (mark.timeNs.has_value()) {
            held.timeNs = mark.timeNs;
        }
    }

    // Drop every mark and the owed end, where the queue they index has been emptied.
    void dropBurstMarks() {
        std::lock_guard lock(_burstMutex);
        _burstMarks.clear();
        _endOwed.store(false, std::memory_order_release);
    }

    /*| contract: the value as nanoseconds where it holds one of the integer types Ints and lies
            from 0 to the largest std::int64_t, and nothing otherwise.
        frame: UHD counts a time_spec in whole seconds and a fraction, and from_ticks at 1e9 a
            second takes the nanoseconds whole up to that bound.
    */
    template <typename... Ints>
    static std::optional<std::int64_t> deviceTimeNs(const gr::pmt::Value& value) {
        std::optional<std::int64_t> ns;
        (
            [&value, &ns] {
                if (const Ints* held = value.get_if<Ints>(); held != nullptr && std::cmp_greater_equal(*held, 0) && std::cmp_less_equal(*held, std::numeric_limits<std::int64_t>::max())) {
                    ns = static_cast<std::int64_t>(*held);
                }
            }(),
            ...);
        return ns;
    }

    void reportIgnoredBurstTag(std::string_view key, std::size_t streamIndex, std::string_view expected) {
        if (_burstTagReported) {
            return;
        }
        _burstTagReported = true;
        this->emitMessage("processBulk()", {{"error", text::tagInvalid(key, streamIndex, expected)}});
    }

    /*| contract: clip and copy what the queue has room for out of the n samples at samples, ring
            the drain's bell where anything went in, and answer how many went in. With second
            given, the same count of the second channel's samples there goes into its queue
            first, at the same indices. The caller is the queue's one producer.
        why: the bell wakes a drain waiting on an empty queue. The ring costs a fence and a
            load and no system call while the drain is sending.
        invariant: the second channel's samples are written before the head that covers them is
            published, so the drain reads both channels' samples behind one acquire of the head.
            The room is read once: the drain only frees room, so the first channel's write
            takes the whole count the second's took.
        verified-by: sink.uhd-two-channels-send-together
    */
    std::size_t stage(const std::complex<float>* samples, std::size_t n, const std::complex<float>* second = nullptr) noexcept {
        const auto clip = [](std::span<const std::complex<float>> from, std::span<std::complex<float>> to) { clipUnit(from, to); };
        if (second != nullptr && _ring2.buf.size() == _ring.buf.size()) {
            n                       = std::min(n, ringRoom(_ring));
            const std::size_t pos   = _ring.head.load(std::memory_order_relaxed) & _ring.mask();
            const std::size_t first = std::min(n, _ring2.buf.size() - pos);
            clip({second, first}, {_ring2.buf.data() + pos, first});
            clip({second + first, n - first}, {_ring2.buf.data(), n - first});
        }
        const std::size_t take = writeWhatFitsInRuns(_ring, samples, n, clip);
        if (take > 0UZ) {
            wakeDrain();
        }
        return take;
    }

    /*| contract: frequency, frequency_correction, lo_offset, the gains, the connector and the
            filter reach the device live, on the thread that applies the settings, the work
            call's worker, under _ctrlMutex. The hook assigns what the device took: both gain
            settings as the device reads them after any gain write, and the connector
            chooseAntenna picks. A key the device refuses fails, once the
            keys the batch wrote before it are written back from old and assigned their old
            values, which get() then answers. No value is published here. A batch on a closed
            device stands for the next start. The run keys carry gr::StoppedOnly.
        contract: a frequency_correction change beside an empty frequency retunes the tune in
            force with the new correction.
        verified-by: sink.uhd-states-the-frequency-the-caller-asked-for
        verified-by: sink.uhd-a-correction-retunes-a-running-sink-on-its-tune
    */
    void applySettings(Settings& s, const Settings& old) {
        const ControlSurfaceCheck<Sink> surfaceCheck{*this}; // sends a moved surface once the body has let go of its locks
        const HeldKept                  kept{*this, s};
        const radio::OnReturn           readings{[this, &s] {
            std::lock_guard lock(_ctrlMutex);
            stateCurrentLocked(s, true);
        }};
        const bool atSetUp = !_hookSetUp;
        _hookSetUp         = true;
        const EmptyFrequencyKeepsTune<Settings> keepTune{s, old, atSetUp}; // an empty frequency takes the tune in force on every return
        if (s.lo_offset->empty()) { // an empty per-channel list changes nothing, as on the source
            s.lo_offset = old.lo_offset.value;
        }
        if (s.bandwidth->empty()) {
            s.bandwidth = old.bandwidth.value;
        }
        if (!_deviceUp.load(std::memory_order_acquire)) {
            // As on the source: the values land on the unit last read under the same device_parameter.
            std::lock_guard lock(_probedMutex);
            if (_probed.probed && _probed.deviceParameter == s.device_parameter.value) {
                landedOnUnit(s, {.probed = true, .truth = &_probed.truth, .coverage = _probed.coverage, .rateHz = _probed.rateHz, .channels = _probed.channels});
            }
            return;
        }
        // As in the source's hook, an applier finds a reset handle and writes nothing.
        std::lock_guard lock(_ctrlMutex);
        bool       tuned = false, gained = false, elements = false, connector = false, filter = false;
        const auto failAfterWriteBack = [&](const auto& member, std::string_view why) {
            std::string refused;
            const auto  note = [&refused](std::string w) {
                if (refused.empty()) {
                    refused = std::move(w);
                }
            };
            if (tuned) {
                note(applyFrequencyLocked(old.frequency.value, old.frequency_correction, old.lo_offset.value));
            }
            if (gained) {
                note(applyGainLocked(old.gains.value));
            }
            if (elements) {
                note(applyElementGainsLocked(boundedElementGains(_openTruth, old.gain_elements.value)));
            }
            if (connector) {
                note(applyAntennaLocked(old.output.value));
            }
            if (filter) {
                note(applyBandwidthSettingLocked(old.bandwidth.value));
            }
            if (!refused.empty()) {
                std::fprintf(stderr, "[uhd::Sink] the device refused a write-back after a failed setting (%s); it may hold a value of that batch\n", refused.c_str());
            }
            // the transmit settings now hold the values rewritten to the device from old
            if (tuned) {
                s.frequency            = old.frequency.value;
                s.frequency_correction = old.frequency_correction.value;
                s.lo_offset            = old.lo_offset.value;
            }
            if (gained || elements) {
                s.gains         = old.gains.value;
                s.gain_elements = old.gain_elements.value;
            }
            if (connector) {
                s.output = old.output.value;
            }
            if (filter) {
                s.bandwidth = old.bandwidth.value;
            }
            this->fail(member, why);
        };
        if (s.frequency.changed() || s.frequency_correction.changed() || s.lo_offset.changed()) {
            // A correction beside an empty frequency retunes the tune in force.
            const bool                retuneHeld = s.frequency->empty() && s.frequency_correction.changed() && _appliedRequestHz > 0.0;
            const std::vector<double> want       = retuneHeld ? heldEachLocked() : s.frequency.value;
            if (const std::string refusal = applyFrequencyLocked(want, s.frequency_correction, s.lo_offset.value); !refusal.empty()) {
                if (s.frequency.changed() && !retuneHeld) {
                    failAfterWriteBack(s.frequency, refusal);
                } else if (s.lo_offset.changed()) {
                    failAfterWriteBack(s.lo_offset, refusal);
                } else {
                    failAfterWriteBack(s.frequency_correction, refusal);
                }
                return;
            }
            tuned = true;
        }
        if (s.gains.changed()) {
            gained = true; // ahead of the writes: one refused on a later channel leaves the earlier ones to write back
            if (const std::string refusal = applyGainLocked(s.gains.value); !refusal.empty()) {
                failAfterWriteBack(s.gains, refusal);
                return;
            }
            if (_gainsWritten.first.has_value() && !s.gains->empty()) {
                s.gains = _gainsWritten.each();
            }
        }
        if (s.gain_elements.changed()) {
            gr::property_map bounded = boundedElementGains(_openTruth, s.gain_elements.value);
            elements                 = true; // as for the overall gain
            if (const std::string refusal = applyElementGainsLocked(bounded); !refusal.empty()) {
                failAfterWriteBack(s.gain_elements, refusal);
                return;
            }
            s.gain_elements = std::move(bounded);
        }
        if (gained || elements) {
            // As in the source's hook: both gain settings take the device's reading.
            if (const std::optional<GainsHeld> held = gainsHeldLocked(s.gain_elements.value); held.has_value()) {
                if (!s.gains->empty()) {
                    s.gains = held->overall;
                }
                s.gain_elements = held->elements;
            }
        }
        if (s.output.changed()) {
            if (const std::string refusal = applyAntennaLocked(s.output.value); !refusal.empty()) {
                failAfterWriteBack(s.output, refusal);
                return;
            }
            connector = true;
            if (_antennaWritten.has_value() && !s.output->empty()) {
                s.output = *_antennaWritten;
            }
        }
        if (s.bandwidth.changed()) {
            if (const std::string refusal = applyBandwidthSettingLocked(s.bandwidth.value); !refusal.empty()) {
                failAfterWriteBack(s.bandwidth, refusal);
                return;
            }
            filter = true;
        }
    }

    // ---- the device, under _ctrlMutex ---------------------------------------------------
    /*| trap: a null handle is a stop that took the device. Every body below that calls libuhd
            tests for it under the control mutex the teardown resets it under, because a start
            reads the lifecycle state before it takes that mutex and a stop can land between
            the two.
    */

    /*| contract: put the device on the reference and the timing selection the settings name,
            before anything else this start configures, where applyReferenceSources says the
            writes belong. An empty name leaves the device on its own selection, and a device
            another handle holds is written nothing, as heldElsewhere states.
    */
    void applyReferenceSourcesLocked() {
        if (_usrp == nullptr || _joined) {
            return;
        }
        applyReferenceSources(*_usrp, settings.clock_source.value, settings.time_source.value, "uhd::Sink");
    }

    /*| contract: put the open device on what the settings ask for, in the order a start owes it:
            the filter range, the width and the coverage the truth read at the open states, the
            clock the open address fixed, the rate through write, and behind a rate that landed
            the connector, the center and the gain. Answers why the start fails, or an empty
            string. The caller holds _ctrlMutex and has read the truth of the open device.
        contract: a rate the device refused leaves sample_rate on the request. The start fails
            and releases the device, so the rate that device held names nothing a caller runs
            on, and a restart of the block asks for the request again.
        why: a transmitter that cannot reach the rate asked for transmits nothing. Left to
            finish, the start arms a burst at the rate the previous program left, with a queue
            sized for another; the rate goes first because the coverage and the queue follow it.
        why: a transmitter that cannot reach the frequency asked for transmits nothing. Left to
            finish, the start arms a burst at whatever the previous program left the
            synthesizer on, while the status line states a frequency the radio is not on.
        why: a unit that holds one LO and one filter for the direction cannot take a frequency,
            lo_offset or bandwidth list whose entries differ, as differingEntriesRefusal()
            states. No unit takes a frequency or a width outside the ranges UHD states, as
            heldValuesRefusal() states.
        verified-by: sink.uhd-a-start-configures-the-rate-first
    */
    template <typename WriteRate>
    std::string configureOpenDeviceLocked(const Settings& cfg, WriteRate&& write) {
        _bwMinHz = _openTruth.bwMinHz;
        _bwMaxHz = _openTruth.bwMaxHz;
        /*| why: the width the device came up with, so a frontend whose filter is fixed in the
                hardware — a WBX states 40 MHz to 40 MHz — states that width rather than nothing.
                The bandwidth applier runs only where the stated range has room in it, so on
                such a frontend it never runs at all. */
        _bwCurHz = _openTruth.bwCurHz;
        publishSurfaceLocked();
        /*| why: the coverage the device stated at the open, so a tune is tested against a real
                span even where the rate applier makes no device call. The applier is otherwise
                the only body that fills this. */
        _freqRanges = _openTruth.freqRanges;
        takeClockInForceLocked();
        if (!applyRateWith(write)) {
            return text::callFailed("set_tx_rate");
        }
        if (holdsOneFrontendPerDirection(_openTruth)) {
            for (const auto& refusal : {differingEntriesRefusal("frequency", cfg.frequency.value, _openTruth), differingEntriesRefusal("lo_offset", cfg.lo_offset.value, _openTruth),
                     differingEntriesRefusal("bandwidth", cfg.bandwidth.value, _openTruth)}) {
                if (refusal.has_value()) {
                    return *refusal;
                }
            }
        }
        if (const auto refusal = heldValuesRefusal(cfg.frequency.value, cfg.frequency_correction.value, cfg.lo_offset.value, cfg.bandwidth.value, _rateActualHz, _openTruth, _freqRanges); refusal.has_value()) {
            return *refusal;
        }
        if (const std::string refusal = applyAntennaLocked(cfg.output.value); !refusal.empty()) {
            return refusal;
        }
        if (const std::string refusal = applyFrequencyLocked(cfg.frequency.value, cfg.frequency_correction, cfg.lo_offset.value); !refusal.empty()) {
            return refusal;
        }
        if (const std::string refusal = applyGainLocked(cfg.gains.value); !refusal.empty()) {
            return refusal;
        }
        if (const std::string refusal = applyElementGainsLocked(boundedElementGains(_openTruth, cfg.gain_elements.value)); !refusal.empty()) {
            return refusal;
        }
        return std::ranges::any_of(cfg.bandwidth.value, [](double hz) { return hz > 0.0; }) ? applyBandwidthSettingLocked(cfg.bandwidth.value) : std::string{};
    }

    /*| contract: write the rate rateToWrite chooses for the request through write, which answers
            what the write left on the device, and behind it the analog filter the rate asks
            for; the rate the device holds is the rate in force, which start() publishes. False
            where the device refused the write. A rate already in force is not written again. Called by the start before the streamer
            exists, which sizes the queue for the rate once the streamer states its maximum
            send.
        verified-by: sink.uhd-a-start-configures-the-rate-first
    */
    template <typename WriteRate>
    bool applyRateWith(WriteRate&& write) {
        const double want = rateToWrite(settings.sample_rate);
        if (!(want > 0.0) || want == _rateActualHz || !writeNeeded(_rateWrittenHz, want)) {
            refreshFreqRangesLocked();
            return true;
        }
        const RateWrite written = write(want);
        if (rateWriteSettled(written)) {
            _rateWrittenHz = want;
        }
        if (written.heldHz > 0.0) {
            _rateActualHz = written.heldHz;
            publishSurfaceLocked();
            publishSendCapLocked();
        }
        /*| invariant: the transmit filter follows the rate the way the receive filter follows the
                sample rate, so a burst leaves through a filter its own width rather than through
                whatever the device came up with.
        */
        if (filterFollowsRate(written, _bwMinHz, _bwMaxHz)) {
            std::ignore        = applyBandwidthLocked(filterWidthsLocked(_bwAskedHz, settings.lo_offset.value));
            _filterFollowsRate = true;
        }
        refreshFreqRangesLocked();
        return written.landed;
    }

    /*| contract: the rate to hand the device for a request: the request on a radio whose clock is
            programmable, and the nearest rate of the transmit ladder the clock and the link
            reach on a fixed clock or on one the open address fixed. The caller holds _ctrlMutex.
        why: an N210's transmit DSP interpolates its fixed 100 MHz clock by a whole number, and
            an odd one turns both halfbands off: 8 MS/s written as it stands lands on
            7.692 MS/s, interpolation 13, on the CIC alone, and the passband droops across the
            signal on the air.
        verified-by: sink.uhd-snaps-the-rate-as-the-source-does
    */
    double rateToWrite(double requestHz) const { return capture::uhd::rateToWrite(requestHz, _openTruth, _clockInForceHz, _wireFormat, Direction::Transmit, "uhd::Sink", _channels.size()); }

    /*| contract: take the clock the open address fixed as the clock in force, so the transmit
            ladder is that clock's. The caller holds _ctrlMutex and has read the truth of the open
            device.
        verified-by: sink.uhd-an-address-that-pins-the-clock-fixes-the-ladder
    */
    void takeClockInForceLocked() { _clockInForceHz = clockInForceAtOpen(openAddress(), _openTruth); }

    // The queue capacity the rate in force asks for, in samples. The caller holds _ctrlMutex.
    std::size_t ringWantSamplesLocked() const { return ringSamplesFor(_rateActualHz, ringFloorSamples(_maxSendSamples), _queueBound); }

    /*| contract: read queue_duration and queue_max_bytes into the bound every sizing takes. The
            caller holds _ctrlMutex.
        frame: the bound is one channel's: queue_max_bytes is shared among the listed channels,
            each queue holding the same samples at the same indices.
    */
    void takeQueueBoundLocked() { _queueBound = queueBoundOfSettings(); }

    QueueBound queueBoundOfSettings() const { return {.seconds = settings.queue_duration, .maxBytes = settings.queue_max_bytes / static_cast<double>(std::max(_channels.size(), 1UZ))}; }

    // The queue capacity the rate the current request snaps to asks for, in samples. Zero
    // where the control mutex stays busy past the status readers' deadline.
    std::size_t queueSamplesForRequest() const {
        CtrlGuard guard(_ctrlMutex, _deviceUp, kStatusWait);
        if (!guard) {
            return 0UZ;
        }
        return ringSamplesFor(rateToWrite(settings.sample_rate), ringFloorSamples(_maxSendSamples), queueBoundOfSettings());
    }

    // The second channel's queue capacity beside a first of samples: the same with two
    // channels listed, and one element with one.
    std::size_t secondQueueSamples(std::size_t samples) const { return _channels.size() > 1UZ ? samples : 1UZ; }

    // Publish the send cap of the rate in force for the drain. The caller holds _ctrlMutex.
    void publishSendCapLocked() { _sendCapSamples.store(sendCapSamples(_rateActualHz, _maxSendSamples), std::memory_order_release); }

    /*| contract: as the source's applyBandwidthLocked, in the transmit direction: widths[i] to
            channel i, each read back, the first into _bwCurHz. It answers whether any write was
            made. The caller holds _ctrlMutex.
    */
    bool applyBandwidthLocked(std::span<const double> widths) {
        if (_usrp == nullptr || widths.empty()) {
            return false;
        }
        _bwWrittenHz.resize(_channels.size());
        _bwEachHz.resize(_channels.size(), 0.0);
        bool wrote = false;
        for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
            const std::optional<double> before = _bwWrittenHz[i];
            applyBandwidth(*_usrp, Direction::Transmit, entryFor(widths, i), _bwWrittenHz[i], _bwEachHz[i], "uhd::Sink", std::span<const std::size_t>(&_channels[i], 1UZ));
            wrote = wrote || _bwWrittenHz[i] != before;
        }
        if (wrote && _channels.size() > 1UZ) {
            for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                try {
                    _bwEachHz[i] = _usrp->get_tx_bandwidth(_channels[i]);
                } catch (const std::exception&) { // the width read at its own write stands
                }
            }
            if (std::ranges::adjacent_find(widths, std::ranges::not_equal_to{}) != widths.end()) {
                std::ranges::fill(_bwWrittenHz, std::nullopt);
            }
        }
        _bwCurHz = _bwEachHz.empty() ? 0.0 : _bwEachHz.front();
        publishSurfaceLocked();
        return wrote;
    }

    /*| contract: as the source's filterWidthsLocked, from the offsets given, each bounded by
            the rate. The caller holds _ctrlMutex.
    */
    std::vector<double> filterWidthsLocked(std::span<const double> asked, std::span<const double> offsets) const {
        std::vector<double> widths;
        for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
            const double hz     = asked.empty() ? 0.0 : entryFor(asked, i);
            const double offset = offsets.empty() ? 0.0 : boundedLoOffsetHz(entryFor(offsets, i), _rateActualHz);
            widths.push_back(hz > 0.0 ? hz : offsetBandwidthFor(_rateActualHz, offset, _bwMinHz, _bwMaxHz));
        }
        return widths;
    }

    // The offsets last written, one per listed channel, zero before any. The caller holds _ctrlMutex.
    std::vector<double> offsetsWrittenLocked() const { return _loOffsetWrittenHz.value_or(std::vector<double>(std::max<std::size_t>(_channels.size(), 1UZ), 0.0)); }

    /*| contract: the transmit coverage re-read on this block's device. On a running block the
            coverage the check tests follows it, as on the source. The
            caller holds _ctrlMutex.
    */
    void refreshFreqRangesLocked() {
        if (_usrp != nullptr) {
            refreshFreqRanges(*_usrp, Direction::Transmit, _freqRanges, "uhd::Sink", _channels.front());
            if (_deviceUp.load(std::memory_order_acquire)) {
                std::lock_guard probed(_probedMutex);
                if (_probed.probed) {
                    _probed.coverage = statedFrequencyRanges(_probed.truth, _freqRanges);
                }
            }
        }
    }

    /*| contract: set the transmit filter to the width offsetBandwidthFor gives for the rate
            and the LO offset written. It acts while the filter follows the rate: the start
            set it from the rate, and no BANDWIDTH write has come since. A filter of that width
            is left alone. A changed width refreshes the coverage. The caller holds _ctrlMutex.
        verified-by: uhd.tx-lo-offset-setting-moves-the-transmit-frontend
    */
    void filterFollowsOffsetLocked() {
        if (!_filterFollowsRate) {
            return;
        }
        if (applyBandwidthLocked(filterWidthsLocked(_bwAskedHz, offsetsWrittenLocked()))) {
            refreshFreqRangesLocked(); // the coverage moves with the filter
        }
    }

    /*| contract: tune the synthesizer to the request given, under the correction given and the
            LO offset given bounded by the rate in force, and answer the refusal, or an empty
            string. The coverage the device states refuses a request outside it, and a frontend
            the offset moves outside the frontend's own coverage; the device refuses a write it
            throws on. A refusal leaves the tuner where it is. A write sets the filter for the
            offset, as filterFollowsOffsetLocked states. The caller holds _ctrlMutex.
        invariant: the request this block states is the read-back carried out of the
            correction, kept in _appliedRequestHz, which the hook assigns and start() publishes.
            A replay of a value already in force writes nothing.
        verified-by: sink.uhd-states-the-frequency-the-caller-asked-for
        verified-by: sink.uhd-tunes-with-the-lo-offset
    */
    std::string applyFrequencyLocked(const std::vector<double>& frequency, double ppm, std::span<const double> loOffsetHz) {
        if (frequency.empty()) {
            return {};
        }
        std::vector<double> each, offsets;
        for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
            const double request = entryFor(frequency, i);
            const double offset  = loOffsetHz.empty() ? offsetsWrittenLocked().at(std::min(i, offsetsWrittenLocked().size() - 1UZ)) : boundedLoOffsetHz(entryFor(loOffsetHz, i), _rateActualHz);
            const auto   f       = tuneFrequencyFor(request, ppm, _freqRanges, offset, _openTruth.frontendRanges);
            if (!f) {
                return coverageRefusal(request, _freqRanges, offset);
            }
            each.push_back(*f);
            offsets.push_back(offset);
        }
        const std::vector<double> others(each.begin() + 1, each.end());
        // A frontend never given an offset holds none. An offset of zero then asks for no write of its own.
        if (writeNeeded(_freqWrittenHz, each.front()) || offsetsWrittenLocked() != offsets || _freqWrittenOthersHz != others) {
            if (_usrp == nullptr) {
                return {};
            }
            try {
                for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                    // An offset of zero tunes without one, and UHD places the frontend.
                    const auto tune = offsets[i] == 0.0 ? ::uhd::tune_request_t(each[i]) : ::uhd::tune_request_t(each[i], offsets[i]);
                    _usrp->set_tx_freq(tune, _channels[i]);
                }
                _freqWrittenHz       = each.front();
                _freqWrittenOthersHz = others;
                _loOffsetWrittenHz   = offsets;
                // The read-back carried back into the frame the caller asks in.
                _appliedFreqHz    = _usrp->get_tx_freq(_channels.front());
                _appliedRequestHz = tunedFrequencyFrom(_appliedFreqHz, ppm);
                _appliedOthersRequestHz.clear();
                for (std::size_t i = 1UZ; i < _channels.size(); ++i) {
                    _appliedOthersRequestHz.push_back(tunedFrequencyFrom(_usrp->get_tx_freq(_channels[i]), ppm));
                }
                filterFollowsOffsetLocked();
            } catch (const std::exception& e) {
                return text::callFailed("set_tx_freq", e.what());
            }
        }
        return {};
    }

    /*| contract: the frequency each listed channel holds in the frame the caller asks in, in
            the order of the channels setting, as frequency states it. The caller holds
            _ctrlMutex.
    */
    std::vector<double> heldEachLocked() const {
        std::vector<double> held{_appliedRequestHz};
        held.insert(held.end(), _appliedOthersRequestHz.begin(), _appliedOthersRequestHz.end());
        return held;
    }

    /*| contract: bound each overall gain asked for, one per listed channel, by the range the
            open device states and write it to its channel as writeOverallGains does, and
            answer the refusal, or an empty string. The gains written are the ones the hook
            assigns where no device read follows.
        verified-by: controls.uhd-a-bounded-gain-is-written-back
    */
    std::string applyGainLocked(const std::vector<double>& gains) {
        if (gains.empty()) {
            return {};
        }
        std::vector<double> each;
        for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
            each.push_back(boundedGainFor(_openTruth, "", entryFor(gains, i), "uhd::Sink"));
        }
        if (_usrp == nullptr) {
            _gainsWritten.hold(each);
            return {};
        }
        if (_gainsWritten.holds(each)) {
            return {};
        }
        if (std::string refusal = writeOverallGains(*_usrp, Direction::Transmit, _channels, each, _gainsWritten); !refusal.empty()) {
            return refusal;
        }
        return readActualGainLocked();
    }

    // The overall gain the first channel holds, for the description. The caller holds _ctrlMutex.
    std::string readActualGainLocked() {
        try {
            _actualGainDb = _usrp->get_tx_gain(_channels.front());
        } catch (const std::exception& e) {
            return text::callFailed("get_tx_gain", e.what());
        }
        return {};
    }

    /*| contract: as the source's gainsHeldLocked, in the transmit direction, the automatic loop
            aside. The caller holds _ctrlMutex.
        verified-by: controls.uhd-both-gain-settings-are-read-after-a-gain-write
    */
    std::optional<GainsHeld> gainsHeldLocked(const gr::property_map& elements) {
        if (_usrp == nullptr || _channels.empty()) {
            return std::nullopt;
        }
        return gainsHeldEach(*_usrp, Direction::Transmit, _channels, _openTruth, elements);
    }

    // The element gains a per-channel map asks for, each entry bounded by its element's range, as on the source.
    static gr::property_map boundedElementGains(const DeviceTruth& t, const gr::property_map& asked) {
        gr::property_map bounded = asked;
        for (auto& [element, value] : bounded) {
            if (std::optional<std::vector<double>> list = numbersIn(value); list.has_value() && gainElementNamed(t, std::string(element), "uhd::Sink")) {
                for (double& dB : *list) {
                    dB = boundedGainFor(t, std::string(element), dB, "uhd::Sink");
                }
                value = std::move(*list);
            }
        }
        return bounded;
    }

    /*| contract: write each element gain of a bounded per-channel map to its listed channel as
            writeElementGains does, and answer the refusal, or an empty string. The caller
            holds _ctrlMutex.
    */
    std::string applyElementGainsLocked(const gr::property_map& elements) {
        if (_usrp == nullptr || elements.empty()) {
            return {};
        }
        for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
            if (std::string refusal = writeElementGains(*_usrp, Direction::Transmit, std::span<const std::size_t>(&_channels[i], 1UZ), elementGainsAt(elements, i), _gainsWritten); !refusal.empty()) {
                return refusal;
            }
        }
        return readActualGainLocked();
    }

    /*| contract: put each listed channel on the connector antennaPerChannel gives it from the
            names given, as chooseAntenna picks it from that channel's own list, and answer the
            refusal, or an empty string. The first channel's connector is the one the block
            states, and the picks are the connectors in force.
    */
    std::string applyAntennaLocked(const std::vector<std::string>& names) {
        if (_usrp == nullptr) {
            return {};
        }
        const auto               wants = antennaPerChannel(names, _channels.size());
        std::vector<std::string> picks;
        try {
            for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                picks.push_back(chooseAntenna(_usrp->get_tx_antennas(_channels[i]), wants[i]));
            }
        } catch (const std::exception&) { // a frontend with one connector and no list
            return {};
        }
        if (std::ranges::any_of(picks, &std::string::empty) || !writeNeeded(_antennaWritten, picks)) {
            return {};
        }
        try {
            for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                _usrp->set_tx_antenna(picks[i], _channels[i]);
            }
            _antennaWritten = picks;
            _actualAntenna  = _usrp->get_tx_antenna(_channels.front());
        } catch (const std::exception& e) {
            return text::callFailed("set_tx_antenna", e.what());
        }
        return {};
    }

    /*| contract: write the analog filter width each listed channel's entry asks for, inside the
            range the unit states, or with zero put that channel's filter back on the rate and
            its LO offset in force. It answers the refusal, or an empty string: a width on a
            fixed filter, one outside the range, one the device refused. The caller holds
            _ctrlMutex.
    */
    std::string applyBandwidthSettingLocked(std::span<const double> asked) {
        if (_usrp == nullptr || asked.empty()) {
            return {};
        }
        for (const double hz : asked) {
            if (hz > 0.0 && !(_bwMaxHz > _bwMinHz)) {
                return text::notSupported(std::format("fixed at {:.0f} Hz", _bwCurHz));
            }
            if (hz > 0.0 && (hz < _bwMinHz || hz > _bwMaxHz)) {
                return text::zeroOrOutOfRange(hz, _bwMinHz, _bwMaxHz, "Hz");
            }
        }
        if (!(_bwMaxHz > _bwMinHz)) {
            return {};
        }
        _bwAskedHz.assign(asked.begin(), asked.end());
        std::ignore = applyBandwidthLocked(filterWidthsLocked(_bwAskedHz, offsetsWrittenLocked()));
        if (std::ranges::any_of(_bwEachHz, [](double hz) { return !(hz > 0.0); })) {
            return text::callFailed("set_tx_bandwidth");
        }
        refreshFreqRangesLocked(); // the coverage moves with the filter
        _filterFollowsRate = true;
        return {};
    }

    /*| contract: the source's check over the sink's keys: a gain that
            is not a finite number, an element the unit does not name, a correction past
            1000 ppm, a bandwidth or an LO offset that is not a finite number, a channel list of
            none or of three or one listing a channel twice, a wire format the family does not
            name, and a gains or output list that holds entries but not one per listed channel.
            On a read unit that holds one LO and one filter for the direction,
            directionListRefusal() refuses a frequency, lo_offset or bandwidth list the batch
            changes, and on any other perChannelRefusal(). Against the unit read it refuses,
            each only where the batch changes that value from _heldSettings, an element the unit does
            not name, a connector it does not list, a frequency the transmit coverage at the
            rate in force does not reach, a width the filter does not take and what
            stoppedOnlyRefusal() refuses; the start tests every value it holds. The unit is the
            last one an open read, kept past a stop; before the first read and under a
            device_parameter other than the one it was read under no unit's domain is tested,
            and chooseAntenna picks TX/RX or the first connector in place of a name the unit
            does not list.
        verified-by: sink.uhd-the-check-refuses-what-the-unit-does-not-take,
            sink.uhd-a-held-value-is-tested-only-where-a-call-changes-it
    */
    std::optional<gr::Refused> checkSettings(const Settings& s) const {
        if (std::ranges::any_of(s.gains.value, [](double dB) { return !std::isfinite(dB); })) {
            return gr::Refused(s.gains, text::kNotFinite);
        }
        if (const auto refusal = elementListsRefusal(s.gain_elements.value, s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.gain_elements, *refusal);
        }
        if (!std::isfinite(s.frequency_correction.value) || std::abs(s.frequency_correction.value) > kMaxCorrectionPpm) {
            return gr::Refused(s.frequency_correction, text::ppmOutOfRange(s.frequency_correction.value, kMaxCorrectionPpm));
        }
        for (const double hz : s.bandwidth.value) {
            if (!std::isfinite(hz) || hz < 0.0) {
                return gr::Refused(s.bandwidth, std::isfinite(hz) ? text::outOfRange(std::format("{} Hz", text::number(hz)), "0 or above") : std::string(text::kNotFinite));
            }
        }
        if (std::ranges::any_of(s.lo_offset.value, [](double hz) { return !std::isfinite(hz); })) {
            return gr::Refused(s.lo_offset, text::kNotFinite);
        }
        if (const auto refusal = channelsRefusal(s.channels.value, false, "in2"); refusal.has_value()) {
            return gr::Refused(s.channels, *refusal);
        }
        if (const auto refusal = widestRefusal(s); refusal.has_value()) {
            return refusal;
        }
        if (std::ranges::find(wireFormats(), s.wire_format.value) == wireFormats().end()) {
            return gr::Refused(s.wire_format, text::invalid("wire format", s.wire_format.value, text::join(wireFormats())));
        }
        if (const auto refusal = perChannelRefusal(s.gains->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.gains, *refusal);
        }
        if (const auto refusal = perChannelRefusal(s.output->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.output, *refusal);
        }
        std::lock_guard lock(_probedMutex);
        const bool read = _probed.probed && _probed.deviceParameter == s.device_parameter.value;
        // As Source::frontendListsRefusal, for the LO and the filter.
        const bool oneFrontend = read && holdsOneFrontendPerDirection(_probed.truth);
        const auto listRefusal = [&](const auto& asked, const auto& held) {
            return oneFrontend ? (asked.value != held.value ? directionListRefusal(asked.value, _probed.truth) : std::nullopt) : perChannelRefusal(asked->size(), s.channels->size());
        };
        if (const auto refusal = listRefusal(s.frequency, _heldSettings.frequency); refusal.has_value()) {
            return gr::Refused(s.frequency, *refusal);
        }
        if (const auto refusal = listRefusal(s.lo_offset, _heldSettings.lo_offset); refusal.has_value()) {
            return gr::Refused(s.lo_offset, *refusal);
        }
        if (const auto refusal = listRefusal(s.bandwidth, _heldSettings.bandwidth); refusal.has_value()) {
            return gr::Refused(s.bandwidth, *refusal);
        }
        if (!read) {
            return std::nullopt; // no unit read, or one read under another device_parameter
        }
        const DeviceTruth& t = _probed.truth;
        if (s.gain_elements.value != _heldSettings.gain_elements.value) {
            for (const auto& [element, value] : s.gain_elements.value) {
                if (std::ranges::none_of(t.gains, [&element](const DeviceTruth::GainElement& g) { return std::string_view(g.name) == std::string_view(element); })) {
                    return gr::Refused(s.gain_elements, text::invalidGainElement(std::string_view(element), gainElementNames(t)));
                }
            }
        }
        for (const std::string& name : s.output.value != _heldSettings.output.value ? s.output.value : std::vector<std::string>{}) {
            if (const auto refusal = connectorRefusal(t.antennas, name); refusal.has_value()) {
                return gr::Refused(s.output, *refusal);
            }
        }
        for (const double hz : s.bandwidth.value != _heldSettings.bandwidth.value ? s.bandwidth.value : std::vector<double>{}) {
            if (hz > 0.0 && !(t.bwMaxHz > t.bwMinHz)) {
                return gr::Refused(s.bandwidth, text::notSupported(std::format("fixed at {:.0f} Hz", t.bwCurHz)));
            }
            if (hz > 0.0 && (hz < t.bwMinHz || hz > t.bwMaxHz)) {
                return gr::Refused(s.bandwidth, text::zeroOrOutOfRange(hz, t.bwMinHz, t.bwMaxHz, "Hz"));
            }
        }
        if (const auto refusal = stoppedOnlyRefusal(s, _heldSettings, _probed.truth, _probed.channels); refusal.has_value()) {
            return refusal;
        }
        if (!_probed.coverage.empty() && (s.frequency.value != _heldSettings.frequency.value || s.lo_offset.value != _heldSettings.lo_offset.value)) {
            for (std::size_t i = 0UZ; i < s.frequency->size(); ++i) {
                const double hz     = s.frequency.value[i];
                const double offset = s.lo_offset->empty() ? 0.0 : boundedLoOffsetHz(entryFor(s.lo_offset.value, i), _probed.rateHz);
                if (const auto refusal = frontendRefusal(hz, s.frequency_correction.value, offset, _probed.coverage); refusal.has_value()) {
                    return gr::Refused(s.frequency, *refusal);
                }
            }
        }
        return std::nullopt;
    }

    // ---- the burst and the drain ------------------------------------------------------------

    ::uhd::tx_streamer::sptr streamerSnapshot() const {
        std::lock_guard lock(_ctrlMutex);
        return _stream;
    }

    /*| contract: whether a parked drain ends the burst on this pass. Once per park: the flag
            the park raises is the record that the attempt was made.
        why: an end of burst is a send, and against a device that stopped consuming it runs the
            whole send timeout, leaves the carrier up and says so. Attempted on every pass, a
            pause against such a device costs one attempt and one line a second for as long as
            the pause lasts, and a stop then joins behind the attempt in flight. The timeout
            is kSendTimeoutS, read from the argument every send here carries; no case drives a
            device that stops consuming.
    */
    static bool endBurstOnThisPass(bool alreadyParked) { return !alreadyParked; }

    /*| contract: end the burst if one is open, and say what the attempt did: NoneOpen where no
            burst was open, Placed where the end went out, and NotPlaced where the send placed
            nothing. The radio stops keying on an end placed; the streamer and the device stay,
            and the next send opens a fresh burst. Every end placed is counted for the stop's
            wait.
        invariant: the streamer is taken as a shared handle, so it stays alive for the send even
            where a teardown resets the block's own pointer underneath.
        trap: a send that placed nothing leaves the radio keyed, so the burst flag goes back up
            and the line says so. UHD returns fewer samples than asked for under a timeout, and
            a flag lowered on such a send tells a teardown the carrier is down when it is not.
        verified-by: sink.uhd-a-stop-waits-for-its-own-acknowledgment
    */
    EndOfBurst endBurstWith(const ::uhd::tx_streamer::sptr& stream) {
        if (stream == nullptr) {
            return EndOfBurst::NoneOpen;
        }
        std::lock_guard send(_sendMutex);
        if (!_bursting.exchange(false, std::memory_order_acq_rel)) {
            return EndOfBurst::NoneOpen;
        }
        try {
            ::uhd::tx_metadata_t md;
            md.start_of_burst = false;
            md.end_of_burst   = true;
            md.has_time_spec  = false;
            const std::array<std::complex<float>, kMaxChannels> nothing{};
            const std::array<const void*, kMaxChannels>         buffs{&nothing[0], &nothing[1]};
            if (stream->send(::uhd::tx_streamer::buffs_type(buffs.data(), sendChannels()), 1, md, kSendTimeoutS) == 0UZ) {
                _bursting.store(true, std::memory_order_release);
                std::fprintf(stderr, "[uhd::Sink] the end of burst was not placed after %.0f s; the carrier stays up\n", kSendTimeoutS);
                return EndOfBurst::NotPlaced;
            }
        } catch (const std::exception& e) {
            _bursting.store(true, std::memory_order_release);
            std::fprintf(stderr, "[uhd::Sink] end of burst: %s\n", e.what());
            return EndOfBurst::NotPlaced;
        }
        _endsPlaced.fetch_add(1, std::memory_order_acq_rel);
        return EndOfBurst::Placed;
    }

    /*| contract: end the burst a stop found open on stream and record what the device said about
            it: stopBurstEnd() as that answer states, and unconfirmedByFlushBoundSamples() for a
            stop that gave up its wait or left the carrier up. The wait for the acknowledgment
            ends once burstAcks() reaches the count of ends placed in the run, or at
            burstAckBoundMs, and a stop that gave up says so on standard error.
        why: the device acknowledges the ends in the order they were placed, so the stop's own
            acknowledgment is the one that brings the count up to the ends placed. A pause ends
            a burst on the drain, the device acknowledges it once that tail has
            played, and the next burst queues behind it: an acknowledgment counted after the stop
            began can be that earlier burst's.
        verified-by: sink.uhd-a-stop-waits-for-its-own-acknowledgment
    */
    void endBurstAtStop(const ::uhd::tx_streamer::sptr& stream, double rateHz, std::string_view wireFormat, std::size_t heldBytes = kDeviceHeldBytes) {
        BurstEnd said = BurstEnd::NoneOpen;
        switch (endBurstWith(stream)) {
        case EndOfBurst::NoneOpen: break;
        case EndOfBurst::NotPlaced: said = BurstEnd::NotPlaced; break;
        case EndOfBurst::Placed: {
            const auto bound = burstAckBoundMs(rateHz, wireFormat, heldBytes);
            if (waitForBurstAck([this] { return burstAcks(); }, _endsPlaced.load(std::memory_order_acquire), bound)) {
                said = BurstEnd::Acknowledged;
            } else {
                said = BurstEnd::Unconfirmed;
                std::fprintf(stderr, "[uhd::Sink] stopped without the device acknowledging the end of burst inside %lld ms; the tail may not have left the radio\n", static_cast<long long>(bound.count()));
            }
            break;
        }
        }
        const bool undecided = said == BurstEnd::Unconfirmed || said == BurstEnd::NotPlaced;
        _unconfirmedBound.store(undecided ? static_cast<std::uint64_t>(heldBytes / wireBytesPerSample(wireFormat)) : 0ULL, std::memory_order_release);
        _stopBurstEnd.store(said, std::memory_order_release);
    }

    /*| frame: the most an N210 or a B2xx holds between the host and the air, in bytes, and the
            figure a stop takes where the open address states no send buffer. An N210's flow
            control lets the host run the unit's SRAM ahead of the transmit DSP, and UHD 4.9
            states that SRAM as USRP2_SRAM_BYTES, 1 MiB, which is also its default send buffer
            there; a B2xx holds less.
        trap: a model with a larger transmit buffer, an X3xx's DRAM FIFO, holds more than this,
            and a stop on one can give up its wait while the tail still plays unless the address
            states the buffer.
    */
    static constexpr std::size_t kDeviceHeldBytes = 1UZ << 20;

    /*| contract: the longest a stop waits for the device to acknowledge its end of burst: the
            play-out at rateHz of heldBytes, what the device can still hold, in the wire format
            in force, with the margin and the floor every play-out here carries.
        why: the device acknowledges once the last sample has left the radio, so the wait is
            the time the samples it holds take to reach the air: about a second for an N210's
            SRAM at 250 kS/s in sc16, and 21 ms past the margin for a B2xx on the rule's frames
            at 61.44 MS/s.
        verified-by: sink.uhd-a-stop-waits-for-the-burst-acknowledgment
    */
    static std::chrono::milliseconds burstAckBoundMs(double rateHz, std::string_view wireFormat, std::size_t heldBytes = kDeviceHeldBytes) {
        return playOutMs(static_cast<std::uint64_t>(heldBytes / wireBytesPerSample(wireFormat)), rateHz);
    }

    /*| contract: wait until acks() reaches target, or until bound has passed, and say whether it
            did. acks is read every millisecond.
        verified-by: sink.uhd-a-stop-waits-for-the-burst-acknowledgment
    */
    template <typename Acks>
    static bool waitForBurstAck(Acks&& acks, std::uint64_t target, std::chrono::milliseconds bound) {
        const auto deadline = std::chrono::steady_clock::now() + bound;
        for (;;) {
            if (acks() >= target) {
                return true;
            }
            if (std::chrono::steady_clock::now() >= deadline) {
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    /*| contract: let the queue reach the streamer, bounded by how long it takes to play out at
            the rate in force. Called with no lock held, before the drain is joined.
    */
    void playOut() {
        double rateHz = 0.0;
        {
            std::lock_guard lock(_ctrlMutex);
            rateHz = _rateActualHz;
        }
        playOutAt(rateHz);
    }

    /*| trap: a held carrier consumes nothing. The drain parks on _held and takes nothing out of
            the ring, so a wait here cannot end by the queue emptying: it runs its whole
            deadline and leaves the queue where it was. A stop made under a hold is a discard,
            and the count it owes goes out through unsentAtStop.
        verified-by: sink.uhd-a-held-stop-ends-at-once
    */
    void playOutAt(double rateHz) {
        if (_held.load(std::memory_order_acquire)) {
            return;
        }
        const std::size_t queued = ringElements();
        if (queued == 0UZ) {
            return;
        }
        const auto deadline = std::chrono::steady_clock::now() + playOutMs(static_cast<std::uint64_t>(queued), rateHz);
        while (ringElements() > 0UZ && !_drainDead.load(std::memory_order_acquire) && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    /*| contract: hand the ring to the streamer for as long as the block runs. A send that
            cannot place its samples ends the drain and the block with it, rather than waiting
            on a device that has stopped taking them.
        frame: the blocking send is this family's pace: the work call only keeps the ring fed.
            A pause ends the burst here and leaves the queue where it is, so a resume sends what
            was already handed over.
        frame: a send reads the ring in place: the whole contiguous span the ring holds, never
            across the ring's end, and at most sendCapSamples of the rate in force. The samples
            leave the ring once it returns. A failed send also takes its span off the ring. The
            unsent count a stop reports holds only samples no send was handed.
        frame: the send's own timeout is the drain's one timed wait. An empty ring and a park
            both wait on _drainBell, which the work call rings after each write and which a
            pause, a resume and a stop ring after they change.
        trap: a sleep of a fixed length on an empty ring can outlast the device's own buffer.
            A B205mini holds 16 frames of 2040 samples, 0.53 ms at 61.44 MS/s, against a 1 ms
            sleep.
        measured: a B205mini at 61.44 MS/s fed 16384-sample chunks at the wall clock's pace
            took 30,100 sends a second of one frame each, and 140 to 620 sends a second over
            the span. The drain's CPU time stayed at 4.0 to 4.2 ms per million samples either
            way, which is UHD's conversion and transport.
        verified-by: sink.uhd-a-send-takes-the-span-up-to-the-cap
    */
    void drainLoop() {
        const ::uhd::tx_streamer::sptr stream = streamerSnapshot();
        if (stream == nullptr) {
            return;
        }
        while (!_drain.stopRequested()) {
            // A pause keeps the queue and waits for the resume.
            if (_held.load(std::memory_order_acquire)) {
                if (endBurstOnThisPass(_drainParked.load(std::memory_order_acquire))) {
                    std::ignore = endBurstWith(stream);
                    _endOwed.store(false, std::memory_order_release);
                    _drainParked.store(true, std::memory_order_release);
                }
                awaitBell([this] {
                    return !_drain.stopRequested() && _held.load(std::memory_order_acquire) && _drainParked.load(std::memory_order_acquire);
                });
                continue;
            }
            if (_drainParked.load(std::memory_order_acquire)) {
                _drainParked.store(false, std::memory_order_release);
            }
            if (_endOwed.exchange(false, std::memory_order_acq_rel)) {
                std::ignore = endBurstWith(stream);
                continue;
            }
            std::size_t       tail = 0;
            const std::size_t have = _ring.available(tail);
            if (have == 0UZ) {
                awaitBell([this] {
                    std::size_t at = 0;
                    return !_drain.stopRequested() && !_held.load(std::memory_order_acquire) && !_endOwed.load(std::memory_order_acquire) && _ring.available(at) == 0UZ;
                });
                continue;
            }
            const std::size_t pos   = tail & _ring.mask();
            const BurstSend   burst = nextBurstSend(tail, std::min({have, _sendCapSamples.load(std::memory_order_acquire), _ring.buf.size() - pos}));
            const bool        sent  = sendChunk(stream, pos, burst.n, burst.endsBurst, burst.timeNs);
            const bool        owed  = retireBurstMarks(tail, burst);
            if (!sent) {
                _drainDead.store(true, std::memory_order_release);
                return;
            }
            if (owed) {
                std::ignore = endBurstWith(stream);
            }
        }
    }

    /*| contract: the send that starts at the ring index tail and takes at most n samples. It
            ends at a burst's last sample and carries end_of_burst there. It stops short of a
            timed sample, and a send that starts at one carries that sample's time.
        verified-by: sink.uhd-a-timed-burst-starts-at-its-time
    */
    BurstSend nextBurstSend(std::size_t tail, std::size_t n) {
        BurstSend       send{.n = n, .endsBurst = false, .timeNs = std::nullopt};
        std::lock_guard lock(_burstMutex);
        for (const BurstMark& mark : _burstMarks) {
            if (mark.position < tail) {
                continue;
            }
            const std::size_t offset = mark.position - tail;
            if (offset >= send.n) {
                break;
            }
            if (mark.timeNs.has_value()) {
                if (offset > 0UZ) {
                    send.n = offset;
                    break;
                }
                send.timeNs = mark.timeNs;
            }
            if (mark.endsBurst) {
                send.n         = offset + 1UZ;
                send.endsBurst = true;
                break;
            }
        }
        return send;
    }

    /*| contract: take the marks of the samples burst sent off the queue, move the ring's tail
            past them, and answer whether a mark among them ended a burst the send did not end.
        why: the epilogue can mark the stream's last sample after the send that takes it was
            formed. The end of burst it asked for then goes out on its own, straight after.
    */
    bool retireBurstMarks(std::size_t tail, const BurstSend& burst) {
        const std::size_t end  = tail + burst.n;
        bool              owed = false;
        std::lock_guard   lock(_burstMutex);
        while (!_burstMarks.empty() && _burstMarks.front().position < end) {
            const BurstMark& mark = _burstMarks.front();
            owed                  = owed || (mark.endsBurst && !(burst.endsBurst && mark.position + 1UZ == end));
            _burstMarks.pop_front();
        }
        _ring.advanceTo(end);
        return owed;
    }

    // Wait on the drain's bell where idle() still holds once the bell is armed.
    template <typename Idle>
    void awaitBell(Idle&& idle) {
        const std::uint32_t token = _drainBell.arm();
        if (idle()) {
            _drainBell.wait(token);
        } else {
            _drainBell.disarm();
        }
    }

    // The channels one send carries: those listed, at most two.
    std::size_t sendChannels() const { return std::min(_channels.size(), kMaxChannels); }

    /*| contract: place the n samples at the queue position pos on the streamer, each listed
            channel's from its own queue, opening a burst where none is open. endsBurst ends
            the burst at the last of them, counted as an end placed. timeNs times the first of
            them on the device clock. False where the device stopped taking them, which is a
            send that timed out or threw. The burst flag is written where the call opens a
            burst and where it ends one.
        frame: a send UHD returns short is finished by further sends of the rest, which carry
            neither the start nor the time and carry the end of burst where the first asked
            for it.
    */
    bool sendChunk(const ::uhd::tx_streamer::sptr& stream, std::size_t pos, std::size_t n, bool endsBurst = false, std::optional<std::int64_t> timeNs = std::nullopt) {
        std::lock_guard    send(_sendMutex);
        ::uhd::tx_metadata_t md;
        md.start_of_burst = !_bursting.load(std::memory_order_acquire);
        md.end_of_burst   = endsBurst;
        md.has_time_spec  = timeNs.has_value();
        if (timeNs.has_value()) {
            md.time_spec = ::uhd::time_spec_t::from_ticks(*timeNs, 1e9);
        }
        const std::size_t                                   channels = sendChannels();
        std::array<const std::complex<float>*, kMaxChannels> from{_ring.buf.data() + pos, nullptr};
        if (channels > 1UZ) {
            from[1] = _ring2.buf.data() + pos;
        }
        std::size_t done = 0UZ;
        try {
            while (done < n) {
                const std::array<const void*, kMaxChannels> buffs{from[0] + done, channels > 1UZ ? from[1] + done : nullptr};
                const std::size_t                           sent = stream->send(::uhd::tx_streamer::buffs_type(buffs.data(), channels), n - done, md, kSendTimeoutS);
                if (sent == 0UZ) {
                    std::fprintf(stderr, "[uhd::Sink] the send timed out after %.0f s; the device stopped taking samples\n", kSendTimeoutS);
                    return false;
                }
                done += sent;
                md.has_time_spec = false;
                if (md.start_of_burst) {
                    md.start_of_burst = false;
                    _bursting.store(true, std::memory_order_release);
                }
            }
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[uhd::Sink] send: %s\n", e.what());
            return false;
        }
        if (endsBurst) {
            _bursting.store(false, std::memory_order_release);
            _endsPlaced.fetch_add(1, std::memory_order_acq_rel);
        }
        return true;
    }

    /*| contract: count one message of the device's asynchronous channel, one count per kind it
            carries: a gap, a lost packet, a late packet, a burst acknowledgment. chain is the
            transmit chain the message names, which counts the acknowledgments apart.
        frame: the device raises an underflow when the host stopped feeding it, an
            underflow-in-packet when a packet ran out mid-way, a sequence error in or out of a
            burst when a packet never arrived, a time error when a packet arrived after the time
            it carried, and a burst acknowledgment when the last sample of a burst left the
            radio. Each chain of a two-channel stream sends its own message, so a gap there
            counts once per chain.
        trap: the codes are bit flags and one message can carry several. Compared for equality,
            a message carrying two flags counts as neither.
        verified-by: sink.uhd-counts-transmit-events-by-bit
    */
    void countAsyncEvent(::uhd::async_metadata_t::event_code_t code, std::size_t chain = 0UZ) {
        using Md = ::uhd::async_metadata_t;
        if ((code & Md::EVENT_CODE_BURST_ACK) != 0) {
            _burstAcksOn[std::min(chain, kMaxChannels - 1UZ)].fetch_add(1, std::memory_order_acq_rel);
        }
        if ((code & (Md::EVENT_CODE_UNDERFLOW | Md::EVENT_CODE_UNDERFLOW_IN_PACKET)) != 0) {
            _counters.underrunEvents.fetch_add(1, std::memory_order_relaxed);
        }
        if ((code & (Md::EVENT_CODE_SEQ_ERROR | Md::EVENT_CODE_SEQ_ERROR_IN_BURST)) != 0) {
            _sequenceErrors.fetch_add(1, std::memory_order_relaxed);
        }
        if ((code & Md::EVENT_CODE_TIME_ERROR) != 0) {
            _latePackets.fetch_add(1, std::memory_order_relaxed);
        }
    }

    /*| contract: take one message off channel, waiting up to timeoutS, and count it. False where
            none arrived; a throw from the channel reaches the caller.
        verified-by: sink.uhd-counts-transmit-events-by-bit
    */
    template <typename Channel>
    bool takeAsyncMessage(Channel& channel, double timeoutS) {
        ::uhd::async_metadata_t md;
        if (!channel.recv_async_msg(md, timeoutS)) {
            return false;
        }
        countAsyncEvent(md.event_code, md.channel);
        return true;
    }

    /*| contract: count what the device's asynchronous channel carries until a stop is requested
            of this thread.
        trap: the poll has a timeout of its own so the thread notices a stop rather than parking
            in the device library until the next message, which on an idle transmitter never
            comes.
    */
    void asyncLoop() {
        const ::uhd::tx_streamer::sptr stream = streamerSnapshot();
        if (stream == nullptr) {
            return;
        }
        while (!_async.stopRequested()) {
            try {
                std::ignore = takeAsyncMessage(*stream, 0.1);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "[uhd::Sink] async channel: %s (the transmit gap counts stop here)\n", e.what());
                return;
            }
        }
    }
};

inline std::string Sink::closedRadio() { return description::render(Sink::descriptionFor(ProbedDomain{})); }

} // namespace capture::uhd
