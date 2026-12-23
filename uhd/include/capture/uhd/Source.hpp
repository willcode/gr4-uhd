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
#include <gnuradio-4.0/Tag.hpp>

#include <gnuradio-4.0/thread/thread_pool.hpp>

#include <capture/common/ControlDesc.hpp>
#include <capture/common/Properties.hpp>
#include <capture/common/Source.hpp>
#include <capture/uhd/Device.hpp>
#include <capture/uhd/Radio.hpp>

#include <uhd/device.hpp>
#include <uhd/exception.hpp>
#include <uhd/property_tree.hpp>
#include <uhd/types/device_addr.hpp>
#include <uhd/types/sensors.hpp>
#include <uhd/types/time_spec.hpp>
#include <uhd/types/tune_request.hpp>
#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/usrp/subdev_spec.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <complex>
#include <concepts>
#include <cstdint>
#include <cstdio>
#include <format>
#include <functional>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <set>
#include <source_location>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace capture::uhd {

/*| role: the receive block for Ettus USRP radios over libuhd, at the head of a chain. It
        streams one or two device channels and states a control surface read from the open
        unit.
    contract: out carries the first channel the channels setting lists and out2 the second.
        The first block of a stream carries gr:sample_rate and gr:frequency, the rate and the
        frequency in force. A block carries the timing tag named time_tag_name where
        time_tag_interval has passed, stamped with the time the device stamped its first sample. The first block after a gap carries gr:rx_overflow with the
        cause in rx_overflow_cause, and gr:n_dropped_samples where the stamps measure the
        shed. The first sample a retune reaches carries the new gr:frequency.
    contract: T is the sample type of both ports. In the float form full scale is 1.0, and
        libuhd divides each code by 32767. In the 16-bit form full scale is 32768: an sc16 wire
        gives the code the radio sent, and an sc8 wire the code times 256, corrected by libuhd for
        the gain of the DSP on an N200, N210, USRP2 or B100. The settings, the readings, the
        controls, the tags and the gap markers are the same in both.
    trap: the DSP core of an N200, N210, USRP2 or B100 halves its samples at some decimations.
        libuhd doubles them in every converter but the one from sc16 to sc16, so the 16-bit form
        of an sc16 stream is 6 dB low there. libuhd offers no read of the factor.
    trap: over an sc8 wire on those four radios the correction is about 1.001, and twice that where
        the core halves. libuhd's table casts the product to 16 bits with no limit, and a part at
        full scale can wrap in the 16-bit form: code -128 can read as a large positive part. Such a
        stream runs on the sc16 wire or in the float form.
    contract: everything a host sets is a member of Settings, written through set() or a
        settings message. frequency, frequency_correction and lo_offset reach a streaming device
        on the block's control thread, one tune at a time in the order given; the gains, the
        automatic gain mode, the connector, the filter, the corrections and device_time are
        written by the settings hook on the consumer thread. A batch carrying one of those waits
        on that thread behind a tune in flight, about 100 ms on a B205mini, and the receive
        waits with it. device_parameter, sample_rate, channels, wire_format, master_clock_rate,
        clock_source, time_source, subdev, the three transport sizes and the thread placement
        carry gr::StoppedOnly, so core refuses a write of one while the block runs; start()
        alone reads them. The three tag settings apply from the next block.
    contract: frequency, gains, input, gain_mode, lo_offset, bandwidth and the two
        corrections hold no entry or one entry per listed channel, each written to its
        channel, and each element of gain_elements holds such a list. An empty list changes
        nothing. After any gain write the hook assigns gains and gain_elements from what the
        device holds.
    contract: the readings a host reads are members of Status, published and never assigned:
        the stream state, the loss counts from the start of the stream, the transport, the
        filter, the unit and its sensors.
    trap: a key the device refuses fails at the set() that wrote it, and a tune the device
        refuses is published beside the request with the refusal as the reason. A start failure
        ends the run. A stream that delivers nothing for at least 5 s ends the
        block with an error.
    invariant: the consumer thread receives into the output edge and never waits on a device
        call another thread makes, apart from the clock offset read once a device-clock set
        latches. _ctrlMutex serializes the control calls. A sensor sweep does not hold it
        across its device reads.
    invariant: _deviceUp stays false until start() has started the stream, ahead of its
        threads. Every holder after that store takes _ctrlMutex and tests _deviceUp under it.
        Until then start() alone uses the device handle.
    invariant: start() keeps the handle it opened in a local, takes _startMutex, tests for a
        stop and only then stores the handle in _usrp under _ctrlMutex. It holds the mutex
        through its write of streaming. stop() raises _stopping and passes _startMutex ahead
        of its teardown, so from the open on a stop waits for the start, and the last state
        word is the stop's. The reference wait polls _stopping: a stop ends it within one
        poll, and the start then releases the device and returns.
    invariant: _startMutex is taken ahead of _teardownMutex, _sensorMutex and _ctrlMutex,
        in that order, and never with one of them held. stop() holds none while it passes.
        hardwareTeardown() does not pass it: a start that fails calls the teardown with the
        mutex held.
    trap: a stop on a second thread during multi_usrp::make runs beside the open, while the
        block holds no handle: the start then releases the handle it opened. A scheduler
        runs its stop sweep and its start sweep under one mutex, and its stop reaches the
        block once start() has returned. A lifecycle Set at the block's own
        message port is such a stop where a second thread calls the scheduler's
        processScheduledMessages() during the start: with no worker running, that call
        handles each block's messages on the calling thread, under no mutex of the sweeps. A
        host never makes that call from a second thread between its request to start the
        scheduler and the return of that request, and never writes a lifecycle change to a
        block's port: it changes the scheduler's state, whose sweeps hold the mutex.
    why: a USRP has no fractional-ppm register. frequency_correction is therefore applied as a
        scaled tune through capture::correctedTuneHz. A positive setting says the reference
        runs fast.
    verified-by: controls.uhd-a-settings-pass-never-waits-on-a-tune
*/
template <capture::SourceSample T>
struct Source : gr::Block<Source<T>> {
    using Description = gr::Doc<R"(USRP source via libuhd.
Complex float or complex 16-bit samples over the sc16 or sc8 wire format. out carries the first device channel the
channels setting lists, and out2 the second where it lists two; out2 may stay unconnected.
The device list asks libuhd with the empty hint; a radio reached only through DPDK is not listed.)">;

    gr::PortOut<T>               out;
    gr::PortOut<T, gr::Optional> out2;

    static constexpr const char* kDevice = "uhd"; // the family name a device listing and a probe carry
    static constexpr bool        kListingOpens = false; // the listing asks libuhd, which opens no unit
    static constexpr double      kDefaultRateHz      = 2'000'000.0;
    static constexpr double      kDefaultFrequencyHz = 100'000'000.0;
    /*| why: the clock_source and time_source settings take a 10 MHz reference and a PPS from
            outside the unit. The block declares ingests/time for them. It leaves the unit's
            reference and PPS outputs as the unit sets them, and declares no emits/time.
    */
#ifdef CAPTURE_BLOCK_LABELS
    static constexpr auto attributes = gr::block::describe(1U, gr::block::labels::family(kDevice, "USRP radios driven through libuhd."),
        gr::block::labels::role::source, gr::block::labels::holds::device, gr::block::labels::ingests::rf, gr::block::labels::ingests::time);
#endif
    struct Settings {
        gr::Annotated<std::string, gr::Visible, gr::StoppedOnly, gr::Doc<"UHD addr kwargs; serial=<s>,type=b200">> device_parameter;
        gr::Annotated<double, gr::Unit<"Hz">, gr::Visible, gr::StoppedOnly, gr::Doc<"requested rate (snapped by UHD)">> sample_rate = kDefaultRateHz;
        gr::Annotated<std::vector<double>, gr::Unit<"Hz">, gr::Visible, gr::Doc<"center frequency, per channel or one on a B2xx">> frequency = std::vector<double>{kDefaultFrequencyHz};
        gr::Annotated<std::vector<double>, gr::Unit<"dB">, gr::Visible, gr::Doc<"overall RX gain per listed channel">> gains  = std::vector<double>{35.0};
        /*| contract: the gain of each element the open unit names, in dB, keyed by the name UHD
                gives it, as a list of one entry per listed channel, each written to its
                channel. An entry is written after the overall gain of the same batch, so the
                element ends on the value given. Each value is bounded to the element's range.
                After any gain write the hook assigns this map and gains from what the device
                holds, since UHD moves the overall gain with an element and the elements with
                the overall gain.
            verified-by: controls.uhd-an-element-gain-is-written-through-its-setting
        */
        gr::Annotated<gr::property_map, gr::Doc<"gain per element the unit names, a list per channel, in dB">> gain_elements;
        gr::Annotated<std::vector<bool>, gr::Doc<"hardware AGC per listed channel">>                       gain_mode = std::vector<bool>{false};
        gr::Annotated<double, gr::Unit<"ppm">, gr::Doc<"applied as a scaled tune">>                         frequency_correction = 0.0;
        /*| contract: the RF frontend tunes this far from the center, and the digital converter
                shifts the band back. A positive offset puts the frontend above the center. The LO
                spur then sits off the center by the offset. Zero lets UHD place the frontend. Each
                tune bounds the offset to half the rate in force either side. The analog filter the
                start sets from the rate widens by twice the offset in force. A change retunes the
                running stream. A start whose tune the coverage refuses fails. A later tune the
                coverage refuses keeps the earlier offset in force, and the setting keeps the
                request. The LO_OFFSET control names this setting.
            verified-by: uhd.lo-offset-setting-moves-the-receive-frontend
        */
        gr::Annotated<std::vector<double>, gr::Unit<"Hz">, gr::Doc<"RF frontend offset from the center; one entry on a B2xx">> lo_offset = std::vector<double>{0.0};
        gr::Annotated<std::vector<std::string>, gr::Doc<"receive connector per listed channel">> input;
        /*| contract: the analog filter width. Zero lets the filter follow the rate and the LO
                offset, as the start sets it; a width outside the range the open unit states is
                refused. The setting keeps the width set, and current_bandwidth states the width
                the device settled on.
            verified-by: controls.uhd-the-check-refuses-what-the-unit-does-not-take
        */
        gr::Annotated<std::vector<double>, gr::Unit<"Hz">, gr::Doc<"analog filter width; one entry on a B2xx; 0 follows the rate">> bandwidth = std::vector<double>{0.0};
        /*| contract: the frontend's automatic DC offset and IQ balance corrections, one entry per
                listed channel. Written only where the open unit's property tree carries the
                enable; a unit without one keeps the value set and writes nothing, and the
                descriptor is absent.
        */
        gr::Annotated<std::vector<bool>, gr::Doc<"automatic DC offset correction, per channel or one on a B2xx">>     dc_offset_correction  = std::vector<bool>{true};
        gr::Annotated<std::vector<bool>, gr::Doc<"automatic IQ balance correction, per channel or one on a B2xx">>    iq_balance_correction = std::vector<bool>{true};
        /*| contract: timing tags taken from the device clock rather than the host's. Turning it
                on sets the device clock, as setDeviceTimeLocked states, at the start or at once.
            verified-by: uhd.device-time
        */
        gr::Annotated<bool, gr::Doc<"timing tags from the device clock; on sets that clock">>                 device_time = false;
        gr::Annotated<bool, gr::Doc<"emit wall-clock timing tags">>                                         emit_time_tags = true;
        gr::Annotated<float, gr::Unit<"s">, gr::Doc<"minimum interval between timing tags">>                time_tag_interval     = 1.0f;
        gr::Annotated<std::string, gr::Doc<"tag time_tag_name">>                                             time_tag_name     = std::string("SDR_WALLCLOCK");
        /*| contract: start() writes it before it reads the control surface and builds the streamer.
            verified-by: uhd.receive-side
        */
        gr::Annotated<std::string, gr::StoppedOnly, gr::Doc<"receive frontend as a subdevice spec, 'A:B'; empty keeps the device's">> subdev;
        /*| contract: one streamer carries the device channels listed, the first on out and the
                second on out2, and both start at one device time. The check refuses a list of no
                channel or of three and a channel listed twice; a start refuses a connected out2
                with one channel listed, and after the open a channel the device does not offer
                under the subdevice spec in force.
            contract: frequency, gains, input, gain_mode, lo_offset, bandwidth, the two
                corrections and each element of gain_elements hold one entry per listed channel
                in the same order, and each entry is written to its channel; the check refuses a
                list of another length but none. On a read B200, B210, B200mini, B205mini or B206mini,
                frequency, lo_offset, bandwidth and the two corrections hold one entry, which
                every channel takes. The sample rate and the clocks apply to the unit. The first
                channel answers the surface; out2's gr:frequency is the second channel's.
            trap: a B210's two receive chains share one local oscillator and one converter
                clock, and UHD's AD936x driver sets the filter and the two corrections for the
                direction, which is why those take one entry there. Each channel's frequency
                and filter are read back after the write and the settings state what each
                channel holds. The gain, the automatic gain and the connector are each chain's
                own.
            verified-by: uhd.two-channels-align
            verified-by: controls.uhd-a-channel-list-is-checked-before-the-open
        */
        gr::Annotated<std::vector<gr::Size_t>, gr::StoppedOnly, gr::Doc<"device channels streamed on out and out2">> channels = std::vector<gr::Size_t>{0U};
        gr::Annotated<std::string, gr::StoppedOnly, gr::Doc<"'sc16' or 'sc8'">>                             wire_format       = std::string("sc16");
        gr::Annotated<std::string, gr::StoppedOnly, gr::Doc<"reference to discipline the device by; empty keeps its own">> clock_source;
        gr::Annotated<std::string, gr::StoppedOnly, gr::Doc<"source of the timing edge; empty keeps its own">> time_source;
        gr::Annotated<double, gr::Unit<"Hz">, gr::StoppedOnly, gr::Doc<"0 lets UHD choose">>                master_clock_rate = 0.0;
        /*| contract: on a B2xx with no num_recv_frames, as a setting or a device-string key, the
                source opens 20 ms of frames at the rate asked for, at most 4 MiB of them (17 ms at
                61.44 MS/s), in frames of a millisecond up to 4086 samples unless recv_frame_size is
                given; every other unit keeps UHD's sizes. A count given leaves the frame to UHD; a
                frame given gets a count of 20 ms of it, never fewer samples than UHD's own 16
                frames of 2040. transport_depth states the frames in use.
            trap: UHD's own 16 frames on a B2xx cover 0.53 ms at 61.44 MS/s.
            verified-by: uhd.a-b2xx-opens-with-the-transport-of-the-rule
        */
        gr::Annotated<double, gr::Unit<"B">, gr::StoppedOnly, gr::Doc<"receive frame bytes; 0: the B2xx rule or UHD's">>    recv_frame_size = 0.0;
        gr::Annotated<double, gr::StoppedOnly, gr::Doc<"receive frames; 0: the B2xx rule or UHD's (N2xx 32)">>               num_recv_frames = 0.0;
        gr::Annotated<double, gr::Unit<"B">, gr::StoppedOnly, gr::Doc<"socket buffer bytes; 0 lets UHD choose (N2xx 50e6)">> recv_buff_size  = 0.0;
        /*| contract: where the receive thread runs. Unset, the thread keeps what the system gives
                it. capture::threading::placeOwnThread states the scale; a placement the system
                refuses is a line on standard error.
            verified-by: threading.an-asked-placement-is-applied-or-named
        */
        gr::Annotated<double, gr::StoppedOnly, gr::Doc<"receive thread real-time priority, 0 to 1; 0 keeps the system's">>   thread_priority = 0.0;
        gr::Annotated<double, gr::StoppedOnly, gr::Doc<"receive thread's processor; -1 keeps the system's choice">>          cpu             = -1.0;

        GR_MAKE_REFLECTABLE(Settings, device_parameter, sample_rate, frequency, gains, gain_elements, gain_mode, frequency_correction, lo_offset, input, bandwidth, dc_offset_correction,
                            iq_balance_correction, device_time, emit_time_tags, time_tag_interval, time_tag_name, subdev, channels, wire_format, clock_source, time_source, master_clock_rate, recv_frame_size,
                            num_recv_frames, recv_buff_size, thread_priority, cpu);
    } settings;

    /*| contract: the readings a host reads through get(). stream_state is a word of
            stream_state. dropped_samples counts the samples the radio shed, from the stream's
            own stamps; overflows the overflow reports, sequence_errors the packets the link
            lost, and dropped_markers the tags the output port refused, each from the start of
            the stream. edge_waits counts the receive loop's waits for room, edge_wait_time and
            edge_wait_longest their total and longest in seconds, and overflows_after_wait the
            overflows that followed one; transport_depth holds the samples of one channel the
            transport frames hold and socket_buffer the socket buffer's bytes, as
            TransportDepth's framesReading() and bufferReading() state them;
            current_bandwidth the filter the device settled on, NaN before a read.
            publishUnitFacts states the unit's facts. Each device sensor of kUnitSensorIds holds
            the newest reading of the unit as publishSensorReadings types it, lo_locked a list
            of lock words and rssi a list of numbers, one per running channel in order, each
            the empty list on a frontend that lists no such sensor, and
            board_sensors every other reading of the unit by its id. A reading the unit did not
            state reads NaN, unread or empty. Each of them, the transport and the filter read
            so before the first start, from the entry of a start until the stream states them
            and from a stop on, and lo_locked and rssi the empty list from the entry of a
            start until the open has read the unit and from a stop on, as publishNotStated()
            leaves them. link_speed reads NaN until an open has read a unit that states it.
            current_sample_rate, current_frequency and current_lo_offset state the rate, the
            tune and the LO offset the device holds while the block runs, the two lists one
            entry per listed channel, the LO offset as the RF LO's distance from the center.
            Each states the device's own figure, with the reason where that figure lies further
            than kReadingToleranceHz (0.5 Hz) from the value set, and a refused retune's reason
            always; each reads not stated from the entry of a start to the open and from a
            stop on. radio is the block's static description, a
            YAML text.
        frame: start() and stop() publish the stream state and the model, the consumer thread
            the counts and the descriptions once a second and at a gap, and the sensor thread
            device sensors after each sweep: a brief sweep each second and a whole one every
            ten. start() and the control thread's retune publish the current_ readings, and
            start() publishes radio as publishRadio() states.
        trap: no thread assigns a member here; every value goes out by publish().
        verified-by: controls.uhd-states-its-readings-as-status,
            controls.uhd-a-reading-carries-the-device-figure-and-its-reason-past-the-tolerance
    */
    struct Status {
        std::string      stream_state    = std::string(stream_state::kStopped);
        std::uint64_t    dropped_samples = 0U;
        std::uint64_t    dropped_markers = 0U;
        std::uint64_t    overflows       = 0U;
        std::uint64_t    sequence_errors = 0U;
        std::uint64_t    edge_waits = 0U;
        double           edge_wait_time = 0.0, edge_wait_longest = 0.0;
        std::uint64_t    overflows_after_wait = 0U;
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
        std::vector<double> rssi;
        gr::property_map board_sensors;
        double              current_sample_rate = description::kNotRead;
        std::vector<double> current_frequency;
        std::vector<double> current_lo_offset;
        std::string         radio = closedRadio();

        GR_MAKE_REFLECTABLE(Status, stream_state, dropped_samples, dropped_markers, overflows, sequence_errors, edge_waits, edge_wait_time, edge_wait_longest, overflows_after_wait,
                            transport_depth, socket_buffer, current_bandwidth, device_model, serial, firmware_version, fpga_version, frontend, link_speed, ref_locked, mimo_locked, gps_locked, gpsdo, gps_time, gps_servo_state, gps_servo_health,
                            gps_servo_tracking, gps_phase_offset, time_last_pps, temp, gps_servo, gps_gpgga, gps_gprmc, lo_locked, rssi, board_sensors, current_sample_rate, current_frequency, current_lo_offset, radio);
    } status;

    GR_MAKE_REFLECTABLE(Source, out, out2, settings, status);

    ::uhd::usrp::multi_usrp::sptr _usrp;
    ::uhd::rx_streamer::sptr      _stream;
    mutable std::mutex          _ctrlMutex; // serializes every UHD control call
    std::mutex                  _teardownMutex; // one hardwareTeardown() owner at a time
    mutable std::mutex          _sensorMutex;   // one sensor sweep at a time; teardown takes it before it releases the device
    std::mutex                  _startMutex;    // held by a start from behind its open through its write of streaming
    std::atomic<bool>           _stopping{false}; // raised by a stop, lowered by the next start
    std::atomic<bool>           _deviceUp{false};
    bool                        _hookSetUp = false; // the hook's alone, which core serializes
    ConsumerThread              _consumer; // receives from the streamer and publishes the samples
    /*| frame: the thread a tune reaches a streaming device on, one at a time in the order the
            settings gave them. The settings hook posts each tune here and goes back to the
            receive.
        measured: a B205mini retune takes about 100 ms. Made on the consumer thread, 59 tunes at
            2 MS/s shed 2.8 s of signal behind 14 markers.
    */
    ControlWorker               _control;
    /*| frame: the sensor readings the device sensors of Status hold, and the thread that sweeps the device for
            them. It runs from the start that opened the device to the teardown that
            releases it, beside the control thread.
    */
    SensorCache                 _sensorCache;
    static constexpr int        kControlFrequency = 0;
    /*| frame: what the control thread hands back about one tune: the request's number, the
            frequency the tuner holds afterwards, and the device clock read after the tune
            returned, which a tune that moved nothing carries none of.
        invariant: every sample the device stamps after that reading was taken at the new
            frequency, so the frequency tag goes on the first of them and never before it.
    */
    /*| role: one frequency tag of a receive: its offset in the block, the first channel's
            frequency for out and the second channel's for out2.
    */
    struct FrequencyTag {
        std::size_t offset   = 0UZ;
        double      hz       = 0.0;
        double      secondHz = std::numeric_limits<double>::quiet_NaN();
    };
    struct TuneResult {
        std::uint64_t                      request = 0;
        double                             heldHz  = 0.0;
        double                             heldSecondHz = std::numeric_limits<double>::quiet_NaN(); // the second listed channel's
        std::optional<::uhd::time_spec_t>  after;
    };
    std::mutex                  _tuneMutex; // guards _tuneResults between the two threads
    std::vector<TuneResult>     _tuneResults;
    std::atomic<std::uint64_t>  _tuneResultsPosted{0};
    std::atomic<std::uint64_t>  _tuneRequests{0}; // the number of the newest frequency request, posted by the hook
    std::atomic<int>            _retunesOpen{0};   // tunes begun whose frequency tag is not yet placed
    std::atomic<bool>           _streamDead{false}; // consumer saw a persistently dead stream
    std::atomic<std::uint64_t>  _overflows{0};
    /*| frame: what the receive loop spent waiting for room on the output edge: the waits, the
            nanoseconds it waited, the longest wait, and the overflow reports that came within
            twice the transport's frames of samples after a wait.
    */
    std::atomic<std::uint64_t>  _edgeWaits{0};
    std::atomic<std::uint64_t>  _edgeWaitNs{0};
    std::atomic<std::uint64_t>  _edgeWaitMaxNs{0};
    std::atomic<std::uint64_t>  _overflowsAfterWait{0};
    std::atomic<std::uint64_t>  _seqErrors{0}; // packets the link lost, the overflows UHD marks out of sequence
    /*| frame: the causes a gap marker names, and which kind the last counted hole was.
    */
    static constexpr int        kGapBufferOverrun = 0;
    static constexpr int        kGapLostPacket    = 1;
    static constexpr int        kGapRetune        = 3;
    static constexpr int        kGapMissingSamples = 4;
    std::atomic<int>            _lastGapCause{kGapBufferOverrun};
    /*| contract: the name a gap marker carries for one of the causes above, and "overflow" for
            a value naming none of them.
        frame: the words the marker's rx_overflow_cause key carries, so a reader tells a radio
            that shed samples from a link that lost a packet.
        verified-by: controls.uhd-a-gap-marker-names-its-cause
    */
    static const char* gapCauseName(int cause) {
        switch (cause) {
        case kGapLostPacket: return "lost packet";
        case kGapRetune: return "retune";
        case kGapMissingSamples: return "missing samples";
        default: return "overflow";
        }
    }
    /*| contract: the cause an overflow report names: a packet the link lost where the report
            says so, a retune where one is open, and the radio's own overrun otherwise. A tune
            is open from the control thread's write until its frequency tag is placed on the
            first sample stamped after it.
        verified-by: controls.uhd-an-overflow-during-a-retune-is-named-for-it
    */
    static int overflowCause(bool outOfSequence, bool retuneOpen) {
        if (outOfSequence) {
            return kGapLostPacket;
        }
        return retuneOpen ? kGapRetune : kGapBufferOverrun;
    }
    /*| contract: the cause the gap marker of one block names, or nothing where the block follows
            the one before it without a gap. A gap a counter recorded since the last marker names
            the latest counted cause. A shed the block's own stamps measure that no counter
            recorded names a retune where one is open, and "missing samples" otherwise.
        verified-by: controls.uhd-a-shed-no-counter-explains-is-marked
    */
    static std::optional<int> gapMarkerFor(bool counted, int lastCause, std::uint64_t shed, bool retuneOpen) {
        if (counted) {
            return lastCause;
        }
        if (shed > 0UL) {
            return retuneOpen ? kGapRetune : kGapMissingSamples;
        }
        return std::nullopt;
    }
    std::atomic<std::uint64_t>  _dropped{0}; // samples the radio shed, from the stream's own stamps
    /*| frame: what the open device said about itself, read once by start(). The same record a
            caller probes while stopped, so the block's own answers and a probe's agree.
        invariant: guarded by _ctrlMutex. Every write of it, of _rateActualHz and of _bwCurHz,
            and every change of the offset in force, is followed by publishSurfaceLocked() under
            the same lock.
    */
    DeviceTruth              _openTruth;
    double                      _bwMinHz = 0.0, _bwMaxHz = 0.0; // analog filter range (read at start)
    double                      _bwCurHz = 0.0;                 // what the first channel's filter holds, read at start and after every write
    std::vector<double>         _bwEachHz;                      // what each listed channel's filter holds, guarded by _ctrlMutex
    std::vector<double>         _bwAskedHz;                     // the bandwidth entry of each listed channel in force, 0 where it follows the rate, guarded by _ctrlMutex
    bool                        _filterFollowsRate = false;     // the start set the filter from the rate, guarded by _ctrlMutex
    std::vector<std::pair<double, double>> _freqRanges;         // tuner coverage at the rate in force
    double                      _appliedFreqHz = 0.0;           // the frequency the tuner holds, in the frame a caller asks in
    std::vector<double>         _appliedOthersHz;               // the same for each listed channel past the first, guarded by _ctrlMutex
    /*| frame: the request and the correction the frequency applier last worked from, guarded
            by _ctrlMutex. A clock move at the start retunes from these.
        trap: the settings hook rewrites the settings members on the consumer thread, under a
            mutex the control thread does not hold, so the control thread works from these
            copies and never reads frequency.
    */
    double                      _requestedFreqHz = 0.0;
    std::vector<double>         _requestedOthersHz; // the request of each listed channel past the first
    double                      _ppmApplied      = 0.0;
    double                      _tunedRfHz     = 0.0;           // the RF frequency the last tune reached, which an LO offset moves
    std::vector<double>         _loOffsetHz;                    // the offset in force on each listed channel, guarded by _ctrlMutex
    /*| frame: the RF LO's distance from the center that each listed channel holds after the
            last tune that moved the tuner: the tune result's RF frequency minus get_rx_freq,
            in the device's hertz. Empty before the first such tune of a start. Guarded by
            _ctrlMutex.
        measured: UHD lands the frontend on its synthesizer's grid and the digital converter
            makes up the rest. On a B205mini the distance therefore differs from the offset
            asked, by 0.16 Hz with no offset and by up to 0.35 Hz under 500 kHz.
    */
    std::vector<double>         _loOffsetHeldHz;
    double                      _rateActualHz  = 0.0;           // what the device answered for the rate last written
    SensorNames                 _sensorNames;   // enumerated and timed once at start()
    std::vector<std::string>    _clockSources;  // reference and timing option lists, read once at start()
    std::vector<std::string>    _timeSources;
    std::size_t                 _maxRecvSamples = 0UZ; // the frame UHD chose, from the streamer
    double                      _recvFramesAsked = 0.0; // num_recv_frames in the open address, zero for UHD's own; guarded by _ctrlMutex
    bool                        _recvFramesByRule = false; // the B2xx rule put num_recv_frames in the open address; guarded by _ctrlMutex
    double                      _recvBuffAsked   = 0.0; // recv_buff_size in the open address, zero for UHD's own; guarded by _ctrlMutex
    std::atomic<bool>           _deviceTime{false};    // device_time in force: timing tags come from the device clock
    /*| frame: what the block knows about the device clock. A set takes effect on the next
            pulse-per-second edge where the time source carries one, up to a second later, and
            at once where none does, so between the write and the effect the device clock
            still reads the seconds since the device came up. _clockSetPending says a set is
            in flight, _clockTargetSec is the whole second it latches, _clockLatchDeadlineNs
            when the block gives the edge up, and _deviceClockSet says a block stamped at or
            past that second has arrived.
        why: a timestamp taken in that window names 1970, and the stamps the stream's shed is
            measured by jump by the whole difference between the two clocks.
    */
    std::atomic<bool>           _clockSetPending{false};
    std::atomic<bool>           _deviceClockSet{false};
    std::atomic<std::int64_t>   _clockTargetSec{0};
    std::atomic<std::uint64_t>  _clockLatchDeadlineNs{0};
    /*| frame: the host clock minus the device clock in nanoseconds, measured when the stream
            starts and again whenever a device-clock set takes effect. It carries a device
            timestamp into the host's epoch.
    */
    std::atomic<std::int64_t>   _deviceToHostNs{0};
    bool                        _agcSupported = false; // whether the frontend carries an AGC at all
    /*| frame: whether the frontend of the unit this start read lists rssi and lo_locked, as
            the record's listsChannelSensor() answers. publishNotStated() clears both, at the
            entry of a start and at a stop, and start() sets them from the read, before the
            sensor thread runs.
    */
    std::atomic<bool>           _rssiStated{false};
    std::atomic<bool>           _loLockStated{false};
    bool                        _agcUnavailableLogged = false; // the missing-AGC line, logged once per open
    std::vector<bool>           _agcOn;                // per listed channel, guarded by _ctrlMutex; gates that channel's manual gain writes
    // The gain_mode the block holds, as its start and its settings hook took it.
    std::atomic<bool>           _surfaceAgc{false};
    /*| frame: what each applier last put on the device, emptied by start() because a fresh
            multi_usrp holds none of the previous device state. Guarded by _ctrlMutex.
    */
    std::optional<double>       _freqWrittenHz, _rateWrittenHz;
    std::optional<std::vector<double>> _loOffsetWrittenHz;         // per listed channel
    std::vector<std::optional<double>> _bwWrittenHz;               // per listed channel
    std::vector<double>         _freqWrittenOthersHz; // the tune of each listed channel past the first
    GainsWritten                _gainsWritten;        // the overall gains in force
    std::optional<std::vector<bool>> _agcWritten; // per listed channel
    std::optional<std::vector<std::string>> _antennaWritten; // per streaming channel
    // The wire format the streamer in force was built with. Guarded by _ctrlMutex.
    std::string                 _wireFormat = "sc16";
    int                         _hostShift  = 0; // hostShiftFor the streamer in force, written by start() before any thread runs
    /*| frame: the converter clock the open address fixed, empty where the open left the
            choice to UHD. Guarded by _ctrlMutex.
    */
    std::optional<double>       _clockInForceHz;
    std::uint64_t               _lastTagTimeNs = 0;
    std::vector<T>              _recvBuf;  // the drain's buffer, on the consumer thread
    std::vector<T>              _recvBuf2; // the second channel's, where out2 takes nothing
    std::vector<std::size_t>         _channels{0UZ}; // the device channels streaming, written by start() before any thread runs
    bool                             _secondPublished = false; // out2 has a reader and a channel, on the consumer thread
    // Whether another handle in this process held the device at the open. Written by start()
    // before the device is marked up.
    bool                        _joined = false;
    /*| role: the rate the device runs and the frequency the tuner holds, for the tags, the
            stamps and the delivery check of the stream.
        frame: written under _ctrlMutex where the appliers move them and read by the consumer
            thread without it. The frequency reads NaN while the tuner holds no tune of this start.
    */
    std::atomic<double>         _rateInForceHz{kDefaultRateHz};
    std::atomic<double>         _frequencyInForceHz{std::numeric_limits<double>::quiet_NaN()};
    std::atomic<double>         _secondFrequencyInForceHz{std::numeric_limits<double>::quiet_NaN()}; // the second listed channel's
    /*| frame: the gr:frequency a tag on out2 carries in place of the first channel's, set on
            the consumer thread before each tag that carries a frequency.
    */
    double                      _secondTagHz = std::numeric_limits<double>::quiet_NaN();
    /*| role: what the last open of this block read out of its unit, for the check and the
            description alike: the truth record, the tuner coverage at the rate in force and that
            rate.
        frame: the block's own, guarded by _probedMutex. A read sets it; a stop keeps it, so the
            stopped block is checked against the unit its text names. Under another
            device_parameter the check tests no unit at once, and the next start forgets it and
            serves the text of none, as forgetOtherUnit() states.
        verified-by: controls.uhd-a-stop-keeps-the-unit-read-until-the-device-changes
    */
    struct ProbedDomain {
        bool                                   probed = false;
        DeviceTruth                            truth;
        std::vector<std::pair<double, double>> coverage;
        double                                 rateHz = 0.0;
        std::size_t                            channels = 0UZ; // the receive channels the unit offers
        std::string                            deviceParameter{}; // the device_parameter the open read it under
    };
    ProbedDomain                _probed;
    /*| role: the settings as the hook last left them, for the check, which tests a value against
            the unit read only where the batch changes it from these.
        frame: written by the hook alone, at each of its returns, under _probedMutex.
    */
    Settings                    _heldSettings{};
    mutable std::mutex          _probedMutex; // guards _probed and _heldSettings, so the check never waits on a device call
    std::string                 _servedRadio = closedRadio(); // the description radio holds, publishRadio()'s alone
    OutputState                   _outputState;
    CurrentValues                 _current;
    ControlProperties     _controlProperties{this};
    Snapshot<SurfaceValues>       _surfaceValues;
    TeardownGuard<Source>         _teardown{this}; // the last member, so its teardown runs first

    std::optional<gr::Message> controlProperty(std::string_view name, gr::Message message) { return answerControlProperty(*this, name, std::move(message)); }

    std::vector<ControlDesc> controlSurface() {
        const SurfaceValues v = _surfaceValues.read();
        return describeControls(v.truth, {.deviceParams = {}, .sampleRate = v.rateHz, .centerFreq = 0.0, .gainMode = _surfaceAgc.load(std::memory_order_acquire)}, v.filterHz, v.clockHz, v.wireFormat, v.channelCount,
                                v.loOffsetHz);
    }

    // The rate and the frequency the tags carry, as the common publish helpers read them.
    double                rateInForce() const { return _rateInForceHz.load(std::memory_order_acquire); }
    std::optional<double> frequencyInForce() const {
        const double hz = _frequencyInForceHz.load(std::memory_order_acquire);
        return std::isnan(hz) ? std::nullopt : std::optional<double>(hz);
    }

    /*| contract: called with _ctrlMutex held, or by start() before the device is up. */
    void publishSurfaceLocked() {
        _surfaceValues.publish({.truth = _openTruth, .rateHz = _rateActualHz, .filterHz = _bwCurHz, .clockHz = _clockInForceHz.value_or(0.0), .wireFormat = _wireFormat, .channelCount = _channels.size(), .loOffsetHz = _loOffsetHz.empty() ? 0.0 : _loOffsetHz.front()});
    }

    // ---- discovery + device truth (no claim / brief exclusive claim) -----------------

    // A value a device string can spell, which is the test the listing applies to every
    // address key it puts into one.
    static bool deviceStringSafe(std::string_view value) { return capture::uhd::deviceStringSafe(value); }

    // (label, device string) pairs for a caller's device list. The transmit block offers the
    // same list, so the body sits in the header both blocks include.
    static std::vector<std::pair<std::string, std::string>> enumerateDevices() { return deviceList(); }

    // The record probeTruth fills and describeControls reads, for a caller that names neither.
    using Truth = DeviceTruth;

    /*| contract: open the device briefly, while the DSP is stopped, and read its receive
            control surface. False when the device cannot be opened. See the trap on the shared
            body for what the rate argument buys.
    */
    static bool probeTruth(const std::string& kwargs, double sampleRateHz, DeviceTruth& truth) {
        return capture::uhd::probeTruth(kwargs, sampleRateHz, truth, Direction::Receive, "uhd::Source", [](::uhd::usrp::multi_usrp& usrp, DeviceTruth& into) { readReceiveExtrasInto(usrp, into); });
    }

    /*| contract: the two property-tree roots the receive chain of one channel hangs off: the
            daughterboard's own frontend first, then the motherboard's receive frontend core.
            Both empty where the device names no subdevice.
        why: the daughterboard slot and the frontend name differ per model — a B2xx answers
            A:A and an N-series with a WBX answers A:0 — so a path written out as a literal
            reads as absent on whichever model it was not written for, and the facility it
            asks about then looks missing when it is there. The two roots differ too: the
            gain and its automatic loop belong to the daughterboard, while the digital
            corrections belong to the converter core on the motherboard, and which of the two
            carries a given facility is a property of the model.
    */
    static std::pair<std::string, std::string> rxFrontendRoots(::uhd::usrp::multi_usrp& usrp, std::size_t channel = 0UZ) {
        try {
            const auto spec = usrp.get_rx_subdev_spec(0);
            if (spec.size() <= channel) {
                return {};
            }
            const auto& pair = spec.at(channel);
            return {std::format("/mboards/0/dboards/{}/rx_frontends/{}", pair.db_name, pair.sd_name), std::format("/mboards/0/rx_frontends/{}", pair.db_name)};
        } catch (const std::exception&) {
            return {};
        }
    }

    /*| contract: the full path of one optional receive facility — "gain/agc/enable",
            "dc_offset/enable", "iq_balance/enable" — under whichever of the two frontend
            roots carries it, or empty where neither does.
        frame: empty is the answer that decides a control is not offered, because UHD takes
            the write for a facility that is not there, warns and changes nothing.
        verified-by: uhd.correction-defaults
    */
    static std::string rxFacilityPath(::uhd::usrp::multi_usrp& usrp, std::string_view leaf, std::size_t channel = 0UZ) {
        const auto [dboard, converter] = rxFrontendRoots(usrp, channel);
        try {
            auto tree = usrp.get_device()->get_tree();
            for (const std::string& root : {dboard, converter}) {
                if (root.empty()) {
                    continue;
                }
                if (const std::string path = root + "/" + std::string(leaf); tree->exists(path)) {
                    return path;
                }
            }
        } catch (const std::exception&) { // no property tree reachable
        }
        return {};
    }

    /*| contract: read one open device's whole receive surface into truth, replacing it: the
            shared record both directions carry, and the three fields the receive frontend alone
            states.
        frame: the one place that says what the receive truth is, so a probe of a stopped device
            and a running block's own record of the device it opened are the same record.
    */
    static void readTruthInto(::uhd::usrp::multi_usrp& usrp, DeviceTruth& truth, std::size_t channel = 0UZ) {
        capture::uhd::readTruthInto(usrp, truth, Direction::Receive, channel);
        readReceiveExtrasInto(usrp, truth, channel);
    }

    /*| contract: which of the three optional corrections this unit's receive frontend carries,
            added to a record the shared reader already filled.
        frame: the three facilities hang off the receive frontend's own property-tree roots,
            so they belong to the receive record alone.
    */
    static void readReceiveExtrasInto(::uhd::usrp::multi_usrp& usrp, DeviceTruth& truth, std::size_t channel = 0UZ) {
        truth.hasAgc           = !rxFacilityPath(usrp, "gain/agc/enable", channel).empty();
        truth.hasDcOffsetCorr  = !rxFacilityPath(usrp, "dc_offset/enable", channel).empty();
        truth.hasIqBalanceCorr = !rxFacilityPath(usrp, "iq_balance/enable", channel).empty();
    }

    // The same probe at whatever rate the device came up at, for a caller with no rate to
    // state. See the trap on the call above.
    static bool probeTruth(const std::string& kwargs, DeviceTruth& truth) { return probeTruth(kwargs, 0.0, truth); }

    bool deviceUp() const { return _deviceUp.load(std::memory_order_acquire); }

    // The probed domain as the check reads it, copied under its mutex.
    ProbedDomain probedDomain() const {
        std::lock_guard lock(_probedMutex);
        return _probed;
    }

    /*| contract: the static description of the receive side of the unit a domain describes.
            Every domain comes from the table the check and the hook read: the coverage at the
            rate in force, the overall and element gain ranges, the connectors, the filter range,
            the rate and clock ranges, the reference and timing lists of the read unit, the wire
            formats, the correction's bound and each default Settings declares. For a domain no
            open read, each domain is the widest of the family, or no bound where no figure covers every model. The text depends on the domain
            alone, never on the settings.
        frame: one group per channel the unit offers, the widest count before an open. The
            frequency, the overall gain and the input hold one entry per running channel, and
            so do the filter and the two corrections, which stand under common instead where
            the unit read holds one of each for the direction.
        verified-by: controls.uhd-describes-the-model-it-drives,
            controls.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
    */
    static description::Document descriptionFor(const ProbedDomain& probed) {
        using description::Domain;
        const Settings              defaults{};
        const DescribedUnit         u{.probed = probed.probed, .truth = &probed.truth, .coverage = probed.coverage, .rateHz = probed.rateHz, .channels = probed.channels};
        const std::string           snap = u.probed ? std::string("nearest") : std::string{};
        const description::Disabled agcOwns{.tests = {{.key = "gain_mode", .values = {true}, .op = {}}}, .description = "The automatic gain controls the gain. The value is held until `gain_mode` is off."};
        const auto facility = [&u](bool has, std::string_view name) { return u.probed && !has ? Domain::absent(std::format("The frontend has no {} correction.", name)) : Domain::flag(); };
        const bool oneFrontend = u.probed && holdsOneFrontendPerDirection(probed.truth);
        // The LO, the filter and the two corrections, under common where the unit holds one for the direction.
        std::vector<description::Setting> frontend{
            {.key = "frequency", .details = u.probed ? "The coverage is the unit's at the rate in force. An LO offset narrows it where the frontend cannot reach the center plus the offset."
                                                     : "On a B200-series unit both channels share one LO, and the list takes one entry once the unit is read.",
             .unit = "Hz", .takes = frequencyDomain(u), .defaultValue = radio::defaultOf(defaults.frequency.value)},
            {.key = "lo_offset", .description = "Moves the RF frontend and its LO spur off the center.", .details = "A value of 0 lets UHD place the frontend. Each tune bounds it to half the rate either side. The setting keeps the value asked.",
             .unit = "Hz", .takes = loOffsetDomain(u), .snap = snap, .affects = {"frequency", "bandwidth"}, .defaultValue = radio::defaultOf(defaults.lo_offset.value)},
            {.key = "bandwidth", .description = "Narrows or widens the analog filter ahead of the converter.", .details = "A value of 0 lets the filter follow the rate and twice the LO offset.", .unit = "Hz",
             .takes = bandwidthDomain(u), .defaultValue = radio::defaultOf(defaults.bandwidth.value)},
            {.key = "dc_offset_correction", .description = "Lets the frontend remove the DC offset at the center.", .takes = facility(probed.truth.hasDcOffsetCorr, "DC offset"), .defaultValue = radio::defaultOf(defaults.dc_offset_correction.value)},
            {.key = "iq_balance_correction", .description = "Lets the frontend balance I against Q.", .takes = facility(probed.truth.hasIqBalanceCorr, "IQ balance"), .defaultValue = radio::defaultOf(defaults.iq_balance_correction.value)},
        };
        if (oneFrontend) {
            for (description::Setting& f : frontend) {
                f.details = (f.details.empty() ? std::string{} : f.details + " ") + "The unit holds one for both channels, and the list takes one entry.";
                f.shared  = true;
            }
        }

        description::Document doc;
        doc.direction = std::string(description::kIn);
        doc.title     = titleOf(u, "receiver");
        doc.comments  = {"gains is the overall gain of each channel. UHD spreads it over the elements, and gain_elements then states each element.",
             "A stream of two channels carries the second listed channel on out2."};
        doc.whole = {
            {.key = "device_parameter", .details = "The value is a UHD device address, such as serial=<serial> or type=b200. An empty value opens the first unit found.", .takes = Domain::text(),
             .change = radio::changeOf(defaults.device_parameter), .defaultValue = radio::defaultOf(defaults.device_parameter.value)},
            {.key = "sample_rate", .details = "A rate that no master clock of the unit reaches fails the start.", .unit = "S/s", .takes = rateDomain(u), .shared = true,
             .change = radio::changeOf(defaults.sample_rate), .snap = "nearest", .affects = {"frequency", "lo_offset", "bandwidth"}, .defaultValue = radio::defaultOf(defaults.sample_rate.value)},
            {.key = "frequency_correction", .details = "The correction scales the tune and leaves the sample rate as it is. A positive value states a reference that runs fast.", .unit = "ppm",
             .takes = Domain::rangeOf(-kMaxCorrectionPpm, kMaxCorrectionPpm), .defaultValue = radio::defaultOf(defaults.frequency_correction.value)},
            {.key = "device_time", .description = "Takes the time tags from the device clock.", .details = "Turning it on sets the device clock to the host's time, at the start or at once.",
             .takes = Domain::flag(), .defaultValue = radio::defaultOf(defaults.device_time.value)},
        };
        for (description::Setting& t : description::timeTagSettings(defaults.emit_time_tags, defaults.time_tag_interval, defaults.time_tag_name.value)) {
            t.details = t.key == "emit_time_tags" ? "Each tag carries `time_tag_name` as gr:trigger_name and the time of its first sample in nanoseconds, from the host clock or with `device_time` from the device." : t.details;
            doc.whole.push_back(std::move(t));
        }
        doc.whole.insert(doc.whole.end(), {
            {.key = "subdev", .description = "Chooses which frontends of the unit stream, in channel order.", .details = "The form is slot:frontend, such as A:A. An empty value keeps the unit's own.", .takes = Domain::text(),
             .change = radio::changeOf(defaults.subdev), .affects = {"channels"}, .defaultValue = radio::defaultOf(defaults.subdev.value)},
            {.key = "channels", .description = "Picks the device channels the block streams on out and out2.", .details = "The list holds one or two channels, none twice.",
             .takes = channelsDomain(u), .change = radio::changeOf(defaults.channels), .defaultValue = radio::defaultOf(defaults.channels.value)},
            {.key = "wire_format", .description = "Chooses the sample format on the link, sc16 or sc8.", .details = "The value sc8 carries twice the rate of sc16 at half the resolution.", .takes = Domain::namesOf(wireFormats()),
             .change = radio::changeOf(defaults.wire_format), .defaultValue = radio::defaultOf(defaults.wire_format.value)},
            {.key = "clock_source", .description = "Decides which 10 MHz reference the unit follows.", .details = "An empty value keeps the unit's own selection.",
             .takes = sourcesDomain(u, probed.truth.clockSources), .shared = true, .change = radio::changeOf(defaults.clock_source), .defaultValue = radio::defaultOf(defaults.clock_source.value)},
            {.key = "time_source", .description = "Decides where the PPS edge the device time latches on comes from.", .details = "An empty value keeps the unit's own selection.",
             .takes = sourcesDomain(u, probed.truth.timeSources), .shared = true, .change = radio::changeOf(defaults.time_source), .defaultValue = radio::defaultOf(defaults.time_source.value)},
            {.key = "master_clock_rate", .description = "Fixes the converter clock the sample rates divide.", .details = "A value of 0 lets UHD choose the clock for the sample rate.", .unit = "Hz",
             .takes = clockDomain(u), .shared = true, .change = radio::changeOf(defaults.master_clock_rate), .affects = {"sample_rate"}, .defaultValue = radio::defaultOf(defaults.master_clock_rate.value)},
            {.key = "recv_frame_size", .description = "Fixes the bytes of one receive frame on the link.", .details = "A value of 0 gives a B2xx frames of 1 ms, and leaves other units to UHD.", .unit = "B",
             .takes = Domain::rangeOf(std::nullopt, std::nullopt), .change = radio::changeOf(defaults.recv_frame_size), .defaultValue = radio::defaultOf(defaults.recv_frame_size.value)},
            {.key = "num_recv_frames", .description = "Fixes how many receive frames the transport holds.", .details = "A value of 0 gives a B2xx 20 ms of frames, and leaves other units to UHD.",
             .takes = Domain::rangeOf(std::nullopt, std::nullopt), .change = radio::changeOf(defaults.num_recv_frames), .defaultValue = radio::defaultOf(defaults.num_recv_frames.value)},
            {.key = "recv_buff_size", .description = "Fixes the bytes of the receive socket buffer.", .details = "A value of 0 lets UHD choose.", .unit = "B", .takes = Domain::rangeOf(std::nullopt, std::nullopt),
             .change = radio::changeOf(defaults.recv_buff_size), .defaultValue = radio::defaultOf(defaults.recv_buff_size.value)},
            {.key = "thread_priority", .description = "Raises the receive thread to a real-time priority.", .details = "The scale runs from 0 to 1. A value of 0 keeps the priority the system gives.",
             .takes = Domain::rangeOf(std::nullopt, std::nullopt), .change = radio::changeOf(defaults.thread_priority), .defaultValue = radio::defaultOf(defaults.thread_priority.value)},
            {.key = "cpu", .description = "Pins the receive thread to one processor.", .details = "A value of -1 keeps the system's choice.", .takes = Domain::rangeOf(std::nullopt, std::nullopt),
             .change = radio::changeOf(defaults.cpu), .defaultValue = radio::defaultOf(defaults.cpu.value)},
        });
        for (std::size_t i = 0; i < describedChannels(u); ++i) {
            doc.channel.push_back({.name = std::to_string(i),
                .settings = {
                    {.key = "gains", .details = "UHD spreads the value over the elements of the chain.", .unit = "dB", .takes = gainDomain(u), .snap = snap, .affects = {"gain_elements"},
                     .disabled = {agcOwns}, .defaultValue = radio::defaultOf(defaults.gains.value)},
                    {.key = "input", .description = "Chooses the connector the channel receives on.", .details = "An empty list keeps the unit's own connector.", .takes = pathDomain(u, "input"),
                     .defaultValue = radio::defaultOf(defaults.input.value)},
                    {.key = "gain_elements", .details = "A write moves `gains`, which then states the overall gain.", .unit = "dB", .takes = elementsDomain(u), .snap = snap, .affects = {"gains"},
                     .disabled = {agcOwns}, .defaultValue = radio::defaultOf(defaults.gain_elements.value)},
                    {.key = "gain_mode", .details = "Turning it off writes the gains `gains` holds.", .takes = u.probed && !probed.truth.hasAgc ? Domain::absent("The unit has no automatic gain.") : Domain::flag(),
                     .defaultValue = radio::defaultOf(defaults.gain_mode.value)},
                },
                .sensors = channelSensors(true, u)});
            if (!oneFrontend) {
                doc.channel.back().settings.insert(doc.channel.back().settings.end(), frontend.begin(), frontend.end());
            }
            doc.channel.back().sensors.insert(doc.channel.back().sensors.end(), {description::currentFrequencySensor(), currentLoOffsetSensor()}); // one entry per listed channel
        }
        if (oneFrontend) {
            doc.whole.insert(doc.whole.end(), frontend.begin(), frontend.end());
        }
        using ST    = description::SensorType;
        doc.sensors = description::streamSensors<Status>("The count comes from the stamps of the stream.", "The name of the motherboard, as UHD states it.");
        doc.sensors.insert(doc.sensors.end(), {
            {.key = "overflows", .description = "Counts the overflows the unit reported since the start.", .details = "One overflow can shed any number of samples. `dropped_samples` states how many.", .unit = "events", .type = ST::integer},
            {.key = "sequence_errors", .description = "Counts the packets the link lost since the start.", .unit = "packets", .type = ST::integer},
            {.key = "edge_waits", .description = "Counts the times the receive loop waited for room on the output since the start.", .unit = "waits", .type = ST::integer},
            {.key = "edge_wait_time", .description = "Reports how long the receive loop waited for room on the output since the start.", .unit = "s", .type = ST::number, .resolution = 1.0e-4},
            {.key = "edge_wait_longest", .description = "Reports the longest wait of the receive loop for room on the output since the start.", .unit = "s", .type = ST::number, .resolution = 1.0e-4},
            {.key = "overflows_after_wait", .description = "Counts the overflows that followed a wait for room since the start.", .unit = "events", .type = ST::integer},
        });
        std::ranges::move(transportSensors(true), std::back_inserter(doc.sensors));
        doc.sensors.push_back({.key = "current_bandwidth", .description = "Reports the width the analog filter settled on.", .details = std::string(description::kNotStatedNumber), .unit = "Hz", .type = ST::number, .resolution = 1000.0});
        std::ranges::move(unitFactSensors(), std::back_inserter(doc.sensors));
        std::ranges::move(unitSensors(u), std::back_inserter(doc.sensors));
        return doc;
    }

    // The description a block serves before any open; defined after the class, which it needs whole.
    static std::string closedRadio();

    /*| contract: publish the description where its text differs from the one the block
            serves, on the thread that runs start(): at its entry where forgetOtherUnit() forgets
            the unit, and right after the open read the unit, before any thread runs. The text
            states the unit _probed holds, the last one an open read, or the family before any
            read; a stop keeps it, and so does a start that fails before its read on the same
            device_parameter. Nothing else writes radio.
        verified-by: controls.uhd-describes-the-model-it-drives
    */
    void publishRadio() {
        std::string text = description::render(radioDescription());
        if (text != _servedRadio) {
            _servedRadio = text;
            this->publish(description::kStatusKey, std::move(text));
        }
    }

    // The description the block serves: of the last unit an open read, or the widest.
    description::Document radioDescription() const {
        std::lock_guard lock(_probedMutex);
        return descriptionFor(_probed);
    }

    // True from a stream that stopped delivering while the device was up to the next start.
    bool streamDead() const { return _streamDead.load(std::memory_order_acquire); }

    /*| contract: I/Q samples the radio shed before this block saw them, since the stream
            started. It only rises within one stream, so a caller watches the difference
            between two readings.
        frame: samples, not packets and not overflow events. UHD reports an overflow as an
            event with no count, and only a count says how much of the signal is gone.
        measured: a 300 ms stall at 8 MS/s on a B205mini sheds about 2.3 million samples
            against one overflow event.
        verified-by: controls.uhd-counts-what-the-device-shed
    */
    std::uint64_t droppedSamples() const { return _dropped.load(std::memory_order_relaxed); }
    std::size_t droppedTags() const { return droppedTagCount(*this); }


    // UHD overflow events since the stream started. The samples they cost are
    // droppedSamples().
    std::uint64_t overflowEvents() const { return _overflows.load(std::memory_order_relaxed); }

    /*| contract: the receive loop's waits for room on the output edge since the stream started:
            how many times it waited, the seconds it waited in all, the longest wait in seconds,
            and the overflow reports that came inside a window after a wait: before the receives
            since it had taken more than twice what the transport's frames hold of one channel
            and one receive more. The window is a span, not a cause. On a unit with a socket
            buffer the window counts the frames and not the buffer, so the count there is a
            lower bound. On a unit another block opened first the window is one receive, so the
            count there is a lower bound too. The loop waits where the edge has less than one
            frame free or a reservation fails.
        frame: UHD returns an overflow report behind the frames buffered before it, on the
            receive after the one that reached it. A receive asks for at most 20 ms of the
            rate, so the report after a wait comes one or more receives late.
        why: a receive thread that waits for the graph cannot drain the transport. A report with
            no wait inside the window came with the edge free to take samples.
        verified-by: uhd.overflow-under-a-stalled-consumer
    */
    struct EdgeWaits {
        std::uint64_t waits = 0;
        double        seconds = 0.0;
        double        longestSeconds = 0.0;
        std::uint64_t overflowsAfterWait = 0;
    };
    EdgeWaits edgeWaits() const {
        return {_edgeWaits.load(std::memory_order_relaxed), static_cast<double>(_edgeWaitNs.load(std::memory_order_relaxed)) * 1e-9,
                static_cast<double>(_edgeWaitMaxNs.load(std::memory_order_relaxed)) * 1e-9, _overflowsAfterWait.load(std::memory_order_relaxed)};
    }

    /*| contract: gaps whose packet never arrived, since the stream started, counted apart
            from the gaps a full buffer caused.
        frame: a buffer runs over when the host stops draining. A packet goes missing on the
            link between the radio and the host, which no host attention fixes.
        measured: a stalled consumer on a B205mini moves the overflow counter and leaves this
            one at zero; the same stall on an N210 over Ethernet moves this one.
        verified-by: uhd.overflow-under-a-stalled-consumer
    */
    std::uint64_t sequenceErrors() const { return _seqErrors.load(std::memory_order_relaxed); }

    /*| contract: what the device said about itself when this block opened it, with the tuner
            coverage the rate and the filter in force give, which is the coverage a tune is
            tested against. An empty record while the block is down.
        verified-by: controls.uhd-the-stated-coverage-is-the-coverage-in-force
    */
    DeviceTruth deviceTruth() const {
        std::lock_guard lock(_ctrlMutex);
        DeviceTruth     t = _openTruth;
        if (!_freqRanges.empty()) {
            t.freqRanges = _freqRanges;
        }
        return t;
    }

    /*| contract: the samples one receive frame holds, as UHD sized it from the transport
            settings and the link. Zero before the streamer exists and after it has gone.
    */
    std::size_t recvFrameSamples() const {
        std::lock_guard lock(_ctrlMutex);
        return _maxRecvSamples;
    }

    /*| contract: the analog filter width the last device this block opened settled on, in
            Hz, read from it at the open and after every write. Zero before the first open. It
            survives a stop, for a caller drawing the control surface of a stopped radio.
        why: UHD coerces a bandwidth to the nearest width the frontend has, which can sit
            below the request.
    */
    double analogBandwidthHz() const {
        std::lock_guard lock(_ctrlMutex);
        return _bwCurHz;
    }

    /*| contract: the wire format the running streamer was built with, which is the packing
            the rates in force are carried in. A control's choice reaches the streamer at the
            next start, so between a write and that start the two differ.
        verified-by: uhd.wire-format
    */
    std::string wireFormatInForce() const {
        std::lock_guard lock(_ctrlMutex);
        return _wireFormat;
    }

    /*| contract: the RF frequency the last accepted tune reached, in Hz, and zero while the
            block is down. An LO offset moves it away from the center frequency by the
            offset; without one the two agree.
    */
    double tunedRfHz() const {
        std::lock_guard lock(_ctrlMutex);
        return _tunedRfHz;
    }

    /*| contract: the samples missing between the stamp a block was expected at and the stamp
            it arrived at: the difference of the two stamps at rateHz, as the nearest whole
            number of samples. A block less than half a sample late, on time or early sheds
            nothing.
        frame: a USRP timestamps every packet, so the stamps say where a block belongs in the
            stream and the gap between two blocks measures what the radio shed between them.
        why: the device takes a sample on every decimation-th tick of its master clock, and
            those ticks can sit a fraction of a sample off the grid of whole sample periods
            counted from the device's epoch. A stamp rounded to that grid
            on its own rounds a half up on one block and down on the next, and each return
            upward reads as one sample shed. Two stamps of one stream sit the same fraction
            off that grid, so their difference is a whole number of samples at any rate, the
            master clock's own included.
        measured: a B205mini at 8 MS/s from a 32 MHz clock, after a change from 1 MS/s, took
            its samples two ticks, half a sample, off the 8 MS/s grid. Rounded one by one, 75
            of 733 stamps each read as one sample shed. The whole master-clock ticks show none
            lost.
        trap: the count is the nearest whole number. The setting a block is measured at can
            differ from the rate the device holds by up to half a hertz, which moves a long
            block's difference by a small fraction of a sample either way, and the whole part
            of one sample less that fraction reads as none.
        verified-by: controls.uhd-counts-what-the-device-shed
        verified-by: controls.uhd-stamps-off-the-sample-grid-count-only-lost-samples
    */
    static std::uint64_t shedBetween(const ::uhd::time_spec_t& expected, const ::uhd::time_spec_t& arrived, double rateHz) {
        const double samples = (arrived - expected).get_real_secs() * rateHz;
        if (!(samples >= 0.5)) { // a value that is not a number fails the test as well
            return 0UL;
        }
        return static_cast<std::uint64_t>(std::min(std::round(samples), 0x1p63)); // 2^63 bounds the conversion
    }

    // The rate picks for a caller holding no probe, by the kind the device string names.
    static std::vector<double> sampleRates(const std::string& kwargs) { return capture::uhd::sampleRates(kwargs); }

    // The shortfall a stream may carry before the block says the host is not keeping up, and
    // the window it is measured over.
    static constexpr double kShortfallFraction = 0.05;
    static constexpr double kShortfallWindowS  = 10.0;

    /*| contract: the fraction of what the rate in force should have delivered that did not
            arrive over a window, negative where more arrived than that rate accounts for,
            and nothing where the window or the rate says nothing.
        why: the ladder states what the radio reaches, and UHD states a link rate for some
            kinds and none for others. A stated rate is the line's own and not what this host
            sustains, so the delivered count against the rate in force is the one statement
            that holds whatever the link is.
        measured: a B205mini asked for 61.44 MS/s over USB 3 delivers about 83 percent of it
            on this host.
        verified-by: controls.uhd-reports-a-rate-the-host-cannot-carry
    */
    static std::optional<double> deliveryShortfall(std::uint64_t delivered, double seconds, double rateHz) {
        if (!(seconds > 0.0) || !(rateHz > 0.0)) {
            return std::nullopt;
        }
        const double expected = rateHz * seconds;
        return (expected - static_cast<double>(delivered)) / expected;
    }

    /*| contract: the delivered count at which the shortfall test next reads the clock, from the
            count and the seconds elapsed at this reading: the count the rate in force adds
            before kShortfallWindowS has passed. The next receive reads it once the window
            has passed, and at a rate that is not a positive number.
        why: the test needs the clock only where the window can close. A stream that keeps
            its rate reaches this count as the window closes. A stream that falls short of its
            rate has gaps, and the first block after each gap reads the clock as well.
        verified-by: controls.uhd-reports-a-rate-the-host-cannot-carry
    */
    static std::uint64_t shortfallNextCheck(std::uint64_t delivered, double elapsedS, double rateHz) {
        const double ahead = (kShortfallWindowS - elapsedS) * rateHz;
        if (!(ahead >= 1.0)) { // a value that is not a number fails the test as well
            return delivered;
        }
        return delivered + static_cast<std::uint64_t>(std::min(ahead, 0x1p62)); // 2^62 bounds the sum
    }

    // The rates to offer a caller for the radio a probe described, ascending.
    static std::vector<double> sampleRatesFor(const DeviceTruth& t, std::string_view wireFormat = "sc16", std::size_t channelCount = 1UZ) { return capture::uhd::sampleRatesFor(t, wireFormat, channelCount); }

    // The LO offset bounded by half the rate either side, the bound the descriptor states.
    static double boundedLoOffsetHz(double offsetHz, double rateHz) { return capture::uhd::boundedLoOffsetHz(offsetHz, rateHz); }

    /*| contract: when the first sample of a block was taken, in nanoseconds. A device
            timestamp names that sample directly; without one the wall clock is read once the
            block has arrived and the block's own duration comes off it.
        why: the device clock is the one the samples are counted against, so a tag taken from
            it carries neither the backlog correction nor the host's own scheduling jitter.
            It means nothing until the device time has been set, and the toggle that turns
            this on sets it first.
        invariant: a timestamp at or below zero, which a device whose clock was never set
            produces, falls back to the wall clock.
        contract: wallNs is the wall-clock reading or a callable returning it, and a callable
            runs only where the block has no device time.
        verified-by: controls.uhd-tag-time-comes-from-the-device
    */
    template <typename WallNs>
    static std::uint64_t blockTagNs(std::optional<std::int64_t> deviceNs, WallNs&& wallNs, std::size_t nSamples, double rateHz) {
        if (deviceNs.has_value() && *deviceNs > 0) {
            return static_cast<std::uint64_t>(*deviceNs);
        }
        if constexpr (std::invocable<WallNs>) {
            return blockStartNs(wallNs(), nSamples, rateHz);
        } else {
            return blockStartNs(wallNs, nSamples, rateHz);
        }
    }

    /*| contract: the timestamp to tag a block with, from the device's stamp on its first
            sample. With deviceEpoch the stamp stands. Without it, toHostNs carries the stamp
            into the host's epoch. Nothing where the block carried no stamp, or where the
            carried value is at or below zero.
        why: the device stamps each sample as it takes it. A tag from that stamp carries
            neither the transport's backlog nor the host's scheduling jitter.
        verified-by: controls.uhd-tag-time-comes-from-the-device
    */
    static std::optional<std::int64_t> deviceStampNs(std::optional<std::int64_t> deviceNs, bool deviceEpoch, std::int64_t toHostNs) {
        if (!deviceNs.has_value()) {
            return std::nullopt;
        }
        if (deviceEpoch) {
            return deviceNs;
        }
        const std::int64_t host = *deviceNs + toHostNs;
        return host > 0 ? std::optional<std::int64_t>{host} : std::nullopt;
    }

    /*| contract: the samples one block's stamp says the radio shed since the block before it,
            and nothing where the expectation cannot speak: none yet, one formed at another
            rate, or a device-clock set in flight.
        why: setting the device clock moves it from the seconds since the device came up to a
            wall-clock time, about 1.79e9 seconds further on, and the stamp difference across
            that jump is that number times the rate — 3.6e15 samples at 2 MS/s. The stream
            lost nothing; the clock it was measured against moved.
        verified-by: controls.uhd-holds-the-tick-grid-across-a-clock-set
    */
    static std::uint64_t shedForBlock(bool haveExpected, bool clockPending, double rateNow, double expectedRate, const ::uhd::time_spec_t& expected, const ::uhd::time_spec_t& arrived) {
        if (!haveExpected || clockPending || rateNow != expectedRate) {
            return 0UL;
        }
        return shedBetween(expected, arrived, rateNow);
    }

    /*| contract: the count the gap marker of one block carries: shed, the samples its stamp
            says the radio shed since the block before it, where shedForBlock can measure them.
            Nothing for a block with no stamp or an expectation that cannot speak.
        frame: each block's shed is measured against the end of the block before it. The
            counts of a stream's markers sum to droppedSamples().
        verified-by: controls.uhd-a-gap-marker-counts-what-the-stamps-measure
    */
    static std::optional<std::uint64_t> markerCountFor(bool stamped, bool haveExpected, bool clockPending, double rateNow, double expectedRate, std::uint64_t shed) {
        if (!stamped || !haveExpected || clockPending || !(rateNow > 0.0) || rateNow != expectedRate) {
            return std::nullopt;
        }
        return shed;
    }

    // How long the block waits for a device-clock set to reach the stream, in milliseconds.
    // A pulse-per-second edge is at most a second away; this is that and a margin.
    static constexpr double kClockLatchLimitMs = 2500.0;

    enum class ClockLatch { Pending, Latched, Abandoned };

    /*| contract: what one block's own seconds say about a device-clock set in flight: the
            clock has reached the second it was asked to latch, the wait for it has run out,
            or neither yet.
        frame: the latch is read from the stream's own stamps, so it costs no device call
            and it names the first block the new clock reached.
        verified-by: controls.uhd-holds-the-tick-grid-across-a-clock-set
    */
    static ClockLatch clockLatchState(std::int64_t blockSeconds, std::int64_t targetSeconds, std::uint64_t nowNs, std::uint64_t deadlineNs) {
        if (blockSeconds >= targetSeconds) {
            return ClockLatch::Latched;
        }
        return nowNs >= deadlineNs ? ClockLatch::Abandoned : ClockLatch::Pending;
    }

    /*| frame: the receives with no samples in them that mean the stream is dead: at least
            five seconds of silence at kRecvTimeoutS each, which covers a B2xx starting its
            stream path at the first start.
    */
    static constexpr int    kDeadReceives  = 50;
    static constexpr double kRecvTimeoutS  = 0.1;

    /*| contract: the samples one receive asks for: the room the output edge has, capped at
            a quarter of the edge (kRecvEdgeShares) and at kRecvWindowS of the rate in force,
            in whole frames, and never below one frame. Zero where the room holds less than
            one frame or the frame is zero. The consumer loop then waits for the graph to move
            and asks again.
        frame: whole frames end every receive on a frame boundary. Each receive therefore
            starts at a frame's first sample and carries that frame's stamp. The consumer loop
            asks for less where the reader takes nothing until it has more than whole frames
            leave it.
        why: a receive lands in a reservation on the output edge and holds it until it returns.
            A receive that fills the edge leaves no room for the next until the reader has
            taken everything, and the transport overflows meanwhile. A receive of a quarter of
            the edge leaves room for the next while the reader takes the rest. The window
            bounds how long a receive holds its samples back from the graph.
        measured: recvFrameSamples() reads 2040 on a B205mini and 363 on an N210.
        measured: B205mini, 64 Ki-sample edge, 5 s at 8 MS/s: receives of the whole edge
            lost 23.4 million of 40 million samples over 31 overflows. Receives of half lost
            none.
        measured: B205mini, 64 Ki-sample edge, 20 s runs at 61.44 MS/s: receives of a
            quarter waited for room 0 times a second and receives of half 160 times, at 1
            percent more user cycles per sample. The overflows differed by less than their
            spread from run to run.
        measured: B205mini, an edge of 50 ms of the rate, the best of three to six 20 s runs
            at 1, 8 and 30 MS/s: 54, 50 and 50 receives a second against 61, 488 and 1830 for
            16384-sample receives, at 15.6, 5.9 and 5.5 million user cycles per million
            samples against 16.1, 6.2 and 6.4 million.
        verified-by: controls.uhd-a-receive-asks-for-whole-frames
        verified-by: uhd.transport-sizing
    */
    static constexpr double      kRecvWindowS    = 0.02;
    static constexpr std::size_t kRecvEdgeShares = 4UZ;
    static std::size_t recvRequest(std::size_t roomSamples, std::size_t edgeSamples, std::size_t frameSamples, double rateHz) {
        if (frameSamples == 0UZ || roomSamples < frameSamples) {
            return 0UZ;
        }
        std::size_t  frames    = std::min(roomSamples, edgeSamples / kRecvEdgeShares) / frameSamples;
        const double capFrames = rateHz > 0.0 ? std::floor(rateHz * kRecvWindowS / static_cast<double>(frameSamples)) : 0.0; // a rate that is not a number fails the test
        if (capFrames < static_cast<double>(frames)) {
            frames = static_cast<std::size_t>(capFrames);
        }
        return std::max(frames, 1UZ) * frameSamples;
    }

    /*| contract: the liveness counter after one receive: zero where samples arrived, one
            more where none did, whatever the error arm said.
        why: a counter that only a timeout raises, and that every other arm clears, never
            reaches the deadline for a device stuck on a bad packet, a failed alignment or a
            broken chain: work() then reports OK for ever while nothing leaves the block.
    */
    static int livenessAfterReceive(int consecutive, std::size_t nSamples) { return nSamples > 0UZ ? 0 : consecutive + 1; }

    /*| contract: whether this error code is the first of its kind in the list, adding it
            where it is. One list per stream.
        why: an arm that prints one line per iteration lets a device stuck on a bad packet
            fill a terminal at a thousand lines a second. One line per distinct code says as
            much and stops.
    */
    static bool firstSightOf(std::vector<int>& seen, int code) {
        if (std::ranges::find(seen, code) != seen.end()) {
            return false;
        }
        seen.push_back(code);
        return true;
    }

    /*| contract: the control surface from probed truth — gain elements, ranges and
            bandwidth differ per USRP model and daughterboard, so there is no static table.
            The caller owns the probe cache.
        frame: heldBandwidthHz above zero carries the width the analog filter holds on a
            running block, and it becomes the BANDWIDTH descriptor's default there. Zero
            leaves the default at the rate-derived value the rate applier programs, the only
            value a caller drawing a surface for a stopped device has.
        frame: clockInForceHz is the master clock a running block holds, zero where UHD
            chooses. Without it the clock is the one an open with ctx.deviceParams fixes, as a
            probe reads it.
        frame: wireFormat is the packing the ladder is cut for and the WIRE_FORMAT default,
            the format a running block holds. Empty takes ctx.wireFormat, the format an
            unstarted block holds staged or set, and a format the family does not name is sc16.
        frame: loOffsetHz is the LO offset a running block holds, and the LO_OFFSET default.
    */
    static std::vector<ControlDesc> describeControls(const DeviceTruth& t, const TruthContext& ctx, double heldBandwidthHz = 0.0, std::optional<double> clockInForceHz = std::nullopt,
                                                     std::string_view wireFormat = {}, std::size_t channelCount = 1UZ, double loOffsetHz = 0.0) {
        const std::string        format = validWireFormat(std::string(wireFormat.empty() ? std::string_view(ctx.wireFormat) : wireFormat));
        std::vector<ControlDesc> out    = gainElementControls(t, "gain_elements");
        /*| frame: the receive connector, as an index into the unit's own list, defaulting to
                the connector in force. A unit that names one connector or none states no
                control, as the sink does. A host writes the name of the option, which choices
                carries, into input.
            verified-by: controls.uhd-states-the-antennas-the-unit-names
        */
        if (t.antennas.size() > 1UZ) {
            ControlDesc c;
            c.id          = "ANTENNA";
            c.label       = "RX connector";
            c.kind        = 3;
            c.min         = 0.0;
            c.max         = static_cast<double>(t.antennas.size() - 1UZ);
            c.step        = 1.0;
            c.options     = t.antennas;
            const auto it = std::ranges::find(t.antennas, t.antenna);
            c.defValue    = it == t.antennas.end() ? 0.0 : static_cast<double>(std::distance(t.antennas.begin(), it));
            c.isGain      = false;
            c.setting     = "input";
            c.choices     = t.antennas;
            out.push_back(std::move(c));
        }
        if (auto bandwidth = bandwidthControl(t, ctx, heldBandwidthHz); bandwidth.has_value()) {
            out.push_back(std::move(*bandwidth));
        }
        /*| frame: each automatic correction is stated only where the frontend's property tree
                carries its enable. A model without one takes the write, logs a warning and
                changes nothing, so a toggle offered for it would be a control that does
                nothing.
            measured: a B205mini comes up with both corrections already running. Its property
                tree reads dc_offset/enable and iq_balance/enable true before anything writes
                them, and the DC bin of a received frame sits below -120 dBFS as the device
                comes up against about -60 dBFS with the corrections written off. Two runs
                read -123.0 and -125.9 dBFS as it came up against -62.0 and -60.0 dBFS off,
                so the 60 dB gap is the reading and the last decibel of it is not. An N210
                with a WBX carries the DC offset enable and no IQ balance enable.
            verified-by: uhd.correction-defaults
        */
        for (const auto& [id, label, present, setting] : {std::tuple{"DC_CORR", "Auto DC offset corr", t.hasDcOffsetCorr, "dc_offset_correction"}, std::tuple{"IQ_CORR", "Auto IQ balance corr", t.hasIqBalanceCorr, "iq_balance_correction"}}) {
            if (!present) {
                continue;
            }
            ControlDesc c;
            c.id       = id;
            c.label    = label;
            c.kind     = 2;
            c.min      = 0.0;
            c.max      = 1.0;
            c.step     = 1.0;
            c.defValue = 1.0;
            c.isGain   = false;
            c.setting  = setting;
            out.push_back(std::move(c));
        }
        /*| frame: the frontend's automatic gain loop, stated where its property tree carries
                the loop's enable, at the mode the context holds.
        */
        if (t.hasAgc) {
            out.push_back(gainModeControl(ctx.gainMode));
        }
        /*| frame: the reference and the timing selection, each an index into the device's own
                option list, defaulting to what the device is running on. The ids are
                UHD's own. Both reach the device at the next start. Both descriptors state the
                start, and both labels say so. Each names its setting, and the option names are
                the words it takes.
        */
        const auto addEnum = [&out](const char* id, const char* label, const char* setting, const std::vector<std::string>& options, const std::string& current) {
            if (options.empty()) {
                return;
            }
            ControlDesc c;
            c.id          = id;
            c.label       = label;
            c.kind        = 3;
            c.min         = 0.0;
            c.max         = static_cast<double>(options.size() - 1UZ);
            c.step        = 1.0;
            c.options     = options;
            const auto it = std::ranges::find(options, current);
            c.defValue    = it == options.end() ? 0.0 : static_cast<double>(std::distance(options.begin(), it));
            c.isGain      = false;
            c.appliesAt   = AppliesAt::Start;
            c.setting     = setting;
            c.choices     = options;
            out.push_back(std::move(c));
        };
        addEnum("CLOCK_SOURCE", "Clock source (next start)", "clock_source", t.clockSources, t.clockSource);
        addEnum("TIME_SOURCE", "Time source (next start)", "time_source", t.timeSources, t.timeSource);
        /*| frame: the LO offset the tuner carries, in hertz as lo_offset takes it, bounded by
                half the rate in force at each end. The default is the offset in force, as ANTENNA's is the connector
                in force.
            measured: a B205mini at 915 MHz with a 1 MHz offset answers 915 MHz from
                get_rx_freq while its RF frontend sits at 916 MHz, and the DC bin falls from
                -58 to -95 dBFS.
            verified-by: controls.uhd-the-lo-offset-default-is-the-offset-in-force
        */
        if (ctx.sampleRate > 0.0) {
            ControlDesc c;
            c.id          = "LO_OFFSET";
            c.label       = "LO offset";
            c.unit        = "Hz";
            c.kind        = 0;
            c.max         = ctx.sampleRate / 2.0;
            c.min         = -c.max;
            c.step        = 1e5;
            c.defValue    = std::clamp(loOffsetHz, c.min, c.max);
            c.isGain      = false;
            c.rateDerived = true;
            c.setting     = "lo_offset";
            c.reading     = kCurrentLoOffsetSensor;
            out.push_back(std::move(c));
        }
        /*| frame: timing tags taken from the device clock rather than the host's. Off by
                default because the device clock means nothing until it has been set, and
                turning this on sets it.
        */
        ControlDesc deviceTime;
        deviceTime.id       = "DEVICE_TIME";
        deviceTime.label    = "Device-time tags";
        deviceTime.kind     = 2;
        deviceTime.min      = 0.0;
        deviceTime.max      = 1.0;
        deviceTime.step     = 1.0;
        deviceTime.defValue = 0.0;
        deviceTime.isGain   = false;
        deviceTime.setting  = "device_time";
        out.push_back(std::move(deviceTime));
        /*| frame: the packing the samples take on the link between the radio and the host.
                sc8 sends eight bits per part instead of sixteen, which halves the bytes and
                doubles the rate a link of a given speed carries, and costs the lower eight
                bits of every sample. The label says that cost, because a caller choosing a
                rate the link could not otherwise reach is trading dynamic range for it.
            trap: the stream argument is fixed when the streamer is built, so a change here
                reaches the radio at the next start, and the descriptor states the start.
            measured: an N210 delivers nothing at 50 MS/s in sc16 and delivers it in sc8.
        */
        ControlDesc wire;
        wire.id       = "WIRE_FORMAT";
        wire.label    = "Wire format (sc8 halves dynamic range)";
        wire.kind     = 3;
        wire.min      = 0.0;
        wire.max      = static_cast<double>(wireFormats().size() - 1UZ);
        wire.step     = 1.0;
        wire.options.assign(wireFormats().begin(), wireFormats().end());
        wire.defValue  = static_cast<double>(std::ranges::find(wireFormats(), format) - wireFormats().begin());
        wire.isGain    = false;
        wire.appliesAt = AppliesAt::Start;
        wire.setting   = "wire_format";
        wire.choices   = wire.options;
        out.push_back(std::move(wire));
        /*| frame: the converter clock, in hertz as master_clock_rate takes it, on a radio that
                lets one be picked. A first
                entry of zero is the choice UHD makes for itself. Every rate is that clock over
                a decimation. The clock therefore decides the whole ladder.
            contract: a radio whose clock range is one continuous span takes any clock in it.
                The descriptor is then anyInRange, and min and max state the span. Otherwise
                min and max are the ends of the list, and only its entries are offered.
            contract: the descriptor applies at the start. On a radio stating a span or
                separate clocks, an explicit clock also reaches a running device at once and
                moves the rate with it. The automatic entry applies only at the next open.
            contract: a radio stating one clock is offered the clocks its product takes, and
                the label names the clock in force. A clock picked there applies at the next
                open alone, through the master_clock_rate device argument. The rate offer
                stays the ladder of the clock in force until that open.
            trap: an explicit write turns UHD's own choice off until the device is opened
                again.
            why: UHD states the rates of a fixed-clock radio for the clock it runs. The ladder
                of any other clock would be a guess at the decimations the image carries.
            measured: a B205mini states 220 kHz to 61.44 MHz and runs 16 or 32 MHz when it
                chooses for itself.
            verified-by: controls.uhd-a-clock-span-takes-any-clock-in-it
            verified-by: controls.uhd-a-product-table-offers-the-clocks-of-a-fixed-clock-radio
        */
        {
            const auto ladder = masterClockLadderMHz(t);
            if (!ladder.empty()) {
                ControlDesc clock;
                clock.id         = "MASTER_CLOCK";
                clock.label      = offersOneClockRate(t) ? std::format("Master clock ({:g} MHz in force; a pick applies at the next start)", t.mclkMinHz / 1e6) : std::string("Master clock");
                clock.unit       = "Hz";
                clock.kind       = 4;
                clock.listValues = ladder;
                std::ranges::transform(clock.listValues, clock.listValues.begin(), [](double mhz) { return mhz * 1e6; });
                clock.anyInRange = t.mclkContinuous;
                clock.min        = clock.anyInRange ? t.mclkMinHz : clock.listValues.front();
                clock.max        = clock.anyInRange ? t.mclkMaxHz : clock.listValues.back();
                clock.step       = 1e6;
                clock.defValue   = 0.0;
                clock.isGain     = false;
                clock.appliesAt  = AppliesAt::Start;
                clock.setting    = "master_clock_rate";
                out.push_back(std::move(clock));
            }
        }
        appendLadderAndCoverage(out, t, clockInForceHz.value_or(clockInForceAtOpen(::uhd::device_addr_t(ctx.deviceParams), t)), format, kDefaultRateHz, kDefaultFrequencyHz, channelCount);
        return out;
    }

    // The entry an enum control's value selects out of a list of count options.
    static std::optional<std::size_t> optionIndexFor(double value, std::size_t count) { return capture::uhd::optionIndexFor(value, count); }

    // ---- device-truth control surface ------------------------------------------------

    /*| contract: the gain writes leaving the automatic mode makes, in order: the overall
            gain the block carries, then every element gain gain_elements holds that the
            open device names. An empty element name is the overall
            gain.
        why: the element write comes last so that the value a caller moved outlives the loop
            that overrode it. The overall gain alone would put the device back on whatever
            gains last carried, while the control the caller moved still reads the value
            it was moved to.
        trap: the element names are a property of the model, so a name held from another
            radio is not written to this one. UHD throws once per element for a name the
            device does not name, which is the check of gain_elements already makes.
        verified-by: controls.uhd-agc-hands-the-gain-back
    */
    static std::vector<std::pair<std::string, double>> agcReleaseWrites(double overallDb, std::span<const std::pair<std::string, double>> held, std::span<const DeviceTruth::GainElement> elements) {
        std::vector<std::pair<std::string, double>> writes{{std::string{}, overallDb}};
        for (const auto& [name, dB] : held) {
            if (std::ranges::any_of(elements, [&name](const DeviceTruth::GainElement& g) { return g.name == name; })) {
                writes.emplace_back(name, dB);
            }
        }
        return writes;
    }

    /*| contract: the line refusing a receive connector the unit does not list, as
            connectorRefusal states it.
        verified-by: controls.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
    */
    static std::optional<std::string> antennaRefusal(std::span<const std::string> offered, const std::string& wanted) { return connectorRefusal(offered, wanted); }

    // ---- readings ------------------------------------------------------------------------

    // The sweep kinds, named on the block the way a caller asks for them.
    using SensorSweep = capture::uhd::SensorSweep;

    /*| contract: one sweep of the device's own readings, the kind asked for, on the calling
            thread. False, reading nothing, where no device is up or the device goes down
            mid-sweep. Full is every sensor and Brief the ones start() measured as cheap.
        invariant: _ctrlMutex is taken only to snapshot the device handle and the sensor
            names, and every read runs outside it. The snapshot is a shared handle. Teardown
            clears _deviceUp first, which aborts a sweep at its next read, and takes
            _sensorMutex before it releases the device.
        why: a GPSDO answers its GPS sensors over a 1 Hz serial link, and one full sweep there
            takes most of a second. A tune or a gain write would wait out that sweep under the
            control mutex.
        measured: on an N210 with a GPSDO a full sweep takes about 700 ms and a brief one
            about 4 ms. On a B205mini both take 4 ms.
    */
    bool sweepDevice(std::vector<SensorReading>& out, SensorSweep sweepKind) const {
        out.clear();
        std::lock_guard             sweep(_sensorMutex);
        ::uhd::usrp::multi_usrp::sptr usrp;
        SensorNames                   names;
        {
            CtrlGuard guard(_ctrlMutex, _deviceUp);
            if (!guard) {
                return false;
            }
            usrp  = _usrp; // shared: the device outlives a teardown that races this sweep
            names = _sensorNames;
        }
        return usrp != nullptr && readDeviceSensors(out, *usrp, names, Direction::Receive, sweepKind, [this] { return _deviceUp.load(std::memory_order_acquire); });
    }

    /*| contract: publish what this stream has lost and how it receives, as the Status values a
            host reads: the overflows, the lost packets, the samples shed, the markers refused,
            the waits for room, the transport and the analog filter the device settled on.
        frame: the three counts are different quantities. UHD raises one overflow event however
            much of the signal went with it, only the sample count says how much that was, and
            sequence_errors counts packets the link lost rather than a buffer that ran over.
        verified-by: controls.uhd-states-its-readings-as-status
    */
    void publishReadings() {
        this->publish("overflows", overflowEvents());
        this->publish("sequence_errors", sequenceErrors());
        this->publish(kDroppedSamplesSensor, droppedSamples());
        this->publish(kDroppedMarkersSensor, static_cast<std::uint64_t>(droppedTags()));
        const EdgeWaits w = edgeWaits();
        this->publish("edge_waits", static_cast<std::uint64_t>(w.waits));
        this->publish("edge_wait_time", w.seconds);
        this->publish("edge_wait_longest", w.longestSeconds);
        this->publish("overflows_after_wait", static_cast<std::uint64_t>(w.overflowsAfterWait));
        const TransportDepth depth = recvDepth();
        this->publish("transport_depth", depth.framesReading());
        this->publish("socket_buffer", depth.bufferReading());
        this->publish("current_bandwidth", analogBandwidthHz() > 0.0 ? analogBandwidthHz() : description::kNotRead);
    }

    /*| contract: the held set of device readings, as the device sensors of Status state it,
            from the sensor thread. lo_locked and rssi are each a list of one entry per channel
            of _channels where the frontend of the unit this start read lists the sensor, and
            the empty list where it lists none, before the open has read a unit and from a
            stop on. start() calls it with no reading once the open has read the unit: a
            channel whose sensor the frontend lists reads unread or NaN until the first sweep.
        verified-by: controls.uhd-a-frontend-without-rssi-states-and-reads-none,
            controls.uhd-a-unit-states-the-sensors-it-lists
    */
    void publishSensors(std::span<const SensorReading> held) {
        publishSensorReadings(held, _channels, Direction::Receive, {.loLocked = _loLockStated.load(std::memory_order_acquire), .rssi = _rssiStated.load(std::memory_order_acquire)}, [this](std::string_view key, gr::pmt::Value value) { this->publish(key, std::move(value)); });
    }

    /*| contract: publish each reading the unit states during a stream as not stated: every
            device sensor unread, NaN or empty as publishSensorReadings leaves an empty set,
            lo_locked and rssi the empty list, and transport_depth, socket_buffer and
            current_bandwidth NaN. It clears _rssiStated and _loLockStated: the block holds no
            unit whose frontend lists either. start() calls it at its entry, right behind its
            write of starting and before the open, and stop() once the unit is released, behind
            its state word. A stopped block reads what a starting one does, behind a run, behind
            a failed start and at a second stop alike. The stream state, the counts and the
            unit's facts are not touched.
        why: a host reads the block for the length of the open, which lasts as long as the unit
            takes to answer. The start states each reading itself and rests on no stop before
            it. Under streaming a device sensor still reads not stated until the sensor
            thread's first sweep.
        why: analogBandwidthHz() keeps the last width across a stop for a caller that draws
            the surface of a stopped radio. publishReadings() alone would state a filter no
            open unit holds.
        frame: start()'s thread before the sensor thread exists, and stop()'s after it is
            joined.
        trap: the case of a start that fails at its open holds the publish ahead of the open and
            behind the state word, on a block that reads streaming at the entry. The lifecycle
            enters a start at stopped or failed.
        verified-by: controls.uhd-a-stop-reads-not-stated,
            controls.uhd-a-start-that-fails-at-its-open-reads-not-stated
    */
    void publishNotStated() {
        _rssiStated.store(false, std::memory_order_release);
        _loLockStated.store(false, std::memory_order_release);
        publishSensors({});
        this->publish("transport_depth", description::kNotRead);
        this->publish("socket_buffer", description::kNotRead);
        this->publish("current_bandwidth", description::kNotRead);
        _current.close(*this, {{kCurrentSampleRateSensor, description::kNotRead}, {kCurrentFrequencySensor, std::vector<double>{}}, {kCurrentLoOffsetSensor, std::vector<double>{}}});
    }

    void currentIs(std::string_view key, const gr::pmt::Value& value, std::string_view reason) { this->publish(key, value, reason); }

    // The rate the device runs as current_sample_rate, with the reason where it lies further than kReadingToleranceHz from the rate set: the open writes the rate, and no other call does. The caller holds _ctrlMutex.
    void stateRateLocked(const Settings& set) {
        if (_rateActualHz > 0.0) {
            _current.state(*this, kCurrentSampleRateSensor, _rateActualHz, holdsAsSet(_rateActualHz, set.sample_rate.value) ? std::string_view{} : text::kNearestRate);
        }
    }

    /*| contract: state the tune and the LO offset the device holds as current_frequency and
            current_lo_offset, outside the hook: refusal as the reason where the coverage or the
            device refused the tune asked, and the tune in force where the tuner holds a value
            further than kReadingToleranceHz from the one asked. The LO offset is the distance
            _loOffsetHeldHz states, per listed channel, and the offset setting given, offsetHz,
            the value it is compared with. The caller holds _ctrlMutex.
        verified-by: controls.uhd-a-refused-retune-states-the-offset-in-force,
            controls.uhd-a-reading-carries-the-device-figure-and-its-reason-past-the-tolerance
    */
    void stateTuneLocked(std::span<const double> want, std::span<const double> offsetHz, std::string_view refusal) {
        if (_requestedFreqHz <= 0.0) {
            return;
        }
        const std::vector<double> held  = heldEachLocked();
        const bool                taken = eachHoldsAsSet(held, want);
        _current.state(*this, kCurrentFrequencySensor, held, !refusal.empty() ? refusal : taken ? std::string_view{} : text::kTuneInForce);
        const std::vector<double>& offsets = _loOffsetHeldHz;
        const bool                 asked   = offsetHz.empty() || eachHoldsAsSet(offsets, offsetHz);
        _current.state(*this, kCurrentLoOffsetSensor, offsets, asked ? std::string_view{} : !refusal.empty() ? refusal : text::kTuneInForce);
    }

    // The output port refused another tag: the marker count a host reads moves with it.
    void droppedTagsMoved(std::size_t lostMarkers) { this->publish(kDroppedMarkersSensor, static_cast<std::uint64_t>(lostMarkers)); }

    /*| contract: the stream state a host reads moves to word, by a publish alone.
        verified-by: controls.uhd-states-its-readings-as-status
    */
    void streamStateIs(std::string_view word, std::string_view reason = {}) { this->publish(kStreamStateSensor, std::string(word), reason); }

    /*| contract: the receive transport in use: the frames and socket buffer the open address
            asked for, by the caller or by the B2xx rule, or UHD's defaults for the kind, the
            frame the streamer chose, and the rate in force. No frame before the streamer exists
            or after it has gone. A unit another block of the process opened first runs on that
            block's transport: the reading says so and gives no frame count.
        verified-by: controls.uhd-the-receive-depth-is-stated-in-time
    */
    TransportDepth recvDepth() const {
        std::lock_guard lock(_ctrlMutex);
        return recvDepthFor(_recvFramesAsked, _recvBuffAsked, _openTruth.deviceKind, _maxRecvSamples, _rateActualHz, _wireFormat, _recvFramesByRule, _channels.size(), _joined);
    }

    // The unit's own name, as the device stated it when this block opened it, as one line for a log.
    std::string identity() const {
        std::lock_guard lock(_ctrlMutex);
        return _openTruth.describe();
    }

    // The unit's facts as the device stated them when this block opened it, each a reading.
    void publishUnit() {
        DeviceTruth truth;
        {
            std::lock_guard lock(_ctrlMutex);
            truth = _openTruth;
        }
        publishUnitFacts(truth, [this](std::string_view key, gr::pmt::Value value) { this->publish(key, std::move(value)); });
    }

    // ---- lifecycle -------------------------------------------------------------------

    // The address this block opens the device with, the settings folded into the caller's
    // selector.
    ::uhd::device_addr_t openAddress() const {
        return ::uhd::device_addr_t(withDeviceArgs(settings.device_parameter.value, settings.master_clock_rate.value, Direction::Receive, settings.recv_frame_size, settings.num_recv_frames, settings.recv_buff_size));
    }

    /*| contract: open the unit the settings name and write every setting to it: the reference
            and timing selections, the subdevice spec, the rate, the connector, the tune, the
            gain mode, the gains, the filter, the two corrections and the device time. Each value
            the device took that differs from the value set is published beside it, with the
            reason, and a value the device refuses fails the start with the reason.
        frame: core applies the values set while stopped on this thread before start(), and
            start() reads the Settings member before the consumer thread exists.
        invariant: the dead flag of the run before is cleared ahead of the first throw. Core
            runs stop() behind a start that throws, and that stop states stopped, whatever
            ended the run before.
        verified-by: controls.uhd-a-start-fails-on-a-refused-tune,
            controls.uhd-a-start-that-throws-behind-a-dead-stream-reads-stopped
    */
    void start() {
        _streamDead.store(false, std::memory_order_release);
        _stopping.store(false, std::memory_order_release);
        const Settings& cfg         = settings;
        const double    askedRateHz = cfg.sample_rate.value;
        streamStateIs(stream_state::kStarting); // ahead of each value put back
        publishNotStated();
        forgetOtherUnit();
        if (const auto refusal = channelsRefusal(cfg.channels.value, out2.isConnected(), "out2"); refusal.has_value()) {
            throwStartFailure("uhd::Source", *refusal);
        }
        _channels.assign(cfg.channels->begin(), cfg.channels->end());
        noteOutputAtStart(*this);
        _lastTagTimeNs = 0;
        _overflows.store(0, std::memory_order_relaxed);
        _seqErrors.store(0, std::memory_order_relaxed);
        _dropped.store(0, std::memory_order_relaxed);
        _edgeWaits.store(0, std::memory_order_relaxed);
        _edgeWaitNs.store(0, std::memory_order_relaxed);
        _edgeWaitMaxNs.store(0, std::memory_order_relaxed);
        _overflowsAfterWait.store(0, std::memory_order_relaxed);
        // A fresh multi_usrp holds none of the previous device's state, so nothing an
        // applier wrote before is still in force.
        _freqWrittenHz.reset();
        _freqWrittenOthersHz.clear();
        _loOffsetWrittenHz.reset();
        _rateWrittenHz.reset();
        _gainsWritten.forget();
        _bwWrittenHz.clear();
        _bwEachHz.clear();
        _bwAskedHz.clear();
        _agcWritten.reset();
        _agcOn.clear();
        _antennaWritten.reset();
        _rateActualHz         = 0.0;
        _bwCurHz              = 0.0;
        _filterFollowsRate    = false;
        _tunedRfHz            = 0.0;
        _loOffsetHz.clear();
        _loOffsetHeldHz.clear();
        _maxRecvSamples       = 0UZ;
        _agcUnavailableLogged = false;
        _clockSetPending.store(false, std::memory_order_release);
        _deviceClockSet.store(false, std::memory_order_release);
        _deviceToHostNs.store(0, std::memory_order_relaxed);
        _clockInForceHz.reset();
        publishSurfaceLocked();
        {
            std::lock_guard tunes(_tuneMutex);
            _tuneResults.clear();
        }
        _tuneResultsPosted.store(0, std::memory_order_release);
        _tuneRequests.store(0, std::memory_order_release);
        _retunesOpen.store(0, std::memory_order_release);
        _frequencyInForceHz.store(std::numeric_limits<double>::quiet_NaN(), std::memory_order_release);
        _secondFrequencyInForceHz.store(std::numeric_limits<double>::quiet_NaN(), std::memory_order_release);
        _wireFormat           = validWireFormat(cfg.wire_format.value);
        _surfaceAgc.store(!cfg.gain_mode->empty() && cfg.gain_mode->front(), std::memory_order_release);
        _deviceTime.store(cfg.device_time.value, std::memory_order_release);
        awaitReleases();
        TransportChoice               transport;
        ::uhd::usrp::multi_usrp::sptr opened;
        try {
            transport = withB2xxRecvTransport(openAddress().to_string(), askedRateHz, _wireFormat, _channels.size(), findUnitsFor);
            opened    = ::uhd::usrp::multi_usrp::make(::uhd::device_addr_t(transport.kwargs));
        } catch (const std::exception& e) {
            throwStartFailure("uhd::Source", text::callFailed(std::format("multi_usrp::make {}", cfg.device_parameter.value), e.what()));
        }
        /*| invariant: from here through its write of streaming the start holds _startMutex,
                and stop() raises _stopping and passes the mutex ahead of its teardown. The
                opened handle stays in a local until the start holds the mutex and has tested
                for a stop, and _usrp takes it under _ctrlMutex behind that test, so a stop
                whose teardown runs beside the open finds no handle and reads none this
                thread writes. A stop ahead of the test ends the start here, with the handle
                released and stopped written. A stop behind it waits. One that arrives ahead
                of the end of the reference wait ends that wait within one poll, where the
                start waits at all, and the start then releases the handle and writes
                stopped; behind the wait the start writes streaming and starts its threads,
                and the stop joins them and writes the last word.
            invariant: no device-free case runs this hold: no start of the cases passes the
                open, which is UHD's own.
            frame: the mutex is held across the device calls that write the references, read
                the control surface, configure the unit and build the streamer, each as long
                as UHD takes to answer, and across the reference wait, which a raised
                _stopping ends within one poll. A stop waits for the device call in flight
                and each one behind it.
        */
        std::unique_lock lastSteps(_startMutex);
        if (stopArrivedInStart(_stopping, this->state())) {
            opened.reset();
            streamStateIs(stream_state::kStopped);
            return;
        }
        {
            // The address parsed for the open above, so it parses here.
            const ::uhd::device_addr_t address(transport.kwargs);
            std::lock_guard            lock(_ctrlMutex);
            _usrp             = std::move(opened);
            _joined           = heldElsewhere(*_usrp);
            _recvFramesAsked  = addressNumber(address, "num_recv_frames");
            _recvFramesByRule = transport.framesByRule;
            _recvBuffAsked    = addressNumber(address, "recv_buff_size");
        }

        /*| invariant: the reference and the timing selection are written before anything
                else this start configures, and the device time after them, which is the
                order the vendor states. The subdevice spec follows them and comes before
                the surface read below.
        */
        std::string subdevFailure;
        {
            std::lock_guard lock(_ctrlMutex);
            applyReferenceSourcesLocked();
            subdevFailure = applySubdevSpec(*_usrp, Direction::Receive, cfg.subdev.value);
            if (subdevFailure.empty()) {
                try {
                    subdevFailure = channelsRefusal(cfg.channels.value, out2.isConnected(), "out2", _usrp->get_rx_num_channels()).value_or(std::string{});
                } catch (const std::exception& e) {
                    subdevFailure = text::callFailed("get_rx_num_channels", e.what());
                }
            }
        }
        if (!subdevFailure.empty()) {
            failStartOnOpenDevice(subdevFailure);
        }

        /*| invariant: the whole control surface is read here, once, from the device this
                block opened, and every applier and descriptor below reads it rather than
                asking the device again. The gain element names, the analog filter, the
                reference and timing lists and the rate set all differ per model and per
                daughterboard.
        */
        std::string truthFailure;
        {
            std::lock_guard lock(_ctrlMutex);
            try {
                readTruthInto(*_usrp, _openTruth, _channels.front());
            } catch (const std::exception& e) {
                /*| invariant: the device is handed off and the record cleared before the start
                        throws.
                */
                truthFailure = e.what();
                _openTruth   = {};
            }
            _bwMinHz      = _openTruth.bwMinHz;
            _bwMaxHz      = _openTruth.bwMaxHz;
            _bwCurHz      = _openTruth.bwCurHz;
            _agcSupported = _openTruth.hasAgc;
            _rssiStated.store(_openTruth.listsChannelSensor("rssi"), std::memory_order_release);
            _loLockStated.store(_openTruth.listsChannelSensor("lo_locked"), std::memory_order_release);
            _clockSources = _openTruth.clockSources;
            _timeSources  = _openTruth.timeSources;
            takeClockInForceLocked();
            publishSurfaceLocked();
        }
        if (!truthFailure.empty()) {
            failStartOnOpenDevice(text::callFailed("control surface read", truthFailure));
        }
        publishUnit();
        publishSensors({}); // until the first sweep: unread or NaN for each channel of a list the frontend lists

        // The coverage is read per rate by applySampleRate below; this is where the tuner
        // sits until a request is accepted, and what a refused request forwards.
        _freqRanges.clear();
        try {
            _appliedFreqHz = _usrp->get_rx_freq(_channels.front());
            _appliedOthersHz.clear();
            for (std::size_t i = 1UZ; i < _channels.size(); ++i) {
                _appliedOthersHz.push_back(_usrp->get_rx_freq(_channels[i]));
            }
        } catch (const std::exception&) {
            _appliedFreqHz = 0.0;
            _appliedOthersHz.assign(_channels.size() - 1UZ, 0.0);
        }

        // The set of sensors stays fixed while the device is open. The names are
        // enumerated once, and each tick reads the values alone.
        _sensorNames        = sensorNamesOf(*_usrp, Direction::Receive, "uhd::Source", kBriefSensorLimitMs, AlwaysLive{}, _channels.front());
        _sensorNames.others = {std::next(_channels.begin()), _channels.end()};

        if (const std::string refusal = applySampleRate(); !refusal.empty()) {
            failStartOnOpenDevice(refusal);
        }
        if (const std::string refusal = writeSettingsAtOpen(cfg); !refusal.empty()) {
            failStartOnOpenDevice(refusal);
        }
        std::ignore = capture::uhd::waitForReference(*_usrp, "uhd::Source", kRefLockLimitMs, 25.0, [this] { return !_stopping.load(std::memory_order_acquire); });
        if (stopArrivedInStart(_stopping, this->state())) {
            endStartForAStop(); // the stop waits at _startMutex
            return;
        }

        if (const std::string overflow = autoClockOverflowOf(askedRateHz); !overflow.empty()) {
            failStartOnOpenDevice(overflow);
        }
        std::string conflict;
        try {
            const ::uhd::stream_args_t streamArgs = streamArgsFor(_wireFormat, _channels);
            _hostShift          = hostShiftFor(_openTruth.deviceKind, _wireFormat);
            const double clock  = masterClockOf(*_usrp);
            _stream             = _usrp->get_rx_stream(streamArgs);
            {
                std::lock_guard lock(_ctrlMutex);
                if (streamMovedClock(clock, masterClockOf(*_usrp))) {
                    rewriteAfterClockMoveLocked();
                }
                /*| invariant: the device time is set once the streamer exists, after any
                        clock move its build made.
                    why: the device counts its time in ticks of the master clock. A time set
                        before a move reads scaled by the ratio of the clocks after it.
                    measured: on a B210, a time of 1000 s set at a 32 MHz clock read 2001.3 s
                        once a two-channel streamer moved the clock to 16 MHz, and a latch of
                        5000 s on the next pulse read 10002 s; set after the streamer, the
                        same latch read 5000 s.
                */
                if (_deviceTime.load(std::memory_order_acquire)) {
                    setDeviceTimeLocked();
                }
                conflict = runCheckLocked(askedRateHz);
            }
            if (conflict.empty()) {
                std::lock_guard lock(_ctrlMutex);
                _maxRecvSamples = _stream->get_max_num_samps();
                // The two clocks read beside each other, which carries every device
                // timestamp into the host's epoch for as long as this stream runs.
                measureClockOffsetLocked();
                startStreamLocked();
            }
        } catch (const std::exception& e) {
            failStartOnOpenDevice(text::callFailed("get_rx_stream", e.what()));
        }
        if (!conflict.empty()) {
            failStartOnOpenDevice(conflict);
        }

        publishTakenAtOpen(cfg);
        publishReadings();
        _deviceUp.store(true, std::memory_order_release);
        publishRadio(); // the open unit's description, before the consumer thread publishes any
        startThreads();
        streamStateIs(stream_state::kStreaming);
        lastSteps.unlock();
        /*| frame: the brief sweep the first read of the device sensors answers, made here on an open
                device. A stop that waited at _startMutex goes on beside it, and ends it as it
                ends any sweep. */
        std::ignore = _sensorCache.fill(SensorSweep::Brief);
        offerControlProperties(*this);
    }

    /*| contract: write the settings start() owes the open device after the rate, in the order
            the appliers need: the connector, the tune, the automatic gain mode before the
            gains, the overall gain, the element gains, the filter, the two corrections. It
            answers the reason for the first value the device refused, or an empty string.
        why: a value the device cannot take at the open fails the start: a connector the unit
            does not list, a tune outside its coverage, an automatic gain mode on a frontend
            without one, a filter or an element the unit does not have, a frequency or a width
            outside the ranges UHD states, as heldValuesRefusal() states, and on
            a unit that holds the LO, the filter and the corrections once for the direction a
            list of them whose entries differ, as differingEntriesRefusal() states.
        verified-by: controls.uhd-a-start-fails-on-a-refused-tune
    */
    std::string writeSettingsAtOpen(const Settings& cfg) {
        std::lock_guard lock(_ctrlMutex);
        if (_usrp == nullptr) {
            return {}; // teardown resets the handle under this mutex
        }
        if (holdsOneFrontendPerDirection(_openTruth)) {
            for (const auto& refusal : {differingEntriesRefusal("frequency", cfg.frequency.value, _openTruth), differingEntriesRefusal("lo_offset", cfg.lo_offset.value, _openTruth),
                     differingEntriesRefusal("bandwidth", cfg.bandwidth.value, _openTruth), differingEntriesRefusal("dc_offset_correction", cfg.dc_offset_correction.value, _openTruth),
                     differingEntriesRefusal("iq_balance_correction", cfg.iq_balance_correction.value, _openTruth)}) {
                if (refusal.has_value()) {
                    return *refusal;
                }
            }
        }
        if (const auto refusal = heldValuesRefusal(cfg.frequency.value, cfg.frequency_correction.value, cfg.lo_offset.value, cfg.bandwidth.value, _rateActualHz, _openTruth, _freqRanges); refusal.has_value()) {
            return *refusal;
        }
        if (const std::string refusal = applyAntennasLocked(cfg.input.value); !refusal.empty()) {
            return refusal;
        }
        if (const std::string refusal = applyFrequencyLocked(cfg); !refusal.empty()) {
            return refusal;
        }
        if (const std::string refusal = applyAgcLocked(cfg.gain_mode.value); !refusal.empty()) {
            return refusal; // before the gains: manual gain writes are skipped while the loop holds them
        }
        if (const std::string refusal = applyGainLocked(boundedGains(_openTruth, cfg.gains.value)); !refusal.empty()) {
            return refusal;
        }
        if (const std::string refusal = applyElementGainsLocked(boundedElementGains(_openTruth, cfg.gain_elements.value, "uhd::Source")); !refusal.empty()) {
            return refusal;
        }
        if (std::ranges::any_of(cfg.bandwidth.value, [](double hz) { return hz > 0.0; })) {
            if (const std::string refusal = applyBandwidthSettingLocked(cfg.bandwidth.value); !refusal.empty()) {
                return refusal;
            }
        }
        return applyCorrectionsLocked(cfg.dc_offset_correction.value, cfg.iq_balance_correction.value, true, true);
    }

    /*| contract: state the rate, the tune and the LO offset the open device holds as the
            current_ readings, and the description of the unit. The filter it settled on goes
            out as current_bandwidth behind this.
    */
    void publishTakenAtOpen(const Settings& cfg) {
        std::lock_guard lock(_ctrlMutex);
        _current.open();
        stateRateLocked(cfg);
        stateTuneLocked(cfg.frequency.value, cfg.lo_offset.value, {});
        std::size_t channels = 0UZ;
        try {
            channels = _usrp == nullptr ? 0UZ : _usrp->get_rx_num_channels();
        } catch (const std::exception&) { // the description then states the widest count
        }
        std::lock_guard probed(_probedMutex);
        _probed = {.probed = true, .truth = _openTruth, .coverage = statedFrequencyRanges(_openTruth, _freqRanges), .rateHz = _rateActualHz, .channels = channels, .deviceParameter = cfg.device_parameter.value};
    }

    /*| contract: end a start that has opened the device. The control thread and the consumer
            thread are joined, the streamer and the device go to the releasing thread as a stop
            hands them over, and a StartFailure carrying reason leaves the call. The next open
            waits for the release.
    */
    [[noreturn]] void failStartOnOpenDevice(std::string_view reason, std::source_location where = std::source_location::current()) {
        std::ignore = hardwareTeardown();
        throwStartFailure("uhd::Source", reason, where);
    }

    /*| contract: start the control thread, the sensor cache's thread and then the consumer thread
            on the open device. A thread the system does not start ends the start through
            failStartOnOpenDevice, which joins the threads that are running.
    */
    void startThreads() {
        try {
            _control.start("uhdctl", this->name.value);
            _sensorCache.start(
                this->name.value, [this](std::vector<SensorReading>& out, SensorSweep kind) { return sweepDevice(out, kind); }, [this](const std::vector<SensorReading>& held) { publishSensors(held); });
            _consumer.clearStop();
            _consumer.thread = std::thread([this, priority = settings.thread_priority.value, processor = settings.cpu.value] {
                nameStreamingThread("uhd", this->name.value);
                std::ignore = placeStreamingThread("uhd::Source", "receive", priority, processor);
                consumerLoop();
            });
        } catch (const std::system_error& e) {
            failStartOnOpenDevice(text::callFailed("std::thread", e.what()));
        }
    }

    /*| contract: put the device on the reference and the timing selection the settings name,
            and read both back where either was asked for. An empty name leaves the device on
            its own selection, and a device another handle holds is written nothing, as
            heldElsewhere states. Called with _ctrlMutex held, from start() alone, before the
            streamer exists and before the device time is set, where applyReferenceSources
            says the writes belong.
    */
    void applyReferenceSourcesLocked() {
        const std::string& wantClock = settings.clock_source.value;
        const std::string& wantTime  = settings.time_source.value;
        if ((wantClock.empty() && wantTime.empty()) || _joined) {
            return;
        }
        applyReferenceSources(*_usrp, wantClock, wantTime, "uhd::Source");
        try {
            std::fprintf(stderr, "[uhd::Source] the device is disciplined by the %s reference and timed by %s\n", _usrp->get_clock_source(0).c_str(), _usrp->get_time_source(0).c_str());
        } catch (const std::exception&) { // a radio that states no selection
        }
    }

    /*| contract: release the device and state the stream stopped, or failed where the
            consumer thread found the stream dead during this start, with the counts it reached
            and each reading of the stream not stated. A stop behind a failed start and a
            second stop publish the same.
        invariant: the state word is written ahead of the counts and of each not-stated value.
            One get() of the word and the readings that reads streaming holds no value the stop
            put back; a host that reads key by key reads the word again behind the readings. The
            counts are final once stop() returns.
        verified-by: controls.uhd-a-stop-reads-not-stated,
            controls.uhd-a-stop-waits-for-a-start-behind-its-open
    */
    void stop() {
        passStartInItsLastSteps(_stopping, _startMutex);
        if (hardwareTeardown()) {
            this->publishEoS();
        }
        if (_streamDead.load(std::memory_order_acquire)) {
            streamStateIs(stream_state::kFailed, text::kStreamingStopped);
        } else {
            streamStateIs(stream_state::kStopped);
        }
        publishReadings();
        publishNotStated();
    }

    /*| contract: end a start behind its reference wait for a stop that arrived behind its
            first test: the device goes to the releasing thread as a stop hands it over, and
            the state reads stopped. Nothing throws. The caller holds _startMutex.
        why: the stop waits at _startMutex behind this start, and the start releases the
            device as the stop would.
    */
    void endStartForAStop() {
        std::ignore = hardwareTeardown();
        streamStateIs(stream_state::kStopped);
    }

    /*| contract: ends the receive and releases the device. It runs once per open device and
            is safe to call twice: it returns true to the caller that released the device and
            false after. It waits for the receive in flight, up to kRecvTimeoutS, and for the
            drain, up to kDrainLimitS: a few milliseconds in the ordinary case and about half a
            second at worst.
        trap: a stop waits longer where one receive overruns its timeout, and by the sensor
            read in flight, which holds the device handle. A GPSDO's gps_time read waits up to
            about a second for its next sentence.
        verified-by: uhd.stop-latency
    */
    bool hardwareTeardown() {
        std::lock_guard teardown(_teardownMutex);
        const bool hadDevice = _usrp != nullptr;
        _deviceUp.store(false, std::memory_order_release);
        _consumer.requestStop();
        // Ahead of the join: a consumer waiting for the control thread to settle is let go.
        _control.stop();
        // A sweep in flight aborts at its next read, since _deviceUp is already false.
        _sensorCache.stop();
        _consumer.joinIfRunning();
        if (_stream != nullptr) {
            std::ignore = stopAndDrainStream();
        }
        /*| invariant: a sensor sweep is waited out before the device is handed to the releasing
                thread. A sweep reads through a shared handle it snapshotted, and a snapshot that
                outlived this call would hold the device open past the release the next start()
                waits for, and USRPs are exclusive.
            frame: _deviceUp is already false, so an in-flight sweep aborts at its next read and
                this waits for one sensor rather than a whole sweep.
        */
        std::lock_guard sensors(_sensorMutex);
        std::lock_guard lock(_ctrlMutex);
        releaseLater(std::move(_stream), std::move(_usrp));
        /*| invariant: the accessors answer what they promise for a block that is down. The
                record, the frame the streamer chose and the frequency the tuner reached all
                belong to a device this block has released.
            frame: the analog filter width stays, as analogBandwidthHz states.
        */
        _openTruth      = {};
        _maxRecvSamples = 0UZ;
        _tunedRfHz      = 0.0;
        publishSurfaceLocked();
        return hadDevice; // _probed stays: the check keeps the unit the text names
    }

    gr::work::Result work(std::size_t requestedWork = std::numeric_limits<std::size_t>::max()) noexcept {
        if (!gr::lifecycle::isActive(this->state()) || stopWhenOutputIsUnconnected(*this)) {
            return {requestedWork, 0UZ, gr::work::Status::DONE};
        }
        if (_deviceUp.load(std::memory_order_acquire) && _streamDead.load(std::memory_order_acquire)) {
            streamStateIs(stream_state::kFailed, text::kStreamingStopped);
            this->emitErrorMessage("work()", std::format("{}: recv {}", text::kStreamingStopped, text::kTimedOut));
            this->requestStop();
            return {requestedWork, 0UZ, gr::work::Status::DONE};
        }
        return {requestedWork, 0UZ, gr::work::Status::OK};
    }

    // ---- settings hook (applied on the consumer thread) ------------------------------

    /*| role: the keys of one batch the hook has written to the device so far, for a write-back
            before a later key fails.
    */
    struct WrittenInBatch {
        bool antenna     = false;
        bool gainMode    = false;
        bool gain        = false;
        bool elements    = false;
        bool bandwidth   = false;
        bool corrections = false;
    };

    /*| contract: write the keys a failing batch already wrote back to the device from old, in
            the order the appliers need, so the device holds what the settings return to. The
            caller holds _ctrlMutex with the device live. A write-back the device refuses is
            stated on stderr, as there is no key left to fail.
    */
    void writeBackLocked(const WrittenInBatch& written, const Settings& old) {
        std::string refused;
        const auto  note = [&refused](std::string why) {
            if (refused.empty()) {
                refused = std::move(why);
            }
        };
        if (written.antenna) {
            note(applyAntennasLocked(old.input.value));
        }
        if (written.gainMode) {
            note(applyAgcLocked(old.gain_mode.value));
        }
        if (written.gain) {
            note(applyGainLocked(boundedGains(_openTruth, old.gains.value)));
        }
        if (written.elements) {
            note(applyElementGainsLocked(boundedElementGains(_openTruth, old.gain_elements.value, "uhd::Source")));
        }
        if (written.bandwidth) {
            note(applyBandwidthSettingLocked(old.bandwidth.value));
        }
        if (written.corrections) {
            note(applyCorrectionsLocked(old.dc_offset_correction.value, old.iq_balance_correction.value, true, true));
        }
        if (!refused.empty()) {
            std::fprintf(stderr, "[uhd::Source] the device refused a write-back after a failed setting (%s); it may hold a value of that batch\n", refused.c_str());
        }
    }

    /*| contract: connector, gain mode, both gain spellings, filter and corrections that the
            write-back restored take their values from old. No value is published from the hook.
    */
    static void assignWrittenBack(Settings& s, const WrittenInBatch& written, const Settings& old) {
        if (written.antenna) {
            s.input = old.input.value;
        }
        if (written.gainMode) {
            s.gain_mode = old.gain_mode.value;
        }
        if (written.gain || written.elements) {
            s.gains         = old.gains.value;
            s.gain_elements = old.gain_elements.value;
        }
        if (written.bandwidth) {
            s.bandwidth = old.bandwidth.value;
        }
        if (written.corrections) {
            s.dc_offset_correction  = old.dc_offset_correction.value;
            s.iq_balance_correction = old.iq_balance_correction.value;
        }
    }

    /*| contract: write each changed setting to the device while it is up, assign the value the
            device took, and fail the key the device refuses. A batch on a closed device stands
            for the next start. The connector, the automatic gain mode, the gains, the filter, the
            two corrections and the device time are written here; a key the device refuses after
            the batch wrote earlier keys fails once those keys are written back from old.
        contract: a change of frequency, frequency_correction or lo_offset is posted to the
            control thread once every other key has landed, and the hook does not wait for it.
            A frequency_correction change beside an empty frequency retunes the tune in force,
            the frequency before the batch, with the new correction.
            The control thread publishes the frequency the tuner holds, or the refusal as the
            reason, and the consumer thread places the frequency tag on the first sample the
            tune reached. Nothing forwards the frequency from here.
        frame: runs on the consumer thread while the block runs, and on a host's thread for a
            block no graph holds.
        trap: a write here waits for _ctrlMutex, which a retune on the control thread holds for
            the length of its device call, about 100 ms on a B205mini. A batch that carries only
            tune keys takes no lock.
        verified-by: controls.uhd-a-settings-pass-never-waits-on-a-tune
        verified-by: controls.uhd-a-refused-gain-mode-leaves-the-surface-mode
        verified-by: controls.uhd-a-correction-retunes-a-running-source-on-its-tune
    */
    void applySettings(Settings& s, const Settings& old) {
        const ControlSurfaceCheck<Source> surfaceCheck{*this}; // sends a moved surface once the body has let go of its locks
        const HeldKept                    kept{*this, s};
        const bool atSetUp = !_hookSetUp;
        _hookSetUp         = true;
        const EmptyFrequencyKeepsTune<Settings> keepTune{s, old, atSetUp}; // an empty frequency takes the tune in force on every return
        // The atomic rather than the handle: the handle is written under the control mutex
        // this test does not hold, and reading it here races that write.
        keepWhereEmpty(s, old); // an empty per-channel list changes nothing
        if (!_deviceUp.load(std::memory_order_acquire)) {
            _surfaceAgc.store(!s.gain_mode->empty() && s.gain_mode->front(), std::memory_order_release);
            landOnUnitRead(s);
            return;
        }
        const bool deviceKeys = s.input.changed() || s.gain_mode.changed() || s.gains.changed() || s.gain_elements.changed() || s.bandwidth.changed() || s.dc_offset_correction.changed()
                                || s.iq_balance_correction.changed() || s.device_time.changed();
        if (deviceKeys && !applyDeviceKeys(s, old)) {
            return;
        }
        // Once the keys stand: a refused gain_mode leaves the surface on the mode in force.
        _surfaceAgc.store(!s.gain_mode->empty() && s.gain_mode->front(), std::memory_order_release);
        // A correction beside an empty frequency retunes the tune in force, which old states.
        const std::vector<double>& want = s.frequency->empty() && s.frequency_correction.changed() ? old.frequency.value : s.frequency.value;
        if ((s.frequency.changed() || s.frequency_correction.changed() || s.lo_offset.changed()) && !want.empty()) {
            const std::uint64_t request = _tuneRequests.fetch_add(1, std::memory_order_acq_rel) + 1U;
            _control.post(kControlFrequency, [this, request, want, ppm = s.frequency_correction.value, offset = s.lo_offset.value] { retune(request, want, ppm, offset); });
        }
    }

    // At each return of the hook, the settings it leaves go to _heldSettings.
    struct HeldKept {
        Source&         block;
        const Settings& s;
        HeldKept(Source& owner, const Settings& settings) : block(owner), s(settings) {}
        HeldKept(const HeldKept&)            = delete;
        HeldKept& operator=(const HeldKept&) = delete;
        ~HeldKept() {
            std::lock_guard lock(block._probedMutex);
            block._heldSettings = s;
        }
    };

    // The per-channel lists other than frequency, gains and input take the value held where a batch empties them.
    static void keepWhereEmpty(Settings& s, const Settings& old) {
        if (s.gain_mode->empty()) {
            s.gain_mode = old.gain_mode.value;
        }
        if (s.lo_offset->empty()) {
            s.lo_offset = old.lo_offset.value;
        }
        if (s.bandwidth->empty()) {
            s.bandwidth = old.bandwidth.value;
        }
        if (s.dc_offset_correction->empty()) {
            s.dc_offset_correction = old.dc_offset_correction.value;
        }
        if (s.iq_balance_correction->empty()) {
            s.iq_balance_correction = old.iq_balance_correction.value;
        }
    }

    /*| contract: at the entry of a start whose device_parameter is not the one the unit last
            read was read under, the block forgets that unit and serves the description of none,
            which the check already follows.
        why: core refuses a publish from the settings hook, so the text cannot move in the batch
            that changes device_parameter.
        verified-by: controls.uhd-a-stop-keeps-the-unit-read-until-the-device-changes
    */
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

    // The hook of a stopped block lands its snap values on the unit last read, as landedOnUnit() states.
    void landOnUnitRead(Settings& s) const {
        std::lock_guard lock(_probedMutex);
        if (_probed.probed && _probed.deviceParameter == s.device_parameter.value) {
            landedOnUnit(s, {.probed = true, .truth = &_probed.truth, .coverage = _probed.coverage, .rateHz = _probed.rateHz, .channels = _probed.channels});
        }
    }

    /*| contract: the body of the hook for the keys written here rather than on the control
            thread. It answers whether the batch stands; a key it failed answers false.
    */
    bool applyDeviceKeys(Settings& s, const Settings& old) {
        // Each applier writes nothing where teardown has reset the handle under this mutex,
        // and the bounds are still assigned from the record the open read.
        std::lock_guard lock(_ctrlMutex);
        WrittenInBatch  written;
        const auto     failAfterWriteBack = [this, &s, &written, &old](const auto& member, std::string_view why) {
            writeBackLocked(written, old);
            assignWrittenBack(s, written, old);
            this->fail(member, why);
            return false;
        };
        if (s.input.changed()) {
            if (const std::string refusal = applyAntennasLocked(s.input.value); !refusal.empty()) {
                return failAfterWriteBack(s.input, refusal);
            }
            written.antenna = true;
        }
        if (s.gain_mode.changed()) {
            if (const std::string refusal = applyAgcLocked(s.gain_mode.value); !refusal.empty()) {
                return failAfterWriteBack(s.gain_mode, refusal);
            }
            written.gainMode = true;
            if (std::ranges::any_of(s.gain_mode.value, [](bool on) { return !on; })) {
                // The overall gain, then every element the loop was holding.
                applyGainReleaseLocked(s.gains.value, s.gain_elements.value);
                written.gain = true;
            }
        }
        if (s.gains.changed() && !s.gains->empty()) {
            std::vector<double> bounded = boundedGains(_openTruth, s.gains.value);
            written.gain                = true; // ahead of the writes: one refused on a later channel leaves the earlier ones to write back
            if (const std::string refusal = applyGainLocked(bounded); !refusal.empty()) {
                return failAfterWriteBack(s.gains, refusal);
            }
            s.gains = std::move(bounded);
        }
        if (s.gain_elements.changed()) {
            gr::property_map bounded = boundedElementGains(_openTruth, s.gain_elements.value, "uhd::Source");
            written.elements         = true; // as for the overall gain
            if (const std::string refusal = applyElementGainsLocked(bounded); !refusal.empty()) {
                return failAfterWriteBack(s.gain_elements, refusal);
            }
            s.gain_elements = std::move(bounded);
        }
        if (written.gain || written.elements) {
            // Each gain write moves the other setting's device value; both state the device.
            if (const std::optional<GainsHeld> held = gainsHeldLocked(s.gain_elements.value); held.has_value()) {
                if (!s.gains->empty()) {
                    s.gains = held->overall;
                }
                s.gain_elements = held->elements;
            }
        }
        if (s.bandwidth.changed()) {
            if (const std::string refusal = applyBandwidthSettingLocked(s.bandwidth.value); !refusal.empty()) {
                return failAfterWriteBack(s.bandwidth, refusal);
            }
            written.bandwidth = true;
        }
        if (s.dc_offset_correction.changed() || s.iq_balance_correction.changed()) {
            if (const std::string refusal = applyCorrectionsLocked(s.dc_offset_correction.value, s.iq_balance_correction.value, s.dc_offset_correction.changed(), s.iq_balance_correction.changed()); !refusal.empty()) {
                return s.dc_offset_correction.changed() ? failAfterWriteBack(s.dc_offset_correction, refusal) : failAfterWriteBack(s.iq_balance_correction, refusal);
            }
            written.corrections = true;
        }
        if (s.device_time.changed()) {
            _deviceTime.store(s.device_time.value, std::memory_order_release);
            if (s.device_time && _usrp != nullptr) {
                setDeviceTimeLocked();
            }
        }
        return true;
    }

    // ---- device-specific appliers ------------------------------------------------------

    /*| contract: tune where the settings given say, under _ctrlMutex, and answer why the start
            fails, or an empty string. A tune the coverage or the device refuses fails the
            start, as the sink's does. Called by start() alone, before the consumer thread
            applies any setting.
        verified-by: controls.uhd-a-start-fails-on-a-refused-tune
    */
    std::string applyFrequencyLocked(const Settings& cfg) {
        if (cfg.frequency->empty()) {
            return {};
        }
        if (tuneWithOffsetLocked(cfg.frequency.value, cfg.frequency_correction, cfg.lo_offset.value) == TuneOutcome::Refused) {
            return std::format("{} ({}, LO offset {})", text::callFailed("set_rx_freq"), hertzList(cfg.frequency.value), hertzList(cfg.lo_offset.value));
        }
        takeRequestLocked(cfg.frequency.value, cfg.frequency_correction);
        return {};
    }

    /*| contract: tune to the request given, under the correction given and the LO offset in
            force, and answer true where the tuner took the write. Called with _ctrlMutex held.
            A block holding no handle writes nothing.
        trap: an LO offset of zero tunes without one. An offset of zero would pin the RF
            frontend at the center, and a request without one lets UHD place the frontend.
        frame: the correction scales the center and not the offset. The digital mixer that
            takes the offset runs on the clock the same reference sets. The offset therefore
            moves with the frontend and the net center lands on the request.
    */
    bool tuneLocked(std::span<const double> requested, double ppm) {
        if (requested.empty()) {
            return false;
        }
        std::vector<double> each;
        for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
            const auto f = tuneFrequencyFor(entryFor(requested, i), ppm, _freqRanges, offsetAtLocked(i), _openTruth.frontendRanges);
            if (!f) {
                std::fprintf(stderr, "[uhd::Source] %.0f Hz with an LO offset of %.0f Hz puts the tuner outside this radio's coverage; it stays where it is\n", entryFor(requested, i), offsetAtLocked(i));
                return false;
            }
            each.push_back(*f);
        }
        const std::vector<double> others(each.begin() + 1, each.end());
        bool                      moved = false;
        if (writeNeeded(_freqWrittenHz, each.front()) || _loOffsetWrittenHz != offsetsInForceLocked() || _freqWrittenOthersHz != others) {
            if (_usrp == nullptr) {
                return false; // teardown resets the handle under this mutex
            }
            try {
                std::vector<double> rfHz; // the RF frequency each channel's tune reached
                for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                    const double offset  = offsetAtLocked(i);
                    const auto   request = offset == 0.0 ? ::uhd::tune_request_t(each[i]) : ::uhd::tune_request_t(each[i], offset);
                    rfHz.push_back(_usrp->set_rx_freq(request, _channels[i]).actual_rf_freq);
                }
                _tunedRfHz           = rfHz.empty() ? 0.0 : rfHz.front();
                _freqWrittenHz       = each.front();
                _freqWrittenOthersHz = others;
                _loOffsetWrittenHz   = offsetsInForceLocked();
                _appliedOthersHz.clear();
                _loOffsetHeldHz.clear();
                for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                    const double centerHz = _usrp->get_rx_freq(_channels[i]);
                    _loOffsetHeldHz.push_back(rfHz[i] - centerHz);
                    if (i == 0UZ) {
                        _appliedFreqHz = tunedFrequencyFrom(centerHz, ppm);
                    } else {
                        _appliedOthersHz.push_back(tunedFrequencyFrom(centerHz, ppm));
                    }
                }
                _frequencyInForceHz.store(_appliedFreqHz, std::memory_order_release);
                _secondFrequencyInForceHz.store(_appliedOthersHz.empty() ? std::numeric_limits<double>::quiet_NaN() : _appliedOthersHz.front(), std::memory_order_release);
                moved = true;
            } catch (const std::exception& e) {
                std::fprintf(stderr, "[uhd::Source] set_rx_freq(%.0f) failed: %s (continuing)\n", each.front(), e.what());
            }
        }
        return moved;
    }

    /*| contract: the frequency each listed channel holds, in the order of the channels
            setting, as frequency states it. Called with _ctrlMutex held.
    */
    std::vector<double> heldEachLocked() const {
        std::vector<double> held{_appliedFreqHz};
        held.insert(held.end(), _appliedOthersHz.begin(), _appliedOthersHz.end());
        return held;
    }

    /*| contract: make the request given the one a later clock move retunes from. Called with
            _ctrlMutex held.
    */
    void takeRequestLocked(std::span<const double> requested, double ppm) {
        _requestedFreqHz = requested.front();
        _requestedOthersHz.clear();
        for (std::size_t i = 1UZ; i < _channels.size(); ++i) {
            _requestedOthersHz.push_back(entryFor(requested, i));
        }
        _ppmApplied = ppm;
    }

    // The frequencies of a list as a message names them.
    static std::string hertzList(std::span<const double> hz) {
        std::string text;
        for (const double f : hz) {
            text += std::format("{}{:.0f} Hz", text.empty() ? "" : ", ", f);
        }
        return text;
    }

    // What a tune under an LO offset did: refused it, found it in force, or moved the tuner.
    enum class TuneOutcome { Refused, Held, Moved };

    /*| contract: tune to the request given under the LO offset given, bounded by the rate in
            force, and say what the tune did. The tuner holds the request where the write moved
            it, or where it already holds that frequency and that offset. Any other tune is
            refused and leaves the previous offset in force: the coverage refused the frontend
            the offset moves, or the device refused the write or holds no handle to take it.
            A tune that moved the tuner sets the filter for the offset, as
            filterFollowsOffsetLocked states. Called with _ctrlMutex held.
    */
    TuneOutcome tuneWithOffsetLocked(std::span<const double> requested, double ppm, std::span<const double> offsetHz) {
        const std::vector<double> previous = _loOffsetHz;
        if (!offsetHz.empty()) { // an empty list keeps the offsets in force
            _loOffsetHz.clear();
            for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
                _loOffsetHz.push_back(boundedLoOffsetHz(entryFor(offsetHz, i), _rateActualHz));
            }
        }
        if (tuneLocked(requested, ppm)) {
            filterFollowsOffsetLocked();
            publishSurfaceLocked();
            return TuneOutcome::Moved;
        }
        bool held = !requested.empty() && _loOffsetWrittenHz == offsetsInForceLocked();
        for (std::size_t i = 0UZ; held && i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
            const auto f = tuneFrequencyFor(entryFor(requested, i), ppm, _freqRanges, offsetAtLocked(i), _openTruth.frontendRanges);
            held         = f.has_value() && (i == 0UZ ? _freqWrittenHz == f : i - 1UZ < _freqWrittenOthersHz.size() && _freqWrittenOthersHz[i - 1UZ] == *f);
        }
        if (held) {
            return TuneOutcome::Held;
        }
        _loOffsetHz = previous;
        return TuneOutcome::Refused;
    }

    /*| contract: write the analog filter offsetBandwidthFor states for the rate and the LO
            offset in force, where the start set the filter from the rate and no BANDWIDTH
            write has moved it since. A filter already that wide takes no write, and a write
            reads the coverage again. Called with _ctrlMutex held and a live device.
        verified-by: uhd.lo-offset-setting-moves-the-receive-frontend
    */
    void filterFollowsOffsetLocked() {
        if (!_filterFollowsRate) {
            return;
        }
        if (applyBandwidthLocked(filterWidthsLocked(_bwAskedHz))) {
            refreshFreqRanges(); // the coverage moves with the filter
        }
    }

    // The LO offset in force on the channel at place i, zero before any tune. Called with _ctrlMutex held.
    double offsetAtLocked(std::size_t i) const { return _loOffsetHz.empty() ? 0.0 : entryFor(_loOffsetHz, i); }

    // The LO offset in force on each listed channel, at least one entry. Called with _ctrlMutex held.
    std::vector<double> offsetsInForceLocked() const {
        std::vector<double> each;
        for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
            each.push_back(offsetAtLocked(i));
        }
        return each;
    }

    /*| contract: the width each listed channel's filter takes for the bandwidth entries asked:
            the entry where it is above zero, and where it is zero the width offsetBandwidthFor
            states for the rate and that channel's LO offset in force. Called with _ctrlMutex
            held.
    */
    std::vector<double> filterWidthsLocked(std::span<const double> asked) const {
        std::vector<double> widths;
        for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
            const double hz = asked.empty() ? 0.0 : entryFor(asked, i);
            widths.push_back(hz > 0.0 ? hz : offsetBandwidthFor(_rateActualHz, offsetAtLocked(i), _bwMinHz, _bwMaxHz));
        }
        return widths;
    }

    /*| contract: tune on the control thread to the request given, under the correction given
            and the lo_offset setting given, and hand the consumer thread the frequency the
            tuner holds afterwards and the device clock read once the tune returned. request
            numbers the frequency request. For the newest request this thread states the
            frequency and the LO offset the tuner holds, as stateTuneLocked() says. The request
            and the correction a later clock move retunes from move only where the tune was not
            refused.
        frame: a request the coverage refuses moves nothing and hands back the frequency in
            force, which current_frequency then states with the refusal. A tune made while a device-clock set is in
            flight carries no clock reading, because the stamps that follow may belong to
            either clock, and its tag goes on the next block.
        verified-by: controls.uhd-a-refused-retune-keeps-the-held-request
        verified-by: controls.uhd-a-refused-retune-states-the-offset-in-force
    */
    void retune(std::uint64_t request, const std::vector<double>& want, double ppm, const std::vector<double>& offsetHz) {
        _retunesOpen.fetch_add(1, std::memory_order_acq_rel);
        TuneResult result;
        result.request = request;
        {
            std::lock_guard lock(_ctrlMutex);
            if (_usrp == nullptr) {
                _retunesOpen.fetch_sub(1, std::memory_order_acq_rel);
                return; // teardown resets the handle under this mutex
            }
            const TuneOutcome outcome = tuneWithOffsetLocked(want, ppm, offsetHz);
            if (outcome != TuneOutcome::Refused) {
                takeRequestLocked(want, ppm);
            }
            if (request == _tuneRequests.load(std::memory_order_acquire)) {
                const std::string why = outcome == TuneOutcome::Refused ? std::format("{} ({}, LO offset {})", text::callFailed("set_rx_freq"), hertzList(want), hertzList(offsetHz)) : std::string{};
                stateTuneLocked(want, offsetHz, why);
            }
            const bool moved     = outcome == TuneOutcome::Moved;
            result.heldHz        = _appliedFreqHz;
            result.heldSecondHz  = _appliedOthersHz.empty() ? std::numeric_limits<double>::quiet_NaN() : _appliedOthersHz.front();
            if (moved && !_clockSetPending.load(std::memory_order_acquire)) {
                try {
                    result.after = _usrp->get_time_now(0);
                } catch (const std::exception&) { // no reading: the tag goes on the next block
                }
            }
        }
        {
            std::lock_guard tunes(_tuneMutex);
            _tuneResults.push_back(std::move(result));
        }
        _tuneResultsPosted.fetch_add(1, std::memory_order_acq_rel);
    }

    /*| contract: write the filter of each listed channel, widths[i] to channel i, each width
            a channel already holds by the last write left out, and read back what each
            channel holds into _bwEachHz, the first into _bwCurHz. It answers whether any
            write was made. Called with _ctrlMutex held and a live device.
        trap: on a B210 UHD's AD936x driver sets one filter for both chains, so a later
            channel's write moves the earlier one's. Every channel is read back after the
            last write, and where the widths differ no channel's write is taken as held.
    */
    bool applyBandwidthLocked(std::span<const double> widths) {
        _bwWrittenHz.resize(_channels.size());
        _bwEachHz.resize(_channels.size(), 0.0);
        bool wrote = false;
        for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
            const std::optional<double> before = _bwWrittenHz[i];
            applyBandwidth(*_usrp, Direction::Receive, entryFor(widths, i), _bwWrittenHz[i], _bwEachHz[i], "uhd::Source", std::span<const std::size_t>(&_channels[i], 1UZ));
            wrote = wrote || _bwWrittenHz[i] != before;
        }
        if (wrote && _channels.size() > 1UZ) {
            for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                try {
                    _bwEachHz[i] = _usrp->get_rx_bandwidth(_channels[i]);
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

    /*| contract: compare what the device runs, once the streamer exists, with what this block
            asked for, and answer why the start fails, or an empty string. The record takes the
            clock the device runs, and the values left automatic are named on standard error.
            Called with _ctrlMutex held, from start() alone.
        verified-by: uhd.device-settings-across-two-blocks
    */
    std::string runCheckLocked(double askedRateHz) {
        const RunValues asked{.clockSource = settings.clock_source.value, .timeSource = settings.time_source.value, .masterClockHz = settings.master_clock_rate.value, .rateHz = askedRateHz};
        const RunValues running = runValuesOf(*_usrp, Direction::Receive, _channels.front());
        if (running.masterClockHz > 0.0) {
            _openTruth.mclkHz = running.masterClockHz;
            publishSurfaceLocked();
        }
        std::string conflict = runConflict(asked, running, _joined);
        if (const std::string line = automaticInForceLine(asked, running, "uhd::Source"); conflict.empty() && !line.empty()) {
            std::fprintf(stderr, "%s\n", line.c_str());
        }
        return conflict;
    }

    /*| contract: why the rate the device read back would overflow UHD's automatic master clock
            beside the rates another handle set on the shared device, as autoClockOverflow
            states, or an empty string. Asked before the streamer is built, which takes that
            multiple again. A device no other handle holds is not asked. Called from start()
            alone.
    */
    std::string autoClockOverflowOf(double askedRateHz) {
        std::lock_guard lock(_ctrlMutex);
        if (!_joined || _usrp == nullptr) {
            return {};
        }
        return autoClockOverflow(askedRateHz, _rateActualHz, Direction::Receive, _channels, autoClockRates(*_usrp));
    }

    /*| contract: write again what a master clock change resets on the converter, each where
            this block wrote it: the tune, the analog filter and the automatic gain control.
            Called with _ctrlMutex held, from start() alone, once the streamer build moved the
            clock as streamMovedClock states.
        measured: on a B210, a two-channel streamer that moved the clock from 32 to 16 MHz left
            the receive baseband filter's cutoff at 11.2 MHz, where a 2 MHz bandwidth had set
            1.4 MHz, and the band at the level a manual gain of 0 dB gives, 55 dB below the
            level with the gain control on; the tuner read back a hertz low. UHD's reads of the
            bandwidth and the gain control still state the values written. The manual gains
            hold across the move.
        verified-by: uhd.two-channels-align
    */
    void rewriteAfterClockMoveLocked() {
        if (_requestedFreqHz > 0.0) {
            _freqWrittenHz.reset();
            std::vector<double> requested{_requestedFreqHz};
            requested.insert(requested.end(), _requestedOthersHz.begin(), _requestedOthersHz.end());
            std::ignore = tuneLocked(requested, _ppmApplied);
        }
        if (std::ranges::any_of(_bwWrittenHz, [](const std::optional<double>& w) { return w.has_value(); })) {
            std::vector<double> widths;
            for (std::size_t i = 0UZ; i < _bwWrittenHz.size(); ++i) {
                widths.push_back(_bwWrittenHz[i].value_or(_bwEachHz[i]));
            }
            std::ranges::fill(_bwWrittenHz, std::nullopt);
            std::ignore = applyBandwidthLocked(widths);
        }
        if (_agcWritten.has_value() && std::ranges::any_of(*_agcWritten, [](bool on) { return on; })) {
            try {
                for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                    if (flagFor(*_agcWritten, i)) {
                        _usrp->set_rx_agc(true, _channels[i]);
                    }
                }
            } catch (const std::exception& e) {
                std::fprintf(stderr, "[uhd::Source] set_rx_agc after the clock move: %s (continuing)\n", e.what());
            }
        }
    }

    /*| contract: whether a time source disciplines the device clock with a pulse per second,
            which is the edge a whole second can be latched on.
        frame: external is a PPS input, gpsdo is the oscillator's own pulse, mimo is the
            pulse of the radio upstream, and UHD spells an external source it drives itself
            with underscores. internal and none have no edge to wait for.
        verified-by: controls.uhd-device-time-from-the-pps
    */
    static bool timeSourceHasPps(std::string_view source) { return source == "external" || source == "_external_" || source == "gpsdo" || source == "mimo"; }

    /*| contract: the whole seconds a sensor's own value text carries, or nothing where the
            text holds no number at all.
        why: sensor_value_t::to_int() is declared signed, which is 32 bits here, so a cast to
            a 64-bit second is applied after the narrowing and widens nothing. UTC seconds
            pass that width on 2038-01-19, after which the accessor throws or answers
            negative and a disciplined oscillator's own second is refused with nothing said.
            The sensor carries its value as text, which has no such width.
        verified-by: controls.uhd-reads-a-disciplined-second
    */
    static std::optional<std::int64_t> wholeSecondsFrom(std::string_view text) {
        std::size_t at = 0;
        while (at < text.size() && (text[at] == ' ' || text[at] == '+')) {
            ++at;
        }
        std::int64_t seconds = 0;
        const auto [ptr, ec] = std::from_chars(text.data() + at, text.data() + text.size(), seconds);
        std::ignore          = ptr;
        return ec == std::errc{} ? std::optional<std::int64_t>{seconds} : std::nullopt;
    }

    /*| contract: the whole second to latch on the next pulse: the second after the GPS time
            the oscillator reports where it has a fix, and the second after the host's clock
            otherwise.
        why: a GPSDO with a fix knows UTC to a fraction of a microsecond, and the host clock
            does not, so a device disciplined by one and timestamped from the other carries
            the host's error into every recording. gpsSeconds names the second the GPS was
            in when it was read, so the edge one second later is the start of the next.
        invariant: a GPS time at or below zero, which an oscillator without a fix reports,
            falls back to the host.
        verified-by: controls.uhd-device-time-from-the-pps
    */
    static std::int64_t ppsWholeSecond(bool gpsLocked, std::int64_t gpsSeconds, std::uint64_t hostNs) {
        if (gpsLocked && gpsSeconds > 0) {
            return gpsSeconds + 1;
        }
        return static_cast<std::int64_t>(hostNs / 1'000'000'000UL) + 1;
    }

    /*| contract: set the device clock, so a block's own timestamp reads as a wall-clock
            time. Called with _ctrlMutex held and a live device.
        frame: with a pulse-per-second source in force the device latches a whole second on
            the next edge, which is where two radios align to better than a packet and where
            a disciplined oscillator's own UTC reaches the samples; otherwise the host clock
            goes on at once, within a fraction of a millisecond.
        trap: the next edge is up to a second away, and until it arrives the device clock is
            neither the host's nor UTC: it is the seconds since the device came up. The block
            holds the whole second it asked for and the deadline it waits until, and the
            consumer thread reads the stream's own stamps to see the new clock arrive. Until
            then the timing tags carry the host's epoch and the stamps measure no shed.
        measured: set_time_now on a B205mini landed 0.16 ms from the host clock; an N210 on
            its GPSDO latches the GPS second and get_time_last_pps then reads the same second
            the gps_time sensor does.
    */
    void setDeviceTimeLocked() {
        _deviceClockSet.store(false, std::memory_order_release);
        try {
            const std::uint64_t ns   = wallClockNs();
            const auto          host = ::uhd::time_spec_t(static_cast<std::int64_t>(ns / 1'000'000'000UL), static_cast<double>(ns % 1'000'000'000UL) / 1e9);
            _clockLatchDeadlineNs.store(ns + static_cast<std::uint64_t>(kClockLatchLimitMs * 1e6), std::memory_order_relaxed);
            if (!timeSourceHasPps(_usrp->get_time_source(0))) {
                _usrp->set_time_now(host, 0);
                _clockTargetSec.store(static_cast<std::int64_t>(ns / 1'000'000'000UL), std::memory_order_relaxed);
                _clockSetPending.store(true, std::memory_order_release);
                return;
            }
            bool         gpsLocked  = false;
            std::int64_t gpsSeconds = 0;
            try {
                gpsLocked = _usrp->get_mboard_sensor("gps_locked", 0).to_bool();
                if (gpsLocked) {
                    // Out of the reading's own text, which carries no width, rather than
                    // through the 32-bit accessor beside it.
                    const auto reading = _usrp->get_mboard_sensor("gps_time", 0);
                    gpsSeconds         = wholeSecondsFrom(reading.value).value_or(static_cast<std::int64_t>(reading.to_real()));
                }
            } catch (const std::exception&) { // no GPS discipline on this unit
            }
            if (gpsLocked && gpsSeconds <= 0) {
                std::fprintf(stderr, "[uhd::Source] the oscillator reads locked and its second could not be read; the device clock takes the host's\n");
            }
            const std::int64_t latched = ppsWholeSecond(gpsLocked, gpsSeconds, ns);
            _usrp->set_time_next_pps(::uhd::time_spec_t(latched), 0);
            _clockTargetSec.store(latched, std::memory_order_relaxed);
            _clockSetPending.store(true, std::memory_order_release);
        } catch (const std::exception& e) {
            _clockSetPending.store(false, std::memory_order_release);
            std::fprintf(stderr, "[uhd::Source] setting the device time: %s (continuing)\n", e.what());
        }
    }

    /*| contract: read the offset between the device clock and the host clock into
            _deviceToHostNs. Called with _ctrlMutex held and a live device.
        why: the device stamps every packet with its own clock, and a tag has to name a host
            wall-clock time whether that clock has been set or not. One reading of the two
            clocks beside each other carries every later stamp across.
    */
    void measureClockOffsetLocked() {
        try {
            const std::uint64_t hostNs   = wallClockNs();
            const std::int64_t  deviceNs = _usrp->get_time_now(0).to_ticks(1'000'000'000.0);
            _deviceToHostNs.store(static_cast<std::int64_t>(hostNs) - deviceNs, std::memory_order_relaxed);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[uhd::Source] reading the device clock: %s (the timing tags fall back to the host clock at the drain)\n", e.what());
        }
    }

    // The same reading taken from the consumer thread, where the device may be going down
    // under it.
    void measureClockOffset() {
        CtrlGuard guard(_ctrlMutex, _deviceUp);
        if (!guard) {
            return;
        }
        measureClockOffsetLocked();
    }

    /*| contract: move a device-clock set that is in flight on by one block: latched once a
            block stamped at or past the second asked for has arrived, abandoned once the
            wait for the edge has run out. Called on the consumer thread.
    */
    void settleDeviceClock(std::int64_t blockSeconds) {
        switch (clockLatchState(blockSeconds, _clockTargetSec.load(std::memory_order_relaxed), wallClockNs(), _clockLatchDeadlineNs.load(std::memory_order_relaxed))) {
        case ClockLatch::Pending: return;
        case ClockLatch::Latched:
            _deviceClockSet.store(true, std::memory_order_release);
            _clockSetPending.store(false, std::memory_order_release);
            measureClockOffset(); // the device clock moved, so the offset measured before it says nothing
            return;
        case ClockLatch::Abandoned:
            _clockSetPending.store(false, std::memory_order_release);
            std::fprintf(stderr, "[uhd::Source] the device clock did not reach the second it was asked to latch within %.0f ms; the timing tags stay in the host's epoch\n", kClockLatchLimitMs);
            return;
        }
    }

    /*| contract: the shared coverage re-read on this block's device. On a running block the
            coverage the check tests follows it; the text follows at the next start. Called with _ctrlMutex held.
        why: a filter write moves the coverage some frontends state.
    */
    void refreshFreqRanges() {
        if (_usrp != nullptr) {
            capture::uhd::refreshFreqRanges(*_usrp, Direction::Receive, _freqRanges, "uhd::Source", _channels.front());
            if (_deviceUp.load(std::memory_order_acquire)) {
                std::lock_guard probed(_probedMutex);
                if (_probed.probed) {
                    _probed.coverage = statedFrequencyRanges(_probed.truth, _freqRanges);
                }
            }
        }
    }

    // The rate applier under _ctrlMutex. Answers why a channel's write was refused, or an
    // empty string.
    std::string applySampleRate() {
        std::lock_guard lock(_ctrlMutex);
        if (_usrp == nullptr) {
            return {}; // teardown resets the handle under this mutex
        }
        return applyRateLocked();
    }

    /*| contract: take the clock the open address fixed as the clock in force, so the ladder is that
            clock's from the first sample rather than the range the device states. The caller
            holds _ctrlMutex and has read the truth of the open device.
        verified-by: sink.uhd-an-address-that-pins-the-clock-fixes-the-ladder
    */
    void takeClockInForceLocked() {
        if (const double pinned = clockInForceAtOpen(openAddress(), _openTruth); pinned > 0.0) {
            _clockInForceHz = pinned;
        }
    }

    // The rate to hand this block's device for a request, from the shared ladder. Called with
    // _ctrlMutex held.
    double rateToWrite(double requestHz) const { return capture::uhd::rateToWrite(requestHz, _openTruth, _clockInForceHz.value_or(0.0), _wireFormat, Direction::Receive, "uhd::Source", _channels.size()); }

    /*| contract: the bounds on a drain of a stopped stream, both durations: the whole drain
            takes at most kDrainLimitS, and one receive waits at most kDrainRecvS for a packet.
        why: a duration holds at every rate. The drain takes every sample the transport holds
            that arrives within kDrainLimitS, 18.4 million at 61.44 MS/s and 600 million at
            2 GS/s, where a count of receives stops at the same number of samples at every
            rate and at a faster rate leaves more of the stream in the transport.
        verified-by: controls.uhd-a-drain-ends-by-duration-at-any-rate
    */
    static constexpr double kDrainRecvS  = 0.05;
    static constexpr double kDrainLimitS = 0.3;

    /*| frame: the samples the drain's own buffer holds, one receive's worth and no bound on the
            drain. The drain throws what it takes away, and so does a receive made while the
            block is not running, which lands in the same buffer, one frame at least.
    */
    static constexpr std::size_t kDrainSamples = 16384UZ;

    // What ended a drain of a stopped stream.
    enum class DrainEnd { EndOfBurst, Empty, Deadline, Failed };

    struct DrainResult {
        std::size_t samples = 0UZ;
        DrainEnd    end     = DrainEnd::Empty;
        double      seconds = 0.0; // from the stop to the end of the drain
    };

    /*| contract: receive through recv until the stream's end-of-burst marker, a receive that
            finds nothing, or limitS on now's clock, whichever comes first, and answer the
            samples taken and which of the three ended it. recv takes the metadata to fill and
            answers the samples received. A receive that reports an overflow and no samples
            goes on to the next one, because packets behind the report are still in flight.
        frame: UHD ends a stopped continuous stream with end_of_burst on its last packet where
            the device marks one. A radio that marks none ends the drain at the first receive
            that waits kDrainRecvS and finds nothing.
        verified-by: controls.uhd-a-drain-ends-by-duration-at-any-rate
    */
    template <typename Recv, typename Now>
    static DrainResult drainStopped(Recv&& recv, Now&& now, double limitS) {
        DrainResult out;
        const auto  began    = now();
        const auto  deadline = began + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(limitS));
        out.end              = DrainEnd::Deadline;
        while (now() < deadline) {
            ::uhd::rx_metadata_t md;
            const std::size_t    n = recv(md);
            out.samples += n;
            if (md.end_of_burst) {
                out.end = DrainEnd::EndOfBurst;
                break;
            }
            if (n == 0UZ && md.error_code != ::uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
                out.end = DrainEnd::Empty;
                break;
            }
        }
        out.seconds = std::chrono::duration<double>(now() - began).count();
        return out;
    }

    /*| contract: stop the device stream and drain it through drainStopped into the drain's
            buffer. Answers the samples taken. Called by the teardown after it has joined the
            consumer thread, which leaves it the one thread that may call recv.
        why: the device quiesces before the streamer goes.
    */
    DrainResult stopAndDrainStream() {
        DrainResult out;
        try {
            _stream->issue_stream_cmd(::uhd::stream_cmd_t(::uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS));
            if (_recvBuf.empty()) {
                _recvBuf.resize(kDrainSamples);
            }
            if (_recvBuf2.size() < _recvBuf.size()) {
                _recvBuf2.resize(_recvBuf.size());
            }
            out = drainStopped([this](::uhd::rx_metadata_t& md) { return recvInto(_recvBuf.data(), _recvBuf2.data(), _recvBuf.size(), md, kDrainRecvS); }, [] { return std::chrono::steady_clock::now(); }, kDrainLimitS);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[uhd::Source] draining the transport: %s (continuing)\n", e.what());
            out.end = DrainEnd::Failed;
        }
        return out;
    }

    /*| contract: receive up to nSamples of every streaming channel, the first channel's into
            first and the second's into second, and answer the samples each received. second
            is read only where two channels stream.
    */
    std::size_t recvInto(T* first, T* second, std::size_t nSamples, ::uhd::rx_metadata_t& md, double timeoutS) {
        std::array<void*, kMaxChannels> buffs{first, second};
        const std::size_t               n = _stream->recv(::uhd::rx_streamer::buffs_type(buffs.data(), std::min(_channels.size(), kMaxChannels)), nSamples, md, timeoutS);
        if constexpr (std::same_as<T, std::complex<std::int16_t>>) {
            if (_hostShift != 0) {
                shiftLeft({first, n}, _hostShift);
                if (_channels.size() > 1UZ) {
                    shiftLeft({second, n}, _hostShift);
                }
            }
        }
        return n;
    }

    /*| contract: what start() asks libuhd's receive streamer for: host samples of this block's
            sample type, fc32 or sc16, over the wire format given, from the device channels
            given.
        verified-by: controls.uhd-the-streamer-hands-over-the-samples-of-the-form
    */
    static constexpr const char* kHostFormat = std::same_as<T, std::complex<float>> ? "fc32" : "sc16";

    static ::uhd::stream_args_t streamArgsFor(const std::string& wireFormat, const std::vector<std::size_t>& channels) {
        ::uhd::stream_args_t args(kHostFormat, wireFormat);
        args.channels = channels;
        return args;
    }

    /*| contract: the lead from the device time a two-channel start is asked at to the time
            both channels begin.
        why: the command has to reach the device before its time comes, and a late one ends
            the stream with a late-command error rather than starting it.
    */
    static constexpr double kAlignedStartLeadS = 0.1;


    /*| contract: the device time a two-channel start names: kAlignedStartLeadS past the whole
            second a pulse latch sets where one is pending, and past the device time now
            otherwise.
        frame: before a pending latch the device counts from its own power-up, and the edge
            moves the clock to the latched second. A start named after that second waits for
            the edge, and one named on the old count would fall behind it.
        trap: a time source that names a pulse the device never receives leaves the clock on
            its own count, and the start never comes. The receives then time out, and work()
            ends the block on a dead stream.
        verified-by: controls.uhd-a-two-channel-start-is-timed
    */
    static ::uhd::time_spec_t alignedStartTime(std::optional<std::int64_t> latchPendingSec, ::uhd::time_spec_t deviceNow) {
        return (latchPendingSec.has_value() ? ::uhd::time_spec_t(static_cast<time_t>(*latchPendingSec), 0.0) : deviceNow) + ::uhd::time_spec_t(kAlignedStartLeadS);
    }

    /*| contract: ask the device to stream continuously. One channel starts at once. Two
            channels start at the time alignedStartTime names, so the first sample of each
            carries the same stamp. Called with _ctrlMutex held.
        why: a start that names no time reaches each channel's chain at a tick of its own, and
            the two streams then begin on different samples.
        verified-by: uhd.two-channels-align
    */
    void startStreamLocked() {
        ::uhd::stream_cmd_t cmd(::uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
        cmd.stream_now = _channels.size() < 2UZ;
        if (!cmd.stream_now) {
            const bool latchPending = _clockSetPending.load(std::memory_order_acquire) && timeSourceHasPps(_usrp->get_time_source(0));
            cmd.time_spec           = alignedStartTime(latchPending ? std::optional<std::int64_t>(_clockTargetSec.load(std::memory_order_relaxed)) : std::nullopt, _usrp->get_time_now(0));
        }
        _stream->issue_stream_cmd(cmd);
    }

    /*| contract: the rate applier's body, with _ctrlMutex already held and the device live.
            On a device another handle holds, each channel's write is checked first, as
            autoClockRefusal states. Answers why a write was refused, or an empty string.
    */
    std::string applyRateLocked() {
        const double asked = settings.sample_rate.value;
        std::string  refusal;
        applyRateWith([this, asked, &refusal](double hz) {
            RateWrite written = writeRate(*_usrp, Direction::Receive, hz, "uhd::Source", _channels,
                                          [this, asked](std::size_t at, double r) { return _joined ? autoClockRefusalOf(*_usrp, asked, r, Direction::Receive, _channels, at) : std::string{}; });
            refusal = written.refusal;
            return written;
        });
        return refusal;
    }

    /*| contract: the rate applier with the device's rate write passed in as write, which answers
            what the write left on the device. The caller holds _ctrlMutex. The rate the device
            holds afterwards, read back whether or not the write went through, is the rate in
            force, which start() publishes where it differs from the request.
        verified-by: sink.uhd-a-start-configures-the-rate-first
    */
    template <typename WriteRate>
    void applyRateWith(WriteRate&& write) {
        const auto want = rateToWrite(static_cast<double>(settings.sample_rate.value));
        if (!writeNeeded(_rateWrittenHz, want)) {
            return;
        }
        const RateWrite written = write(want);
        if (rateWriteSettled(written)) {
            _rateWrittenHz = want;
        }
        if (written.heldHz > 0.0) {
            _rateActualHz = written.heldHz;
            _rateInForceHz.store(written.heldHz, std::memory_order_release);
            publishSurfaceLocked();
        }
        /*| invariant: the analog filter tracks the rate: UHD coerces a bandwidth to the nearest
                valid value, so this asks for fs itself, clamped into the range the frontend
                states. The lo_offset setting bounded by the rate widens it, as
                offsetBandwidthFor states.
            trap: a manual BANDWIDTH write survives only until the next start, whose rate write
                re-derives it.
        */
        if (filterFollowsRate(written, _bwMinHz, _bwMaxHz)) {
            // Before the first tune, the offsets the settings ask stand for the ones in force.
            if (_loOffsetHz.empty()) {
                for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ) && !settings.lo_offset->empty(); ++i) {
                    _loOffsetHz.push_back(boundedLoOffsetHz(entryFor(settings.lo_offset.value, i), _rateActualHz));
                }
            }
            std::ignore        = applyBandwidthLocked(filterWidthsLocked(_bwAskedHz));
            _filterFollowsRate = true;
        }
        refreshFreqRanges();
    }

    /*| contract: the element gains a per-channel map asks for, each entry of each list bounded
            by the range its element states on the unit truth describes. An entry that holds no number, or that names no element
            of the unit, is kept as it stands: the check refuses it.
        verified-by: controls.uhd-an-element-gain-is-written-through-its-setting
    */
    static gr::property_map boundedElementGains(const DeviceTruth& t, const gr::property_map& asked, std::string_view blockTag) {
        gr::property_map bounded = asked;
        for (auto& [element, value] : bounded) {
            if (std::optional<std::vector<double>> list = numbersIn(value); list.has_value() && gainElementNamed(t, std::string(element), blockTag)) {
                for (double& dB : *list) {
                    dB = boundedGainFor(t, std::string(element), dB, blockTag);
                }
                value = std::move(*list);
            }
        }
        return bounded;
    }

    /*| contract: the overall gains a list asks for, one per listed channel, each bounded by the
            overall range truth states.
    */
    static std::vector<double> boundedGains(const DeviceTruth& t, std::span<const double> asked) {
        std::vector<double> bounded;
        for (const double dB : asked) {
            bounded.push_back(boundedGainFor(t, "", dB, "uhd::Source"));
        }
        return bounded;
    }

    /*| contract: write the overall gains, already bounded, each to its listed channel as
            writeOverallGains does, and answer the refusal, or an empty string. Gains in force
            are not written again, and nothing is written while the automatic loop holds the
            gain path. An element write leaves no overall gain in force, so the same overall
            gain asked after one is written again.
        verified-by: controls.uhd-a-bounded-gain-is-written-back
        verified-by: controls.uhd-an-element-write-leaves-the-overall-gain-to-be-written
    */
    std::string applyGainLocked(std::span<const double> wants) {
        if (wants.empty() || _usrp == nullptr) {
            return {};
        }
        std::vector<double> each;
        for (std::size_t i = 0UZ; i < std::max<std::size_t>(_channels.size(), 1UZ); ++i) {
            each.push_back(entryFor(wants, i));
        }
        if (!agcAnyLocked()) {
            return writeOverallGains(*_usrp, Direction::Receive, _channels, each, _gainsWritten);
        }
        // The loop holds some channels' gain: write the others one by one.
        _gainsWritten.forget();
        for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
            GainsWritten one;
            if (const std::string refusal = agcAtLocked(i) ? std::string{} : writeOverallGains(*_usrp, Direction::Receive, std::span<const std::size_t>(&_channels[i], 1UZ), std::span<const double>(&each[i], 1UZ), one);
                !refusal.empty()) {
                return refusal;
            }
        }
        return {};
    }

    // Whether the automatic loop holds the gain of the channel at place i, or of any. Called with _ctrlMutex held.
    bool agcAtLocked(std::size_t i) const { return i < _agcOn.size() && _agcOn[i]; }
    bool agcAnyLocked() const { return std::ranges::any_of(_agcOn, [](bool on) { return on; }); }

    /*| contract: the overall gains and the element gains the device holds after a gain write,
            as gainsHeldBy reads them, and nothing where the block holds no device, the
            automatic loop holds the gain path or a read throws. The caller holds _ctrlMutex.
        verified-by: controls.uhd-both-gain-settings-are-read-after-a-gain-write
    */
    std::optional<GainsHeld> gainsHeldLocked(const gr::property_map& elements) {
        if (_usrp == nullptr || agcAnyLocked() || _channels.empty()) {
            return std::nullopt;
        }
        return gainsHeldEach(*_usrp, Direction::Receive, _channels, _openTruth, elements);
    }

    /*| contract: write each element gain of a bounded per-channel map to its streaming
            channel, and answer the refusal, or an empty string. Nothing is written to a
            channel whose gain path the automatic loop holds; the release writes the map.
    */
    std::string applyElementGainsLocked(const gr::property_map& elements) {
        if (_usrp == nullptr) {
            return {};
        }
        for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
            if (agcAtLocked(i)) {
                continue;
            }
            if (const std::string refusal = writeElementGains(*_usrp, Direction::Receive, std::span<const std::size_t>(&_channels[i], 1UZ), elementGainsAt(elements, i), _gainsWritten); !refusal.empty()) {
                return refusal;
            }
        }
        return {};
    }

    /*| contract: the element gains of a map as agcReleaseWrites takes them, the entries that
            hold a number.
    */
    static std::vector<std::pair<std::string, double>> elementGainList(const gr::property_map& elements) {
        std::vector<std::pair<std::string, double>> list;
        for (const auto& [element, value] : elements) {
            if (const std::optional<double> dB = capture::detail::numberIn(value)) {
                list.emplace_back(std::string(element), *dB);
            }
        }
        return list;
    }

    /*| contract: write what leaving the automatic mode owes each listed channel whose loop is
            off: the overall gain asked for, where one was, then the element gains the settings
            hold for it, each bounded, as agcReleaseWrites orders them. A write the device
            refuses is a line on standard error. The caller holds _ctrlMutex.
    */
    void applyGainReleaseLocked(std::span<const double> overallDb, const gr::property_map& elements) {
        if (_usrp == nullptr) {
            return; // teardown resets the handle under this mutex
        }
        const std::vector<double> overall = boundedGains(_openTruth, overallDb);
        const gr::property_map    bounded = boundedElementGains(_openTruth, elements, "uhd::Source");
        _gainsWritten.forget(); // an element write moves the overall gain, and a refused write leaves it unknown
        for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
            if (agcAtLocked(i)) {
                continue; // the loop still holds this channel
            }
            const double first = overall.empty() ? 0.0 : entryFor(overall, i);
            for (const auto& [element, dB] : agcReleaseWrites(first, elementGainList(elementGainsAt(bounded, i)), _openTruth.gains)) {
                if (element.empty() && overall.empty()) {
                    continue;
                }
                try {
                    if (element.empty()) {
                        _usrp->set_rx_gain(first, _channels[i]);
                    } else {
                        _usrp->set_rx_gain(dB, element, _channels[i]);
                    }
                } catch (const std::exception& e) {
                    std::fprintf(stderr, "[uhd::Source] set_rx_gain(%s, %.1f) failed: %s (continuing)\n", element.c_str(), dB, e.what());
                }
            }
        }
    }

    /*| contract: put each listed channel's automatic gain control into the mode its entry asks
            for, and answer the refusal, or an empty string. A frontend that carries no
            automatic gain control refuses the mode on; off writes nothing there.
        why: the open reads from the frontend's property tree whether it carries an AGC. UHD
            takes the write on a model without one and changes nothing.
        measured: a B205mini carries one and lifts a -72 dBFS signal to -16 dBFS with zero
            commanded. An N210 with a WBX carries none: on UHD 4.9.0.1 the call returns there
            and the gain does not move.
        verified-by: uhd.agc
    */
    std::string applyAgcLocked(const std::vector<bool>& modes) {
        if (_usrp == nullptr || modes.empty()) {
            return {}; // teardown resets the handle under this mutex
        }
        std::vector<bool> each;
        for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
            each.push_back(flagFor(modes, i));
        }
        const bool any = std::ranges::any_of(each, [](bool on) { return on; });
        if (!_agcSupported) {
            _agcOn.assign(_channels.size(), false);
            return any ? text::notSupported() : std::string{};
        }
        if (_agcWritten == each) {
            return {};
        }
        try {
            for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                _usrp->set_rx_agc(each[i], _channels[i]);
            }
            _agcOn      = each;
            _agcWritten = each;
            if (any) {
                // The loop owns the gain path and moves it, so nothing the block wrote
                // before is still in force.
                _gainsWritten.forget();
            }
        } catch (const std::exception& e) {
            return text::callFailed("set_rx_agc", e.what());
        }
        return {};
    }

    /*| contract: write the analog filter width each listed channel's entry asks for, inside
            the range the unit states, and answer the refusal, or an empty string. A channel
            whose entry is zero follows the rate and its LO offset, as the start sets it; one
            above zero stops following. A fixed filter refuses a width. The caller holds
            _ctrlMutex with the device live.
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
            return {}; // a fixed filter: every entry is zero, which follows the rate
        }
        _bwAskedHz.assign(asked.begin(), asked.end());
        std::ignore = applyBandwidthLocked(filterWidthsLocked(_bwAskedHz));
        if (std::ranges::any_of(_bwEachHz, [](double hz) { return !(hz > 0.0); })) {
            return text::callFailed("set_rx_bandwidth");
        }
        refreshFreqRanges(); // the coverage moves with the filter
        return {};
    }

    /*| contract: write the automatic DC offset and IQ balance corrections asked for, each where
            writeDc or writeIq says and the frontend carries its enable, each listed channel's
            entry to that channel. It answers the refusal, or an empty string. A frontend without the enable
            is written nothing.
        frame: a model without the enable takes the write, logs a warning and changes nothing.
        verified-by: uhd.correction-defaults
    */
    std::string applyCorrectionsLocked(const std::vector<bool>& dc, const std::vector<bool>& iq, bool writeDc, bool writeIq) {
        if (_usrp == nullptr) {
            return {};
        }
        try {
            for (std::size_t i = 0UZ; i < _channels.size(); ++i) {
                if (writeDc && _openTruth.hasDcOffsetCorr && !dc.empty()) {
                    _usrp->set_rx_dc_offset(flagFor(dc, i), _channels[i]);
                }
                if (writeIq && _openTruth.hasIqBalanceCorr && !iq.empty()) {
                    _usrp->set_rx_iq_balance(flagFor(iq, i), _channels[i]);
                }
            }
        } catch (const std::exception& e) {
            return text::callFailed("set_rx_dc_offset or set_rx_iq_balance", e.what());
        }
        return {};
    }

    /*| contract: the antenna applier, from the names given, placed on the streaming channels by
            antennaPerChannel. A name outside the list the unit states is refused before any
            device call, in the words antennaRefusal gives. The first channel's connector, once
            the device takes it, becomes the one in force on the surface. It answers the refusal,
            by the list or by the device, or an empty string: the names written, the names in
            force or no names. The caller holds _ctrlMutex.
        verified-by: controls.uhd-each-channel-takes-its-own-antenna, for the refusal ahead of a device call
        verified-by: uhd.antenna, for the surface's default following a landed write
        verified-by: uhd.two-channels-follow-their-antennas
    */
    std::string applyAntennasLocked(const std::vector<std::string>& names) {
        if (names.empty()) {
            return {};
        }
        const auto wants = antennaPerChannel(names, _channels.size());
        for (const std::string& want : wants) {
            if (want.empty()) {
                continue;
            }
            if (const auto refusal = antennaRefusal(_openTruth.antennas, want); refusal.has_value()) {
                return *refusal;
            }
        }
        if (_usrp == nullptr || !writeNeeded(_antennaWritten, wants)) {
            return {};
        }
        try {
            for (std::size_t i = 0UZ; i < wants.size(); ++i) {
                if (!wants[i].empty()) {
                    _usrp->set_rx_antenna(wants[i], _channels[i]);
                }
            }
            _antennaWritten = wants;
            if (!wants.front().empty()) {
                _openTruth.antenna = wants.front();
            }
            publishSurfaceLocked();
        } catch (const std::exception& e) {
            return text::callFailed("set_rx_antenna", e.what());
        }
        return {};
    }

    /*| contract: refuse what no unit takes and, once an open has probed this block's unit, what
            that unit does not take: a gain or an element gain that is not a finite number, an
            element the unit does not name, a frequency_correction that is not finite or past
            1000 ppm, a negative or non-finite bandwidth, a non-finite lo_offset, a channel list
            of none or more than two or one that lists a channel twice, a gains or input list
            that holds entries but not one per listed channel, a wire format the family does
            not name, and what frontendListsRefusal() refuses. Against the unit read it refuses
            an element the unit does not name, a connector it does not list, a frequency the
            coverage at the rate in force does not reach under the LO offset, a width outside
            the filter range it states or any width on a fixed filter, an automatic gain mode
            on a frontend without one, and what stoppedOnlyRefusal() refuses, each only where
            the batch changes that value from _heldSettings; the start tests every value it holds. The
            unit is the last one an open read, kept past a stop; before the first read and
            under a device_parameter other than the one it was read under no unit's domain is
            tested, and any value of the right type is taken.
        why: a check reads the settings after the batch, and a value set before the read, or
            for another unit, would otherwise refuse every later batch on any key.
        frame: the probed domain is the block's, read under _probedMutex, which no device call
            holds, so the check never waits on a tune.
        verified-by: controls.uhd-the-check-refuses-what-the-unit-does-not-take,
            controls.uhd-a-held-value-is-tested-only-where-a-call-changes-it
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
        if (const auto refusal = channelsRefusal(s.channels.value, false, "out2"); refusal.has_value()) {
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
        if (const auto refusal = perChannelRefusal(s.input->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.input, *refusal);
        }
        if (const auto refusal = perChannelRefusal(s.gain_mode->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.gain_mode, *refusal);
        }
        std::lock_guard lock(_probedMutex);
        const bool read = _probed.probed && _probed.deviceParameter == s.device_parameter.value;
        if (const auto refusal = frontendListsRefusal(s, read); refusal.has_value()) {
            return refusal;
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
        for (const std::string& name : s.input.value != _heldSettings.input.value ? s.input.value : std::vector<std::string>{}) {
            if (const auto refusal = antennaRefusal(t.antennas, name); refusal.has_value()) {
                return gr::Refused(s.input, *refusal);
            }
        }
        if (s.gain_mode.value != _heldSettings.gain_mode.value && std::ranges::any_of(s.gain_mode.value, [](bool on) { return on; }) && !t.hasAgc) {
            return gr::Refused(s.gain_mode, text::notSupported());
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

    /*| contract: refuse a list of frequency, lo_offset, bandwidth or either correction that does
            not fit: on a read unit that holds one for the direction, a list the batch changes
            from _heldSettings that directionListRefusal() refuses; on any other unit, and before a
            read, one perChannelRefusal() refuses. The caller holds _probedMutex.
        why: a list set for two channels before the read stays held until a batch changes
            it, and the start refuses one whose entries differ.
        verified-by: controls.uhd-a-b2xx-holds-one-filter-and-correction-for-the-direction,
            controls.uhd-a-b2xx-holds-one-lo-for-the-direction,
            controls.uhd-a-per-channel-list-holds-one-entry-per-channel
    */
    std::optional<gr::Refused> frontendListsRefusal(const Settings& s, bool read) const {
        if (read && holdsOneFrontendPerDirection(_probed.truth)) {
            const auto changed = [](const auto& asked, const auto& held) { return asked.value != held.value; };
            if (const auto refusal = changed(s.frequency, _heldSettings.frequency) ? directionListRefusal(s.frequency.value, _probed.truth) : std::nullopt; refusal.has_value()) {
                return gr::Refused(s.frequency, *refusal);
            }
            if (const auto refusal = changed(s.lo_offset, _heldSettings.lo_offset) ? directionListRefusal(s.lo_offset.value, _probed.truth) : std::nullopt; refusal.has_value()) {
                return gr::Refused(s.lo_offset, *refusal);
            }
            if (const auto refusal = changed(s.bandwidth, _heldSettings.bandwidth) ? directionListRefusal(s.bandwidth.value, _probed.truth) : std::nullopt; refusal.has_value()) {
                return gr::Refused(s.bandwidth, *refusal);
            }
            if (const auto refusal = changed(s.dc_offset_correction, _heldSettings.dc_offset_correction) ? directionListRefusal(s.dc_offset_correction.value, _probed.truth) : std::nullopt; refusal.has_value()) {
                return gr::Refused(s.dc_offset_correction, *refusal);
            }
            if (const auto refusal = changed(s.iq_balance_correction, _heldSettings.iq_balance_correction) ? directionListRefusal(s.iq_balance_correction.value, _probed.truth) : std::nullopt; refusal.has_value()) {
                return gr::Refused(s.iq_balance_correction, *refusal);
            }
            return std::nullopt;
        }
        if (const auto refusal = perChannelRefusal(s.frequency->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.frequency, *refusal);
        }
        if (const auto refusal = perChannelRefusal(s.lo_offset->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.lo_offset, *refusal);
        }
        if (const auto refusal = perChannelRefusal(s.bandwidth->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.bandwidth, *refusal);
        }
        if (const auto refusal = perChannelRefusal(s.dc_offset_correction->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.dc_offset_correction, *refusal);
        }
        if (const auto refusal = perChannelRefusal(s.iq_balance_correction->size(), s.channels->size()); refusal.has_value()) {
            return gr::Refused(s.iq_balance_correction, *refusal);
        }
        return std::nullopt;
    }

    /*| contract: refuse what no USRP takes, whatever unit the block opens: a frequency that is
            not a finite number and a time-tag interval outside 0 to description::kTimeTagCeilingS.
        verified-by: controls.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
    */
    static std::optional<gr::Refused> widestRefusal(const Settings& s) {
        if (std::ranges::any_of(s.frequency.value, [](double hz) { return !std::isfinite(hz); })) {
            return gr::Refused(s.frequency, text::kNotFinite);
        }
        if (const double interval = s.time_tag_interval.value; !(interval >= 0.0 && interval <= description::kTimeTagCeilingS)) {
            return gr::Refused(s.time_tag_interval, text::outOfRange(interval, 0.0, description::kTimeTagCeilingS, "s"));
        }
        return std::nullopt;
    }

    // The widest correction the check takes, in ppm either way: no reference a USRP carries is
    // off by more.
    static constexpr double kMaxCorrectionPpm = 1000.0;

    // ---- consumer thread: settings hook + recv + hold-and-retry publish --------------

    /*| contract: where in a block of nSamples the frequency tag of one tune goes: the offset
            of the first sample stamped at or after the clock reading the tune carries, zero
            where the tune carries no reading or the block no stamp, and nothing where every
            sample of the block was taken before the reading. A reading more than
            kTuneTagLimitS past the block's first stamp belongs to a device clock that moved
            under the tune, and the tag goes on the first sample.
        verified-by: controls.uhd-a-retune-tag-lands-on-the-first-sample-it-reached
    */
    static constexpr double kTuneTagLimitS = 2.0;
    static std::optional<std::size_t> tuneTagOffset(std::optional<::uhd::time_spec_t> after, std::optional<::uhd::time_spec_t> first, double rateHz, std::size_t nSamples) {
        if (!after.has_value() || !first.has_value() || !(rateHz > 0.0)) {
            return 0UZ;
        }
        const double aheadS = (*after - *first).get_real_secs();
        if (!(aheadS > 0.0) || aheadS > kTuneTagLimitS) {
            return 0UZ;
        }
        const double at = std::ceil(aheadS * rateHz - 1e-6); // a millionth of a sample absorbs the rounding of two stamps
        if (at >= static_cast<double>(nSamples)) {
            return std::nullopt;
        }
        return static_cast<std::size_t>(at);
    }

    /*| contract: publish one receive from the reservation it landed in: the tags its first
            sample carries, a frequency tag at each offset given, in order, and then the
            nSamples received. An offset behind the one before it goes on that one's sample.
            firstNs returns the time of the first sample and runs only where a timing tag
            needs it. The edge takes the samples when the span is released, and the caller
            moves the graph's progress counter after that.
    */
    template <typename Reservation, typename Second, typename FirstNs>
    void publishReceived(Reservation& span, Second& second, std::size_t nSamples, FirstNs&& firstNs, std::span<const FrequencyTag> tags) {
        _secondTagHz = _secondFrequencyInForceHz.load(std::memory_order_acquire);
        publishBlockHeadTags(*this, firstNs);
        std::size_t at = 0UZ;
        for (const FrequencyTag& tag : tags) {
            at           = std::max(at, tag.offset);
            _secondTagHz = tag.secondHz;
            auto tagMap  = out.makeTagMap();
            gr::tag::put(tagMap, gr::tag::FREQUENCY, tag.hz);
            publishOutputTag(*this, std::move(tagMap), at);
        }
        if (_secondPublished) {
            second.publish(nSamples);
        }
        span.publish(nSamples);
    }

    /*| contract: publish on out2 each tag the shared helpers publish on out, at the same
            offset, while a second channel streams to a reader there. Both writers advance by
            the same count on every receive, so the offset names the same sample on each. A
            tag carrying gr:frequency carries the second channel's frequency there.
        verified-by: controls.uhd-out2-states-the-second-channels-frequency
    */
    template <typename TagMap>
    void publishFurtherOutputTag(const TagMap& tagMap, std::size_t offset) {
        if (_secondPublished) {
            TagMap second(tagMap);
            if (std::isfinite(_secondTagHz) && second.contains(std::pmr::string(gr::tag::FREQUENCY.key()))) {
                gr::tag::put(second, gr::tag::FREQUENCY, _secondTagHz);
            }
            out2.publishTag(std::move(second), offset);
        }
    }

    /*| contract: the readings and the sensor sweeps are due once each kReadingsPeriod: the
            consumer thread publishes the stream's readings and asks the sensor thread for a
            brief sweep, and for a whole sweep every kWholeSweepEvery of them. It waits on
            nothing.
        verified-by: controls.uhd-states-its-readings-as-status
    */
    static constexpr std::chrono::milliseconds kReadingsPeriod{1000};
    static constexpr std::uint64_t             kWholeSweepEvery = 10U;

    void readingsDue(std::chrono::steady_clock::time_point& due, std::uint64_t& sweepsMade) {
        const auto now = std::chrono::steady_clock::now();
        if (now < due) {
            return;
        }
        due = now + kReadingsPeriod;
        publishReadings();
        _sensorCache.request(++sweepsMade % kWholeSweepEvery == 0U ? SensorSweep::Full : SensorSweep::Brief);
    }

    void consumerLoop() {
        const std::size_t frame = _stream->get_max_num_samps();
        _recvBuf.resize(std::max(kDrainSamples, frame));
        _recvBuf2.resize(_channels.size() > 1UZ ? _recvBuf.size() : 0UZ);
        _secondPublished            = _channels.size() > 1UZ && out2.isConnected();
        auto&             writer    = out.streamWriter();
        auto&             writer2   = out2.streamWriter();
        // Both writers take every receive, so the room is the smaller of the two.
        const auto        roomNow   = [&] { return _secondPublished ? std::min(writer.available(), writer2.available()) : writer.available(); };
        // And the shorter of the two edges bounds a receive.
        const auto        edgeNow   = [&] { return _secondPublished ? std::min(writer.buffer().size(), writer2.buffer().size()) : writer.buffer().size(); };
        const auto        keepGoing = [this] { return gr::lifecycle::isActive(this->state()) && !_consumer.stopRequested(); };
        std::uint64_t    gapsSeen            = 0;
        int              consecutiveTimeouts = 0;
        std::vector<int> seenErrors; // one line per error kind per stream
        double             expectedRate        = 0.0;
        ::uhd::time_spec_t expectedAt;
        double             secondsPerSample    = 0.0; // at expectedRate
        bool               haveExpected        = false;
        std::uint64_t delivered           = 0;
        bool          shortfallSaid       = false;
        std::uint64_t shortfallCheckAt    = 0; // the delivered count at which the clock is next read
        const auto    streamStart         = std::chrono::steady_clock::now();
        std::uint64_t tunesTaken          = 0;
        std::vector<TuneResult>                      tunesOpen;
        std::vector<FrequencyTag>                   frequencyTags;
        auto          readingsAt          = std::chrono::steady_clock::now() + kReadingsPeriod;
        std::uint64_t sweepsMade          = 0;

        bool published = false; // the pass before released a reservation holding samples
        /*| frame: an overflow report counts as after a wait while the receives since the wait
                have taken no more than twice what the transport's frames hold of one channel
                and one receive more. A transport of unknown depth counts the receive after
                the wait and the one after it.
            why: the device buffers samples of its own beyond the host's frames, and UHD
                states no figure for them. Twice the frames held the report in three runs on
                one B205mini at 61.44 MS/s.
            measured: B205mini, 61.44 MS/s, num_recv_frames=301 of 4086 samples (1229886), a 1 s
                stall: the report came 708547 to 1247899 samples after the last wait in three
                runs.
        */
        const std::uint64_t afterWaitWindow = 2U * recvDepth().framesHeldSamples();
        bool                afterWait       = false;
        std::uint64_t       sinceWait       = 0;
        const auto waitForRoom = [&](std::size_t seen, std::size_t edgeSamples) {
            const auto t0 = std::chrono::steady_clock::now();
            awaitProgress(*this, seen, edgeSamples);
            const auto ns = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count());
            _edgeWaits.fetch_add(1, std::memory_order_relaxed);
            _edgeWaitNs.fetch_add(ns, std::memory_order_relaxed);
            if (ns > _edgeWaitMaxNs.load(std::memory_order_relaxed)) {
                _edgeWaitMaxNs.store(ns, std::memory_order_relaxed);
            }
            afterWait = true;
            sinceWait = 0;
            return std::chrono::nanoseconds(ns);
        };

        /*| contract: a receive asks for whole frames while the reader takes samples. Once the
                room under one frame has stood unchanged for roomWaitBound, receives ask for the
                room there is, up to the end of the frame, until a whole frame fits again.
            why: a reader that waits for the whole edge gets nothing where whole frames leave the
                last part of it empty, and an edge shorter than a frame holds none. Either way
                the stream would stand still with no message.
            frame: libuhd hands the rest of a frame to the next receive, stamped at that
                receive's first sample. intoFrame counts the samples of the frame already taken,
                and the next receive of whole frames asks for that many less, which ends it on a
                frame boundary. A receive that falls short of its request ended with its packet.
            verified-by: controls.uhd-a-reader-of-the-whole-edge-gets-it
        */
        bool                     fillRoom  = false;
        std::size_t              intoFrame = 0UZ;
        std::chrono::nanoseconds stoodFor{0};

        while (!_consumer.stopFlag.load(std::memory_order_acquire)) {
            /*| invariant: a writer span hands its samples to the edge when it is released at
                    the end of the pass, not when publish() is called on it. The graph's
                    progress counter moves here, after the release, so a reader it wakes finds
                    the samples.
            */
            if (published) {
                published = false;
                this->progress->incrementAndGet();
                this->progress->notify_all();
            }
            applyChangedSettingsAndReadings(*this); // applySettings() -> UHD control calls run on this thread
            readingsDue(readingsAt, sweepsMade);

            /*| frame: a receive lands in a reservation on the output edge, and the samples
                    it returns are published from there. While the block is not running, as
                    between the start and the scheduler's first call, a receive lands in the
                    drain's buffer instead and is not published, which keeps the transport
                    drained.
            */
            const bool        publishing = keepGoing();
            const std::size_t room       = publishing ? roomNow() : _recvBuf.size();
            const std::size_t edge       = publishing ? edgeNow() : 2UZ * room;
            const std::size_t whole      = recvRequest(room, edge, frame, rateInForce());
            fillRoom                     = fillRoom && whole == 0UZ;
            const std::size_t request    = fillRoom ? std::min(room, frame - intoFrame) : whole > 0UZ ? whole - intoFrame : 0UZ;
            if (request == 0UZ) {
                const std::size_t seen   = this->progress->value();
                const std::size_t before = publishing ? roomNow() : 0UZ;
                if (!publishing || before < frame) {
                    const std::chrono::nanoseconds waited = waitForRoom(seen, edge);
                    const bool                     stood  = publishing && before > 0UZ && roomNow() == before;
                    stoodFor                              = stood ? stoodFor + waited : std::chrono::nanoseconds{0};
                    fillRoom                              = fillRoom || (stood && stoodFor >= roomWaitBound(edge, streamRateHz(*this)));
                }
                continue;
            }
            stoodFor = std::chrono::nanoseconds{0};
            auto span  = writer.template tryReserve<gr::SpanReleasePolicy::ProcessNone>(publishing ? request : 0UZ);
            auto span2 = writer2.template tryReserve<gr::SpanReleasePolicy::ProcessNone>(publishing && _secondPublished ? request : 0UZ);
            if (publishing && (span.empty() || (_secondPublished && span2.empty()))) {
                waitForRoom(this->progress->value(), edge);
                continue;
            }

            ::uhd::rx_metadata_t md;
            std::size_t        nSamples = 0;
            try {
                if (_channels.size() > 1UZ && !_secondPublished && _recvBuf2.size() < request) {
                    _recvBuf2.resize(request); // the second channel's samples, with no reader on out2
                }
                nSamples = recvInto(publishing ? span.data() : _recvBuf.data(), publishing && _secondPublished ? span2.data() : _recvBuf2.data(), request, md, kRecvTimeoutS);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "[uhd::Source] recv: %s\n", e.what());
                _streamDead.store(true, std::memory_order_release);
                return;
            }

            intoFrame = nSamples == request ? (intoFrame + nSamples) % frame : 0UZ;

            const bool overflowAfterWait = afterWait;
            if (afterWait) {
                sinceWait += nSamples;
                afterWait = sinceWait <= afterWaitWindow + request;
            }
            if (md.error_code == ::uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
                /*| frame: UHD marks both a buffer that ran over and a packet that never
                        arrived as an overflow, and tells them apart with out_of_sequence.
                        A host that stopped draining causes the first; the link between the
                        radio and the host causes the second.
                */
                if (md.out_of_sequence) {
                    _seqErrors.fetch_add(1, std::memory_order_relaxed);
                } else {
                    _overflows.fetch_add(1, std::memory_order_relaxed);
                    if (overflowAfterWait) {
                        _overflowsAfterWait.fetch_add(1, std::memory_order_relaxed);
                    }
                }
                _lastGapCause.store(overflowCause(md.out_of_sequence, _retunesOpen.load(std::memory_order_acquire) > 0), std::memory_order_relaxed);
            } else if (md.error_code != ::uhd::rx_metadata_t::ERROR_CODE_NONE && md.error_code != ::uhd::rx_metadata_t::ERROR_CODE_TIMEOUT
                       && firstSightOf(seenErrors, static_cast<int>(md.error_code))) {
                // The vendor's own name for the arm, once per kind per stream.
                std::fprintf(stderr, "[uhd::Source] recv: %s (said once per error kind per stream)\n", md.strerror().c_str());
            }
            /*| invariant: every receive that delivered nothing counts against one deadline,
                    whichever arm it took. A device stuck on a bad packet, a failed alignment
                    or a broken chain delivers nothing just as a timeout does.
            */
            consecutiveTimeouts = livenessAfterReceive(consecutiveTimeouts, nSamples);
            if (consecutiveTimeouts >= kDeadReceives) {
                _streamDead.store(true, std::memory_order_release);
                return;
            }
            if (nSamples == 0) {
                continue;
            }

            /*| invariant: the stamps are measured at the rate in force, and no block is
                    measured against an expectation formed before a device-clock set moved the
                    clock the stamps come from.
            */
            const bool                   clockPending = _clockSetPending.load(std::memory_order_acquire);
            std::uint64_t                shedHere     = 0;
            std::optional<std::uint64_t> markerCount;
            if (const double rateNow = rateInForce(); md.has_time_spec && rateNow > 0.0) {
                shedHere    = shedForBlock(haveExpected, clockPending, rateNow, expectedRate, expectedAt, md.time_spec);
                markerCount = markerCountFor(true, haveExpected, clockPending, rateNow, expectedRate, shedHere);
                if (shedHere != 0UL) {
                    _dropped.fetch_add(shedHere, std::memory_order_relaxed);
                }
                if (rateNow != expectedRate) {
                    secondsPerSample = 1.0 / rateNow;
                }
                expectedAt   = md.time_spec + ::uhd::time_spec_t(static_cast<double>(nSamples) * secondsPerSample);
                expectedRate = rateNow;
                haveExpected = true;
            }
            if (clockPending && md.has_time_spec) {
                settleDeviceClock(md.time_spec.get_full_secs());
            }

            /*| frame: one marker on the first delivered block after any gap, naming the latest
                    cause: a buffer that ran over, a packet the link lost, or a shed the stamps
                    measure that neither counted. An overflow report carries no samples, so two gaps before
                    one delivered block share its marker.
            */
            const auto gaps    = _overflows.load(std::memory_order_relaxed) + _seqErrors.load(std::memory_order_relaxed);
            const bool gapHere = gaps != gapsSeen || shedHere != 0UL;
            if (const auto cause = gapMarkerFor(gaps != gapsSeen, _lastGapCause.load(std::memory_order_relaxed), shedHere, _retunesOpen.load(std::memory_order_acquire) > 0)) {
                emitOverflowTag(*this, gapCauseName(*cause), markerCount);
            }
            gapsSeen = gaps;

            /*| frame: what the host actually took, against the rate the radio is running.
                    No header states what a link carries, and a ladder entry the host cannot
                    keep up with otherwise says nothing at all: it just delivers less. One
                    line, once per stream, after a window long enough that a slow start does
                    not decide it. The clock is read where shortfallNextCheck says, and at
                    the first block after a gap.
            */
            delivered += nSamples;
            if (!shortfallSaid && (delivered >= shortfallCheckAt || gapHere)) {
                const double elapsed   = std::chrono::duration<double>(std::chrono::steady_clock::now() - streamStart).count();
                const double rateNowHz = rateInForce();
                if (elapsed >= kShortfallWindowS) {
                    shortfallSaid = true;
                    if (const auto shortfall = deliveryShortfall(delivered, elapsed, rateNowHz); shortfall.value_or(0.0) > kShortfallFraction) {
                        std::fprintf(stderr, "[uhd::Source] %.1f percent of %.0f S/s did not arrive over the first %.0f s; this host and link do not carry that rate\n", 100.0 * *shortfall, rateNowHz,
                                     elapsed);
                    }
                } else {
                    shortfallCheckAt = shortfallNextCheck(delivered, elapsed, rateNowHz);
                }
            }

            const double rateHz = rateInForce();

            /*| frame: each tune the control thread finished puts its frequency tag on the
                    first sample it reached, which may fall inside this block or in a later
                    one. The control thread publishes the frequency of the newest request
                    alone, so an older tune finishing late does not put its frequency back.
            */
            if (const std::uint64_t posted = _tuneResultsPosted.load(std::memory_order_acquire); posted != tunesTaken) {
                tunesTaken = posted;
                std::lock_guard tunes(_tuneMutex);
                std::ranges::move(_tuneResults, std::back_inserter(tunesOpen));
                _tuneResults.clear();
            }
            frequencyTags.clear();
            while (!tunesOpen.empty()) {
                const TuneResult& tune = tunesOpen.front();
                const auto        at   = tuneTagOffset(tune.after, md.has_time_spec ? std::optional<::uhd::time_spec_t>(md.time_spec) : std::nullopt, rateHz, nSamples);
                if (!at.has_value()) {
                    break;
                }
                frequencyTags.push_back({.offset = *at, .hz = tune.heldHz, .secondHz = tune.heldSecondHz});
                _retunesOpen.fetch_sub(1, std::memory_order_acq_rel);
                tunesOpen.erase(tunesOpen.begin());
            }
            if (publishing && keepGoing()) {
                /*| frame: the device stamps every packet with the tick its first sample was
                        taken at, so that stamp is the tag wherever the block carries one: with
                        the toggle on it stands, carrying the device's own epoch, and with the
                        toggle off it is carried into the host's epoch by the offset measured at
                        start. Either way the tag names the sample rather than the delivery, and
                        the transport's backlog — 300 ms of it on an N210 that absorbed a stall
                        — is not in it.
                    trap: a block with no stamp falls back to the clock read after recv()
                        returned, less the block's own duration. That reading is late by whatever
                        the transport held beyond this block, which no reading here can see.
                */
                const auto firstNs = [this, &md, nSamples, rateHz] {
                    std::optional<std::int64_t> stampNs;
                    if (md.has_time_spec) {
                        const bool deviceEpoch = _deviceTime.load(std::memory_order_acquire) && _deviceClockSet.load(std::memory_order_acquire);
                        stampNs = deviceStampNs(md.time_spec.to_ticks(1'000'000'000.0), deviceEpoch, _deviceToHostNs.load(std::memory_order_relaxed));
                    }
                    return blockTagNs(stampNs, wallClockNs, nSamples, rateHz);
                };
                publishReceived(span, span2, nSamples, firstNs, frequencyTags);
                published = true;
            }
        }
    }
};

template <capture::SourceSample T>
std::string Source<T>::closedRadio() {
    return description::render(descriptionFor(ProbedDomain{}));
}

} // namespace capture::uhd

