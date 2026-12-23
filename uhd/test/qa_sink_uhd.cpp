/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
/*| role: the USRP sink block's decisions a radio is not needed for: the transmit connector, the
        transmit filter, the queue in front of the streamer and the device listing. No device is
        opened.
    why: every one of these is a pure function, a ring the case builds itself or an address the
        case spells, so the rule it pins is checked here rather than on the bench.
*/
#include <capture/common/Properties.hpp>
#include <capture/common/Sink.hpp>
#include <capture/uhd/Sink.hpp>
#include <capture/uhd/Source.hpp>

#include <gnuradio-4.0/Graph.hpp>

#include "support/Cases.hpp"
#include "support/Labels.hpp"
#include "support/Losses.hpp"
#include "support/PublishOrder.hpp"
#include "support/Built.hpp"
#include "support/Description.hpp"
#include "support/ScheduledGraph.hpp"
#include "support/Surface.hpp"

#include "B205miniUnit.hpp"
#include "B210Truth.hpp"
#include "PlaceholderHandle.hpp"
#include "UnparsedAddress.hpp"

#include <uhd/property_tree.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/sensors.hpp>
#include <uhd/types/time_spec.hpp>
#include <uhd/version.hpp>
#include <uhd/usrp/mboard_eeprom.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <expected>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

namespace {

/*| role: a stand-in for the part of a USRP the reference wait and the sensor sweep read: the
        clock and time selections, the motherboard's sensors and each frontend's, the reference
        lock's reads counted. No device is opened.
*/
struct SensorStandIn {
    std::string                                  clockSource = "internal";
    bool                                         clockThrows = false;
    int                                          lockAfter   = 0; // ref_locked reads true from this read on, and never where negative
    int                                          refReads    = 0;
    std::vector<std::string>                     mboard{"ref_locked", "gps_time"};
    std::vector<std::string>                     rx{"lo_locked", "rssi"};
    std::vector<std::string>                     tx{"lo_locked"};
    int                                          slowRecordMs = 8; // a GPSDO's serial record, slower than a poll affords

    std::string get_clock_source(std::size_t) const {
        if (clockThrows) {
            throw std::runtime_error("no clock source");
        }
        return clockSource;
    }
    std::string                                  timeSource = "none";
    std::string                  get_time_source(std::size_t) const { return timeSource; }
    ::uhd::time_spec_t           get_time_last_pps(std::size_t) const { return ::uhd::time_spec_t(12.5); }
    std::vector<std::string>     get_mboard_sensor_names(std::size_t) const { return mboard; }
    std::vector<std::string>     get_rx_sensor_names(std::size_t) const { return rx; }
    std::vector<std::string>     get_tx_sensor_names(std::size_t) const { return tx; }
    ::uhd::sensor_value_t        get_mboard_sensor(const std::string& name, std::size_t) {
        if (name == "ref_locked") {
            ++refReads;
            return {"Ref", lockAfter >= 0 && refReads > lockAfter, "locked", "unlocked"};
        }
        if (name == "mimo_locked") {
            return {"MIMO", false, "locked", "unlocked"};
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(slowRecordMs));
        return {"GPS epoch", std::string("1790000000"), "seconds"};
    }
    ::uhd::sensor_value_t get_rx_sensor(const std::string& name, std::size_t) const {
        return name == "rssi" ? ::uhd::sensor_value_t{"RSSI", -40.0, "dB"} : ::uhd::sensor_value_t{"LO", true, "locked", "unlocked"};
    }
    ::uhd::sensor_value_t get_tx_sensor(const std::string&, std::size_t) const {
        return {"LO", false, "locked", "unlocked"};
    }
};

/*| role: the sensor stand-in with a device whose property tree the EEPROM read reaches: empty
        until a case creates the EEPROM node. refuse makes the enumeration throw.
*/
struct EepromStandIn : SensorStandIn {
    struct Device {
        ::uhd::property_tree::sptr tree = ::uhd::property_tree::make();
        ::uhd::property_tree::sptr get_tree() const { return tree; }
    };
    std::shared_ptr<Device>  device = std::make_shared<Device>();
    bool                     refuse = false;
    std::shared_ptr<Device>  get_device() const { return device; }
    std::vector<std::string> get_mboard_sensor_names(std::size_t i) const {
        if (refuse) {
            throw std::runtime_error("enumeration refused");
        }
        return SensorStandIn::get_mboard_sensor_names(i);
    }
};

/*| role: a stand-in for a transmit streamer's asynchronous channel: the messages it hands out,
        one per read, in order, and nothing once they are spent. No device is opened.
*/
struct AsyncChannelStandIn {
    std::vector<::uhd::async_metadata_t::event_code_t> codes;
    std::size_t                                        next = 0;

    bool recv_async_msg(::uhd::async_metadata_t& md, double) {
        if (next >= codes.size()) {
            return false;
        }
        md.event_code = codes[next++];
        return true;
    }
};

/*| role: a stand-in for a transmit streamer: a send places what it is handed, or nothing where
        placeNothing is raised, and counts the ends of burst it placed; the asynchronous channel
        hands out nothing. No device is opened.
*/
struct StreamStandIn : ::uhd::tx_streamer {
    std::atomic<bool> placeNothing{false};
    std::atomic<int>  endsPlaced{0};

    std::size_t get_num_channels() const override { return 1UZ; }
    std::size_t get_max_num_samps() const override { return 363UZ; }
    std::size_t send(const buffs_type&, const std::size_t nsamps, const ::uhd::tx_metadata_t& md, const double) override {
        if (placeNothing.load()) {
            return 0UZ;
        }
        if (md.end_of_burst) {
            endsPlaced.fetch_add(1);
        }
        return nsamps;
    }
    bool recv_async_msg(::uhd::async_metadata_t&, double) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return false;
    }
    void post_output_action(const std::shared_ptr<::uhd::rfnoc::action_info>&, const std::size_t) override {}
#if UHD_VERSION >= 4110000
    /*| frame: a transmit streamer under UHD 4.11 has a pure virtual get_stream_info(), which
            an earlier UHD does not declare. Each stand-in here answers it with no keys.
    */
    ::uhd::device_addr_t get_stream_info(const std::size_t) const override { return {}; }
#endif
};


/*| role: a stand-in for a transmit streamer that keeps the size of each send and the samples
        it placed, and asks the drain to stop once it holds total samples. No device is opened.
*/
struct RecordingStream : ::uhd::tx_streamer {
    capture::uhd::Sink&              sink;
    std::size_t                      total;
    std::vector<std::size_t>         sendSizes;
    std::vector<std::complex<float>> placed;

    RecordingStream(capture::uhd::Sink& s, std::size_t n) : sink(s), total(n) {}
    std::size_t get_num_channels() const override { return 1UZ; }
    std::size_t get_max_num_samps() const override { return 363UZ; }
    std::size_t send(const buffs_type& buffs, const std::size_t nsamps, const ::uhd::tx_metadata_t& md, const double) override {
        if (md.end_of_burst || nsamps == 0UZ) {
            return nsamps;
        }
        const auto* p = static_cast<const std::complex<float>*>(buffs[0]);
        sendSizes.push_back(nsamps);
        placed.insert(placed.end(), p, p + nsamps);
        if (placed.size() >= total) {
            sink._drain.requestStop();
        }
        return nsamps;
    }
    bool recv_async_msg(::uhd::async_metadata_t&, double) override { return false; }
    void post_output_action(const std::shared_ptr<::uhd::rfnoc::action_info>&, const std::size_t) override {}
#if UHD_VERSION >= 4110000
    ::uhd::device_addr_t get_stream_info(const std::size_t) const override { return {}; }
#endif
};

/*| role: the two ends a graph gives a device block under test, a feed of zeros and a drain.
*/
struct ZeroFeed : gr::Block<ZeroFeed> {
    gr::PortOut<std::complex<float>> out;
    GR_MAKE_REFLECTABLE(ZeroFeed, out);

    [[nodiscard]] std::complex<float> processOne() const noexcept { return {}; }
};

struct Drain : gr::Block<Drain> {
    gr::PortIn<std::complex<float>> in;
    GR_MAKE_REFLECTABLE(Drain, in);

    gr::work::Status processBulk(gr::InputSpanLike auto& /*input*/) noexcept { return gr::work::Status::OK; }
};

/*| role: how a run under the default scheduler ended.
*/
struct RunEnd {
    bool                     returned = false;
    bool                     failed   = false;
    std::string              error;
    std::vector<std::string> errors;
};

/*| contract: run the graph with runAndWait() under the default scheduler, as a program's main()
        does, and answer whether the call returned inside five seconds, whether it failed, the
        error it failed with, and the error events the run left on the message plane.
    trap: a run that never ends keeps its thread and its scheduler. Both are left behind on the
        heap rather than destroyed under a scheduler still running, and the case reads the
        answer as a run that did not return.
*/
RunEnd runToEnd(gr::Graph flow) {
    RunEnd end;
    auto*  scheduled = new capture::test::ScheduledGraph<>();
    if (!scheduled->adopt(std::move(flow)).has_value()) {
        delete scheduled;
        return end;
    }
    auto        outcome = std::make_shared<std::atomic<int>>(0); // 0 running, 1 succeeded, 2 failed
    auto        error   = std::make_shared<std::string>();         // written before outcome, read after it
    std::thread runner([scheduled, outcome, error] {
        const auto result = scheduled->runAndWait();
        if (!result.has_value()) {
            *error = result.error().message;
        }
        outcome->store(result.has_value() ? 1 : 2, std::memory_order_release);
    });
    const auto  deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (outcome->load(std::memory_order_acquire) == 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (outcome->load(std::memory_order_acquire) == 0) {
        runner.detach();
        return end;
    }
    runner.join();
    end.returned = true;
    end.failed   = outcome->load(std::memory_order_acquire) == 2;
    end.error    = *error;
    end.errors   = scheduled->errors();
    delete scheduled;
    return end;
}

/*| role: a stand-in for a transmit streamer that keeps every send's metadata: where in the
        stream it starts, how many samples it asks for, whether they come from the queue, and
        the start, the end and the time it carries. With a second buffer it also keeps whether
        that buffer reads the second channel's queue at the same position, and whether every
        sample there holds the value of the first. No device is opened.
    frame: a send that does not read the queue is an end of burst placed on its own, which
        carries one zero sample per channel.
*/
struct BurstStream : ::uhd::tx_streamer {
    struct Send {
        std::size_t         first     = 0UZ;
        std::size_t         n         = 0UZ;
        bool                fromQueue = false;
        bool                starts    = false;
        bool                ends      = false;
        bool                timed     = false;
        std::int64_t        timeNs    = 0;
        std::size_t         channels  = 1UZ;
        bool                secondInPlace = false;
        std::complex<float> secondValue{};
        bool                secondEven = false;
    };
    capture::uhd::Sink&      sink;
    mutable std::mutex       mutex;
    std::vector<Send>        log;
    std::size_t              placed = 0UZ;
    std::atomic<std::size_t> queued{0};
    std::atomic<std::size_t> endsSent{0};

    explicit BurstStream(capture::uhd::Sink& s) : sink(s) {}
    std::size_t get_num_channels() const override { return 1UZ; }
    std::size_t get_max_num_samps() const override { return 363UZ; }
    std::size_t send(const buffs_type& buffs, const std::size_t nsamps, const ::uhd::tx_metadata_t& md, const double) override {
        const auto*     p         = static_cast<const std::complex<float>*>(buffs[0]);
        const auto*     begin     = sink._ring.buf.data();
        const bool      fromQueue = p >= begin && p < begin + sink._ring.buf.size();
        std::lock_guard lock(mutex);
        Send            send{placed, nsamps, fromQueue, md.start_of_burst, md.end_of_burst, md.has_time_spec, md.has_time_spec ? md.time_spec.to_ticks(1e9) : 0, buffs.size()};
        if (buffs.size() > 1UZ) {
            const auto* q      = static_cast<const std::complex<float>*>(buffs[1]);
            send.secondInPlace = fromQueue && q == sink._ring2.buf.data() + (p - begin);
            send.secondValue   = q[0];
            send.secondEven    = std::all_of(q, q + nsamps, [&](const std::complex<float>& v) { return v == q[0]; });
        }
        log.push_back(send);
        if (fromQueue) {
            placed += nsamps;
            queued.store(placed);
        }
        if (md.end_of_burst) {
            endsSent.fetch_add(1UZ);
        }
        return nsamps;
    }
    bool recv_async_msg(::uhd::async_metadata_t&, double) override { return false; }
    void post_output_action(const std::shared_ptr<::uhd::rfnoc::action_info>&, const std::size_t) override {}
#if UHD_VERSION >= 4110000
    ::uhd::device_addr_t get_stream_info(const std::size_t) const override { return {}; }
#endif

    std::vector<Send> sends() const {
        std::lock_guard lock(mutex);
        return log;
    }
};

/*| role: a sink block driven without a device: a queue, the burst stand-in behind it and the
        drain the case starts itself. The block is never started, so no device is opened.
*/
struct BurstRig {
    capture::uhd::Sink           sink{};
    std::shared_ptr<BurstStream> stream;

    explicit BurstRig(std::size_t queueSamples = 65536UZ, std::size_t channels = 1UZ) {
        capture::resizeRing(sink._ring, queueSamples);
        if (channels > 1UZ) {
            sink._channels = {0UZ, 1UZ};
            sink._channelCount.store(2UZ);
            capture::resizeRing(sink._ring2, queueSamples);
        }
        sink._maxSendSamples = 363UZ;
        sink._rateActualHz   = 1.0e6;
        sink.publishSendCapLocked();
        stream       = std::make_shared<BurstStream>(sink);
        sink._stream = stream;
        sink._deviceUp.store(true);
    }
    ~BurstRig() {
        sink._drain.requestStop();
        sink.wakeDrain();
        sink._drain.joinIfRunning();
        sink._deviceUp.store(false);
        sink._stream.reset();
    }
    BurstRig(const BurstRig&)            = delete;
    BurstRig& operator=(const BurstRig&) = delete;

    void startDrain() {
        sink._drain.start([this] { sink.drainLoop(); });
    }

    // Wait until the stand-in holds n queued samples and ends end-of-burst sends, or two seconds.
    bool waitFor(std::size_t n, std::size_t ends) const {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (std::chrono::steady_clock::now() < deadline) {
            if (stream->queued.load() >= n && stream->endsSent.load() >= ends) {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return false;
    }
};

/*| role: a stream of n samples of value, 0.5 unless a case sets it, carrying the tags a case
        lists, at their stream indices.
        It ends its stream once mayEnd holds, where a case gives one.
*/
struct BurstFeed : gr::Block<BurstFeed> {
    gr::PortOut<std::complex<float>> out;
    GR_MAKE_REFLECTABLE(BurstFeed, out);

    std::size_t                                          n = 0UZ;
    std::vector<std::pair<std::size_t, gr::property_map>> tags;
    std::function<bool()>                                mayEnd;
    std::complex<float>                                  value{0.5f, 0.0f};
    std::size_t                                          _sent = 0UZ;

    gr::work::Status processBulk(gr::OutputSpanLike auto& output) {
        const std::size_t count = std::min(output.size(), n - _sent);
        std::fill_n(output.begin(), count, value);
        for (const auto& [index, map] : tags) {
            if (index >= _sent && index < _sent + count) {
                output.publishTag(map, index - _sent);
            }
        }
        output.publish(count);
        _sent += count;
        if (_sent < n || (mayEnd && !mayEnd())) {
            return gr::work::Status::OK;
        }
        return gr::work::Status::DONE;
    }
};

/*| role: passes its input through, and when the input ends publishes tx_eob = true at the
        end-of-stream index, one past the last sample.
*/
struct EndBurstAtStreamEnd : gr::Block<EndBurstAtStreamEnd> {
    gr::PortIn<std::complex<float>>  in;
    gr::PortOut<std::complex<float>> out;
    GR_MAKE_REFLECTABLE(EndBurstAtStreamEnd, in, out);

    gr::work::Status processBulk(gr::InputSpanLike auto& input, gr::OutputSpanLike auto& output) {
        std::ranges::copy(input, output.begin());
        return gr::work::Status::OK;
    }

    gr::work::Status processEpilogue(gr::InputSpanLike auto& /*input*/, gr::OutputSpanLike auto& output) {
        if (!gr::lifecycle::isShuttingDown(this->state())) {
            output.publishTag(gr::property_map{{gr::tag::TX_EOB.key(), true}}, 0UZ);
        }
        output.publish(0UZ);
        return gr::work::Status::OK;
    }
};

/*| role: the graph end of a burst case: it hands each span it is given to a sink block outside
        the graph, and at the end of the stream the tags its own input holds past the last
        sample.
    why: the sink's start opens a device, so the sink itself cannot run under a scheduler here.
        The spans and the tag ring the scheduler gives this block are the ones it would give
        the sink.
*/
struct BurstProbe : gr::Block<BurstProbe> {
    gr::PortIn<std::complex<float>> in;
    GR_MAKE_REFLECTABLE(BurstProbe, in);

    capture::uhd::Sink* target = nullptr;

    gr::work::Status processBulk(gr::InputSpanLike auto& input) noexcept { return target->stageBulk(input); }

    gr::work::Status processEpilogue(gr::InputSpanLike auto& input) noexcept {
        std::ignore = target->endBurstAtStreamEnd(in, input.streamIndex);
        return gr::work::Status::OK;
    }
};

// The same graph end for a sink of two channels: in2's spans go to the second channel.
struct BurstPairProbe : gr::Block<BurstPairProbe> {
    gr::PortIn<std::complex<float>> in;
    gr::PortIn<std::complex<float>> in2;
    GR_MAKE_REFLECTABLE(BurstPairProbe, in, in2);

    capture::uhd::Sink* target = nullptr;

    gr::work::Status processBulk(gr::InputSpanLike auto& input, gr::InputSpanLike auto& input2) noexcept { return target->stageBulk(input, input2); }
};

using BurstTags = std::vector<std::pair<std::size_t, gr::property_map>>;

gr::property_map burstEnd() { return {{gr::tag::TX_EOB.key(), true}}; }

/*| contract: run n samples carrying tags through a feed, a relay where relayed is set, and the
        probe into rig's sink, and answer whether the run ended by itself. The feed ends its
        stream once mayEnd holds, where one is given.
*/
bool runBursts(BurstRig& rig, std::size_t n, BurstTags tags, bool relayed = false, std::function<bool()> mayEnd = {}) {
    gr::Graph flow;
    auto&     feed = flow.emplaceBlock<BurstFeed>();
    feed.n         = n;
    feed.tags      = std::move(tags);
    feed.mayEnd    = std::move(mayEnd);
    auto& probe    = flow.emplaceBlock<BurstProbe>();
    probe.target   = &rig.sink;
    if (relayed) {
        auto& relay = flow.emplaceBlock<EndBurstAtStreamEnd>();
        if (!flow.connect<"out", "in">(feed, relay).has_value() || !flow.connect<"out", "in">(relay, probe).has_value()) {
            return false;
        }
    } else if (!flow.connect<"out", "in">(feed, probe).has_value()) {
        return false;
    }
    const RunEnd end = runToEnd(std::move(flow));
    return end.returned && !end.failed;
}

/*| contract: run n samples through two feeds, the first of value 0.5 carrying tags and the
        second of value second carrying tags2, into rig's two-channel sink, and answer whether
        the run ended by itself.
*/
bool runBurstPair(BurstRig& rig, std::size_t n, BurstTags tags, BurstTags tags2, std::complex<float> second) {
    gr::Graph flow;
    auto&     feed  = flow.emplaceBlock<BurstFeed>();
    feed.n          = n;
    feed.tags       = std::move(tags);
    auto& feed2     = flow.emplaceBlock<BurstFeed>();
    feed2.n         = n;
    feed2.tags      = std::move(tags2);
    feed2.value     = second;
    auto& probe     = flow.emplaceBlock<BurstPairProbe>();
    probe.target    = &rig.sink;
    if (!flow.connect<"out", "in">(feed, probe).has_value() || !flow.connect<"out", "in2">(feed2, probe).has_value()) {
        return false;
    }
    const RunEnd end = runToEnd(std::move(flow));
    return end.returned && !end.failed;
}

struct TimedSample {
    std::size_t  index  = 0UZ;
    std::int64_t timeNs = 0;
};

/*| contract: the sends a case recorded against the bursts it tagged. Every queued sample goes
        out once and in order. A send from the queue carries the end of burst exactly when it
        ends at a burst's last sample, and a time exactly when it starts at a timed sample,
        with that sample's time. No send runs past a burst's last sample or into a timed sample
        after its own first. A send carries the start of burst exactly when it is the first or
        follows a send that ended a burst.
*/
void expectBurstSends(std::string_view scenario, const std::vector<BurstStream::Send>& sends, std::size_t n, const std::vector<std::size_t>& lastSamples, const std::vector<TimedSample>& timed) {
    using namespace boost::ut;
    std::size_t queued     = 0UZ;
    bool        burstEnded = true;
    for (const BurstStream::Send& send : sends) {
        expect(send.starts == burstEnded) << std::format("{}: the send at {} carries start_of_burst exactly when it opens a burst", scenario, send.first);
        burstEnded = send.ends;
        if (!send.fromQueue) {
            continue;
        }
        expect(send.first == queued) << std::format("{}: the send at {} follows the one before it", scenario, send.first);
        queued += send.n;
        const std::size_t last       = send.first + send.n - 1UZ;
        const auto        timedStart = std::ranges::find(timed, send.first, &TimedSample::index);
        expect(send.ends == std::ranges::contains(lastSamples, last)) << std::format("{}: the send over [{}, {}] carries end_of_burst exactly when {} is a burst's last sample", scenario, send.first, last, last);
        expect(send.timed == (timedStart != timed.end())) << std::format("{}: the send at {} carries a time exactly when it starts at a timed sample", scenario, send.first);
        expect(send.timeNs == (timedStart != timed.end() ? timedStart->timeNs : 0)) << std::format("{}: the send at {} carries its first sample's time and no other", scenario, send.first);
        for (const std::size_t end : lastSamples) {
            expect(!(send.first <= end && end < last)) << std::format("{}: the send over [{}, {}] runs past the burst's last sample {}", scenario, send.first, last, end);
        }
        for (const TimedSample& t : timed) {
            expect(!(send.first < t.index && t.index <= last)) << std::format("{}: the send over [{}, {}] runs into the timed sample {}", scenario, send.first, last, t.index);
        }
    }
    expect(queued == n) << std::format("{}: every queued sample goes out once", scenario);
    for (const std::size_t end : lastSamples) {
        expect(std::ranges::any_of(sends, [end](const BurstStream::Send& s) { return s.fromQueue && s.ends && s.first + s.n == end + 1UZ; })) << std::format("{}: the burst's last sample {} goes out on a send that ends the burst", scenario, end);
    }
}

// The sink's frequency applier on the settings it holds, as a start runs it: true where the
// tune was taken.
bool tuneTaken(capture::uhd::Sink& sink) {
    std::lock_guard lock(sink._ctrlMutex);
    return sink.applyFrequencyLocked(sink.settings.frequency.value, sink.settings.frequency_correction, sink.settings.lo_offset.value).empty();
}

// get() of key as T, empty where the sink answers none.
template <typename T, typename Block>
std::optional<T> heldAs(const Block& blk, std::string_view key) {
    const auto held = blk.template get<T>(key);
    return held.has_value() ? std::optional<T>(*held) : std::nullopt;
}

// Whether the sink left key out of force: set() refused it or the hook failed it.
bool keyRefused(const std::expected<gr::settings::Values, gr::settings::Rejected>& took, std::string_view key) {
    if (!took.has_value()) {
        return true;
    }
    const auto entry = took->find(key);
    return entry != took->end() && entry->second.state == gr::settings::Value::State::failed;
}

// A sink standing on its own, set up with its device down, then marked up with no handle
// behind it, as if a start had opened a unit.
void markUp(capture::uhd::Sink& sink) {
    std::ignore = sink.check({});
    sink._deviceUp.store(true, std::memory_order_release);
}

} // namespace

int main(int argc, char** argv) {
    using namespace boost::ut;
    capture::test::Cases cases(argc, argv);

    cases("sink.uhd-antenna-and-bandwidth", [] {
        using capture::uhd::Sink;
        const std::vector<std::string> b2xx{"TX/RX"};
        const std::vector<std::string> twoPort{"A", "TX/RX", "B"};

        // A caller who named a connector the device offers gets it.
        expect(capture::uhd::Sink::chooseAntenna(twoPort, "B") == "B") << "the connector asked for";
        expect(capture::uhd::Sink::chooseAntenna(b2xx, "TX/RX") == "TX/RX");

        // A caller who named nothing, or named a connector this model does not have, gets
        // TX/RX where the device offers it.
        expect(capture::uhd::Sink::chooseAntenna(twoPort, "") == "TX/RX") << "TX/RX is the default where it exists";
        expect(capture::uhd::Sink::chooseAntenna(twoPort, "RX2") == "TX/RX") << "and stands in for a connector this model does not have";
        expect(capture::uhd::Sink::chooseAntenna(b2xx, "") == "TX/RX");

        // A model with no TX/RX transmits from its first port rather than from a name it does
        // not have.
        const std::vector<std::string> named{"TX1", "TX2"};
        expect(capture::uhd::Sink::chooseAntenna(named, "") == "TX1") << "the device's own first entry";
        expect(capture::uhd::Sink::chooseAntenna(named, "TX2") == "TX2");
        expect(capture::uhd::Sink::chooseAntenna({}, "TX/RX").empty()) << "a device offering nothing is left alone";

        // The filter follows the rate, inside the range the device states.
        expect(capture::uhd::bandwidthFor(2.0e6, 0.2e6, 56.0e6) == 2.0e6) << "the rate itself, where the range holds it";
        expect(capture::uhd::bandwidthFor(80.0e6, 0.2e6, 56.0e6) == 56.0e6) << "a rate above the range takes the ceiling";
        expect(capture::uhd::bandwidthFor(0.1e6, 0.2e6, 56.0e6) == 0.2e6) << "and one below it the floor";
        expect(capture::uhd::bandwidthFor(2.0e6, 0.0, 0.0) == 2.0e6) << "a frontend stating no range leaves the rate as it stands";

        // The control surface states the connector only where the device offers a choice, and
        // the filter only where its range has room in it.
        capture::uhd::DeviceTruth fixedFilter;
        fixedFilter.antennas = b2xx;
        fixedFilter.antenna  = "TX/RX";
        fixedFilter.bwMinHz  = 40.0e6;
        fixedFilter.bwMaxHz  = 40.0e6;
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 915.0e6};
        const auto                  narrow = capture::uhd::Sink::describeControls(fixedFilter, ctx);
        expect(narrow.size() == 1UZ && narrow.front().id == capture::kSampleRateControl) << "a single connector and a fixed filter leave a caller the rate alone to move";

        capture::uhd::DeviceTruth wide;
        wide.antennas = twoPort;
        wide.antenna  = "TX/RX";
        wide.bwMinHz  = 0.2e6;
        wide.bwMaxHz  = 56.0e6;
        wide.gains.push_back({"PGA", 0.0, 89.75, 0.25, 10.0});
        const auto offered = capture::uhd::Sink::describeControls(wide, ctx);
        expect(offered.size() == 4UZ) << "a gain element, the connector, the filter and the rate";
        expect(offered.front().id == "PGA") << "the gain element keeps the name the device gave it";
        expect(offered[1].id == "ANTENNA") << "the connector is an index into the device's own list";
        expect(offered[1].options.size() == 3UZ);
        expect(offered[1].defValue == 1.0) << "defaulting to the port a transmit caller gets";
        expect(offered[2].id == "BANDWIDTH" && offered[2].unit == "Hz" && offered[2].setting == "bandwidth") << "and the filter is stated in hertz, the unit of its setting";
        expect(offered[2].defValue == 2.0e6) << "derived from the rate where the block holds no width yet";
        expect(offered[2].rateDerived) << "and re-derived at every rate change";
        expect(capture::uhd::Sink::describeControls(wide, ctx, 1.5e6)[2].defValue == 1.5e6) << "a width the block holds is the default, inside the range";
        expect(capture::uhd::Sink::describeControls(wide, ctx, 80.0e6)[2].defValue == 56.0e6) << "and one past the range takes the ceiling";
    });

    cases("sink.uhd-snaps-the-rate-as-the-source-does", [] {
        /*| frame: the transmit records of an N210, a fixed 100 MHz clock over a 1 Gbit link whose
                transmit DSP states every whole interpolation, odd ones among them, and of a
                B205mini, whose clock is programmable.
        */
        capture::uhd::DeviceTruth n210;
        n210.mclkMinHz     = 100.0e6;
        n210.mclkMaxHz     = 100.0e6;
        n210.linkBytesPerS = 125.0e6;
        for (int n = 1; n <= 512; ++n) {
            const double r = 100.0e6 / static_cast<double>(n);
            n210.rates.emplace_back(r, r);
        }
        capture::uhd::DeviceTruth b205;
        b205.mclkMinHz = 220'000.0;
        b205.mclkMaxHz = 61'440'000.0;
        for (int n = 1; n <= 256; ++n) {
            const double r = 16.0e6 / static_cast<double>(n);
            b205.rates.emplace_back(r, r);
        }

        capture::uhd::Sink sink;
        sink._openTruth = n210;
        expect(sink.rateToWrite(8.0e6) == 100.0e6 / 12.0) << "8 MS/s on an N210 is interpolation 12, both halfbands in, rather than 13 on the CIC alone";
        expect(sink.rateToWrite(30.72e6) == 25.0e6) << "and 30.72 MS/s is the most the link carries in sc16";
        sink._openTruth = b205;
        expect(sink.rateToWrite(8.0e6) == 8.0e6) << "a B205mini reaches 8 MS/s by choosing its clock";
        expect(sink.rateToWrite(30.72e6) == 30.72e6) << "and 30.72 MS/s the same way";
        sink._openTruth  = n210;
        sink._wireFormat = "sc8";
        expect(sink.rateToWrite(30.72e6) == 25.0e6) << "sc8 reaches 50 MS/s, and 25 MS/s is still the nearest even interpolation";
        expect(sink.rateToWrite(45.0e6) == 50.0e6) << "a request past the sc16 ceiling reaches 50 MS/s in sc8";
    });

    cases("sink.uhd-a-refused-rate-write-reads-the-rate-back", [] {
        constexpr auto dir     = capture::uhd::Direction::Transmit;
        const auto     refused = capture::uhd::writeRateWith(8.0e6, [](double) { throw std::runtime_error("refused"); }, [] { return 2.0e6; }, dir, "case");
        expect(!refused.landed) << "a refused write says so";
        expect(refused.heldHz == 2.0e6) << "and states the rate the device still holds";

        const auto mute = capture::uhd::writeRateWith(
            8.0e6, [](double) { throw std::runtime_error("refused"); }, []() -> double { throw std::runtime_error("unreachable"); }, dir, "case");
        expect(!mute.landed && mute.heldHz == 0.0) << "a device that cannot be asked either states no rate";

        double     wrote  = 0.0;
        const auto landed = capture::uhd::writeRateWith(8.0e6, [&wrote](double r) { wrote = r; }, [] { return 7.999e6; }, dir, "case");
        expect(wrote == 8.0e6) << "the rate asked for is the rate written";
        expect(landed.landed && landed.heldHz == 7.999e6) << "and the rate stated is the one the device answers";
    });

    cases("sink.uhd-waits-for-the-reference", [] {
        SensorStandIn internal;
        const auto    none = capture::uhd::waitForReference(internal, "case", 60.0, 1.0);
        expect(!none.waited && none.waitedMs == 0.0) << "an internal clock is not waited for";
        expect(internal.refReads == 0) << "and its reference sensor is not read";

        SensorStandIn unstated;
        unstated.clockThrows = true;
        expect(!capture::uhd::waitForReference(unstated, "case", 60.0, 1.0).waited) << "a radio stating no clock source has no reference to wait for";

        SensorStandIn late;
        late.clockSource = "external";
        late.lockAfter   = 3;
        const auto locked = capture::uhd::waitForReference(late, "case", 1500.0, 1.0);
        expect(locked.waited && locked.locked) << "an external reference is waited for until it locks";
    });

    cases("sink.uhd-reads-the-transmit-sensors", [] {
        /*| frame: the brief set is a timing the host makes, so the limit here sits far above a read
                preempted on a loaded host and the slow record far above the limit.
        */
        SensorStandIn device;
        device.slowRecordMs = 400;
        const auto names    = capture::uhd::sensorNamesOf(device, capture::uhd::Direction::Transmit, "case", 50.0);
        expect(names.frontend == std::vector<std::string>{"lo_locked"}) << "the transmit frontend's names";
        expect(std::ranges::find(names.brief, "gps_time") == names.brief.end()) << "a slow record is left out of the brief set";
        expect(std::ranges::find(names.brief, "ref_locked") != names.brief.end()) << "and the reference lock is in it";

        const auto live = [] { return true; };
        std::vector<capture::SensorReading> out;
        expect(capture::uhd::readDeviceSensors(out, device, names, capture::uhd::Direction::Transmit, capture::uhd::SensorSweep::Full, live)) << "a full sweep runs through";
        const auto find = [&out](const std::string& id) { return std::ranges::find_if(out, [&id](const capture::SensorReading& r) { return r.id == id; }); };
        expect(find("ref_locked") != out.end() && find("ref_locked")->value == "locked") << "the reference lock, under the unit's own name";
        expect(find("lo_locked") != out.end() && find("lo_locked")->value == "unlocked" && !find("lo_locked")->good && find("lo_locked")->state == std::optional<bool>{false}) << "the transmit synthesizer's lock, under the unit's own name, its state false";
        expect(find("lo_locked") != out.end() && find("lo_locked")->label == "LO lock") << "and labeled in an operator's words";
        expect(find("ref_locked") != out.end() && find("ref_locked")->label == "Reference lock") << "a terse device name gives way to an operator's";
        expect(find("gps_time") != out.end() && find("gps_time")->label == "GPS epoch") << "and a name nothing replaces is the device's own";
        expect(find("rssi") == out.end()) << "no receive frontend reading";
        expect(find("gps_time") != out.end()) << "a full sweep reads the slow record";
        expect(find("clock_source") != out.end() && find("clock_source")->value == "internal") << "the reference selection beside the sensors";
        expect(!find("clock_source")->brief && !find("time_source")->brief) << "the selections the controls state are no glance rows";
        expect(find("time_source") != out.end() && find("time_last_pps") != out.end()) << "and the timing selection and the last edge";
        expect(find("time_last_pps") != out.end() && find("time_last_pps")->number == std::optional<double>{12.5} && find("time_last_pps")->unit == "s") << "the last edge a number of seconds";

        out.clear();
        capture::uhd::readDeviceSensors(out, device, names, capture::uhd::Direction::Transmit, capture::uhd::SensorSweep::Brief, live);
        expect(find("gps_time") == out.end() && find("lo_locked") != out.end()) << "a brief sweep leaves the slow record out";

        const auto rxNames = capture::uhd::sensorNamesOf(device, capture::uhd::Direction::Receive, "case", 50.0);
        out.clear();
        capture::uhd::readDeviceSensors(out, device, rxNames, capture::uhd::Direction::Receive, capture::uhd::SensorSweep::Full, live);
        expect(find("lo_locked") != out.end() && find("lo_locked")->value == "locked" && find("rssi") != out.end()) << "the receive frontend's readings keep their own names";
        expect(find("rssi") != out.end() && find("rssi")->number == std::optional<double>{-40.0} && find("rssi")->unit == "dB") << "a real sensor its number and its unit apart";

        int        reads   = 0;
        const auto dropped = [&reads] { return ++reads < 2; };
        out.clear();
        expect(!capture::uhd::readDeviceSensors(out, device, names, capture::uhd::Direction::Transmit, capture::uhd::SensorSweep::Full, dropped)) << "a device going down mid-sweep ends it";
        expect(out.empty()) << "with nothing published";
    });

    cases("sink.uhd-a-b2xx-states-the-sensors-of-its-model", [] {
        /*| frame: no device is opened. The description of the transmit side of the records
                of the five B2xx models and of an X310, each listing the sensors of a B210 with
                no GPSDO: what the model fixes and the unit's list cannot say.
        */
        using capture::uhd::Sink;
        const auto tempOf = [](const capture::uhd::DeviceTruth& truth) {
            const capture::description::Document doc = Sink::descriptionFor({.probed = true, .truth = truth, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 1UZ});
            const auto                           it  = std::ranges::find(doc.sensors, std::string_view("temp"), &capture::description::Sensor::key);
            return it == doc.sensors.end() ? std::string("not listed") : it->details;
        };
        for (const std::string_view model : {"B200", "B210", "B200mini", "B205mini", "B206mini"}) {
            capture::uhd::DeviceTruth truth = b210Truth();
            truth.model                     = std::string(model);
            expect(capture::uhd::holdsOneFrontendPerDirection(truth)) << model << "holds one frontend for the direction";
            expect(tempOf(truth).contains("AD936x transceiver")) << model << "says whose temperature temp is:" << tempOf(truth);
            capture::test::expectDeclares<Sink::Settings, Sink::Status>(Sink::descriptionFor({.probed = true, .truth = truth, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 1UZ}), model, gpsdoKeysAnd({"mimo_locked"}));
        }
        capture::uhd::DeviceTruth x310 = b210Truth();
        x310.model                     = "X310";
        x310.deviceKind                = "X-Series Device";
        expect(tempOf(x310).contains("degrees Celsius") && !tempOf(x310).contains("AD936x")) << "the temp of an X310 names no transceiver:" << tempOf(x310);
    });

    cases("sink.uhd-a-unit-states-the-sensors-it-lists", [] {
        /*| frame: no device is opened. One sink holds the record and the readings of a unit
                that lists every sensor a transmit side may state, then the record of an N210
                with no GPSDO behind a frontend that lists its lock alone, as a start leaves
                it, then that of a frontend with no sensor. The record of the stand-in B205mini
                is the one the shared reader reads.
        */
        using capture::uhd::Sink;
        const auto keysOf = [](const std::vector<capture::description::Sensor>& list) {
            std::vector<std::string> keys;
            for (const capture::description::Sensor& r : list) {
                keys.push_back(r.key);
            }
            return keys;
        };
        const auto has    = [](const std::vector<std::string>& keys, std::string_view key) { return std::ranges::find(keys, key) != keys.end(); };
        const auto gps    = [](const std::vector<std::string>& keys) { return std::ranges::count_if(keys, [](const std::string& k) { return k == "gpsdo" || k.starts_with("gps_"); }); };
        const auto isNan  = [](const std::optional<double>& held) { return held.has_value() && std::isnan(*held); };
        // The sink as its start() leaves it behind the read of a unit, on one channel.
        const auto opened = [](Sink& sink, const capture::uhd::DeviceTruth& truth) {
            sink._channels = {0UZ};
            sink.publishNotStated();
            sink._loLockStated.store(truth.listsChannelSensor("lo_locked"));
            {
                std::lock_guard lock(sink._probedMutex);
                sink._probed = {.probed = true, .truth = truth, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6, .channels = 1UZ};
            }
            sink.publishSensors({});
            sink.publishRadio();
        };
        const capture::description::Document family = Sink::descriptionFor({});

        capture::uhd::DeviceTruth full = b210Truth();
        full.model                     = "N210r4";
        full.mboardSensors             = {"mimo_locked", "ref_locked"};
        full.mboardSensors.insert(full.mboardSensors.end(), kGpsdoSensors.begin(), kGpsdoSensors.end());
        full.frontendSensors = {"temp", "lo_locked"};
        Sink sink;
        std::ignore = sink.check({}); // the setup, which a Status value waits for
        opened(sink, full);
        capture::description::Document doc = sink.radioDescription();
        expect(keysOf(doc.sensors) == keysOf(family.sensors) && keysOf(doc.channel.front().sensors) == keysOf(family.channel.front().sensors)) << "a unit that lists every sensor states the full list, the family's";
        expect(gps(keysOf(doc.sensors)) == 10) << "the ten readings of its GPSDO among them";
        sink.publishSensors(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "locked", .good = true, .brief = true, .state = true},
            {.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true}, {.id = "temp", .label = "Temperature", .value = "41.5 C", .number = 41.5, .unit = "C"},
            {.id = "gps_time", .label = "GPS time", .value = "1790000000 s", .number = 1790000000.0, .unit = "s"}, {.id = "gpsdo", .label = "GPSDO", .value = "present", .good = true, .state = true}});
        expect(fatal(heldAs<double>(sink, "temp") == std::optional<double>{41.5} && heldAs<std::string>(sink, "gpsdo") == std::optional<std::string>{"present"})) << "the setup: the first unit stated its temperature and its GPSDO";
        expect(fatal(heldAs<std::vector<std::string>>(sink, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{"locked"}})) << "and its lock";

        capture::uhd::DeviceTruth n210 = full;
        n210.mboardSensors             = {"mimo_locked", "ref_locked"};
        n210.frontendSensors           = {"lo_locked"};
        opened(sink, n210);
        doc                                = sink.radioDescription();
        const std::vector<std::string> own = keysOf(doc.sensors);
        expect(!has(own, "temp")) << "a unit that lists no temperature sensor states none in its description";
        expect(gps(own) == 0) << "nor any reading of a GPSDO it does not carry";
        expect(has(own, "ref_locked") && has(own, "mimo_locked") && has(own, "time_last_pps") && has(own, "board_sensors")) << "it states its two locks and the two readings no list names";
        expect(keysOf(doc.channel.front().sensors) == std::vector<std::string>{"lo_locked", "current_frequency"}) << "and its channel the lock the frontend lists, beside the tune it holds";
        capture::test::expectDeclares<Sink::Settings, Sink::Status>(doc, "a sink on a unit with no temperature sensor", gpsdoKeysAnd({"temp"}));
        expect(isNan(heldAs<double>(sink, "temp")) && isNan(heldAs<double>(sink, "gps_time")) && heldAs<std::string>(sink, "gpsdo") == std::optional<std::string>{"unread"}) << "the start leaves the not-stated value under each key the unit before stated";
        sink.publishSensors(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "locked", .good = true, .brief = true, .state = true},
            {.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true}});
        expect(isNan(heldAs<double>(sink, "temp")) && heldAs<std::string>(sink, "ref_locked") == std::optional<std::string>{"locked"}) << "and a sweep of the sensors it lists leaves the temperature not stated";

        capture::uhd::DeviceTruth basic = n210; // a frontend that lists no sensor, as a BasicTX
        basic.frontendSensors.clear();
        opened(sink, basic);
        expect(keysOf(sink.radioDescription().channel.front().sensors) == std::vector<std::string>{"current_frequency"}) << "a channel whose frontend lists no sensor states none of the unit's";
        const auto locks = heldAs<std::vector<std::string>>(sink, "lo_locked");
        expect(locks.has_value() && locks->empty()) << "and the lock reads the empty list, no word of the unit before";

        capture::uhd::test::B205miniUnit unit;
        capture::uhd::DeviceTruth        mini;
        capture::uhd::readTruthInto(unit, mini, capture::uhd::Direction::Transmit);
        expect(mini.mboardSensors == std::vector<std::string>{"ref_locked"} && mini.frontendSensors == std::vector<std::string>{"temp", "lo_locked"}) << "the transmit record holds the motherboard's list and the transmit frontend's";
        capture::test::expectDeclares<Sink::Settings, Sink::Status>(Sink::descriptionFor({.probed = true, .truth = mini, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 1UZ}), "a B205mini sink", gpsdoKeysAnd({"mimo_locked"}));
    });

    cases("sink.uhd-a-stop-reads-not-stated", [] {
        /*| frame: no device is opened. The sink states the readings of a stream through its
                own publishing members, then stop() runs on a block that holds no unit, as it
                does behind a failed start, and runs again. A PublishOrder takes the key of
                each publish across the first stop; underrun_events stands for the counts,
                which one call publishes.
        */
        capture::uhd::Sink sink;
        std::ignore = sink.check({});
        const auto isNan = [](const std::optional<double>& held) { return held.has_value() && std::isnan(*held); };
        sink._openTruth.serial     = "30F1234";
        sink._openTruth.deviceKind = "B-Series Device";
        sink._maxSendSamples       = 2040UZ;
        sink._rateActualHz         = 61.44e6;
        sink._bwCurHz              = 56.0e6;
        sink._latePackets.store(4U);
        sink._counters.unsentAtStop.store(96U);
        sink._deviceUp.store(true); // the filter and the facts are read on an open device alone
        sink._loLockStated.store(true); // as a start leaves it on a frontend that lists its lock
        sink.publishUnit();
        sink.publishReadings();
        sink.publishSensors(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "locked", .good = true, .brief = true, .state = true},
            {.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true}, {.id = "temp", .label = "Temperature", .value = "41.5 C", .number = 41.5, .unit = "C"},
            {.id = "gps_gpgga", .label = "GPGGA", .value = "$GPGGA,,,,,,0,,,,,,,,*66"}, {.id = "fan", .label = "Fan", .value = "3000 rpm", .number = 3000.0, .unit = "rpm"}});
        sink.streamStateIs(capture::stream_state::kStreaming);
        const auto depthBefore = heldAs<double>(sink, "transport_depth");
        const auto boardBefore = heldAs<gr::property_map>(sink, "board_sensors");
        expect(fatal(heldAs<double>(sink, "current_bandwidth") == std::optional<double>{56.0e6} && depthBefore.has_value() && *depthBefore > 0.0 && heldAs<double>(sink, "socket_buffer") == std::optional<double>{0.0}))
            << "the stream stated its filter and its transport";
        expect(fatal(heldAs<std::string>(sink, "ref_locked") == std::optional<std::string>{"locked"} && heldAs<double>(sink, "temp") == std::optional<double>{41.5} && boardBefore.has_value() && boardBefore->contains("fan")))
            << "and its sensors";

        {
            capture::test::PublishOrder order(sink);
            sink.stop();
            expect(order.aheadOfEach(capture::kStreamStateSensor, {"underrun_events", "current_bandwidth", "transport_depth", "socket_buffer", "ref_locked", "lo_locked", "temp", "gps_gpgga", "board_sensors"})) << "the stop writes the state word ahead of the counts and of each reading it puts back: " << order.keys();
        }
        expect(isNan(heldAs<double>(sink, "current_bandwidth")) && isNan(heldAs<double>(sink, "transport_depth")) && isNan(heldAs<double>(sink, "socket_buffer"))) << "a stopped sink states no filter and no transport";
        expect(heldAs<std::string>(sink, "ref_locked") == std::optional<std::string>{"unread"} && isNan(heldAs<double>(sink, "temp"))) << "a word reads unread and a number NaN";
        expect(heldAs<std::string>(sink, "gps_gpgga") == std::optional<std::string>{std::string{}}) << "a text is empty";
        const auto locks = heldAs<std::vector<std::string>>(sink, "lo_locked");
        const auto board = heldAs<gr::property_map>(sink, "board_sensors");
        expect(locks.has_value() && locks->empty()) << "the locks of the channels that ran are the empty list";
        expect(board.has_value() && board->empty()) << "and the board map empty";
        capture::test::expectStreamStateAlone(sink, capture::stream_state::kStopped, "a stopped USRP sink");
        expect(heldAs<std::uint64_t>(sink, "late_packets") == std::optional<std::uint64_t>{4U} && heldAs<std::uint64_t>(sink, "unsent_at_stop") == std::optional<std::uint64_t>{96U}) << "the counts of the run that ended stay";
        expect(heldAs<std::string>(sink, "serial") == std::optional<std::string>{"30F1234"}) << "and so do the unit's facts";

        sink.stop();
        expect(heldAs<std::vector<std::string>>(sink, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{}}) << "a second stop reads the same empty list";
        expect(isNan(heldAs<double>(sink, "current_bandwidth")) && isNan(heldAs<double>(sink, "temp")) && heldAs<std::string>(sink, "ref_locked") == std::optional<std::string>{"unread"}) << "and the same not-stated values";
    });

    cases("sink.uhd-a-block-never-started-reads-not-stated", [] {
        /*| frame: as controls.uhd-a-block-never-started-reads-not-stated, on the sink. */
        capture::uhd::Sink blk{};
        std::ignore = blk.check({}); // the setup, which a Status value waits for
        for (const char* key : {"transport_depth", "socket_buffer", "current_bandwidth", "link_speed", "gps_time", "gps_servo_state", "gps_servo_health", "gps_servo_tracking", "gps_phase_offset", "time_last_pps", "temp"}) {
            const auto held = heldAs<double>(blk, key);
            expect(held.has_value() && std::isnan(*held)) << key << "reads NaN, as a stop leaves it, and no 0 a host would take for a stated value";
        }
        expect(heldAs<std::string>(blk, "ref_locked") == std::optional<std::string>{"unread"} && heldAs<std::string>(blk, "gpsdo") == std::optional<std::string>{"unread"}) << "each word reads unread";
        expect(heldAs<std::vector<std::string>>(blk, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{}}) << "and the list of a channel's lock is empty";
        capture::test::expectStreamStateAlone(blk, capture::stream_state::kStopped, "a USRP sink never started");
        expect(heldAs<std::uint64_t>(blk, "late_packets") == std::optional<std::uint64_t>{0U} && heldAs<std::uint64_t>(blk, "unsent_at_stop") == std::optional<std::uint64_t>{0U}) << "a count of the sink's own run reads 0";
    });

    cases("sink.uhd-a-start-that-fails-at-its-open-reads-not-stated", [] {
        /*| frame: as controls.uhd-a-start-that-fails-at-its-open-reads-not-stated, on the
                sink.
        */
        struct StatedSink : capture::uhd::Sink {
            using capture::uhd::Sink::publish;
        };
        const auto threw = [](auto& started) {
            try {
                started.start();
            } catch (const capture::StartFailure&) {
                return true;
            }
            return false;
        };
        StatedSink blk{};
        expect(fatal(capture::uhd::test::uhdRefusesAddress())) << "UHD's parser refuses the address, so no device is asked for";
        std::ignore = blk.check({}); // the setup, which a Status value waits for
        expect(fatal(blk.set(gr::property_map{{"device_parameter", std::string("a=b=c")}}).has_value())) << "the check takes the selector, which names no key the block reads";
        const std::array<const char*, 6> numbers{"temp", "gps_time", "time_last_pps", "transport_depth", "socket_buffer", "current_bandwidth"};
        for (const char* key : numbers) {
            blk.publish(key, 1.0);
        }
        blk.streamStateIs(capture::stream_state::kStreaming);
        expect(fatal(std::ranges::all_of(numbers, [&blk](const char* key) { return heldAs<double>(blk, key) == std::optional<double>{1.0}; }))) << "the block states each number ahead of the start";
        {
            capture::test::PublishOrder order(blk);
            expect(fatal(threw(blk))) << "the start fails at its open";
            expect(order.aheadOfEach(capture::kStreamStateSensor, {"current_bandwidth", "transport_depth", "socket_buffer", "ref_locked", "lo_locked", "temp", "gps_gpgga", "board_sensors"})) << "the start writes the state word ahead of each reading it puts back: " << order.keys();
        }
        expect(heldAs<std::string>(blk, capture::kStreamStateSensor) == std::optional<std::string>{std::string(capture::stream_state::kStarting)}) << "the stream state reads starting, as it does for the length of an open";
        for (const char* key : numbers) {
            const auto held = heldAs<double>(blk, key);
            expect(held.has_value() && std::isnan(*held)) << key << "reads NaN, and not the value stated ahead of the start";
        }
        expect(heldAs<std::string>(blk, "ref_locked") == std::optional<std::string>{"unread"} && heldAs<std::string>(blk, "gpsdo") == std::optional<std::string>{"unread"}) << "each word reads unread";
        expect(heldAs<std::vector<std::string>>(blk, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{}}) << "and the list of a channel's lock is empty: no unit was read";
    });

    cases("sink.uhd-names-a-gpsdo-the-open-did-not-find", [] {
        using capture::uhd::gpsdoUndetected;
        const std::vector<std::string> plain{"mimo_locked", "ref_locked"};
        const std::vector<std::string> disciplined{"gps_gpgga", "gps_gprmc", "gps_time", "gps_locked", "gps_servo", "mimo_locked", "ref_locked"};
        expect(gpsdoUndetected("internal", plain)) << "an EEPROM naming an internal GPSDO beside no GPS sensor is a GPSDO the open did not find";
        expect(gpsdoUndetected("onboard", plain)) << "and so is an onboard one";
        expect(!gpsdoUndetected("internal", disciplined)) << "a GPSDO the open found publishes its GPS sensors";
        expect(!gpsdoUndetected("none", plain) && !gpsdoUndetected("", plain)) << "a unit whose EEPROM names none, or keeps no such field, has none to find";

        SensorStandIn device;
        device.mboard       = plain;
        device.slowRecordMs = 0;
        auto names          = capture::uhd::sensorNamesOf(device, capture::uhd::Direction::Receive, "case", 50.0);
        expect(!names.gpsdoUndetected) << "a device with no EEPROM to read states no missing GPSDO";

        EepromStandIn named;
        named.mboard       = plain;
        named.slowRecordMs = 0;
        expect(capture::uhd::eepromGpsdo(named).empty()) << "a tree that holds no EEPROM node answers no GPSDO";
        expect(!capture::uhd::sensorNamesOf(named, capture::uhd::Direction::Receive, "case", 50.0).gpsdoUndetected) << "and states none missing";
        ::uhd::usrp::mboard_eeprom_t eeprom;
        eeprom["gpsdo"] = "internal";
        named.device->tree->create<::uhd::usrp::mboard_eeprom_t>("/mboards/0/eeprom").set(eeprom);
        expect(capture::uhd::eepromGpsdo(named) == "internal") << "the EEPROM read answers the node's gpsdo key";
        expect(capture::uhd::sensorNamesOf(named, capture::uhd::Direction::Receive, "case", 50.0).gpsdoUndetected) << "and an open with no GPS sensor states the GPSDO missing";
        named.refuse = true;
        expect(!capture::uhd::sensorNamesOf(named, capture::uhd::Direction::Receive, "case", 50.0).gpsdoUndetected) << "a refused enumeration states nothing about a GPSDO";
        named.refuse = false;
        named.mboard = disciplined;
        expect(!capture::uhd::sensorNamesOf(named, capture::uhd::Direction::Receive, "case", 50.0).gpsdoUndetected) << "and an open that published the GPS sensors states none missing";

        const auto live = [] { return true; };
        std::vector<capture::SensorReading> out;
        const auto find = [&out](const std::string& id) { return std::ranges::find_if(out, [&id](const capture::SensorReading& r) { return r.id == id; }); };
        expect(capture::uhd::readDeviceSensors(out, device, names, capture::uhd::Direction::Receive, capture::uhd::SensorSweep::Full, live));
        expect(find("gpsdo") == out.end()) << "and publishes no reading about one";

        SensorStandIn fitted; // its motherboard states gps_time, a sensor of a GPSDO the open found
        fitted.slowRecordMs = 0;
        out.clear();
        expect(capture::uhd::readDeviceSensors(out, fitted, capture::uhd::sensorNamesOf(fitted, capture::uhd::Direction::Receive, "case", 50.0), capture::uhd::Direction::Receive,
                                               capture::uhd::SensorSweep::Full, live));
        expect(find("gpsdo") != out.end() && find("gpsdo")->state == std::optional<bool>{true} && find("gpsdo")->good) << "a GPSDO the open found reads present";

        names.gpsdoUndetected = true;
        for (const auto sweep : {capture::uhd::SensorSweep::Full, capture::uhd::SensorSweep::Brief}) {
            out.clear();
            expect(capture::uhd::readDeviceSensors(out, device, names, capture::uhd::Direction::Receive, sweep, live));
            const auto gpsdo = find("gpsdo");
            expect(fatal(gpsdo != out.end())) << "a GPSDO the open did not find is a reading of its own";
            expect(!gpsdo->good && gpsdo->brief) << "marked failed, on a glance row";
            expect(gpsdo->state == std::optional<bool>{false}) << "a state that reads absent";
            expect(std::ranges::none_of(out, [](const capture::SensorReading& r) { return r.id.starts_with("gps_"); })) << "no reading takes a GPS sensor's gps_ prefix";
        }
    });

    cases("sink.uhd-a-sensor-the-unit-lacks-reads-unread", [] {
        // A unit that states no temperature and carries no GPSDO, as an N210 without one: the
        // readings it does not state read NaN or unread, and those it states their values.
        SensorStandIn n210;
        n210.mboard       = {"mimo_locked", "ref_locked"};
        n210.slowRecordMs = 0;
        n210.lockAfter    = -1;
        const auto names  = capture::uhd::sensorNamesOf(n210, capture::uhd::Direction::Receive, "case", 50.0);
        std::vector<capture::SensorReading> held;
        expect(fatal(capture::uhd::readDeviceSensors(held, n210, names, capture::uhd::Direction::Receive, capture::uhd::SensorSweep::Full, [] { return true; })));
        gr::property_map published;
        capture::uhd::publishSensorReadings(held, std::vector<std::size_t>{0UZ}, capture::uhd::Direction::Receive, {.loLocked = true, .rssi = true}, [&published](std::string_view key, gr::pmt::Value value) { published.insert_or_assign(std::pmr::string(key), std::move(value)); });
        const auto word   = [&published](const char* key) { return published.contains(key) ? published.at(key).value_or(std::string{}) : std::string("not published"); };
        const auto number = [&published](const char* key) { return published.contains(key) ? published.at(key).value_or(0.0) : 0.0; };
        expect(std::isnan(number("temp")) && std::isnan(number("gps_time")) && std::isnan(number("gps_servo_state"))) << "a number the unit does not state reads NaN";
        expect(word("gps_locked") == "unread" && word("gpsdo") == "unread") << "a two-state sensor it does not state reads unread" << word("gps_locked") << word("gpsdo");
        expect(word("gps_gpgga").empty()) << "and a text it does not state is empty";
        expect(word("ref_locked") == "unlocked" && word("mimo_locked") == "unlocked") << "a lock it states its word";
        expect(number("time_last_pps") == 12.5) << "and the last edge its number";
        expect(published.contains("lo_locked") && published.at("lo_locked") == gr::pmt::Value(std::vector<std::string>{"locked"})) << "a channel's lock a list of words";
        published.clear();
        capture::uhd::publishSensorReadings(held, std::vector<std::size_t>{0UZ, 1UZ}, capture::uhd::Direction::Receive, {.loLocked = true, .rssi = true}, [&published](std::string_view key, gr::pmt::Value value) { published.insert_or_assign(std::pmr::string(key), std::move(value)); });
        expect(published.contains("lo_locked") && published.at("lo_locked") == gr::pmt::Value(std::vector<std::string>{"locked", "unread"})) << "and unread for a channel that states none";

        capture::uhd::Sink sink;
        std::ignore = sink.check({}); // the setup, which a Status value waits for
        expect(sink.get<std::string>("gps_locked").value_or(std::string{}) == "unread") << "a block before its first sweep reads unread";
        sink.publishSensors({}); // as its start does, ahead of the first sweep
        const auto temp = sink.get<double>("temp");
        expect(temp.has_value() && std::isnan(*temp) && sink.get<std::string>("gpsdo").value_or(std::string{}) == "unread") << "and from its start NaN";
    });

    cases("sink.uhd-listing-pairs-are-the-sources", [] {
        // The sink offers the device list the source offers, from one body both blocks call,
        // so a caller choosing a unit for transmit reads the entry it chose for receive.
        uhd::device_addr_t b205;
        b205["type"]    = "b200";
        b205["serial"]  = "30D3AB9";
        b205["product"] = "B205mini";
        const auto entry = capture::uhd::listingEntryFor(b205);
        expect(entry.label == "USRP B205mini 30D3AB9") << "the label names the product and the serial";
        expect(entry.deviceString == "driver=uhd,type=b200,serial=30D3AB9") << "and the device string carries the keys that select it";
        expect(entry.unspellableKey.empty()) << "which this address can be spelled with";

        // Two transports answering for one unit share an identity, so the listing keeps one
        // entry for it.
        uhd::device_addr_t again;
        again["type"]   = "b200";
        again["serial"] = "30D3AB9";
        expect(capture::uhd::listingEntryFor(again).identity == entry.identity) << "an address of the same keys is the same unit";

        uhd::device_addr_t other;
        other["type"]   = "b200";
        other["serial"] = "30D3ABA";
        expect(capture::uhd::listingEntryFor(other).identity != entry.identity) << "and a different serial is a different unit";

        uhd::device_addr_t noSerial;
        noSerial["type"] = "usrp2";
        noSerial["addr"] = "192.168.10.2";
        const auto network = capture::uhd::listingEntryFor(noSerial);
        expect(network.label == "USRP usrp2") << "a unit stating no serial is named by its type";
        expect(network.deviceString == "driver=uhd,type=usrp2,addr=192.168.10.2") << "and selected by the address it answers on";

        // A value a device string cannot spell leaves the unit out rather than naming another
        // radio or none.
        uhd::device_addr_t odd;
        odd["type"]   = "b200";
        odd["serial"] = "30D,3AB9";
        const auto refused = capture::uhd::listingEntryFor(odd);
        expect(refused.unspellableKey == "serial") << "the listing names the key it could not spell";
        expect(refused.identity.empty()) << "and the entry carries no identity";
        expect(capture::uhd::deviceStringSafe("30D3AB9")) << "an ordinary serial is spellable";
        expect(!capture::uhd::deviceStringSafe("a,b")) << "one carrying the separator between two pairs is not";
        expect(!capture::uhd::deviceStringSafe("a=b")) << "nor one carrying the separator between a key and a value";
    });

    cases("sink.uhd-refuses-a-rate-that-is-not-a-positive-number", [] {
        using capture::uhd::Sink;
        // The rate applier is the only body that reads the device's coverage, and a rate that
        // is not positive asks it for nothing. Left to run, the block would transmit at
        // whatever rate and frequency the previous program left the radio on, with every tune
        // of the run refused against an empty coverage.
        expect(capture::uhd::Sink::startRefusal(2.0e6).empty()) << "an ordinary rate starts";
        expect(capture::uhd::Sink::startRefusal(61.44e6).empty()) << "and so does the top of a B2xx";
        expect(!capture::uhd::Sink::startRefusal(0.0).empty()) << "a rate of zero does not";
        expect(!capture::uhd::Sink::startRefusal(-1.0).empty()) << "nor a negative one";
        expect(!capture::uhd::Sink::startRefusal(std::numeric_limits<double>::quiet_NaN()).empty()) << "nor one that is not a number";
    });

    cases("sink.uhd-marks-a-lock-only-where-it-applies", [] {
        SensorStandIn device;
        device.lockAfter  = -1; // the reference never locks, and no MIMO cable is fitted
        device.mboard     = {"ref_locked", "mimo_locked"};
        const auto names  = capture::uhd::sensorNamesOf(device, capture::uhd::Direction::Receive, "case", 50.0);
        const auto live   = [] { return true; };
        std::vector<capture::SensorReading> out;
        const auto find  = [&out](const std::string& id) { return std::ranges::find_if(out, [&id](const capture::SensorReading& r) { return r.id == id; }); };
        const auto sweep = [&] {
            out.clear();
            capture::uhd::readDeviceSensors(out, device, names, capture::uhd::Direction::Receive, capture::uhd::SensorSweep::Full, live);
        };
        sweep();
        expect(find("ref_locked") != out.end() && find("ref_locked")->value == "unlocked" && find("ref_locked")->good) << "an internal clock's reference reading is published and not marked";
        expect(!find("ref_locked")->brief) << "and is no glance row";
        expect(find("mimo_locked") != out.end() && find("mimo_locked")->good && !find("mimo_locked")->brief) << "nor is a MIMO lock with no MIMO source";
        device.clockSource = "external";
        sweep();
        expect(find("ref_locked") != out.end() && !find("ref_locked")->good && find("ref_locked")->brief) << "an external reference that has not locked is marked, on a glance row";
        expect(find("mimo_locked") != out.end() && find("mimo_locked")->good) << "and the MIMO lock still does not apply";
        device.clockSource = "mimo";
        sweep();
        expect(find("mimo_locked") != out.end() && !find("mimo_locked")->good) << "a MIMO clock source marks its own lock";
        device.clockSource = "internal";
        device.timeSource  = "mimo";
        sweep();
        expect(find("mimo_locked") != out.end() && !find("mimo_locked")->good && find("ref_locked")->good) << "and so does a MIMO time source";
        device.clockThrows = true;
        device.timeSource  = "none";
        sweep();
        expect(find("ref_locked") != out.end() && find("ref_locked")->good) << "a radio that states no clock source has no reference to mark";
    });

    cases("sink.uhd-bounds-the-transmit-gain-at-the-device", [] {
        using capture::uhd::Sink;
        // UHD coerces a gain past the frontend's range without refusing it, so a request of
        // 200 dB reaches the device's maximum power with only the read-back to say so.
        expect(capture::uhd::boundedGainDb(40.0, 0.0, 89.75) == 40.0) << "a request inside the range is passed through";
        expect(capture::uhd::boundedGainDb(200.0, 0.0, 89.75) == 89.75) << "one above it takes the ceiling";
        expect(capture::uhd::boundedGainDb(-20.0, 0.0, 89.75) == 0.0) << "and one below it the floor";
        expect(capture::uhd::boundedGainDb(std::numeric_limits<double>::quiet_NaN(), 0.0, 89.75) == 0.0) << "a request that is not a number takes the quiet end";
        expect(capture::uhd::boundedGainDb(40.0, 0.0, 0.0) == 40.0) << "a device stating no usable range leaves a finite request alone";
        expect(capture::uhd::boundedGainDb(40.0, 10.0, 5.0) == 40.0) << "and so does one whose range is reversed";

        // The two cross: a frontend stating no overall range and a gain element whose ends are
        // equal both reach the unusable-range branch, and a value that is not a number passed
        // through it reaches the device.
        expect(capture::uhd::boundedGainDb(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0) == 0.0) << "an unusable range still refuses a value that is not a number";
        expect(capture::uhd::boundedGainDb(std::numeric_limits<double>::quiet_NaN(), 10.0, 5.0) == 10.0) << "and so does a reversed one";
        expect(std::isfinite(capture::uhd::boundedGainDb(std::numeric_limits<double>::quiet_NaN(), 40.0e6, 40.0e6))) << "a fixed stage answers the one value it has";

        bool insideRange = true;
        for (int dB = -100; dB <= 300; ++dB) {
            const double bounded = capture::uhd::boundedGainDb(static_cast<double>(dB), 0.0, 38.0);
            if (bounded < 0.0 || bounded > 38.0) {
                insideRange = false;
            }
        }
        expect(insideRange) << "nothing reaches the device outside the range it states, over the whole span";
    });

    cases("sink.uhd-tunes-with-the-lo-offset", [] {
        using capture::uhd::Sink;
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};

        expect(capture::uhd::boundedLoOffsetHz(10.0e6, 8.0e6) == 4.0e6) << "an offset past half the rate is held at the band edge";
        expect(capture::uhd::boundedLoOffsetHz(-3.0e6, 8.0e6) == -3.0e6) << "an offset inside the band stands as it is";

        // The synthesizer has to reach the center plus the offset, and a center inside the
        // coverage whose offset takes the synthesizer past its edge is refused.
        Sink edge{};
        edge._freqRanges   = coverage;
        edge._rateActualHz = 8.0e6;
        edge.settings.frequency     = std::vector<double>{6000.0e6};
        edge.settings.lo_offset     = std::vector<double>{2.0e6};
        expect(!tuneTaken(edge)) << "a center whose offset leaves the coverage is refused";

        // A running sink's settings hook takes lo_offset as a tune input, with no handle. The
        // center sits 2 MHz below the coverage's top edge and the offset takes the frontend
        // past it: the tune is refused, the key fails, and the offset in force stays.
        Sink running{};
        std::ignore = running.set(gr::property_map{{"sample_rate", 8.0e6}, {"frequency", std::vector<double>{coverage.front().second - 2.0e6}}});
        markUp(running);
        running._freqRanges   = coverage;
        running._rateActualHz = 8.0e6;
        expect(!keyRefused(running.set(gr::property_map{{"thread_priority", 0.5}}), "thread_priority")) << "a setting no tune reads is taken";
        expect(keyRefused(running.set(gr::property_map{{"lo_offset", std::vector<double>{3.0e6}}}), "lo_offset")) << "a changed offset tunes, and the refused tune fails the offset";
        expect(running.settings.lo_offset.value == std::vector<double>{0.0}) << "which keeps the offset in force";
        running._deviceUp.store(false);
    });

    cases("sink.uhd-a-correction-retunes-a-running-sink-on-its-tune", [] {
        /*| frame: a running sink's settings hook with no handle. The tune in force sits 10 kHz
                above the coverage's floor. A correction of 500 ppm commands it about 50 kHz
                lower, which the coverage refuses. A correction of 100 ppm lands inside it.
        */
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};
        constexpr double                             kTune = 49.01e6;

        capture::uhd::Sink running{};
        std::ignore = running.set(gr::property_map{{"sample_rate", 8.0e6}, {"frequency", std::vector<double>{kTune}}});
        markUp(running);
        running._freqRanges       = coverage;
        running._rateActualHz     = 8.0e6;
        running._appliedRequestHz = kTune;
        expect(keyRefused(running.set(gr::property_map{{"frequency", std::vector<double>{}}, {"frequency_correction", 500.0}}), "frequency_correction"))
            << "a correction beside an empty frequency tunes the tune in force, and the refused tune fails the correction";
        expect(running.settings.frequency_correction.value == 0.0) << "which keeps the correction in force";
        expect(!keyRefused(running.set(gr::property_map{{"frequency", std::vector<double>{}}, {"frequency_correction", 100.0}}), "frequency_correction")) << "a correction the coverage takes is taken";
        expect(running.settings.frequency.value == std::vector<double>{kTune}) << "and the frequency reads the tune in force";
        running._deviceUp.store(false);
    });

    cases("sink.uhd-states-the-frequency-the-caller-asked-for", [] {
        using capture::uhd::Sink;
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};

        // The tune is the request divided by one plus the fraction, which is exact. The
        // first-order product differs by the request times the square of the fraction, ten
        // hertz at 1 GHz and 100 ppm, against a tuner that steps in hundredths of a hertz.
        const double commanded = capture::uhd::tuneFrequencyFor(1.0e9, 100.0, coverage).value();
        expect(commanded < 1.0e9) << "a fast reference is commanded low";
        expect(std::abs(commanded - 1.0e9 / 1.0001) < 1e-3) << "by the exact scale";
        expect(std::abs(commanded - 1.0e9 * (1.0 - 100.0 / 1e6)) > 5.0) << "which sits about ten hertz from the product form";
        expect(std::abs(commanded - 1.0e9 * (1.0 - 100.0 / 1e6)) < 15.0);

        // The read-back is carried back into the caller's own frame, so the stated value can
        // be written back without the correction being applied twice.
        expect(std::abs(capture::uhd::tunedFrequencyFrom(commanded, 100.0) - 1.0e9) < 1e-3) << "the frequency stated is the one asked for";
        expect(capture::uhd::tunedFrequencyFrom(914'999'999.404, 0.0) == 914'999'999.404) << "with no correction the read-back stands as it is";
        expect(capture::uhd::tunedFrequencyFrom(100.0e6, -1.0e6) == 100.0e6) << "minus a million ppm has no inverse and states the read-back as it stands";

        // And the block states that value rather than the one the synthesizer was commanded.
        capture::uhd::Sink sink{};
        sink._appliedRequestHz = 1.0e9;
        sink._appliedFreqHz    = commanded;
        sink._deviceUp.store(true);
        expect(sink.tunedRfHz() == 1.0e9) << "the block states the frequency the caller asked for";
        sink._deviceUp.store(false);

        // A frequency outside the coverage the device states is refused, and the refusal
        // leaves the request the block last accepted where it was.
        capture::uhd::Sink refused{};
        refused._freqRanges = coverage;
        refused.settings.frequency   = std::vector<double>{7.0e9};
        expect(!tuneTaken(refused)) << "a tune outside the radio's transmit coverage is refused";
        refused.settings.frequency = std::vector<double>{};
        expect(tuneTaken(refused)) << "a settings map naming no frequency asks for no tune";

        // A running sink fails the key of a request outside the coverage, and the setting keeps
        // the center the radio is on.
        capture::uhd::Sink outside{};
        std::ignore = outside.set(gr::property_map{{"frequency", std::vector<double>{915.0e6}}});
        markUp(outside);
        outside._freqRanges       = coverage;
        outside._appliedRequestHz = 915.0e6; // a tune that landed earlier in the run
        expect(keyRefused(outside.set(gr::property_map{{"frequency", std::vector<double>{7.0e9}}}), "frequency")) << "a request outside the coverage fails the key";
        expect(outside.settings.frequency->front() == 915.0e6) << "and the setting stays on the center the radio is on";
        expect(outside.tunedRfHz() == 915.0e6) << "which is the center the reader states beside it";
        outside._deviceUp.store(false);
    });

    cases("sink.uhd-every-control-it-describes-it-writes", [] {
        // A caller drawing the surface the block states can write every part of it through the
        // setting each descriptor names, and the surface states nothing the device lacks.
        capture::uhd::DeviceTruth wide;
        wide.antennas = {"TX/RX", "RX2"};
        wide.antenna  = "TX/RX";
        wide.bwMinHz  = 0.2e6;
        wide.bwMaxHz  = 56.0e6;
        wide.gains.push_back({"PGA", 0.0, 89.75, 0.25, 10.0});
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 915.0e6};
        const auto&                 keys = gr::settings::detail::declarationTable<capture::uhd::Sink>().keyMetadata;
        for (const auto& c : capture::uhd::Sink::describeControls(wide, ctx)) {
            expect(!c.setting.empty() && keys.contains(std::pmr::string(c.setting + "::type"))) << c.id << " names a setting the sink declares: " << c.setting;
        }
        const auto pga = capture::test::descriptorOf(capture::uhd::Sink::describeControls(wide, ctx), "PGA");
        expect(pga.has_value() && pga->setting == "gain_elements" && pga->element == "PGA") << "the gain element names its map and its key";
        const auto antenna = capture::test::descriptorOf(capture::uhd::Sink::describeControls(wide, ctx), "ANTENNA");
        expect(antenna.has_value() && antenna->setting == "output" && antenna->choices == wide.antennas) << "and the connector the words it takes";
    });

    cases("sink.uhd-describes-the-model-it-drives", [] {
        /*| frame: the description of a closed sink, then of the same sink with a WBX record in
                its probed domain, as a start leaves it, then after the stop gives the unit up,
                and after a read of another unit. No device is opened.
        */
        using capture::uhd::Sink;
        Sink sink{};
        expect(fatal(sink.check({}).has_value()));
        const std::string unread = capture::test::descriptionOf(sink);
        capture::test::keepDescription("uhd-sink-unread.yaml", unread);
        expect(unread == Sink::closedRadio() && unread == capture::description::render(sink.radioDescription())) << "a block no open has run serves the description before a read";
        expect(unread.contains("direction: out\ntitle: \"USRP transmitter\"\n") && !unread.contains("\ncaution:")) << "a transmitter with no caution of the whole document";
        expect(!unread.contains("tx_") && !unread.contains("  device:\n") && !unread.contains("radio_lists")) << "no prefixed key and no family name";

        capture::uhd::DeviceTruth wbx;
        wbx.model = "N210r4";
        wbx.gains.push_back({"PGA0", 0.0, 31.5, 0.5, 0.0});
        wbx.gainMaxDb  = 31.5;
        wbx.gainStepDb = 0.5;
        wbx.antennas   = {"TX/RX"};
        wbx.bwMinHz    = 40.0e6;
        wbx.bwMaxHz    = 40.0e6;
        {
            std::lock_guard lock(sink._probedMutex);
            sink._probed = {.probed = true, .truth = wbx, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6, .channels = 1UZ};
        }
        sink.publishRadio(); // as start() does right after the open
        const std::string open = capture::test::descriptionOf(sink);
        capture::test::keepDescription("uhd-sink-n210-wbx.yaml", open);
        expect(open.contains("title: \"USRP N210r4 transmitter\"\n") && open.contains("      ranges: [[50000000, 2200000000]]\n")) << "the transmit coverage of the model";
        expect(open.contains("    choices: [0]\n")) << "a fixed filter takes only 0";
        const Sink::ProbedDomain b210{.probed = true, .truth = b210Truth(), .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        const std::string        two = capture::description::render(Sink::descriptionFor(b210));
        capture::test::keepDescription("uhd-sink-b210.yaml", two);
        sink.stop();
        expect(capture::test::descriptionOf(sink) == open && capture::description::render(sink.radioDescription()) == open) << "the stop keeps the text of the unit read";
        expect(!sink.check(gr::property_map{{"bandwidth", std::vector<double>{20.0e6}}}).has_value()) << "and the check keeps the unit read, as the text names it";
        {
            std::lock_guard lock(sink._probedMutex);
            sink._probed = b210;
        }
        sink.publishRadio(); // as the next start does after reading another unit
        expect(capture::test::descriptionOf(sink) == two) << "the next read of another unit replaces it";
    });

    cases("sink.uhd-a-value-inside-its-widest-domain-is-taken-or-refused", [] {
        using capture::uhd::Sink;
        capture::test::InsideTally tally;
        Sink                       unread{};
        expect(fatal(unread.check({}).has_value()));
        capture::test::expectDeclares<Sink::Settings, Sink::Status>(unread.radioDescription(), "an unread USRP sink");
        capture::test::expectWidestIsChecked(unread, unread.radioDescription(), "an unread USRP sink", tally);
        expect(unread.check(gr::property_map{{"frequency", std::vector<double>{7.2e9 + 1.0}}}).has_value()) << "a frequency no figure bounds is taken before a read";
        Sink src{};
        expect(fatal(src.set(gr::property_map{{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 100.0e6}}, {"gains", std::vector<double>{0.0, 0.0}}, {"lo_offset", std::vector<double>{0.0, 0.0}}, {"bandwidth", std::vector<double>{0.0, 0.0}}}).has_value()));
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = b210Truth(), .coverage = {{50.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        }
        src.publishRadio(); // as start() does after the read
        src._deviceUp.store(true);
        capture::test::expectDeclares<Sink::Settings, Sink::Status>(src.radioDescription(), "a running two-channel B210 sink", gpsdoKeysAnd({"mimo_locked"}));
        capture::test::expectWidestIsChecked(src, src.radioDescription(), "a running two-channel B210 sink", tally);
        src._deviceUp.store(false);
        // Stopped, the check and the hook keep the domains of the unit the text names, tried on
        // one channel, since a list of channels alone beside two-entry lists is refused for them.
        expect(fatal(src.set(gr::property_map{{"channels", std::vector<gr::Size_t>{0U}}, {"frequency", std::vector<double>{100.0e6}}, {"gains", std::vector<double>{0.0}}, {"lo_offset", std::vector<double>{0.0}}, {"bandwidth", std::vector<double>{0.0}}}).has_value()));
        capture::test::expectWidestIsChecked(src, src.radioDescription(), "a stopped B210 sink", tally);
        tally.expectEachTaken("a USRP sink");
    });

    cases("sink.uhd-the-check-refuses-what-the-unit-does-not-take", [] {
        capture::uhd::Sink sink{};
        expect(!sink.set(gr::property_map{{"gains", std::vector<double>{std::numeric_limits<double>::quiet_NaN()}}}).has_value()) << "a gain that is not a number";
        expect(!sink.set(gr::property_map{{"channels", std::vector<gr::Size_t>{1U, 1U}}}).has_value()) << "a channel listed twice";
        expect(sink.set(gr::property_map{{"frequency", std::vector<double>{7.0e9}}}).has_value()) << "an unprobed sink tests no unit's coverage";
        capture::uhd::DeviceTruth wbx;
        wbx.gains.push_back({"PGA0", 0.0, 31.5, 0.5, 0.0});
        wbx.bwMinHz = 40.0e6;
        wbx.bwMaxHz = 40.0e6;
        {
            std::lock_guard lock(sink._probedMutex);
            sink._probed = {.probed = true, .truth = wbx, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6};
        }
        expect(!sink.check(gr::property_map{{"frequency", std::vector<double>{3.0e9}}}).has_value()) << "a frequency outside the transmit coverage";
        expect(!sink.check(gr::property_map{{"frequency", std::vector<double>{915.0e6}}, {"gain_elements", gr::property_map{{"PGA", 1.0}}}}).has_value()) << "an element the unit does not name";
        expect(!sink.check(gr::property_map{{"frequency", std::vector<double>{915.0e6}}, {"bandwidth", std::vector<double>{20.0e6}}}).has_value()) << "a width on a fixed filter";
        expect(sink.check(gr::property_map{{"frequency", std::vector<double>{915.0e6}}, {"gain_elements", gr::property_map{{"PGA0", 10.0}}}}).has_value()) << "and what the unit takes passes";
        {
            std::lock_guard lock(sink._probedMutex);
            sink._probed.truth.antennas = {"TX/RX"};
        }
        expect(!sink.check(gr::property_map{{"frequency", std::vector<double>{915.0e6}}, {"output", std::vector<std::string>{"RX2"}}}).has_value()) << "a connector the unit does not list, as on the source";
        expect(sink.check(gr::property_map{{"frequency", std::vector<double>{915.0e6}}, {"output", std::vector<std::string>{"TX/RX"}}}).has_value()) << "and one it lists passes";
    });
    cases("sink.uhd-a-per-channel-list-holds-one-entry-per-channel", [] {
        capture::uhd::Sink sink{};
        expect(!sink.set(gr::property_map{{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{915.0e6, 916.0e6}}, {"gains", std::vector<double>{10.0, 20.0}}}).has_value())
            << "two channels beside one LO offset and one filter width are refused";
        expect(fatal(sink.set(gr::property_map{{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{915.0e6, 916.0e6}}, {"gains", std::vector<double>{10.0, 20.0}}, {"lo_offset", std::vector<double>{0.0, 0.0}},
                                              {"bandwidth", std::vector<double>{0.0, 0.0}}}).has_value()))
            << "two channels take two centers, two gains, two offsets and two widths";
        for (const char* key : {"lo_offset", "bandwidth"}) {
            expect(!sink.set(gr::property_map{{key, std::vector<double>{0.0}}}).has_value()) << "one" << key << "for two channels is refused";
        }
        expect(!sink.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA0", 10.0}}}}).has_value()) << "and an element gain for one channel of two";
        expect(sink.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA0", std::vector<double>{10.0, 20.0}}}}}).has_value()) << "a list of one per channel passes";
        expect(sink.set(gr::property_map{{"gain_elements", gr::property_map{}}}).has_value());
        expect(sink.settings.frequency.value == std::vector<double>{915.0e6, 916.0e6} && sink.settings.gains.value == std::vector<double>{10.0, 20.0}) << "and hold one entry each";
        expect(!sink.set(gr::property_map{{"frequency", std::vector<double>{915.0e6}}}).has_value()) << "one center for two channels is refused";
        expect(!sink.set(gr::property_map{{"gains", std::vector<double>{10.0}}}).has_value()) << "and one gain";
        expect(!sink.set(gr::property_map{{"output", std::vector<std::string>{"TX/RX"}}}).has_value()) << "and one connector";
        expect(sink.set(gr::property_map{{"output", std::vector<std::string>{"TX/RX", "TX/RX"}}}).has_value()) << "a connector per channel passes";

        // The gain applier bounds each entry and holds it for its channel.
        sink._openTruth.gainMinDb = 0.0;
        sink._openTruth.gainMaxDb = 89.75;
        sink._channels            = {0UZ, 1UZ};
        sink._deviceUp.store(true);
        expect(fatal(sink.set(gr::property_map{{"gains", std::vector<double>{100.0, 20.0}}}).has_value()));
        expect(sink.settings.gains.value == std::vector<double>{89.75, 20.0}) << "each channel's gain inside the range, in channel order";
        sink._deviceUp.store(false);
    });
    cases("sink.uhd-a-b2xx-holds-one-lo-and-one-filter-for-the-direction", [] {
        using capture::uhd::Sink;
        const auto placeOf = [](const capture::description::Document& doc, const char* key) {
            const bool whole  = std::ranges::any_of(doc.whole, [key](const capture::description::Setting& s) { return s.key == key && s.shared; });
            const auto groups = std::ranges::count_if(doc.channel, [key](const capture::description::Channel& c) { return std::ranges::any_of(c.settings, [key](const auto& s) { return s.key == key; }); });
            return std::pair{whole, groups};
        };
        const gr::property_map two{{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 100.0e6}}, {"gains", std::vector<double>{0.0, 0.0}}, {"lo_offset", std::vector<double>{0.0, 0.0}},
            {"bandwidth", std::vector<double>{0.0, 0.0}}};
        Sink b210{};
        expect(fatal(b210.set(two).has_value()));
        {
            std::lock_guard lock(b210._probedMutex);
            b210._probed = {.probed = true, .truth = b210Truth(), .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        }
        const capture::description::Document doc = b210.radioDescription();
        for (const char* key : {"frequency", "lo_offset", "bandwidth"}) {
            expect(placeOf(doc, key) == std::pair{true, std::ptrdiff_t{0}}) << key << "stands under common on a B210";
        }
        expect(b210.check(gr::property_map{{"gains", std::vector<double>{1.0, 1.0}}}).has_value()) << "the lists set before the read stand beside a batch that leaves them";
        expect(b210.check(gr::property_map{{"frequency", std::vector<double>{101.0e6}}}).has_value()) << "one frequency for two channels is taken";
        expect(b210.set(gr::property_map{{"bandwidth", std::vector<double>{20.0e6}}}).has_value()) << "and so is one width";
        expect(!b210.check(gr::property_map{{"frequency", std::vector<double>{100.0e6, 2.0e9}}}).has_value()) << "two frequencies are refused";
        expect(!b210.check(gr::property_map{{"lo_offset", std::vector<double>{0.0, 100.0e3}}}).has_value()) << "and so are two LO offsets";
        expect(!b210.check(gr::property_map{{"bandwidth", std::vector<double>{20.0e6, 10.0e6}}}).has_value()) << "and two widths";

        capture::uhd::DeviceTruth x310 = b210Truth();
        x310.model                     = "X310";
        Sink other{};
        expect(fatal(other.set(two).has_value()));
        {
            std::lock_guard lock(other._probedMutex);
            other._probed = {.probed = true, .truth = x310, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        }
        expect(placeOf(other.radioDescription(), "bandwidth") == std::pair{false, std::ptrdiff_t{2}}) << "an X310 states a filter in each channel group";
        expect(!other.check(gr::property_map{{"bandwidth", std::vector<double>{20.0e6}}}).has_value()) << "and refuses one width for two channels";
    });
    cases("sink.uhd-a-b205mini-states-and-takes-the-range-uhd-reports", [] {
        // A sink that reads the B205mini stand-in, whose frontend UHD reports as 50 MHz to 6 GHz, at 4 MS/s and then at 2 MS/s, and keeps the unit as a start keeps it.
        using capture::uhd::Sink;
        capture::uhd::test::B205miniUnit unit;
        Sink                             sink{};
        expect(fatal(sink.check({}).has_value()));
        Sink::Settings cfg;
        for (const double rate : {4.0e6, 2.0e6}) {
            unit.rateHz = rate;
            capture::uhd::readTruthInto(unit, sink._openTruth, capture::uhd::Direction::Transmit);
            sink._freqRanges   = sink._openTruth.freqRanges;
            sink._rateActualHz = rate;
            cfg.sample_rate    = rate;
            sink.publishTakenAtOpen(cfg);
            sink.publishRadio();
            expect(capture::test::descriptionOf(sink).contains("ranges: [[50000000, 6000000000]]\n")) << "the text states the frontend's range UHD reports, at" << rate;
        }
        const std::string text = capture::test::descriptionOf(sink);
        capture::test::keepDescription("uhd-sink-b205mini.yaml", text);
        expect(text.contains("ranges: [[0, 0], [200000, 56000000]]\n")) << "and the filter it reports";

        const auto below = sink.check(gr::property_map{{"frequency", std::vector<double>{49.5e6}}});
        expect(!below.has_value()) << "49.5 MHz, inside the widened coverage and below the frontend, is refused";
        expect(sink.check(gr::property_map{{"frequency", std::vector<double>{50.0e6}}}).has_value()) << "50 MHz is taken";
        expect(sink.set(gr::property_map{{"frequency", std::vector<double>{60.0e6}}}).has_value()) << "60 MHz is taken";
        expect(sink.set(gr::property_map{{"gains", std::vector<double>{20.0}}}).has_value()) << "and a later batch beside it is taken";
        expect(heldAs<std::vector<double>>(sink, "frequency") == std::optional<std::vector<double>>{std::vector<double>{60.0e6}}) << "with 60 MHz still held";

        const auto refused = sink.check(gr::property_map{{"frequency", std::vector<double>{40.0e6}}});
        expect(!refused.has_value()) << "40 MHz is refused";
        expect(sink.set(gr::property_map{{"gains", std::vector<double>{10.0}}}).has_value()) << "once: the next batch is taken";
        const auto offset = sink.check(gr::property_map{{"frequency", std::vector<double>{5999.5e6}}, {"lo_offset", std::vector<double>{1.0e6}}});
        expect(!offset.has_value()) << "a center whose offset carries the frontend past 6 GHz is refused";
    });
    cases("sink.uhd-a-held-value-is-tested-only-where-a-call-changes-it", [] {
        // A sink set to 40 MHz before any read, then read as a B210 whose coverage UHD states as 49 MHz to 6001 MHz.
        using capture::uhd::Sink;
        Sink sink{};
        expect(fatal(sink.set(gr::property_map{{"frequency", std::vector<double>{40.0e6}}}).has_value())) << "a closed sink takes 40 MHz";
        {
            std::lock_guard lock(sink._probedMutex);
            sink._probed = {.probed = true, .truth = b210Truth(), .coverage = {{49.0e6, 6001.0e6}}, .rateHz = 2.0e6, .channels = 2UZ};
        }
        expect(sink.check(gr::property_map{{"gains", std::vector<double>{10.0}}}).has_value()) << "a gain batch beside the held 40 MHz is taken";
        expect(!sink.check(gr::property_map{{"frequency", std::vector<double>{45.0e6}}}).has_value()) << "a batch that moves it to 45 MHz is refused";
    });
    cases("sink.uhd-an-unread-sink-states-no-figure-of-the-unit", [] {
        using capture::uhd::Sink;
        Sink                                  sink{};
        const capture::description::Document doc     = sink.radioDescription();
        const auto                            noBound = [](const std::vector<capture::description::Setting>& in, std::string_view key) {
            const auto it = std::ranges::find(in, key, &capture::description::Setting::key);
            return it != in.end() && it->takes.kind == capture::description::Domain::Kind::text && it->takes.entryKeys.empty();
        };
        expect(noBound(doc.whole, "sample_rate") && noBound(doc.whole, "channels")) << "the rate and the channels state no domain before a read";
        expect(fatal(!doc.channel.empty()));
        expect(noBound(doc.channel.front().settings, "frequency") && noBound(doc.channel.front().settings, "bandwidth")) << "nor do the frequency and the filter";
        expect(sink.check(gr::property_map{{"channels", std::vector<gr::Size_t>{5U}}}).has_value()) << "channel 5 is taken before a read";
        expect(sink.check(gr::property_map{{"frequency", std::vector<double>{8.0e9}}}).has_value()) << "and so is 8 GHz";
    });
    cases("sink.uhd-a-subdev-batch-is-not-held-to-the-old-channel-count", [] {
        using capture::uhd::Sink;
        capture::uhd::DeviceTruth x310 = b210Truth();
        x310.model                     = "X310";
        Sink sink{};
        expect(fatal(sink.check({}).has_value()));
        {
            std::lock_guard lock(sink._probedMutex);
            sink._probed = {.probed = true, .truth = x310, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 1UZ};
        }
        gr::property_map two{{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 100.0e6}}, {"gains", std::vector<double>{0.0, 0.0}}, {"lo_offset", std::vector<double>{0.0, 0.0}},
            {"bandwidth", std::vector<double>{0.0, 0.0}}};
        expect(!sink.check(two).has_value()) << "two channels under the spec read are refused";
        two.insert_or_assign("subdev", std::string("A:0 B:0"));
        expect(sink.check(two).has_value()) << "and taken in the batch that changes the spec";
    });
    cases("sink.uhd-a-stop-keeps-the-unit-read-until-the-device-changes", [] {
        capture::uhd::Sink        sink{};
        expect(fatal(sink.check({}).has_value()));
        capture::uhd::DeviceTruth one;
        one.model        = "N210r4";
        one.clockSources = {"internal", "external"};
        one.mclkMinHz    = 100.0e6;
        one.mclkMaxHz    = 100.0e6;
        one.gains.push_back({"PGA", 0.0, 89.75, 0.25, 0.0});
        {
            std::lock_guard lock(sink._probedMutex);
            sink._probed = {.probed = true, .truth = one, .coverage = {}, .rateHz = 0.0, .channels = 1UZ};
        }
        sink.publishRadio(); // as start() does after the read
        const std::string read = capture::test::descriptionOf(sink);
        expect(!sink.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA0", 10.0}}}}).has_value()) << "a probed unit refuses an element it does not name";
        std::ignore = sink.hardwareTeardown();
        expect(capture::test::descriptionOf(sink) == read) << "the stop keeps the text of the unit read";
        expect(!sink.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA0", 10.0}}}}).has_value()) << "and the check keeps its elements";
        expect(!sink.set(gr::property_map{{"channels", std::vector<gr::Size_t>{1U}}}).has_value()) << "a channel the unit does not offer is refused while stopped";
        expect(!sink.set(gr::property_map{{"clock_source", std::string("gpsdo")}}).has_value()) << "and a reference it does not list";
        expect(!sink.set(gr::property_map{{"master_clock_rate", 50.0e6}}).has_value()) << "and a clock outside its range";
        expect(fatal(sink.set(gr::property_map{{"device_parameter", std::string("serial=other")}}).has_value())) << "another device is set";
        expect(sink.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA0", 10.0}}}, {"channels", std::vector<gr::Size_t>{1U}}, {"clock_source", std::string("gpsdo")}}).has_value())
            << "the check reads no unit at once: the next unit's element, channel and reference pass until its open";
        expect(capture::test::descriptionOf(sink) == read) << "the text stays until a start, since the hook publishes nothing";
        sink.forgetOtherUnit(); // as start() does at its entry
        expect(capture::test::descriptionOf(sink) == capture::uhd::Sink::closedRadio()) << "where it goes back to no unit";
        expect(fatal(sink.set(gr::property_map{{"device_parameter", std::string{}}}).has_value()));
        expect(sink.check(gr::property_map{{"gain_elements", gr::property_map{{"PGA0", 10.0}}}}).has_value()) << "and the unit forgotten stays forgotten under the first device_parameter";
    });
    cases("sink.uhd-a-send-takes-the-span-up-to-the-cap", [] {
        using capture::uhd::Sink;
        expect(Sink::sendCapSamples(61.44e6, 2040UZ) == 301UZ * 2040UZ) << "10 ms at 61.44 MS/s in whole frames of a B205mini's 2040 samples";
        expect(Sink::sendCapSamples(61.44e6, 2040UZ) <= 614400UZ && Sink::sendCapSamples(61.44e6, 2040UZ) > 614400UZ - 2040UZ) << "within one frame of the 10 ms";
        expect(Sink::sendCapSamples(250.0e3, 2040UZ) == 2040UZ) << "and never below one frame where 10 ms is less";
        expect(Sink::sendCapSamples(0.0, 363UZ) == 363UZ) << "one frame where no rate is in force";
        expect(Sink::sendCapSamples(1.0e6, 0UZ) == 10000UZ) << "and 10 ms alone where the streamer states no frame";

        /*| frame: a queue of 65536 at 1 MS/s over a stand-in stating a 363-sample frame, so the cap
                is 27 frames, 9801 samples. The 30000 samples staged start 5536 samples before the
                queue's end, and the drain runs on this thread until the stand-in holds them all.
        */
        Sink sink{};
        capture::resizeRing(sink._ring, 65536UZ);
        sink._ring.head.store(60000UZ);
        sink._ring.tail.store(60000UZ);
        std::vector<std::complex<float>> staged(30000UZ);
        for (std::size_t i = 0UZ; i < staged.size(); ++i) {
            staged[i] = {static_cast<float>(i % 1000UZ) / 1000.0f, 0.0f};
        }
        expect(sink.stage(staged.data(), staged.size()) == staged.size()) << "the queue takes every staged sample";
        sink._maxSendSamples = 363UZ;
        sink._rateActualHz   = 1.0e6;
        sink.publishSendCapLocked();
        auto stream  = std::make_shared<RecordingStream>(sink, staged.size());
        sink._stream = stream;
        sink._drain.clearStop();
        sink.drainLoop();
        sink._stream.reset();

        expect(stream->placed == staged) << "every sample reaches the streamer once and in order";
        expect(fatal(!stream->sendSizes.empty()));
        expect(stream->sendSizes.front() == 5536UZ) << "the first send ends at the queue's end";
        expect(std::ranges::max(stream->sendSizes) <= 9801UZ) << "and no send holds more than the cap";
    });

    cases("sink.uhd-the-queue-follows-its-settings", [] {
        using capture::uhd::Sink;
        Sink sink{};
        sink._maxSendSamples = 2040UZ;
        sink._rateActualHz   = 61.44e6;
        sink.takeQueueBoundLocked();
        expect(sink.ringWantSamplesLocked() == (1UZ << 24)) << "the default settings hold a quarter second at 61.44 MS/s";
        sink._rateActualHz = 2.0e9;
        expect(sink.ringWantSamplesLocked() * sizeof(std::complex<float>) == (4UZ << 30)) << "and a quarter second of CF32 at 2 GS/s, 4 GiB";

        sink.settings.queue_duration  = 0.05;
        sink.settings.queue_max_bytes = 64.0 * 1024.0 * 1024.0;
        expect(sink.ringWantSamplesLocked() * sizeof(std::complex<float>) == (4UZ << 30)) << "a setting reaches the queue at the next sizing and not before";
        sink.takeQueueBoundLocked();
        expect(sink.ringWantSamplesLocked() * sizeof(std::complex<float>) == (64UZ << 20)) << "the byte ceiling caps the queue at 2 GS/s";
        sink._rateActualHz = 8.0e6;
        expect(sink.ringWantSamplesLocked() == (1UZ << 19)) << "and the duration sets it where the ceiling does not bind";
    });

    cases("sink.uhd-the-stop-bound-reads-the-stated-buffer", [] {
        using capture::uhd::Sink;
        expect(Sink::deviceHeldBytesFor(::uhd::device_addr_t("serial=30D3AB9,type=b200")) == Sink::kDeviceHeldBytes) << "an address that states no send buffer takes 1 MiB";
        expect(Sink::deviceHeldBytesFor(::uhd::device_addr_t("addr=192.168.10.3,send_buff_size=4194304")) == 4194304UZ) << "an address that states one takes it";
        expect(Sink::deviceHeldBytesFor(::uhd::device_addr_t("send_buff_size=0")) == Sink::kDeviceHeldBytes) << "a stated zero takes 1 MiB";
        expect(Sink::deviceHeldBytesFor(::uhd::device_addr_t("send_buff_size=lots")) == Sink::kDeviceHeldBytes) << "and so does a value that is not a number";

        Sink stated{};
        stated.settings.send_buff_size = 4194304.0;
        expect(Sink::deviceHeldBytesFor(stated.openAddress()) == 4194304UZ) << "the block's own send_buff_size reaches the address the bound reads";

        // The host's send frames count where the address states both keys, as the B2xx rule's does.
        const ::uhd::device_addrs_t b205{::uhd::device_addr_t("type=b200,serial=30D3AB9")};
        const auto rule = capture::uhd::withB2xxTransport(capture::uhd::Direction::Transmit, Sink{}.openAddress().to_string(), 61.44e6, "sc16", 1UZ, [&b205](const std::string&) { return b205; });
        expect(Sink::deviceHeldBytesFor(::uhd::device_addr_t(rule.kwargs)) == Sink::kDeviceHeldBytes + 513UZ * 8176UZ) << "the rule's 513 frames of 8176 bytes at 61.44 MS/s add to the 1 MiB: " << rule.kwargs;
        expect(Sink::deviceHeldBytesFor(::uhd::device_addr_t("send_buff_size=4194304,num_send_frames=64,send_frame_size=8176")) == 4194304UZ + 64UZ * 8176UZ) << "and to a stated send buffer";
        expect(Sink::deviceHeldBytesFor(::uhd::device_addr_t("num_send_frames=64")) == Sink::kDeviceHeldBytes) << "a count with no frame size stated adds nothing";

        constexpr std::size_t kHeld = 4UZ << 20;
        expect(Sink::burstAckBoundMs(250.0e3, "sc16", kHeld) == capture::playOutMs(kHeld / 4UZ, 250.0e3)) << "the wait is the play-out of the stated buffer";
        expect(Sink::burstAckBoundMs(250.0e3, "sc16", kHeld) > Sink::burstAckBoundMs(250.0e3, "sc16")) << "longer than the 1 MiB a device stating none is given";

        const auto stream = std::make_shared<StreamStandIn>();
        Sink       unconfirmed{};
        unconfirmed._bursting.store(true);
        unconfirmed.endBurstAtStop(stream, 61.44e6, "sc16", kHeld);
        expect(unconfirmed.stopBurstEnd() == Sink::BurstEnd::Unconfirmed) << "a stop whose acknowledgment never came";
        expect(unconfirmed.unconfirmedByFlushBoundSamples() == kHeld / 4UZ) << "states the stated buffer as what the device can still hold";
    });

    cases("sink.uhd-the-queue-follows-the-rate", [] {
        using capture::uhd::Sink;
        // Every wait this block makes is sized from the queue, and the queue is a quarter of a
        // second at the rate in force. A floor of 2^19 samples is that quarter second at
        // 2 MS/s and 2.62 s at the 250 kS/s a B205mini also runs, and a stop would then cost
        // that.
        constexpr std::size_t kUsbSend = 2040UZ; // a B205mini's streamer
        constexpr std::size_t kNetSend = 363UZ;  // an N210's
        expect(capture::uhd::Sink::ringFloorSamples(kUsbSend) == 8UZ * kUsbSend) << "the floor is eight of the streamer's own maximum send";
        expect(capture::uhd::Sink::ringFloorSamples(kNetSend) == 4096UZ) << "a streamer whose send is small takes the block's own least queue";
        expect(capture::uhd::Sink::ringFloorSamples(0UZ) == 4096UZ) << "as does one that states no maximum at all";

        // The floor binds at and below four times the floor, whatever the maximum send. Stated
        // against the send instead, the rule holds only where eight sends reach 4096 samples.
        expect(capture::ringSamplesFor(65280.0, capture::uhd::Sink::ringFloorSamples(kUsbSend)) == 16384UZ) << "a B205mini's floor binds at 65280 S/s, four times itself";
        expect(capture::ringSamplesFor(65280.0 * 1.01, capture::uhd::Sink::ringFloorSamples(kUsbSend)) == 32768UZ) << "and the rate's own quarter second binds above it";
        expect(capture::ringSamplesFor(16384.0, capture::uhd::Sink::ringFloorSamples(kNetSend)) == 4096UZ) << "which the floor binds at";
        expect(capture::ringSamplesFor(16384.0 * 1.01, capture::uhd::Sink::ringFloorSamples(kNetSend)) == 8192UZ) << "and not above";

        bool everyRateIsQuick       = true;
        bool everyRateCoversThePark = true;
        for (const double rate : {195312.5, 250000.0, 1.0e6, 2.0e6, 2.1e6, 8.0e6, 20.0e6, 61.44e6}) {
            const std::size_t queue  = capture::ringSamplesFor(rate, capture::uhd::Sink::ringFloorSamples(kUsbSend));
            const double      heldMs = 1000.0 * static_cast<double>(queue) / rate;
            if (heldMs > 800.0) {
                everyRateIsQuick = false;
            }
            if (heldMs < 100.0) {
                everyRateCoversThePark = false;
            }
        }
        expect(everyRateIsQuick) << "no rate these radios run holds more than eight hundred milliseconds of queue";
        expect(everyRateCoversThePark) << "and every one of them holds more than the scheduler's hundred-millisecond park";

        const std::size_t slow = capture::ringSamplesFor(250000.0, capture::uhd::Sink::ringFloorSamples(kUsbSend));
        expect(1000.0 * static_cast<double>(slow) / 250000.0 < 400.0) << "a quarter of a second at 250 kS/s rather than the 2.6 s a fixed floor holds";
        expect(capture::ringSamplesFor(250000.0) > slow) << "which is the floor a radio running no slower than 2 MS/s keeps";
        expect(capture::playOutMs(slow, 250000.0).count() < 800) << "so the play-out a stop waits for stays inside eight hundred milliseconds";
    });

    cases("sink.uhd-a-held-stop-ends-at-once", [] {
        // The drain parks on the hold and takes nothing out of the ring, so a wait for the
        // queue to reach the air cannot end by the queue emptying: it would run its whole
        // deadline and leave the queue exactly where it was. A stop under a hold is a discard,
        // and the samples it leaves are counted as unsent.
        capture::uhd::Sink                       sink{};
        const std::vector<std::complex<float>> staged(4096, std::complex<float>{0.25f, -0.25f});
        expect(capture::writeWhatFits(sink._ring, staged.data(), staged.size()) == staged.size()) << "the queue holds what the work calls staged";
        // At 1 S/s the deadline is past an hour, so a stop that waits fails at the test's timeout.
        expect(capture::playOutMs(staged.size(), 1.0) > std::chrono::hours(1)) << "and a wait for it at 1 S/s would outlast the test";

        sink._held.store(true);
        sink.playOutAt(1.0);
        expect(capture::ringFill(sink._ring) == staged.size()) << "a stop made while the carrier is held returns and leaves the queue for the stop to count as unsent";
    });

    cases("sink.uhd-a-failed-start-ends-the-run", [] {
        // A transmit graph whose radio does not open, run the way a program's main() runs one.
        expect(fatal(capture::uhd::test::uhdRefusesAddress())) << "UHD's parser refuses the address, so no device is asked for";
        gr::Graph flow;
        auto&     feed = flow.emplaceBlock<ZeroFeed>();
        auto&     sink = flow.emplaceBlock<capture::uhd::Sink>({{"device_parameter", std::string("a=b=c")}});
        expect(flow.connect<"out", "in">(feed, sink).has_value()) << "the feed wires to the sink";
        const RunEnd end = runToEnd(std::move(flow));
        expect(end.returned) << "runAndWait() returns by itself";
        expect(end.failed) << "and fails, since the sink never opened";
        expect(!end.error.empty()) << "with an error";
        expect(!end.errors.empty()) << "and on the message plane";
    });

    cases("sink.uhd-a-release-runs-behind-the-stop", [] {
        /*| frame: the case hands over two shared pointers in place of a streamer and a device.
                Each deleter sleeps 300 ms and records its place in the order. No device is
                opened.
        */
        auto order  = std::make_shared<std::vector<int>>();
        auto guard  = std::make_shared<std::mutex>();
        auto slow   = [order, guard](int id) {
            return std::shared_ptr<int>(new int(id), [order, guard](int* p) {
                std::this_thread::sleep_for(std::chrono::milliseconds(300));
                std::lock_guard lock(*guard);
                order->push_back(*p);
                delete p;
            });
        };
        auto stream = slow(1);
        auto device = slow(2);

        capture::uhd::releaseLater(std::move(stream), std::move(device));
        expect(stream == nullptr && device == nullptr) << "the caller holds nothing of the device once it has handed it over";
        {
            std::lock_guard lock(*guard);
            expect(order->empty()) << "the release is still running when the stop returns";
        }

        capture::uhd::awaitReleases();
        std::lock_guard lock(*guard);
        expect(*order == std::vector<int>{1, 2}) << "the streamer goes before the device";
    });

    cases("sink.uhd-the-release-ends-before-the-library-at-exit", [] {
        /*| frame: the case forks a child that hands a release off and leaves main at once, as
                a program does right after a stop. The child makes the registry first, as the
                wait ahead of every open makes it, and a static object after it, as the vendor
                library's open makes its own. The release writes 'r' to a pipe when it ends, and
                the static object writes 'l' when it is destroyed.
        */
        int ends[2] = {-1, -1};
        expect(pipe(ends) == 0) << "the pipe opens";
        std::fflush(nullptr);
        const pid_t child = fork();
        if (child == 0) {
            close(ends[0]);
            std::ignore = std::freopen("/dev/null", "w", stdout);
            std::ignore = std::freopen("/dev/null", "w", stderr);
            static int out = ends[1];
            struct Library {
                ~Library() {
                    const char c = 'l';
                    std::ignore  = write(out, &c, 1);
                }
            };
            capture::uhd::awaitReleases();
            static Library library;
            capture::uhd::releaseLater(std::shared_ptr<int>(new int(0), [](int* p) {
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                const char c = 'r';
                std::ignore  = write(out, &c, 1);
                delete p;
            }));
            std::exit(0);
        }
        close(ends[1]);
        std::string order;
        char        c = 0;
        while (read(ends[0], &c, 1) == 1) {
            order += c;
        }
        close(ends[0]);
        int status = 0;
        expect(waitpid(child, &status, 0) == child && WIFEXITED(status) && WEXITSTATUS(status) == 0) << "the child leaves main and exits cleanly";
        expect(order == std::string("rl")) << "the release ends before the library's static objects go, read " << order;
    });

    cases("sink.uhd-a-rate-read-back-that-fails-states-no-rate", [] {
        int        reads = 0;
        const auto once  = capture::uhd::writeRateWith(
            8.0e6, [](double) {},
            [&reads]() -> double {
                if (reads++ == 0) {
                    throw std::runtime_error("busy");
                }
                return 8.0e6;
            },
            capture::uhd::Direction::Transmit, "case");
        expect(once.landed) << "the write went through";
        expect(once.heldHz == 0.0 && reads == 1) << "and a read-back that failed states no rate, read once under its own words";
        expect(!capture::uhd::filterFollowsRate(once, 0.2e6, 56.0e6)) << "so no filter follows a rate nobody read";
        expect(capture::uhd::filterFollowsRate({.landed = true, .heldHz = 8.0e6}, 0.2e6, 56.0e6)) << "a landed write that was read back moves the filter";
        expect(!capture::uhd::filterFollowsRate({.landed = true, .heldHz = 8.0e6}, 40.0e6, 40.0e6)) << "a fixed filter takes no write";
        expect(!capture::uhd::filterFollowsRate({.landed = false, .heldHz = 8.0e6}, 0.2e6, 56.0e6)) << "nor does a refused rate";
        expect(!capture::uhd::rateWriteSettled(once)) << "a landed write nobody read back settles no rate, so the next replay writes it again";
        expect(!capture::uhd::rateWriteSettled({.landed = false, .heldHz = 2.0e6})) << "and neither does a refused one";
        expect(capture::uhd::rateWriteSettled({.landed = true, .heldHz = 2.0e6})) << "a landed write read back settles it";

        // The sink's rate applier: the first write lands and its read-back fails.
        int        writes = 0;
        const auto flaky  = [&writes](double hz) { return capture::uhd::RateWrite{.landed = true, .heldHz = writes++ == 0 ? 0.0 : hz}; };
        capture::uhd::DeviceTruth b205;
        b205.mclkMinHz = 220.0e3;
        b205.mclkMaxHz = 61.44e6;
        b205.rates     = {{2.0e6, 2.0e6}};
        capture::uhd::Sink sink{};
        sink.settings.sample_rate = 2.0e6;
        sink._openTruth           = b205;
        expect(sink.applyRateWith(flaky) && writes == 1) << "a landed write nobody read back";
        expect(sink.applyRateWith(flaky) && writes == 2) << "is written again at the next replay";
    });

    cases("sink.uhd-a-control-writes-through-its-setting", [] {
        /*| frame: a sink whose device is up with no handle behind it. The hook's appliers write
                no device, and the bounds are assigned from the record the open read.
        */
        capture::uhd::Sink sink{};
        sink._openTruth.antennas  = {"TX/RX", "RX2"};
        sink._openTruth.antenna   = "TX/RX";
        sink._openTruth.gainMinDb = 0.0;
        sink._openTruth.gainMaxDb = 89.75;
        sink._openTruth.gains.push_back({"PGA", 0.0, 89.75, 0.25, 10.0});
        markUp(sink);
        expect(fatal(sink.set(gr::property_map{{"gains", std::vector<double>{20.0}}}).has_value())) << "a host sets the overall gain";
        expect(sink.settings.gains->size() == 1UZ && sink.settings.gains->front() == 20.0) << "through gains";
        expect(fatal(sink.set(gr::property_map{{"gains", std::vector<double>{200.0}}}).has_value()));
        expect(sink.settings.gains->front() == 89.75) << "bounded by the range the device states";
        expect(fatal(sink.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA", 100.0}}}}).has_value())) << "a host sets an element";
        expect(capture::uhd::numbersIn(sink.settings.gain_elements.value.at("PGA")) == std::optional<std::vector<double>>{std::vector<double>{89.75}}) << "bounded by the element's range";
        sink._deviceUp.store(false);
    });

    cases("sink.uhd-states-the-rate-in-force", [] {
        /*| frame: an N210's transmit truth, a fixed 100 MHz clock stating its divisors. The
                block holds no device: the rate write is the stand-in the case passes, which
                lands the rate written and reads back a quarter hertz off it, as a device's
                rate grid does, and the start's statement of what the open device took runs on
                what that write left. The stop runs on a block that holds no unit.
        */
        capture::uhd::DeviceTruth n210;
        n210.mclkMinHz     = 100.0e6;
        n210.mclkMaxHz     = 100.0e6;
        n210.mclkHz        = 100.0e6;
        n210.linkBytesPerS = 125.0e6;
        n210.freqRanges    = {{50.0e6, 2.2e9}};
        for (int n = 1; n <= 512; ++n) {
            const double r = 100.0e6 / static_cast<double>(n);
            n210.rates.emplace_back(r, r);
        }
        capture::uhd::Sink sink{};
        expect(fatal(sink.set(gr::property_map{{"sample_rate", 8.0e6}}).has_value())) << "the setup, which a Status value waits for";
        const auto rateNotStated = [&sink] {
            const auto rate = heldAs<double>(sink, "current_sample_rate");
            return rate.has_value() && std::isnan(*rate);
        };
        expect(rateNotStated()) << "a block never started states no rate";
        sink._openTruth = n210;
        expect(fatal(sink.configureOpenDeviceLocked(sink.settings, [](double hz) { return capture::uhd::RateWrite{.landed = true, .heldHz = hz + 0.25}; }).empty())) << "the rate lands";
        sink.publishTakenAtOpen(sink.settings);
        const auto rate = sink.get("current_sample_rate");
        expect(heldAs<double>(sink, "current_sample_rate") == std::optional<double>{100.0e6 / 12.0 + 0.25}) << "a running block states the rate the device reads back, interpolation 12 off its grid, whatever the setting carries";
        expect(rate.has_value() && rate->reason == capture::text::kNearestRate) << "with the nearest rate as its reason";
        sink.stop();
        expect(rateNotStated()) << "and a stopped block states none";
    });

    cases("sink.uhd-a-stop-ends-the-reference-wait", [] {
        using namespace std::chrono;
        // The shared wait ends when its live predicate falls, well inside its limit.
        SensorStandIn external;
        external.clockSource = "external";
        external.lockAfter   = -1; // a reference that never locks
        // The predicate falls after the third read: a stop made during the wait.
        const auto wait = capture::uhd::waitForReference(external, "test", 60000.0, 1.0, [&external] { return external.refReads < 3; });
        expect(wait.waited && !wait.locked && wait.stopped) << "a stop ends the wait and the wait says a stop ended it";
        expect(external.refReads == 3) << "with no read after the poll that saw it";
        SensorStandIn unlocked;
        unlocked.clockSource = "external";
        unlocked.lockAfter   = -1;
        const auto full      = capture::uhd::waitForReference(unlocked, "test", 40.0, 5.0);
        expect(!full.stopped && !full.locked && full.waitedMs >= 40.0) << "with nothing ending it the wait runs to its limit";

        // The block's teardown lowers the predicate before anything else and then waits for a
        // start's wait to let go of its handle.
        capture::uhd::Sink sink{};
        expect(sink.referenceWaitLive()) << "a block that is not stopping lets the wait run";
        std::unique_lock  held(sink._startMutex); // a start inside its wait, holding the snapshot
        std::atomic<bool> returned{false};
        std::thread       stopping([&sink, &returned] {
            sink.stop();
            returned.store(true);
        });
        const auto deadline = steady_clock::now() + seconds(5);
        while (sink.referenceWaitLive() && steady_clock::now() < deadline) {
            std::this_thread::sleep_for(milliseconds(1));
        }
        expect(!sink.referenceWaitLive()) << "the teardown lowers the answer first";
        expect(!returned.load()) << "and waits for the wait to let go of its handle";
        held.unlock();
        stopping.join();
        expect(returned.load()) << "then goes on to release the device";
    });

    cases("sink.uhd-an-address-that-pins-the-clock-fixes-the-ladder", [] {
        /*| frame: a B205mini opened with master_clock_rate in its address. The device still states
                its whole clock range, and its rate set is the ladder of the 30.72 MHz clock the
                key fixed.
        */
        capture::uhd::DeviceTruth b205;
        b205.mclkMinHz = 220'000.0;
        b205.mclkMaxHz = 61'440'000.0;
        b205.mclkHz    = 30.72e6;
        for (int n = 1; n <= 256; ++n) {
            const double r = 30.72e6 / static_cast<double>(n);
            b205.rates.emplace_back(r, r);
        }
        expect(capture::uhd::clockInForceAtOpen(::uhd::device_addr_t("type=b200,master_clock_rate=30720000"), b205) == 30.72e6) << "the key fixes the clock the device read";
        expect(capture::uhd::clockInForceAtOpen(::uhd::device_addr_t("type=b200"), b205) == 0.0) << "an address without it leaves the clock to UHD";

        // The sink's address carries its setting, and the rate it hands the device follows.
        capture::uhd::Sink sink{};
        sink.settings.device_parameter  = std::string("type=b200");
        sink.settings.master_clock_rate = 30.72e6;
        sink._openTruth        = b205;
        sink.takeClockInForceLocked();
        expect(sink.rateToWrite(2.0e6) == 30.72e6 / 16.0) << "2 MS/s lands on the even decimation 16 rather than on 15, odd";
        capture::uhd::Sink chosen{};
        chosen.settings.device_parameter = std::string("type=b200");
        chosen._openTruth       = b205;
        chosen.takeClockInForceLocked();
        expect(chosen.rateToWrite(2.0e6) == 2.0e6) << "with no key UHD chooses a clock for the request";

        // A second open in one process: the device's own node says whether the clock is fixed, whatever this address carries.
        b205.autoTickRate = false; // the first open's key fixed the clock
        expect(capture::uhd::clockInForceAtOpen(::uhd::device_addr_t("type=b200"), b205) == 30.72e6) << "a clock the device says is fixed is fixed, with no key in this address";
        b205.autoTickRate = true; // the first open carried no key, and this one's is ignored
        expect(capture::uhd::clockInForceAtOpen(::uhd::device_addr_t("type=b200,master_clock_rate=30720000"), b205) == 0.0) << "and a clock the device says UHD chooses is left to UHD, key or none";
        b205.autoTickRate.reset();
        expect(capture::uhd::clockInForceAtOpen(::uhd::device_addr_t("type=b200,master_clock_rate=30720000"), b205) == 30.72e6) << "a device without the node falls back on the address";
        capture::uhd::Sink second{};
        second.settings.device_parameter = std::string("type=b200");
        second._openTruth                = b205;
        second._openTruth.autoTickRate   = false;
        second.takeClockInForceLocked();
        expect(second.rateToWrite(2.0e6) == 30.72e6 / 16.0) << "so a sink opened beside a source that fixed the clock snaps to that clock's ladder";

        // The source's address carries a key the caller typed into the device string as well.
        capture::uhd::Source<std::complex<float>> typed{};
        typed.settings.device_parameter = std::string("type=b200,master_clock_rate=30.72e6");
        typed._openTruth       = b205;
        typed.takeClockInForceLocked();
        expect(typed.rateToWrite(2.0e6) == 30.72e6 / 16.0) << "the receive ladder is the fixed clock's too";
        capture::uhd::Source<std::complex<float>> unpinned{};
        unpinned.settings.device_parameter = std::string("type=b200");
        unpinned._openTruth       = b205;
        unpinned.takeClockInForceLocked();
        expect(unpinned.rateToWrite(2.0e6) == 2.0e6) << "and a device string with no key leaves it to UHD";
    });

    cases("sink.uhd-counts-transmit-events-by-bit", [] {
        using Code = ::uhd::async_metadata_t;
        const auto both = [](Code::event_code_t a, Code::event_code_t b) { return static_cast<Code::event_code_t>(a | b); };
        capture::uhd::Sink  sink{};
        AsyncChannelStandIn channel{.codes = {both(Code::EVENT_CODE_UNDERFLOW, Code::EVENT_CODE_SEQ_ERROR), Code::EVENT_CODE_SEQ_ERROR_IN_BURST, Code::EVENT_CODE_TIME_ERROR,
                                        both(Code::EVENT_CODE_UNDERFLOW_IN_PACKET, Code::EVENT_CODE_BURST_ACK), Code::EVENT_CODE_USER_PAYLOAD}};
        expect(sink.takeAsyncMessage(channel, 0.0));
        expect(sink.underrunEvents() == 1UZ) << "a message carrying an underflow and a sequence error is a gap";
        expect(sink.sequenceErrors() == 1UZ) << "and a lost packet, each counted once";
        expect(sink.takeAsyncMessage(channel, 0.0));
        expect(sink.sequenceErrors() == 2UZ) << "a sequence error inside a burst is a lost packet";
        expect(sink.underrunEvents() == 1UZ) << "and no gap of the host's making";
        expect(sink.takeAsyncMessage(channel, 0.0));
        expect(sink.latePackets() == 1UZ) << "a time error is a late packet";
        expect(sink.underrunEvents() == 1UZ && sink.sequenceErrors() == 2UZ) << "and nothing else";
        expect(sink.takeAsyncMessage(channel, 0.0));
        expect(sink.underrunEvents() == 2UZ && sink.burstAcks() == 1UZ) << "a packet that ran out and an acknowledgment in one message count as both";
        expect(sink.takeAsyncMessage(channel, 0.0));
        expect(sink.underrunEvents() == 2UZ && sink.sequenceErrors() == 2UZ && sink.latePackets() == 1UZ && sink.burstAcks() == 1UZ) << "a user payload counts as none of them";
        expect(!sink.takeAsyncMessage(channel, 0.0)) << "a channel with no message left answers false";
    });

    cases("sink.uhd-a-stop-waits-for-the-burst-acknowledgment", [] {
        using capture::uhd::Sink;
        using std::chrono::milliseconds;
        // The wait ends on the acknowledgment rather than at its bound: the count reaches the
        // target at the third poll.
        int        polls = 0;
        const auto acks  = [&polls] { return std::uint64_t{++polls < 3 ? 3U : 4U}; };
        expect(Sink::waitForBurstAck(acks, 4, milliseconds(60000))) << "the acknowledgment arrived";
        expect(polls == 3) << "and the wait ended at the poll that saw it";
        // A count short of the target does not answer for it.
        expect(!Sink::waitForBurstAck([] { return std::uint64_t{4}; }, 5, milliseconds(20))) << "no acknowledgment came inside the bound";

        // The bound is the play-out of what the device can hold, so it grows as the rate falls
        // and as the wire format narrows.
        const auto n210Slow = Sink::burstAckBoundMs(250.0e3, "sc16");
        expect(n210Slow > milliseconds(1000)) << "an N210's SRAM holds about a second at 250 kS/s";
        expect(n210Slow == capture::playOutMs(static_cast<std::uint64_t>(Sink::kDeviceHeldBytes / 4UZ), 250.0e3));
        expect(Sink::burstAckBoundMs(250.0e3, "sc8") > n210Slow) << "a narrower sample holds more of them";
        expect(Sink::burstAckBoundMs(2.0e6, "sc16") < n210Slow) << "and a faster rate plays them out sooner";
        expect(Sink::burstAckBoundMs(61.44e6, "sc16") - capture::playOutMs(0, 61.44e6) < milliseconds(10)) << "down to a few milliseconds past the margin every play-out carries";

        // A fresh sink has placed no end of burst at a stop.
        const Sink fresh{};
        expect(fresh.stopBurstEnd() == Sink::BurstEnd::NoneOpen);
        expect(fresh.burstAcks() == 0UZ);
    });

    cases("sink.uhd-a-stop-waits-for-its-own-acknowledgment", [] {
        using capture::uhd::Sink;
        using Code        = ::uhd::async_metadata_t;
        const auto stream = std::make_shared<StreamStandIn>();
        Sink       idle{};
        idle.endBurstAtStop(stream, 61.44e6, "sc16");
        expect(idle.stopBurstEnd() == Sink::BurstEnd::NoneOpen && idle.unconfirmedByFlushBoundSamples() == 0UZ) << "a stop with no burst open places nothing and owes nothing";

        // The stop's own acknowledgment arrives.
        Sink acked{};
        acked._bursting.store(true);
        std::thread own([&acked] {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            acked.countAsyncEvent(Code::EVENT_CODE_BURST_ACK);
        });
        acked.endBurstAtStop(stream, 61.44e6, "sc16");
        own.join();
        expect(acked.stopBurstEnd() == Sink::BurstEnd::Acknowledged && acked.unconfirmedByFlushBoundSamples() == 0UZ) << "an acknowledged end owes nothing";

        // The send places no end, and the carrier stays up.
        stream->placeNothing.store(true);
        Sink keyed{};
        keyed._bursting.store(true);
        keyed.endBurstAtStop(stream, 61.44e6, "sc8");
        expect(keyed.stopBurstEnd() == Sink::BurstEnd::NotPlaced) << "a stop whose end was not placed says so rather than that no burst was open";
        expect(keyed._bursting.load()) << "with the burst flag back up";
        expect(keyed.unconfirmedByFlushBoundSamples() == Sink::kDeviceHeldBytes / 2UZ) << "and the bound in the wire format in force";
    });

    cases("sink.uhd-a-start-configures-the-rate-first", [] {
        /*| frame: an N210's transmit truth: a fixed 100 MHz clock stating its divisors, a 1 Gbit
                link and a fixed filter. The block holds no device, so the rate write is the
                stand-in the case passes and every other device write finds no handle.
        */
        capture::uhd::DeviceTruth n210;
        n210.mclkMinHz     = 100.0e6;
        n210.mclkMaxHz     = 100.0e6;
        n210.mclkHz        = 100.0e6;
        n210.linkBytesPerS = 125.0e6;
        n210.bwMinHz       = 40.0e6;
        n210.bwMaxHz       = 40.0e6;
        n210.freqRanges    = {{50.0e6, 2.2e9}};
        for (int n = 1; n <= 512; ++n) {
            const double r = 100.0e6 / static_cast<double>(n);
            n210.rates.emplace_back(r, r);
        }
        std::vector<double> asked;
        const auto          lands = [&asked](double hz) {
            asked.push_back(hz);
            return capture::uhd::RateWrite{.landed = true, .heldHz = hz};
        };
        capture::uhd::Sink sink{};
        sink.settings.sample_rate = 8.0e6;
        sink.settings.frequency   = std::vector<double>{915.0e6};
        sink._openTruth  = n210;
        const std::string failed = sink.configureOpenDeviceLocked(sink.settings, lands);
        expect(asked.size() == 1UZ && std::abs(asked.front() - 100.0e6 / 12.0) < 1.0) << "the block writes the snapped rate, interpolation 12";
        expect(failed.empty()) << "the rate lands before the tune, which finds no handle here and writes nothing";

        capture::uhd::Sink refused{};
        refused.settings.sample_rate = 8.0e6;
        refused.settings.frequency   = std::vector<double>{915.0e6};
        refused._openTruth  = n210;
        const auto refuses = [](double) { return capture::uhd::RateWrite{.landed = false, .heldHz = 5.0e6}; };
        expect(!refused.configureOpenDeviceLocked(refused.settings, refuses).empty()) << "a refused rate fails the start before the tune";
        expect(static_cast<double>(refused.settings.sample_rate) == 8.0e6) << "the setting keeps the request rather than the rate a released device held";
        expect(!refused.applyRateWith(refuses)) << "and a refused write answers so";
    });

    cases("sink.uhd-both-blocks-declare-their-labels", [] {
        capture::test::expectLabels<capture::uhd::Source<std::complex<float>>>({"family/uhd", "role/source", "holds/device", "ingests/rf", "ingests/time"});
        capture::test::expectLabels<capture::uhd::Source<std::complex<std::int16_t>>>({"family/uhd", "role/source", "holds/device", "ingests/rf", "ingests/time"});
        capture::test::expectLabels<capture::uhd::Sink>({"family/uhd", "role/sink", "holds/device", "emits/rf", "ingests/time"});
    });

    cases("sink.uhd-a-timed-burst-starts-at-its-time", [] {
        /*| frame: the first burst's time arrives as an unsigned 64-bit count and the second's as
                a signed one; both are nanoseconds on the device clock.
        */
        constexpr std::size_t  kSamples = 1500UZ;
        constexpr std::int64_t kFirstNs = 1'720'000'000'123'456'789LL;
        constexpr std::int64_t kNextNs  = 1'720'000'001'000'000'250LL;
        BurstRig               rig;
        rig.startDrain();
        const BurstTags tags{{300UZ, {{gr::tag::TX_SOB.key(), true}, {gr::tag::TX_TIME.key(), static_cast<std::uint64_t>(kFirstNs)}}}, {899UZ, burstEnd()}, {900UZ, {{gr::tag::TX_TIME.key(), kNextNs}}}, {1499UZ, burstEnd()}};
        expect(runBursts(rig, kSamples, tags)) << "the stream ends and the run returns";
        expect(rig.waitFor(kSamples, 2UZ)) << "the drain sends every sample and both ends";
        expectBurstSends("timed bursts", rig.stream->sends(), kSamples, {899UZ, 1499UZ}, {{300UZ, kFirstNs}, {900UZ, kNextNs}});
    });

    cases("sink.uhd-a-mistyped-burst-tag-is-reported-once", [] {
        constexpr std::size_t kSamples = 1000UZ;
        BurstRig              rig;
        gr::MsgPortIn         reports;
        expect(fatal(rig.sink.msgOut.connect(reports).has_value())) << "the case reads the sink's message port";
        rig.startDrain();
        const BurstTags tags{{100UZ, {{gr::tag::TX_EOB.key(), std::int32_t{1}}}}, {300UZ, {{gr::tag::TX_TIME.key(), 1.5}}}, {500UZ, {{gr::tag::TX_TIME.key(), std::int64_t{-1}}}}};
        expect(runBursts(rig, kSamples, tags)) << "the stream ends and the run returns";
        expect(rig.waitFor(kSamples, 0UZ)) << "the drain sends every sample";
        expectBurstSends("mistyped tags", rig.stream->sends(), kSamples, {}, {});

        auto                     messages = reports.streamReader().get();
        std::vector<std::string> errors;
        for (const gr::Message& m : messages) {
            if (m.data.has_value()) {
                if (const std::string text = capture::detail::textField(*m.data, "error"); !text.empty()) {
                    errors.push_back(text);
                }
            }
        }
        std::ignore = messages.consume(messages.size());
        expect(fatal(errors.size() == 1UZ)) << "one report for the run";
    });

    cases("sink.uhd-a-stream-end-tag-ends-the-burst-at-the-last-sample", [] {
        /*| frame: the relay publishes tx_eob at the end-of-stream index once its input ends. The
                drain starts after the run, so the epilogue finds the stream's last sample still
                queued.
        */
        constexpr std::size_t kSamples = 3000UZ;
        BurstRig              rig(4096UZ);
        expect(runBursts(rig, kSamples, {}, true)) << "the stream ends and the run returns";
        rig.startDrain();
        expect(rig.waitFor(kSamples, 1UZ)) << "the drain sends every sample and an end";
        const auto sends = rig.stream->sends();
        expectBurstSends("tx_eob at the end of the stream", sends, kSamples, {kSamples - 1UZ}, {});
        expect(std::ranges::all_of(sends, &BurstStream::Send::fromQueue)) << "no end of burst goes out on its own";
    });

    cases("sink.uhd-a-stream-end-tag-after-the-last-send-ends-the-burst-alone", [] {
        /*| frame: the feed ends its stream only once the stand-in holds every sample, so the
                epilogue finds the stream's last sample already sent.
        */
        constexpr std::size_t kSamples = 3000UZ;
        BurstRig              rig;
        rig.startDrain();
        auto* stream = rig.stream.get();
        expect(runBursts(rig, kSamples, {}, true, [stream] { return stream->queued.load() >= kSamples; })) << "the stream ends and the run returns";
        expect(rig.waitFor(kSamples, 1UZ)) << "the drain sends every sample and an end";
        const auto sends = rig.stream->sends();
        expect(fatal(!sends.empty()));
        expect(!sends.back().fromQueue && sends.back().ends && sends.back().first == kSamples) << "the last send follows the last sample, holds no queued sample and ends the burst";
        expect(std::none_of(sends.begin(), std::prev(sends.end()), [](const BurstStream::Send& s) { return s.ends; })) << "no send of queued samples ends a burst";
    });

    cases("sink.uhd-feeds-one-or-two-channels", [] {
        using gr::lifecycle::State;
        // Two channels with in2 unconnected are refused. The address is one UHD refuses to
        // parse, so no device is asked for either way.
        expect(fatal(capture::uhd::test::uhdRefusesAddress())) << "UHD's parser refuses the address, so no device is asked for";
        capture::uhd::Sink unfed{};
        unfed.settings.channels = std::vector<gr::Size_t>{0U, 1U};
        expect(!unfed.takeChannelSetting().empty()) << "two channels need in2";
        unfed.settings.device_parameter = capture::uhd::test::kUnparsedAddress;
        std::ignore            = unfed.changeStateTo(State::INITIALISED);
        const auto started     = unfed.changeStateTo(State::RUNNING);
        expect(fatal(!started.has_value())) << "the start fails";
        expect(!unfed.deviceUp() && unfed._stream == nullptr) << "with no streamer built";

        capture::uhd::Sink               fed{};
        gr::PortOut<std::complex<float>> feed2;
        expect(fatal(feed2.connect(fed.in2).has_value())) << "in2 has a writer";
        expect(!fed.takeChannelSetting().empty()) << "a connected in2 needs a second channel";
        fed.settings.channels = std::vector<gr::Size_t>{0U, 1U, 2U};
        expect(!fed.takeChannelSetting().empty()) << "three channels are refused";
        fed.settings.channels = std::vector<gr::Size_t>{1U, 1U};
        expect(!fed.takeChannelSetting().empty()) << "and so is a channel listed twice";
        fed.settings.channels = std::vector<gr::Size_t>{1U, 0U};
        expect(fed.takeChannelSetting().empty()) << "two channels with in2 connected are taken, in either order";
        const auto               stream = std::make_shared<StreamStandIn>();
        std::vector<std::size_t> asked;
        expect(fed.armAfterReferenceWait([&](const ::uhd::stream_args_t& args) -> ::uhd::tx_streamer::sptr {
            asked = args.channels;
            return stream;
        }).empty());
        expect(asked == std::vector<std::size_t>{1UZ, 0UZ}) << "one streamer is built on both, in the order listed";
        fed.stop();
        capture::uhd::awaitReleases();

        // The second channel alone is the one the streamer is built on.
        capture::uhd::Sink side{};
        side.settings.channels = std::vector<gr::Size_t>{1U};
        expect(side.takeChannelSetting().empty()) << "one channel is taken";
        asked.clear();
        expect(side.armAfterReferenceWait([&](const ::uhd::stream_args_t& args) -> ::uhd::tx_streamer::sptr {
            asked = args.channels;
            return stream;
        }).empty());
        expect(asked == std::vector<std::size_t>{1UZ}) << "the streamer is built on device channel 1";
        side.stop();
        capture::uhd::awaitReleases();

        capture::uhd::Sink plain{};
        expect(plain.takeChannelSetting().empty());
        asked.clear();
        expect(plain.armAfterReferenceWait([&](const ::uhd::stream_args_t& args) -> ::uhd::tx_streamer::sptr {
            asked = args.channels;
            return stream;
        }).empty());
        expect(asked == std::vector<std::size_t>{0UZ}) << "and the default list builds it on channel 0";
        plain.stop();
        capture::uhd::awaitReleases();
    });

    cases("sink.uhd-two-channels-send-together", [] {
        /*| frame: in carries 0.5 and in2 0.25j, with the burst tags on in2 alone. The send
                that carries them is one for both channels, so the tags shape it as they would
                on in.
        */
        constexpr std::size_t       kSamples = 1500UZ;
        constexpr std::int64_t      kTimeNs  = 1'720'000'000'123'456'789LL;
        const std::complex<float>   second{0.0f, 0.25f};
        BurstRig                    rig(65536UZ, 2UZ);
        rig.startDrain();
        const BurstTags tags2{{300UZ, {{gr::tag::TX_TIME.key(), kTimeNs}}}, {899UZ, burstEnd()}, {1499UZ, burstEnd()}};
        expect(runBurstPair(rig, kSamples, {}, tags2, second)) << "the stream ends and the run returns";
        expect(rig.waitFor(kSamples, 2UZ)) << "the drain sends every sample and both ends";
        const auto sends = rig.stream->sends();
        expectBurstSends("tags on in2", sends, kSamples, {899UZ, 1499UZ}, {{300UZ, kTimeNs}});
        for (const BurstStream::Send& send : sends) {
            expect(send.channels == 2UZ) << std::format("the send at {} carries both channels", send.first);
            if (send.fromQueue) {
                expect(send.secondInPlace && send.secondEven && send.secondValue == second) << std::format("the send at {} reads in2's samples from the second queue at its own position", send.first);
            }
        }

        // An end counts as acknowledged once both chains have acknowledged it.
        using Code = ::uhd::async_metadata_t::event_code_t;
        rig.sink.countAsyncEvent(Code::EVENT_CODE_BURST_ACK, 0UZ);
        expect(rig.sink.burstAcks() == 0UZ) << "one chain's acknowledgment is half of one end";
        rig.sink.countAsyncEvent(Code::EVENT_CODE_BURST_ACK, 1UZ);
        expect(rig.sink.burstAcks() == 1UZ) << "the other chain's completes it";
        capture::uhd::Sink one{};
        one.countAsyncEvent(Code::EVENT_CODE_BURST_ACK, 1UZ);
        expect(one.burstAcks() == 1UZ) << "with one channel, an acknowledgment from either chain counts";
    });

    return cases.report();
}
