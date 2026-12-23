/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
/*| role: the USRP driver's decisions, where a stored value meets a device.
    why: a USRP states its control surface rather than carrying a table, so what can be
        settled without hardware is the arithmetic the driver applies to what the device
        said. None of this opens anything.
    frame: the ranges and gain figures here are a B205mini's, which keeps the numbers
        readable; the decisions hold for any USRP that states its own.
*/
#include <capture/uhd/Sink.hpp>
#include <capture/uhd/Source.hpp>

#include "support/BothForms.hpp"
#include "support/Cases.hpp"
#include "support/Losses.hpp"
#include "support/PublishOrder.hpp"
#include "support/Built.hpp"
#include "support/Description.hpp"
#include "support/Surface.hpp"

#include "B205miniUnit.hpp"
#include "B210Truth.hpp"
#include "PlaceholderHandle.hpp"
#include "UnparsedAddress.hpp"

#include <uhd/convert.hpp>
#include <uhd/stream.hpp>
#include <uhd/types/dict.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/ranges.hpp>
#include <uhd/types/time_spec.hpp>
#include <uhd/version.hpp>

#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <format>
#include <functional>
#include <expected>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace {

/*| role: a stand-in for the gain writes of a B2xx chain in either direction: each channel
        carries one element, PGA, which is the overall gain. Each write is logged, and the
        writes to the channel named in refuseOn throw.
*/
struct GainWriteStandIn {
    struct Write {
        std::string element; // empty for the overall gain
        double      dB = 0.0;
        std::size_t ch = 0UZ;
        bool        operator==(const Write&) const = default;
    };
    std::vector<double>        pga{0.0, 0.0};
    std::vector<Write>         writes;
    std::optional<std::size_t> refuseOn;

    void write(const std::string& element, double dB, std::size_t ch) {
        if (refuseOn == ch) {
            throw std::runtime_error("gain write refused");
        }
        writes.push_back({element, dB, ch});
        pga.at(ch) = dB;
    }
    void set_rx_gain(double dB, std::size_t ch) { write("", dB, ch); }
    void set_tx_gain(double dB, std::size_t ch) { write("", dB, ch); }
    void set_rx_gain(double dB, const std::string& element, std::size_t ch) { write(element, dB, ch); }
    void set_tx_gain(double dB, const std::string& element, std::size_t ch) { write(element, dB, ch); }
};

/*| role: a stand-in for the reads the shared truth reader makes, with any of them refused on
        request, the way a model that lacks a facility refuses it. It answers as an N210 with a
        WBX would in both directions, three gain elements named. No device is opened.
*/
struct TruthStandIn {
    std::set<std::string> refuse; // the reads that throw, by the names below
    std::string           spec;   // the subdevice spec both directions answer, none where empty
    // The sensor names it lists: an N210's with no GPSDO found, and a WBX's in both directions.
    std::vector<std::string> mboardSensors{"mimo_locked", "ref_locked"};
    std::vector<std::string> rxSensors{"lo_locked"};
    std::vector<std::string> txSensors{"lo_locked"};

    void check(const std::string& what) const {
        if (refuse.contains(what)) {
            throw std::runtime_error(what + " refused");
        }
    }
    static ::uhd::dict<std::string, std::string> info() {
        ::uhd::dict<std::string, std::string> d;
        d["mboard_id"] = "N210r4";
        return d;
    }
    std::vector<std::string> gainNames() const {
        check("gain_names");
        return {"PGA0", "BAD", "ADC-pga"};
    }
    ::uhd::gain_range_t gainRange(const std::string& g) const {
        check("gain_range:" + g);
        return ::uhd::gain_range_t(0.0, g == "ADC-pga" ? 6.0 : 31.5, 0.5);
    }
    std::vector<std::string> antennas() const {
        check("antennas");
        return {"TX/RX", "RX2"};
    }
    ::uhd::meta_range_t rates() const {
        ::uhd::meta_range_t out;
        for (int n = 1; n <= 512; ++n) {
            out.push_back(::uhd::range_t(100.0e6 / static_cast<double>(n)));
        }
        return out;
    }
    double bandwidth() const {
        check("bandwidth");
        return 2.0e6;
    }

    ::uhd::dict<std::string, std::string> get_usrp_rx_info(std::size_t) const { return info(); }
    ::uhd::dict<std::string, std::string> get_usrp_tx_info(std::size_t) const { return info(); }
    std::string                           get_mboard_name(std::size_t) const { return "N210r4"; }
    ::uhd::usrp::subdev_spec_t            subdevSpec() const {
        check("subdev_spec");
        return ::uhd::usrp::subdev_spec_t(spec);
    }
    ::uhd::usrp::subdev_spec_t            get_rx_subdev_spec(std::size_t) const { return subdevSpec(); }
    ::uhd::usrp::subdev_spec_t            get_tx_subdev_spec(std::size_t) const { return subdevSpec(); }
    ::uhd::device::sptr                   get_device() const { throw std::runtime_error("no property tree"); }
    std::vector<std::string>              get_rx_gain_names(std::size_t) const { return gainNames(); }
    std::vector<std::string>              get_tx_gain_names(std::size_t) const { return gainNames(); }
    ::uhd::gain_range_t                   get_rx_gain_range(const std::string& g, std::size_t) const { return gainRange(g); }
    ::uhd::gain_range_t                   get_tx_gain_range(const std::string& g, std::size_t) const { return gainRange(g); }
    double                                get_rx_gain(const std::string&, std::size_t) const { return 3.0; }
    double                                get_tx_gain(const std::string&, std::size_t) const { return 3.0; }
    ::uhd::gain_range_t                   get_rx_gain_range(std::size_t) const { return ::uhd::gain_range_t(0.0, 38.0, 0.5); }
    ::uhd::gain_range_t                   get_tx_gain_range(std::size_t) const { return ::uhd::gain_range_t(0.0, 38.0, 0.5); }
    std::vector<std::string>              get_rx_antennas(std::size_t) const { return antennas(); }
    std::vector<std::string>              get_tx_antennas(std::size_t) const { return antennas(); }
    std::string                           get_rx_antenna(std::size_t channel) const { return channel == 1UZ ? "RX2" : "TX/RX"; }
    std::string                           get_tx_antenna(std::size_t channel) const { return channel == 1UZ ? "RX2" : "TX/RX"; }
    ::uhd::freq_range_t                   get_rx_freq_range(std::size_t) const { return ::uhd::freq_range_t(48.75e6, 2201.25e6, 0.0); }
    ::uhd::freq_range_t                   get_tx_freq_range(std::size_t) const { return ::uhd::freq_range_t(48.75e6, 2201.25e6, 0.0); }
    ::uhd::freq_range_t                   get_fe_rx_freq_range(std::size_t) const { return ::uhd::freq_range_t(50.0e6, 2200.0e6, 0.0); }
    ::uhd::freq_range_t                   get_fe_tx_freq_range(std::size_t) const { return ::uhd::freq_range_t(50.0e6, 2200.0e6, 0.0); }
    ::uhd::meta_range_t                   get_rx_bandwidth_range(std::size_t) const { return ::uhd::meta_range_t(0.2e6, 56.0e6, 0.0); }
    ::uhd::meta_range_t                   get_tx_bandwidth_range(std::size_t) const { return ::uhd::meta_range_t(0.2e6, 56.0e6, 0.0); }
    double                                get_rx_bandwidth(std::size_t) const { return bandwidth(); }
    double                                get_tx_bandwidth(std::size_t) const { return bandwidth(); }
    ::uhd::meta_range_t                   get_master_clock_rate_range(std::size_t) const { return ::uhd::meta_range_t(100.0e6, 100.0e6, 0.0); }
    double                                get_master_clock_rate(std::size_t) const { return 100.0e6; }
    ::uhd::meta_range_t                   get_rx_rates(std::size_t) const { return rates(); }
    ::uhd::meta_range_t                   get_tx_rates(std::size_t) const { return rates(); }
    std::vector<std::string>              get_clock_sources(std::size_t) const {
        check("clock_sources");
        return {"internal", "external", "gpsdo"};
    }
    std::string get_clock_source(std::size_t) const {
        check("clock_source");
        return "internal";
    }
    std::vector<std::string> get_time_sources(std::size_t) const {
        check("time_sources");
        return {"none", "external"};
    }
    std::string get_time_source(std::size_t) const {
        check("time_source");
        return "none";
    }
    std::vector<std::string> get_mboard_sensor_names(std::size_t) const {
        check("mboard_sensor_names");
        return mboardSensors;
    }
    std::vector<std::string> get_rx_sensor_names(std::size_t) const {
        check("frontend_sensor_names");
        return rxSensors;
    }
    std::vector<std::string> get_tx_sensor_names(std::size_t) const {
        check("frontend_sensor_names");
        return txSensors;
    }
};

/*| role: the truth stand-in with a property tree the link reads reach, empty until a case
        creates a node, and a master clock the case sets: the range the device states and the
        clock in force, whose divisors are the rates it states. No device is opened.
*/
struct TreeStandIn : TruthStandIn {
    struct Device {
        ::uhd::property_tree::sptr tree = ::uhd::property_tree::make();
        ::uhd::property_tree::sptr get_tree() const { return tree; }
    };
    std::shared_ptr<Device> device     = std::make_shared<Device>();
    ::uhd::meta_range_t     clockRange = ::uhd::meta_range_t(100.0e6, 100.0e6, 0.0);
    double                  clockHz    = 100.0e6;
    std::string             mboardName = "N210r4"; // what get_mboard_name answers
    std::string             mboardId   = "N210r4"; // the information map's mboard_id
    std::string             frontend;              // its rx_subdev_name and tx_subdev_name, none where empty

    ::uhd::dict<std::string, std::string> infoFor(const char* frontendKey) const {
        ::uhd::dict<std::string, std::string> d;
        d["mboard_id"] = mboardId;
        if (!frontend.empty()) {
            d[frontendKey] = frontend;
        }
        return d;
    }
    ::uhd::dict<std::string, std::string> get_usrp_rx_info(std::size_t) const { return infoFor("rx_subdev_name"); }
    ::uhd::dict<std::string, std::string> get_usrp_tx_info(std::size_t) const { return infoFor("tx_subdev_name"); }
    std::string                           get_mboard_name(std::size_t) const { return mboardName; }
    std::shared_ptr<Device>               get_device() const { return device; }
    ::uhd::meta_range_t     get_master_clock_rate_range(std::size_t) const { return clockRange; }
    double                  get_master_clock_rate(std::size_t) const { return clockHz; }
    ::uhd::meta_range_t     clockRates() const {
        ::uhd::meta_range_t out;
        for (int n = 512; n >= 1; --n) {
            out.push_back(::uhd::range_t(clockHz / static_cast<double>(n)));
        }
        return out;
    }
    ::uhd::meta_range_t get_rx_rates(std::size_t) const { return clockRates(); }
    ::uhd::meta_range_t get_tx_rates(std::size_t) const { return clockRates(); }
};

using CF32 = std::complex<float>;
using CI16 = std::complex<std::int16_t>;

// The form a case takes whose subject does not depend on the sample type.
using FloatSource = capture::uhd::Source<CF32>;

using capture::test::inBothForms;

/*| contract: run libuhd's own converter from a wire format to host samples of T over the words
        given, at the scalar given, and answer the samples.
    frame: a streamer picks its converter by the same pair of names, and by no other property.
*/
template <typename T, typename Word>
std::vector<T> converted(const std::string& wire, const std::vector<Word>& words, std::size_t samples, double scalar) {
    ::uhd::convert::id_type id;
    id.input_format          = wire;
    id.num_inputs            = 1UZ;
    id.output_format         = capture::uhd::Source<T>::kHostFormat;
    id.num_outputs           = 1UZ;
    const auto     converter = ::uhd::convert::get_converter(id)();
    std::vector<T> out(samples);
    converter->set_scalar(scalar);
    converter->conv(words.data(), out.data(), samples);
    return out;
}

/*| role: a stand-in for a receive streamer that hands the source's consumer loop the blocks it
        was given, each stamped from whole master-clock ticks as UHD stamps a packet. A receive
        that asks for less than the rest of a block takes what it asked for, and the next one
        takes on from there, stamped at its own first sample as UHD stamps the rest of a frame.
        After the last block it asks the loop to stop. No device is opened.
*/
struct StampedStream : ::uhd::rx_streamer {
    struct Block {
        double      rateHz  = 0.0;
        long long   ticks   = 0; // the master-clock tick of the block's first sample
        std::size_t samples = 0UZ;
    };
    FloatSource& src;
    double                clockHz;
    std::vector<Block>    blocks;
    std::size_t           next  = 0UZ;
    std::size_t           taken = 0UZ; // the samples of blocks[next] already handed over

    StampedStream(FloatSource& source, double clock, std::vector<Block> given) : src(source), clockHz(clock), blocks(std::move(given)) {}

    std::size_t get_num_channels() const override { return 1UZ; }
    std::size_t get_max_num_samps() const override { return 2040UZ; }
    std::size_t recv(const buffs_type& buffs, const std::size_t nsamps, ::uhd::rx_metadata_t& md, const double, const bool) override {
        md.reset();
        if (next == blocks.size()) {
            src._consumer.requestStop();
            md.error_code = ::uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
            return 0UZ;
        }
        const Block& block = blocks[next];
        const std::size_t n = std::min(block.samples - taken, nsamps);
        std::fill_n(static_cast<std::complex<float>*>(buffs[0]), n, std::complex<float>{});
        md.has_time_spec = true;
        md.time_spec     = ::uhd::time_spec_t::from_ticks(block.ticks + std::llround(static_cast<double>(taken) * clockHz / block.rateHz), clockHz);
        taken += n;
        if (taken == block.samples) {
            ++next;
            taken = 0UZ;
        }
        return n;
    }
    void issue_stream_cmd(const ::uhd::stream_cmd_t&) override {}
    void post_input_action(const std::shared_ptr<::uhd::rfnoc::action_info>&, const std::size_t) override {}
#if UHD_VERSION >= 4110000
    /*| frame: UHD 4.11 declares get_stream_info() on both streamers as pure virtual, and an
            earlier UHD lacks it. Every stand-in in this file answers it with no keys.
    */
    ::uhd::device_addr_t get_stream_info(const std::size_t) const override { return {}; }
#endif
};

/*| role: what one run of the source's consumer loop over a stamped stand-in counted: the
        samples it read as shed and the gap markers it placed, by cause.
*/
struct StampedRun {
    std::uint64_t shed    = 0UL;
    std::size_t   missing = 0UZ;
};

StampedRun runStamped(double clockHz, double firstRateHz, std::vector<StampedStream::Block> blocks) {
    using namespace boost::ut;
    FloatSource            src{};
    gr::PortIn<std::complex<float>> reader;
    expect(src.out.connect(reader).has_value()) << "the markers reach a reader";
    src.settings.sample_rate = firstRateHz;
    src._rateInForceHz.store(firstRateHz);
    src._stream     = std::make_shared<StampedStream>(src, clockHz, std::move(blocks));
    src._consumer.clearStop();
    src.consumerLoop();
    src._stream.reset();

    StampedRun run{.shed = src.droppedSamples()};
    auto       tags = reader.tagReader().get();
    for (const gr::Tag& tag : tags) {
        for (const auto& [key, value] : tag.map) {
            if (std::string_view(key.data(), key.size()) == "rx_overflow_cause") {
                const std::string_view cause = value.value_or(std::string_view{});
                run.missing += cause == std::string_view("missing samples") ? 1UZ : 0UZ;
            }
        }
    }
    std::ignore = tags.consume(0UZ);
    return run;
}

/*| role: a stand-in for a receive streamer that fills every receive whole with samples numbered
        from zero, across the frames of a B205mini, and keeps the size of each. ahead runs before
        each receive. No device is opened.
*/
struct NumberedStream : ::uhd::rx_streamer {
    double                   rateHz;
    std::function<void()>    ahead;
    std::vector<std::size_t> sizes;
    std::size_t              handedOver = 0UZ;

    explicit NumberedStream(double rate) : rateHz(rate) {}

    std::size_t get_num_channels() const override { return 1UZ; }
    std::size_t get_max_num_samps() const override { return 4086UZ; }
    std::size_t recv(const buffs_type& buffs, const std::size_t nsamps, ::uhd::rx_metadata_t& md, const double, const bool) override {
        if (ahead) {
            ahead();
        }
        md.reset();
        auto* out = static_cast<std::complex<float>*>(buffs[0]);
        for (std::size_t i = 0UZ; i < nsamps; ++i) {
            out[i] = {static_cast<float>(handedOver + i), 0.0f};
        }
        md.has_time_spec = true;
        md.time_spec     = ::uhd::time_spec_t::from_ticks(static_cast<long long>(handedOver), rateHz);
        handedOver += nsamps;
        sizes.push_back(nsamps);
        return nsamps;
    }
    void issue_stream_cmd(const ::uhd::stream_cmd_t&) override {}
    void post_input_action(const std::shared_ptr<::uhd::rfnoc::action_info>&, const std::size_t) override {}
#if UHD_VERSION >= 4110000
    ::uhd::device_addr_t get_stream_info(const std::size_t) const override { return {}; }
#endif
};

/*| role: a stand-in for a receive streamer over two channels. Each receive fills the first
        buffer with ones and the second with twos, up to one frame, and stamps the block at the
        samples handed over so far. After the given number of receives it asks the loop to stop.
        It counts the receives that handed it other than two buffers. No device is opened.
*/
template <typename T>
struct TwoChannelStream : ::uhd::rx_streamer {
    capture::uhd::Source<T>& src;
    std::size_t              receives;
    double                   rateHz;
    std::size_t              taken       = 0UZ;
    std::size_t              handedOver  = 0UZ;
    std::size_t              notTwoBuffs = 0UZ;

    TwoChannelStream(capture::uhd::Source<T>& source, std::size_t count, double rate) : src(source), receives(count), rateHz(rate) {}

    std::size_t get_num_channels() const override { return 2UZ; }
    std::size_t get_max_num_samps() const override { return 1000UZ; }
    std::size_t recv(const buffs_type& buffs, const std::size_t nsamps, ::uhd::rx_metadata_t& md, const double, const bool) override {
        md.reset();
        if (buffs.size() != 2UZ) {
            ++notTwoBuffs;
            return 0UZ;
        }
        if (taken == receives) {
            src._consumer.requestStop();
            md.error_code = ::uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
            return 0UZ;
        }
        const std::size_t n = std::min(nsamps, get_max_num_samps());
        std::fill_n(static_cast<T*>(buffs[0]), n, T{1, 0});
        std::fill_n(static_cast<T*>(buffs[1]), n, T{2, 0});
        md.has_time_spec = true;
        md.time_spec     = ::uhd::time_spec_t::from_ticks(static_cast<long long>(handedOver), rateHz);
        handedOver += n;
        ++taken;
        return n;
    }
    void issue_stream_cmd(const ::uhd::stream_cmd_t&) override {}
    void post_input_action(const std::shared_ptr<::uhd::rfnoc::action_info>&, const std::size_t) override {}
#if UHD_VERSION >= 4110000
    ::uhd::device_addr_t get_stream_info(const std::size_t) const override { return {}; }
#endif
};

/*| role: the source with its lifecycle state set to RUNNING by hand, so its consumer loop
        publishes without a start that opens a device.
*/
template <typename T>
struct RunningSource : capture::uhd::Source<T> {
    void markState(gr::lifecycle::State state) { gr::atomic_ref(this->_state).store_release(state); }
};

// A running source over the stand-in, its out on an edge of the given length that reader reads.
void openEdge(RunningSource<CF32>& src, gr::PortIn<std::complex<float>>& reader, std::size_t edgeSamples, const std::shared_ptr<NumberedStream>& stream) {
    using namespace boost::ut;
    expect(fatal(src.out.resizeBuffer(edgeSamples).has_value() && src.out.connect(reader).has_value())) << "the edge is made";
    expect(fatal(src.out.streamWriter().buffer().size() == edgeSamples)) << "at the length asked";
    src.settings.sample_rate = stream->rateHz;
    src._rateInForceHz.store(stream->rateHz);
    src._stream = stream;
    src.markState(gr::lifecycle::State::RUNNING);
    src._consumer.clearStop();
}

/*| role: what one reader of a source port took: the samples, whether every one held the value
        the port's channel was filled with, and the stream index and keys of every tag.
*/
struct PortTake {
    std::size_t                                    samples = 0UZ;
    bool                                           allEqual = true;
    std::vector<std::pair<std::size_t, std::string>> tags;
};

template <typename T>
PortTake takeFrom(gr::PortIn<T>& reader, T filled) {
    PortTake    take;
    auto        data = reader.streamReader().get(reader.streamReader().available());
    take.samples     = data.size();
    take.allEqual    = std::ranges::all_of(data, [filled](T s) { return s == filled; });
    std::ignore      = data.consume(data.size());
    auto tags        = reader.tagReader().get();
    for (const gr::Tag& tag : tags) {
        std::string keys;
        for (const auto& [key, value] : tag.map) {
            keys += std::string(key.data(), key.size()) + ";";
        }
        take.tags.emplace_back(tag.index, keys);
    }
    std::ignore = tags.consume(tags.size());
    return take;
}

// What the calls print on standard error, the descriptor taken aside for the duration.
template <typename Calls>
std::string stderrOf(Calls&& calls) {
    std::fflush(stderr);
    std::FILE* capture = std::tmpfile();
    const int  saved   = ::dup(2);
    ::dup2(::fileno(capture), 2);
    calls();
    std::fflush(stderr);
    ::dup2(saved, 2);
    ::close(saved);
    std::rewind(capture);
    std::string text;
    for (int c = std::fgetc(capture); c != EOF; c = std::fgetc(capture)) {
        text.push_back(static_cast<char>(c));
    }
    std::fclose(capture);
    return text;
}

// The MASTER_CLOCK descriptor, which states master_clock_rate in hertz, with its entries and
// its ends in MHz, the unit the clock cases are written in.
capture::ControlDesc inMegahertz(capture::ControlDesc c) {
    std::ranges::transform(c.listValues, c.listValues.begin(), [](double hz) { return hz / 1e6; });
    c.min /= 1e6;
    c.max /= 1e6;
    c.step /= 1e6;
    c.defValue /= 1e6;
    c.unit = "MHz";
    return c;
}

// The value a block holds for key as T, or nothing where get() answers none.
template <typename T, typename Block>
std::optional<T> heldAs(const Block& blk, std::string_view key) {
    const auto held = blk.template get<T>(key);
    return held.has_value() ? std::optional<T>(*held) : std::nullopt;
}

// Whether a set() left key out of force: the call refused, or the block's apply failed the key.
// The per-channel lists beside frequency, gains and input, at their defaults, for n channels.
gr::property_map channelDefaults(std::size_t n, gr::property_map with = {}) {
    with.insert_or_assign("gain_mode", std::vector<bool>(n, false));
    with.insert_or_assign("lo_offset", std::vector<double>(n, 0.0));
    with.insert_or_assign("bandwidth", std::vector<double>(n, 0.0));
    with.insert_or_assign("dc_offset_correction", std::vector<bool>(n, true));
    with.insert_or_assign("iq_balance_correction", std::vector<bool>(n, true));
    return with;
}

bool keyRefused(const std::expected<gr::settings::Values, gr::settings::Rejected>& took, std::string_view key) {
    if (!took.has_value()) {
        return true;
    }
    const auto entry = took->find(key);
    return entry != took->end() && entry->second.state == gr::settings::Value::State::failed;
}

// A source standing on its own, set up with its device down, then marked up with no handle
// behind it, as if a start had opened a unit: every applier finds no handle and writes nothing.
void markUp(FloatSource& src) {
    std::ignore = src.check({});
    src._deviceUp.store(true, std::memory_order_release);
}

} // namespace

int main(int argc, char** argv) {
    using namespace boost::ut;
    capture::test::Cases cases(argc, argv);

    cases("controls.uhd-frequency-out-of-range-refused", [] {
        // What a B205mini states at 2 MS/s: the 50 MHz to 6 GHz front end, widened by half
        // the rate at each end by the digital down-converter behind it.
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};

        expect(capture::uhd::tuneFrequencyFor(100.0e6, 0.0, coverage).value() == 100.0e6) << "inside the stated coverage";
        expect(capture::uhd::tuneFrequencyFor(49.0e6, 0.0, coverage).has_value()) << "the lower edge is inside";
        expect(capture::uhd::tuneFrequencyFor(6001.0e6, 0.0, coverage).has_value()) << "and so is the upper one";

        expect(!capture::uhd::tuneFrequencyFor(40.0e6, 0.0, coverage).has_value()) << "40 MHz is refused rather than tuned to 49 MHz";
        expect(!capture::uhd::tuneFrequencyFor(6.1e9, 0.0, coverage).has_value()) << "and 6.1 GHz rather than tuned to 6001 MHz";
        expect(!capture::uhd::tuneFrequencyFor(-1.0, 0.0, coverage).has_value()) << "a negative request is refused";

        // The correction is folded in before the test, because the scaled frequency is the
        // one the tuner has to reach. It is the exact scale, the request divided by one plus
        // the fraction.
        expect(std::abs(capture::uhd::tuneFrequencyFor(1.0e9, 100.0, coverage).value() - 1.0e9 / 1.0001) < 1e-3) << "a positive ppm tunes low, the crystal-error convention";
        expect(std::abs(capture::uhd::tuneFrequencyFor(1.0e9, -100.0, coverage).value() - 1.0e9 / 0.9999) < 1e-3) << "and a negative one tunes high";
        expect(!capture::uhd::tuneFrequencyFor(49.0e6, 100.0, coverage).has_value()) << "a request at the edge that the correction carries outside is refused";

        // A radio that stated no coverage reaches nothing, rather than reaching whatever the
        // vendor library coerces a request to.
        expect(!capture::uhd::tuneFrequencyFor(100.0e6, 0.0, {}).has_value()) << "no stated coverage is no coverage";
    });

    cases("controls.uhd-bounds-the-lo-offset", [] {
        // What a B205mini states at 2 MS/s, and the offsets a caller can ask for at 61.44.
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};

        expect(FloatSource::boundedLoOffsetHz(30.0e6, 61.44e6) == 30.0e6) << "an offset inside half the rate is applied as it stands";
        expect(FloatSource::boundedLoOffsetHz(40.0e6, 61.44e6) == 30.72e6) << "and one beyond it is held at half the rate";
        expect(FloatSource::boundedLoOffsetHz(-40.0e6, 61.44e6) == -30.72e6) << "at each end";
        expect(FloatSource::boundedLoOffsetHz(1.0e6, 0.0) == 1.0e6) << "a rate of zero states no bound to apply";
        expect(FloatSource::boundedLoOffsetHz(std::numeric_limits<double>::quiet_NaN(), 2.0e6) == 0.0) << "and a value that is not a number is no offset at all";

        /*| frame: the request handed to the tuner puts the RF frontend at the center plus
                the offset, so the coverage has to hold that frontend frequency. UHD coerces
                one past the end of that coverage without refusing it. */
        expect(capture::uhd::tuneFrequencyFor(6000.0e6, 0.0, coverage, 0.0).value() == 6000.0e6) << "a center inside the coverage, with no offset";
        expect(!capture::uhd::tuneFrequencyFor(6000.0e6, 0.0, coverage, 30.0e6).has_value()) << "an offset that carries the frontend past the top is refused";
        expect(!capture::uhd::tuneFrequencyFor(60.0e6, 0.0, coverage, -30.0e6).has_value()) << "and so is one that carries it below the bottom";
        expect(capture::uhd::tuneFrequencyFor(100.0e6, 0.0, coverage, 30.0e6).value() == 100.0e6) << "an offset the coverage holds tunes the center that was asked for";
        expect(std::abs(capture::uhd::tuneFrequencyFor(100.0e6, 100.0, coverage, 1.0e6).value() - 100.0e6 / 1.0001) < 1e-6) << "and the correction is still folded into the center first";
    });

    cases("controls.uhd-agc-hands-the-gain-back", [] {
        // The elements a B2xx names, and the ones an N-series with a WBX names beside them.
        const std::vector<capture::uhd::DeviceTruth::GainElement> b2xx{{"PGA", 0.0, 76.0, 1.0, 0.0}, {"ATT", 0.0, 31.5, 0.5, 0.0}};

        // Nothing was asked for while the loop had the gain path, so leaving it writes the
        // overall gain and nothing else.
        const auto plain = FloatSource::agcReleaseWrites(35.0, {}, b2xx);
        expect(plain.size() == 1UZ) << "one write";
        expect(plain.front().first.empty()) << "an empty element name is the overall gain";
        expect(plain.front().second == 35.0);

        // A caller moved the PGA while the loop held it. The overall gain goes first and
        // the element after it, so the device ends on the value the caller moved it to and
        // not on whatever gains last carried.
        const std::vector<std::pair<std::string, double>> held{{"PGA", 12.0}};
        const auto                                        after = FloatSource::agcReleaseWrites(35.0, held, b2xx);
        expect(after.size() == 2UZ);
        expect(after.front().second == 35.0) << "the overall gain first";
        expect(after.back().first == std::string("PGA"));
        expect(after.back().second == 12.0) << "and the element the caller moved last, so it wins";

        // Several elements keep the order they were asked in.
        const std::vector<std::pair<std::string, double>> two{{"PGA", 12.0}, {"ATT", 6.0}};
        const auto                                        both = FloatSource::agcReleaseWrites(0.0, two, b2xx);
        expect(both.size() == 3UZ);
        expect(both[1].first == std::string("PGA") && both[1].second == 12.0);
        expect(both[2].first == std::string("ATT") && both[2].second == 6.0);

        /*| frame: a block restarted against another model. The element names are the
                model's, so a name held from the radio before it is not written to this one:
                UHD refuses it once per element, which is the check a direct write already
                makes. */
        const std::vector<capture::uhd::DeviceTruth::GainElement> wbx{{"PGA0", 0.0, 31.5, 0.5, 0.0}, {"ADC-digital", 0.0, 6.0, 0.5, 0.0}};
        const auto                                             other = FloatSource::agcReleaseWrites(20.0, two, wbx);
        expect(other.size() == 1UZ) << "the overall gain alone, the held names being another radio's";
        expect(other.front().first.empty() && other.front().second == 20.0);
        expect(FloatSource::agcReleaseWrites(20.0, held, {}).size() == 1UZ) << "and a radio that names no element takes only the overall gain";
    });

    cases("controls.uhd-counts-what-the-device-shed", [] {
        using Source = FloatSource;
        using Spec          = ::uhd::time_spec_t;
        constexpr double hz = 8.0e6;
        const Spec       t0 = Spec(7, 0.25);

        // A block that arrived where it was expected cost nothing.
        expect(Source::shedBetween(t0, t0, hz) == 0UL) << "no gap is no loss";

        // A 300 ms gap at 8 MS/s, the cost of a host that stopped draining.
        expect(Source::shedBetween(t0, t0 + Spec(0.3), hz) == 2'400'000UL) << "the gap is the count, in samples";

        // A block that arrived early is no negative gap.
        expect(Source::shedBetween(t0 + Spec(0.3), t0, hz) == 0UL) << "an early arrival sheds nothing";
        expect(Source::shedBetween(Spec(0.0), Spec(-5.0 / hz), hz) == 0UL) << "and neither does a stamp before the stream";

        /*| frame: a device takes a sample on every decimation-th tick of its master clock and
                stamps a packet from whole ticks, as UHD's own from_ticks builds it. Each row
                is a clock and a decimation: the B205mini's 8 MS/s and 5 MS/s, its master
                clock at a decimation of one, and an N210's rate from 100 MHz by 12, which is
                no whole number of hertz. Every phase of the first sample against the rate's
                grid is taken, the half included. A thousand blocks of 16384 samples in a row
                shed nothing, and one or a thousand samples missing between two of them
                count one or a thousand.
        */
        struct Row {
            double    clockHz;
            long long decim;
        };
        constexpr Row             rows[] = {{32.0e6, 4}, {40.0e6, 8}, {61.44e6, 1}, {100.0e6, 12}};
        constexpr long long       kBlock = 16'384;
        constexpr long long       kFirst = 7LL * 32'000'000LL;
        for (const auto& [clockHz, decim] : rows) {
            const double rateHz = clockHz / static_cast<double>(decim);
            for (long long phase = 0; phase < decim; ++phase) {
                std::uint64_t shed = 0, lostOne = 0, lostMany = 0;
                for (long long k = 1; k < 1000; ++k) {
                    const long long before = kFirst + phase + (k - 1) * kBlock * decim;
                    const Spec      due    = Spec::from_ticks(before, clockHz) + Spec(static_cast<double>(kBlock) / rateHz);
                    shed += Source::shedBetween(due, Spec::from_ticks(before + kBlock * decim, clockHz), rateHz);
                    lostOne += Source::shedBetween(due, Spec::from_ticks(before + (kBlock + 1) * decim, clockHz), rateHz);
                    lostMany += Source::shedBetween(due, Spec::from_ticks(before + (kBlock + 1000) * decim, clockHz), rateHz);
                }
                const std::string where = std::format("{:.0f} S/s, the first sample {} of {} ticks off the grid", rateHz, phase, decim);
                expect(shed == 0UL) << "stamps off the grid shed nothing at" << where;
                expect(lostOne == 999UL) << "a sample lost after each block counts one each at" << where;
                expect(lostMany == 999'000UL) << "a thousand lost after each block count a thousand each at" << where;
            }
        }
    });

    cases("controls.uhd-holds-the-tick-grid-across-a-clock-set", [] {
        using Source = FloatSource;
        using Spec = ::uhd::time_spec_t;

        // A block that arrived where the expectation put it cost nothing; one that arrived
        // late cost the gap.
        const Spec expected = Spec(0, 16'384.0 / 2.0e6);
        expect(Source::shedForBlock(true, false, 2.0e6, 2.0e6, expected, expected) == 0UL) << "no gap is no loss";
        expect(Source::shedForBlock(true, false, 2.0e6, 2.0e6, expected, expected + Spec(1.2)) == 2'400'000UL) << "the gap is the count, in samples";

        /*| frame: setting the device clock moves it from the seconds since the device came
                up to a wall-clock time. At 2 MS/s the stamp difference across that move is
                about 3.6e15 samples, and the stream lost none of them.
        */
        const Spec jumped = Spec(1'789'900'000, 0.0);
        expect(Source::shedForBlock(true, true, 2.0e6, 2.0e6, expected, jumped) == 0UL) << "a block that arrived while a clock set was in flight is not measured";
        expect(Source::shedForBlock(true, false, 2.0e6, 2.0e6, expected, jumped) > 1'000'000'000'000'000UL) << "and the same block measured against that clock would count the whole move";
        expect(Source::shedForBlock(false, false, 2.0e6, 2.0e6, expected, expected + Spec(1.2)) == 0UL) << "no expectation yet is no measurement";
        expect(Source::shedForBlock(true, false, 4.0e6, 2.0e6, expected, expected + Spec(1.2)) == 0UL) << "and neither is one formed at another rate";

        // The latch is read from the stream's own stamps.
        constexpr std::uint64_t kNow      = 1'789'936'968'000'000'000UL;
        constexpr std::uint64_t kDeadline = kNow + 1'000'000'000UL;
        expect(FloatSource::clockLatchState(1'789'936'969L, 1'789'936'969L, kNow, kDeadline) == FloatSource::ClockLatch::Latched) << "a block stamped at the second asked for";
        expect(FloatSource::clockLatchState(1'789'936'970L, 1'789'936'969L, kNow, kDeadline) == FloatSource::ClockLatch::Latched) << "or past it";
        expect(FloatSource::clockLatchState(12L, 1'789'936'969L, kNow, kDeadline) == FloatSource::ClockLatch::Pending) << "the seconds since the device came up are not that clock";
        expect(FloatSource::clockLatchState(12L, 1'789'936'969L, kNow + 2'000'000'000UL, kDeadline) == FloatSource::ClockLatch::Abandoned) << "and an edge that never arrived is given up at the deadline";

        // The tag source: the device's own stamp, carried into the host's epoch unless the
        // caller asked for the device's.
        constexpr std::int64_t kUptimeNs = 12'000'000'000LL;
        constexpr std::int64_t kOffset   = 1'789'936'956'000'000'000LL;
        expect(FloatSource::deviceStampNs(kUptimeNs, false, kOffset).value() == kUptimeNs + kOffset) << "a stamp taken before the clock was set still names a host time";
        expect(FloatSource::deviceStampNs(kUptimeNs, true, kOffset).value() == kUptimeNs) << "and the device's own epoch stands where a caller asked for it";
        expect(!FloatSource::deviceStampNs(std::nullopt, false, kOffset).has_value()) << "a block with no stamp carries no device time";
        expect(!FloatSource::deviceStampNs(std::optional<std::int64_t>{12LL}, false, -1'000'000'000'000LL).has_value()) << "and an offset that carries a stamp before the epoch is not a time";

        // The tag a block then carries, against the clock read at the drain.
        constexpr std::uint64_t kWallNs = 1'700'000'000'000'000'000UL;
        expect(FloatSource::blockTagNs(FloatSource::deviceStampNs(kUptimeNs, false, kOffset), kWallNs, 16384UZ, 2.0e6) == static_cast<std::uint64_t>(kUptimeNs + kOffset)) << "the device stamp names the first sample";
        expect(FloatSource::blockTagNs(FloatSource::deviceStampNs(std::nullopt, false, kOffset), kWallNs, 16384UZ, 2.0e6) == kWallNs - 8'192'000UL) << "and without one the drain reading less the block's own duration does";
    });

    cases("controls.uhd-forwards-the-frequency-the-tuner-holds", [] {
        // With no correction the read-back is the answer, whatever UHD coerced it to.
        expect(capture::uhd::tunedFrequencyFrom(914'999'999.404, 0.0) == 914'999'999.404) << "the tuner's own value, unchanged";
        expect(capture::uhd::tunedFrequencyFrom(100.0e6, 0.0) == 100.0e6);

        /*| frame: the tune is the request divided by one plus the fraction, so the value to
                state is the read-back carried back out of that scale. Asking for 1 GHz at
                +100 ppm tunes about 999.9 MHz, and the tuner then reads that back.
        */
        const double tuned = capture::uhd::tuneFrequencyFor(1.0e9, 100.0, std::vector<std::pair<double, double>>{{49.0e6, 6001.0e6}}).value();
        expect(tuned < 1.0e9) << "a fast reference tunes low";
        expect(std::abs(tuned - 1.0e9 / 1.0001) < 1e-3) << "by the exact scale, the request divided by one plus the fraction";
        expect(std::abs(capture::uhd::tunedFrequencyFrom(tuned, 100.0) - 1.0e9) < 1e-3) << "and the frequency stated for it is the one asked for";

        /*| frame: the first-order product differs from the exact form by the request times the
                square of the fraction, which at 1 GHz and 100 ppm is ten hertz — larger than
                the hundredth of a hertz a USRP tunes in.
        */
        expect(std::abs(tuned - 1.0e9 * (1.0 - 100.0 / 1e6)) > 5.0) << "the product form sits about ten hertz away";
        expect(std::abs(tuned - 1.0e9 * (1.0 - 100.0 / 1e6)) < 15.0);

        // Without the scale carried back out, the next write of the stated value would
        // scale it a second time and the tuner would walk.
        expect(capture::uhd::tunedFrequencyFrom(999'900'000.0, 100.0) > 999'900'000.0) << "a positive correction states a frequency above the tuner's";
        expect(capture::uhd::tunedFrequencyFrom(1'000'100'000.0, -100.0) < 1'000'100'000.0) << "and a negative one below it";

        // A correction that scales to zero or turns the sign over has no inverse.
        expect(capture::uhd::tunedFrequencyFrom(100.0e6, -1.0e6) == 100.0e6) << "minus a million ppm states the read-back as it stands";
        expect(capture::uhd::tunedFrequencyFrom(100.0e6, -2.0e6) == 100.0e6) << "and so does anything beyond it";
    });

    cases("controls.uhd-rate-ladder-from-the-device", [] {
        // A B205mini: a programmable master clock, and a stated rate set that is only the
        // ladder of whichever clock the probe caught.
        capture::uhd::DeviceTruth b205;
        b205.mclkMinHz = 220'000.0;
        b205.mclkMaxHz = 61'440'000.0;
        for (int n = 1; n <= 256; ++n) {
            const double r = 16.0e6 / static_cast<double>(n);
            b205.rates.emplace_back(r, r);
        }
        const auto ladder = FloatSource::sampleRatesFor(b205);
        expect(ladder == FloatSource::sampleRates("type=b200")) << "the picks stand, and the 16 MHz ceiling the device stated does not";
        expect(ladder.size() == 10UZ) << "ten entries";
        expect(ladder.front() == 250e3 && ladder.back() == 61440e3) << "250 kS/s to 61.44 MS/s";
        for (const double r : ladder) {
            expect(r >= b205.mclkMinHz / capture::uhd::kMaxDecimation && r <= b205.mclkMaxHz) << "every entry is inside what the master clock reaches";
        }

        // A clock range that cannot reach the top of the list drops the entries above it.
        capture::uhd::DeviceTruth narrow = b205;
        narrow.mclkMaxHz               = 20.0e6;
        const auto narrowLadder        = FloatSource::sampleRatesFor(narrow);
        expect(narrowLadder.size() == 8UZ) << "the entries above 20 MS/s are dropped";
        expect(narrowLadder[6] == 16000e3 && narrowLadder.back() == 20.0e6) << "and the fastest clock is offered after the last pick under it";

        /*| frame: a fixed master clock is the other radio: the stated set is its own ladder,
                and an N-series reaches 100 MHz over an even divisor with the FPGA halfband
                in the chain. The link cuts the top of it: UHD states 125 MB/s for an N2xx's
                link, which carries 31.25 MS/s at four bytes a sample.
        */
        capture::uhd::DeviceTruth fixed;
        fixed.mclkMinHz     = 100.0e6;
        fixed.mclkMaxHz     = 100.0e6;
        fixed.linkBytesPerS = 125.0e6;
        for (int n = 1; n <= 512; ++n) {
            const double r = 100.0e6 / static_cast<double>(n);
            fixed.rates.emplace_back(r, r);
        }
        const auto fixedLadder = capture::uhd::reachableRatesFor(fixed);
        expect(std::ranges::find(fixedLadder, 100.0e6 / 3.0) == fixedLadder.end()) << "an odd divisor runs the CIC alone and droops, so the radio does not reach it";
        expect(std::ranges::find(fixedLadder, 100.0e6 / 7.0) == fixedLadder.end());
        expect(std::ranges::find(fixedLadder, 100.0e6) == fixedLadder.end()) << "the undivided clock is four times what the link carries";
        expect(std::ranges::find(fixedLadder, 50.0e6) == fixedLadder.end()) << "and half of it is twice";
        expect(fixedLadder.back() == 25.0e6) << "25 MS/s is the highest even divisor under the link's 31.25 MS/s";
        expect(std::ranges::find(fixedLadder, 12.5e6) != fixedLadder.end()) << "every even divisor below it is reachable";
        expect(fixedLadder.size() > 100UZ) << "which on a 100 MHz clock is hundreds of entries";
        expect(std::ranges::is_sorted(fixedLadder)) << "ascending";

        /*| frame: what a caller is offered is shorter than that. The entries below about
                1 MS/s sit less than a percent apart, and a list drawn over all of them
                cannot be aimed by hand, so the offer is the static picks for the kind that
                lie on the ladder plus the ladder's own top.
        */
        const auto offered = FloatSource::sampleRatesFor(fixed);
        expect(offered.size() == FloatSource::sampleRates("type=usrp2").size()) << "the offer is the static picks, every one of which this clock reaches";
        expect(offered.front() == 250.0e3 && offered.back() == 25.0e6) << "250 kS/s to the link's ceiling";
        for (const double r : offered) {
            expect(std::ranges::find(fixedLadder, r) != fixedLadder.end()) << "and every entry offered is one the radio reaches";
        }
        expect(offered.size() < fixedLadder.size()) << "the offer is a part of the ladder and not the whole of it";

        // sc8 is two bytes a sample instead of four, so the same link carries twice the rate.
        expect(capture::uhd::wireBytesPerSample("sc16") == 4UZ);
        expect(capture::uhd::wireBytesPerSample("sc8") == 2UZ);
        expect(capture::uhd::linkCeilingHz("sc8", fixed.linkBytesPerS) == 2.0 * capture::uhd::linkCeilingHz("sc16", fixed.linkBytesPerS)) << "half the bytes is twice the rate";
        const auto narrowWire = capture::uhd::reachableRatesFor(fixed, "sc8");
        expect(narrowWire.back() == 50.0e6) << "so sc8 reaches the divisor sc16 could not carry";
        expect(std::ranges::find(narrowWire, 100.0e6) == narrowWire.end()) << "and still not the undivided clock";
        expect(FloatSource::sampleRatesFor(fixed, "sc8").back() == 50.0e6) << "and the top of the ladder is offered whatever the picks reach";

        // A link UHD states no rate for cuts nothing.
        capture::uhd::DeviceTruth unstated = fixed;
        unstated.linkBytesPerS           = 0.0;
        expect(capture::uhd::reachableRatesFor(unstated).back() == 100.0e6) << "with no link rate the ladder is the clock's own reach";

        /*| frame: a request between two entries goes to the nearer entry of the whole
                ladder, so the rate the block states is one it chose rather than whatever the
                device coerced it to. */
        expect(capture::uhd::snapToLadder(8.0e6, fixedLadder) == 100.0e6 / 12.0) << "8 MS/s is nearest decimation 12";
        expect(capture::uhd::snapToLadder(30.72e6, fixedLadder) == 25.0e6) << "and a request above the ceiling lands on the ceiling";
        expect(capture::uhd::snapToLadder(12.5e6, fixedLadder) == 12.5e6) << "an entry is its own nearest";
        expect(capture::uhd::snapToLadder(8.0e6, {}) == 8.0e6) << "an empty ladder leaves the request alone";

        // A probe that described nothing falls back to the picks rather than to an empty
        // list, because a caller with no rates to offer cannot start.
        expect(FloatSource::sampleRatesFor({}) == FloatSource::sampleRates("type=b200")) << "no truth is the static answer";
        expect(capture::uhd::reachableRatesFor({}).empty()) << "and a radio that stated nothing reaches nothing this can name";
    });

    cases("controls.uhd-the-source-rate-answers-for-two-radios", [] {
        /*| frame: an N210, a fixed 100 MHz clock reached over a 1 Gbit link, and a B205mini, whose
                clock is programmable. The receive block's answers are the shared ladder's.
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

        FloatSource src;
        src._openTruth = n210;
        expect(src.rateToWrite(8.0e6) == 100.0e6 / 12.0) << "8 MS/s on an N210 is decimation 12";
        expect(src.rateToWrite(30.72e6) == 25.0e6) << "and 30.72 MS/s is the top of the ladder the link allows";
        expect(FloatSource::sampleRatesFor(n210) == std::vector<double>{250e3, 500e3, 1000e3, 2000e3, 2500e3, 5000e3, 6250e3, 10000e3, 12500e3, 25000e3}) << "an N210 is offered the static picks";
        src._openTruth = b205;
        expect(src.rateToWrite(8.0e6) == 8.0e6) << "a B205mini reaches 8 MS/s by choosing its clock";
        expect(src.rateToWrite(30.72e6) == 30.72e6) << "and 30.72 MS/s the same way";
        expect(FloatSource::sampleRatesFor(b205) == capture::uhd::programmableClockRates()) << "and is offered the programmable picks";
        for (const auto* t : {&n210, &b205}) {
            src._openTruth = *t;
            for (const double request : {8.0e6, 30.72e6}) {
                expect(src.rateToWrite(request) == capture::uhd::rateToWrite(request, *t, 0.0, "sc16", capture::uhd::Direction::Receive, "case")) << "the block answers what the shared ladder answers";
            }
        }
    });

    cases("controls.uhd-an-mpm-device-is-cut-at-its-own-rate", [] {
        using capture::uhd::Direction;
        /*| frame: a device an MPM daemon runs carries mpm_version beside a link-rate node that
                holds 125000000 bytes per second whatever its link, kept as a size_t. This one
                runs a fixed 2 GHz clock and is reached by address, over a 100 Gbit link that
                no node states.
        */
        TreeStandIn mpm;
        mpm.clockRange = ::uhd::meta_range_t(2.0e9, 2.0e9, 0.0);
        mpm.clockHz    = 2.0e9;
        mpm.device->tree->create<std::size_t>("/mboards/0/link_max_rate").set(125000000UZ);
        mpm.device->tree->create<std::string>("/mboards/0/mpm_version").set("5.3");
        capture::uhd::DeviceTruth truth;
        capture::uhd::readTruthInto(mpm, truth, Direction::Receive);
        expect(capture::uhd::statedLinkBytesPerS(mpm) == 0.0) << "a size_t node is one UHD's check does not read, so it states nothing";
        expect(truth.linkBytesPerS == 0.0) << "and the truth carries no link";
        expect(capture::uhd::offersOneClockRate(truth)) << "one master-clock rate is a fixed clock";
        expect(capture::uhd::reachableRatesFor(truth).back() == 2.0e9) << "the ladder reaches the radio's own clock";
        expect(capture::uhd::rateToWrite(2.0e9, truth, 0.0, "sc16", Direction::Receive, "case") == 2.0e9) << "a 2 GS/s request is written as it stands";
        expect(FloatSource::sampleRatesFor(truth).back() == 2.0e9) << "and the top of the offer is the radio's own rate";
        expect(truth.describe().find("link rate unknown, ceiling 2000 MS/s from the radio") != std::string::npos) << "the device line names the ceiling and where it comes from";

        /*| frame: the same radio with the node as a double, the type UHD's check reads, holding
                the 125 MB/s an N2xx states. The figure then cuts the ladder at 31.25 MS/s in
                sc16, which is the 64th divisor of the clock. */
        TreeStandIn stated = mpm;
        stated.device      = std::make_shared<TreeStandIn::Device>();
        stated.device->tree->create<double>("/mboards/0/link_max_rate").set(125.0e6);
        capture::uhd::DeviceTruth statedTruth;
        capture::uhd::readTruthInto(stated, statedTruth, Direction::Receive);
        expect(statedTruth.linkBytesPerS == 125.0e6) << "a double node states the link, nothing taken off";
        expect(capture::uhd::rateToWrite(2.0e9, statedTruth, 0.0, "sc16", Direction::Receive, "case") == 31.25e6) << "and cuts a 2 GS/s request to 31.25 MS/s";
        expect(statedTruth.describe().find("link 125 MB/s as UHD states it") != std::string::npos) << "the device line states UHD's figure";
        expect(statedTruth.describe().find("unknown") == std::string::npos) << "and says nothing is unknown";

        /*| frame: an X4xx at 245.76 MHz states that one clock rate. The request is its own
                clock, decimation 1, where the placeholder read as a stated link would snap it
                to 30.72 MS/s. */
        TreeStandIn x4xx = mpm;
        x4xx.clockRange  = ::uhd::meta_range_t(245.76e6, 245.76e6, 0.0);
        x4xx.clockHz     = 245.76e6;
        capture::uhd::DeviceTruth x4xxTruth;
        capture::uhd::readTruthInto(x4xx, x4xxTruth, Direction::Receive);
        expect(capture::uhd::rateToWrite(245.76e6, x4xxTruth, 0.0, "sc16", Direction::Receive, "case") == 245.76e6) << "245.76 MS/s is written as it stands";
        x4xxTruth.linkBytesPerS = 125.0e6;
        expect(capture::uhd::rateToWrite(245.76e6, x4xxTruth, 0.0, "sc16", Direction::Receive, "case") == 30.72e6) << "the placeholder taken as a stated link snaps it to decimation 8";
    });

    cases("controls.uhd-the-link-ceiling-is-the-rate-uhd-states", [] {
        using capture::uhd::Direction;
        const auto truthOf = [](TreeStandIn& device) {
            capture::uhd::DeviceTruth t;
            capture::uhd::readTruthInto(device, t, Direction::Receive);
            return t;
        };
        const auto write = [](double hz, const capture::uhd::DeviceTruth& t, double clockHz, std::string_view wire) { return capture::uhd::rateToWrite(hz, t, clockHz, wire, Direction::Receive, "case"); };

        // The ceiling is the stated bytes per second over the bytes a sample takes, exactly.
        expect(capture::uhd::linkCeilingHz("sc16", 125.0e6) == 31.25e6) << "UHD's N2xx figure carries 31.25 MS/s in sc16";
        expect(capture::uhd::linkCeilingHz("sc8", 125.0e6) == 62.5e6) << "and 62.5 MS/s in sc8";
        expect(capture::uhd::linkCeilingHz("sc16", 500.0e6) == 125.0e6) << "a B2xx on USB 3 carries 125 MS/s";
        expect(capture::uhd::linkCeilingHz("sc16", 53.248e6) == 13.312e6) << "and on USB 2 13.312 MS/s";

        /*| frame: an X3xx: a fixed 200 MHz clock, reached by address over a link UHD states no
                rate for, as UHD creates no link-rate node for the kind. The reader takes no
                selector, so the address has no say. */
        TreeStandIn x3xx;
        x3xx.clockRange             = ::uhd::meta_range_t(200.0e6, 200.0e6, 0.0);
        x3xx.clockHz                = 200.0e6;
        const auto x3xxTruth        = truthOf(x3xx);
        expect(x3xxTruth.linkBytesPerS == 0.0) << "no node, no link rate";
        expect(capture::uhd::reachableRatesFor(x3xxTruth).back() == 200.0e6) << "the ladder reaches the radio's own 200 MS/s";
        expect(write(200.0e6, x3xxTruth, 0.0, "sc16") == 200.0e6) << "and a 200 MS/s request is written as it stands";
        expect(write(30.72e6, x3xxTruth, 0.0, "sc16") == 200.0e6 / 6.0) << "a request between two divisors goes to the nearer even one";
        expect(x3xxTruth.describe().find("link rate unknown, ceiling 200 MS/s from the radio") != std::string::npos) << "the device line says the link rate is unknown";

        /*| frame: an N2xx: a fixed 100 MHz clock, and the 125 MB/s double UHD's usrp2 driver
                states for its Gigabit Ethernet link. sc16 carries 31.25 MS/s, whose highest
                even divisor is 25 MS/s, and sc8 carries 62.5 MS/s, which reaches 50 MS/s. */
        TreeStandIn n2xx;
        n2xx.device->tree->create<double>("/mboards/0/link_max_rate").set(125.0e6);
        const auto n2xxTruth = truthOf(n2xx);
        expect(n2xxTruth.linkBytesPerS == 125.0e6) << "the truth carries UHD's figure, nothing taken off";
        expect(capture::uhd::reachableRatesFor(n2xxTruth).back() == 25.0e6) << "the sc16 ladder tops at 25 MS/s";
        expect(write(50.0e6, n2xxTruth, 0.0, "sc16") == 25.0e6) << "a 50 MS/s request is snapped to it";
        expect(write(50.0e6, n2xxTruth, 0.0, "sc8") == 50.0e6) << "and written as it stands in sc8";
        expect(n2xxTruth.describe() == std::string("N210r4, link 125 MB/s as UHD states it")) << "the device line states UHD's figure";

        /*| frame: a B2xx: a programmable clock to 61.44 MHz, and the double UHD's b200 driver
                states for its bus: 500 MB/s on USB 3, 53.248 MB/s on USB 2. A clock a control
                pinned makes the radio fixed, and the ladder of that clock is cut at the
                ceiling. */
        const auto b2xxOn = [&truthOf](double bytesPerS) {
            TreeStandIn b2xx;
            b2xx.clockRange = ::uhd::meta_range_t(220.0e3, 61.44e6, 0.0);
            b2xx.clockHz    = 30.72e6;
            if (bytesPerS > 0.0) {
                b2xx.device->tree->create<double>("/mboards/0/link_max_rate").set(bytesPerS);
            }
            return truthOf(b2xx);
        };
        for (const auto& [bytesPerS, pinnedTop] : {std::pair{500.0e6, 30.72e6}, std::pair{53.248e6, 7.68e6}}) {
            const auto b2xxTruth = b2xxOn(bytesPerS);
            expect(b2xxTruth.linkBytesPerS == bytesPerS) << "the truth carries UHD's figure for the bus";
            expect(write(30.72e6, b2xxTruth, 30.72e6, "sc16") == pinnedTop) << "a pinned 30.72 MHz clock tops at its highest even divisor the bus carries";
        }

        // On USB 3 the ceiling, 125 MS/s in sc16, lies past the converter, so it cuts nothing.
        const auto usb3 = b2xxOn(500.0e6);
        expect(write(61.44e6, usb3, 0.0, "sc16") == 61.44e6) << "a programmable clock writes 61.44 MS/s as it stands";
        expect(FloatSource::sampleRatesFor(usb3) == capture::uhd::programmableClockRates()) << "and offers every pick";

        /*| frame: on USB 2 the ceiling is 13.312 MS/s in sc16 and 26.624 MS/s in sc8. The offer
                stops there and ends with the ceiling itself, and a request past it is written
                at the ceiling, as a fixed clock's request is written at the top of its
                ladder. */
        const auto usb2 = b2xxOn(53.248e6);
        const auto usb2Sc16 = FloatSource::sampleRatesFor(usb2, "sc16");
        expect(usb2Sc16.back() == 13.312e6) << "the sc16 offer tops at UHD's ceiling";
        expect(usb2Sc16[usb2Sc16.size() - 2UZ] == 8.0e6) << "after the last pick under it";
        const auto usb2Sc8 = FloatSource::sampleRatesFor(usb2, "sc8");
        expect(usb2Sc8.back() == 26.624e6 && usb2Sc8[usb2Sc8.size() - 2UZ] == 16.0e6) << "and the sc8 offer at twice that";
        expect(write(30.72e6, usb2, 0.0, "sc16") == 13.312e6) << "30.72 MS/s is written at the sc16 ceiling";
        expect(write(30.72e6, usb2, 0.0, "sc8") == 26.624e6) << "and at the sc8 ceiling";
        expect(write(8.0e6, usb2, 0.0, "sc16") == 8.0e6) << "a request under the ceiling stands";

        // A programmable clock UHD states no link for is offered its fastest clock and takes any request.
        const auto unstatedB2xx = b2xxOn(0.0);
        expect(unstatedB2xx.linkBytesPerS == 0.0) << "no node, no link rate";
        expect(FloatSource::sampleRatesFor(unstatedB2xx).back() == 61.44e6) << "the offer reaches the fastest clock";
        expect(write(61.44e6, unstatedB2xx, 0.0, "sc16") == 61.44e6) << "and 61.44 MS/s is written as it stands";
    });

    cases("controls.uhd-several-clock-rates-are-a-variable-clock", [] {
        using capture::uhd::Direction;
        /*| frame: a radio that states two master-clock rates, 245.76 and 250 MHz, and the rate
                set of the one in force. UHD chooses the clock for a request, so the request
                is written as it stands.
        */
        TreeStandIn two;
        two.clockRange = ::uhd::meta_range_t();
        two.clockRange.push_back(::uhd::range_t(245.76e6));
        two.clockRange.push_back(::uhd::range_t(250.0e6));
        two.clockHz = 245.76e6;
        two.device->tree->create<std::string>("/mboards/0/mpm_version").set("5.3");
        capture::uhd::DeviceTruth truth;
        capture::uhd::readTruthInto(two, truth, Direction::Receive);
        expect(truth.mclkMinHz == 245.76e6 && truth.mclkMaxHz == 250.0e6) << "the truth spans both rates";
        expect(!capture::uhd::offersOneClockRate(truth)) << "two rates are a variable clock";
        expect(capture::uhd::reachableRatesFor(truth).empty()) << "which states no ladder of its own";
        expect(capture::uhd::rateToWrite(100.0e6, truth, 0.0, "sc16", Direction::Receive, "case") == 100.0e6) << "and takes a request as it stands";
        const auto offer = FloatSource::sampleRatesFor(truth);
        expect(offer.back() == 250.0e6) << "the offer reaches the fastest clock, far past the last pick";
        expect(offer[offer.size() - 2UZ] == 245.76e6 && offer[offer.size() - 3UZ] == 61.44e6) << "which follows the picks and the other stated clock";

        // The same radio stating only the rate in force is a fixed clock, and the request snaps.
        TreeStandIn one = two;
        one.clockRange  = ::uhd::meta_range_t(245.76e6, 245.76e6, 0.0);
        capture::uhd::DeviceTruth oneTruth;
        capture::uhd::readTruthInto(one, oneTruth, Direction::Receive);
        expect(capture::uhd::offersOneClockRate(oneTruth)) << "one rate is a fixed clock";
        expect(capture::uhd::rateToWrite(100.0e6, oneTruth, 0.0, "sc16", Direction::Receive, "case") == 122.88e6) << "whose nearest even decimation to 100 MS/s is 2";
        expect(!capture::uhd::offersOneClockRate(capture::uhd::DeviceTruth{})) << "a truth stating no clock is neither";
    });

    cases("controls.uhd-a-refused-filter-write-states-no-width", [] {
        /*| frame: the filter applier both blocks run, driven through the two callables that
                stand for the device. A write the device refuses throws, as UHD does.
        */
        for (const auto dir : {capture::uhd::Direction::Receive, capture::uhd::Direction::Transmit}) {
            std::optional<double> written;
            double                held   = 1.5e6; // a width an earlier write left
            int                   writes = 0;
            capture::uhd::applyBandwidthWith(
                2.0e6, written, held,
                [&writes](double) {
                    ++writes;
                    throw std::runtime_error("refused");
                },
                [] { return 2.0e6; }, dir, "case");
            expect(writes == 1) << "the write was made";
            expect(held == 0.0) << "a refused write leaves the block stating no width";
            expect(!written.has_value()) << "and nothing recorded as written, so the next request writes again";

            capture::uhd::applyBandwidthWith(2.0e6, written, held, [](double) {}, [] { return 1.92e6; }, dir, "case");
            expect(written == std::optional<double>{2.0e6}) << "a write that lands is recorded";
            expect(held == 1.92e6) << "and the width stated is the one the device settled on";

            capture::uhd::applyBandwidthWith(2.0e6, written, held, [&writes](double) { ++writes; }, [] { return 0.0; }, dir, "case");
            expect(writes == 1 && held == 1.92e6) << "a width already in force is not written again";
        }
    });

    cases("controls.uhd-a-refused-read-costs-its-own-field", [] {
        using capture::uhd::Direction;
        const auto read = [](std::set<std::string> refused, Direction dir) {
            TruthStandIn device;
            device.refuse = std::move(refused);
            capture::uhd::DeviceTruth truth;
            capture::uhd::readTruthInto(device, truth, dir);
            return truth;
        };
        const auto names = [](const capture::uhd::DeviceTruth& t) {
            std::vector<std::string> out;
            for (const auto& g : t.gains) {
                out.push_back(g.name);
            }
            return out;
        };
        for (const auto dir : {Direction::Receive, Direction::Transmit}) {
            const auto whole = read({}, dir);
            expect(names(whole) == std::vector<std::string>{"PGA0", "BAD", "ADC-pga"}) << "nothing refused, every element";
            expect(whole.product == "N210r4" && whole.clockSources.size() == 3UZ && whole.timeSources.size() == 2UZ && whole.bwCurHz == 2.0e6);
            expect(whole.linkBytesPerS == 0.0) << "a device stating no link rate carries none";
            expect(whole.mclkHz == 100.0e6 && !capture::uhd::reachableRatesFor(whole).empty()) << "and the rate ladder is read";

            expect(names(read({"gain_range:BAD"}, dir)) == std::vector<std::string>{"PGA0", "ADC-pga"}) << "a refused element range drops that element alone";

            const auto noWidth = read({"bandwidth"}, dir);
            expect(noWidth.bwMinHz == 0.2e6 && noWidth.bwMaxHz == 56.0e6) << "a refused filter width keeps the range";
            expect(noWidth.bwCurHz == 0.0) << "and states no width";

            const auto noTimeList = read({"time_sources"}, dir);
            expect(noTimeList.clockSources.size() == 3UZ && noTimeList.clockSource == "internal") << "a refused time-source list keeps the clock-source list";
            expect(noTimeList.timeSources.empty() && noTimeList.timeSource == "none") << "and the time source in force";

            const auto noClockList = read({"clock_sources"}, dir);
            expect(noClockList.clockSources.empty() && noClockList.clockSource == "internal") << "a refused clock-source list keeps the clock in force";
            expect(noClockList.timeSources.size() == 2UZ && noClockList.timeSource == "none") << "and the time-source list";

            const auto noClock = read({"clock_source"}, dir);
            expect(noClock.clockSources.size() == 3UZ && noClock.timeSources.size() == 2UZ) << "a refused clock-source read keeps both lists";

            const auto noSpec = read({"subdev_spec"}, dir);
            expect(noSpec.subdev.empty() && noSpec.product == "N210r4" && noSpec.antennas.size() == 2UZ) << "a refused subdevice spec keeps the rest";

            const auto noPorts = read({"antennas"}, dir);
            expect(noPorts.antennas.empty() && noPorts.antenna == "TX/RX") << "a refused connector list keeps the connector in force";
        }
    });

    cases("controls.uhd-a-pinned-clock-is-a-fixed-clock", [] {
        /*| frame: a B205mini once a control has written its converter clock. The device
                still states the range it can reach, but UHD's own choice is cleared inside
                the driver until the next open, so every rate from here is that one clock
                over a decimation.
        */
        capture::uhd::DeviceTruth b205;
        b205.mclkMinHz = 220'000.0;
        b205.mclkMaxHz = 61'440'000.0;
        b205.mclkHz    = 30.72e6;
        for (int n = 1; n <= 256; ++n) {
            const double r = 30.72e6 / static_cast<double>(n); // the ladder the device states once the clock is pinned
            b205.rates.emplace_back(r, r);
        }

        // Left on the stated range the radio reads as programmable, and nothing is snapped.
        expect(capture::uhd::reachableRatesFor(b205).empty()) << "a clock that can move states no ladder of its own";
        expect(FloatSource::sampleRatesFor(b205) == FloatSource::sampleRates("type=b200")) << "so the picks are what a caller is offered";

        const auto pinned = capture::uhd::ladderTruthFor(b205, 30.72e6);
        expect(pinned.mclkMinHz == pinned.mclkMaxHz) << "a clock in force is a fixed clock";
        expect(pinned.mclkMinHz == 30.72e6);
        const auto ladder = capture::uhd::reachableRatesFor(pinned);
        expect(!ladder.empty()) << "which states its own ladder";
        expect(std::ranges::find(ladder, 30.72e6 / 15.0) == ladder.end()) << "decimation 15 is odd, so the radio is not offered it";
        expect(std::ranges::find(ladder, 30.72e6 / 16.0) != ladder.end()) << "decimation 16 is even";
        expect(capture::uhd::snapToLadder(2.0e6, ladder) == 30.72e6 / 16.0) << "so a 2 MS/s request lands on 1.92 MS/s rather than on the 2.048 MS/s UHD reaches by an odd decimation";
        expect(capture::uhd::snapToLadder(7.68e6, ladder) == 7.68e6) << "and a rate the pinned clock divides exactly is its own answer";

        // Nothing pinned leaves the truth alone, whatever the device stated.
        expect(capture::uhd::ladderTruthFor(b205, 0.0).mclkMaxHz == b205.mclkMaxHz) << "no clock in force changes nothing";
    });

    cases("controls.uhd-reports-a-rate-the-host-cannot-carry", [] {
        /*| frame: what the host took against what the rate in force should have delivered.
                No header states what a link carries, so this is the one statement about it
                that holds whatever the link is.
        */
        expect(FloatSource::deliveryShortfall(100'000'000UL, 10.0, 10.0e6).value() == 0.0) << "a stream that kept up is short of nothing";
        expect(std::abs(FloatSource::deliveryShortfall(508'000'000UL, 10.0, 61.44e6).value() - 0.173) < 0.002) << "a B205mini asked for 61.44 MS/s delivers about 83 percent of it";
        expect(FloatSource::deliveryShortfall(508'000'000UL, 10.0, 61.44e6).value() > FloatSource::kShortfallFraction) << "which is past the fraction that is worth a line";
        expect(FloatSource::deliveryShortfall(101'000'000UL, 10.0, 10.0e6).value() < 0.0) << "a count past the rate is a negative shortfall rather than a fault";

        expect(!FloatSource::deliveryShortfall(0UL, 0.0, 10.0e6).has_value()) << "no window says nothing";
        expect(!FloatSource::deliveryShortfall(0UL, 10.0, 0.0).has_value()) << "and neither does no rate";

        // The clock is read once the stream has delivered what the rest of the window holds.
        using Src = FloatSource;
        expect(Src::shortfallNextCheck(0UL, 0.0, 10.0e6) == static_cast<std::uint64_t>(Src::kShortfallWindowS * 10.0e6)) << "from the start, the whole window at the rate";
        expect(Src::shortfallNextCheck(40'000'000UL, Src::kShortfallWindowS / 2.0, 10.0e6) == 40'000'000UL + static_cast<std::uint64_t>(Src::kShortfallWindowS / 2.0 * 10.0e6)) << "part way, the rest of it";
        expect(Src::shortfallNextCheck(7UL, Src::kShortfallWindowS, 10.0e6) == 7UL) << "a closed window reads the clock at the next receive";
        expect(Src::shortfallNextCheck(7UL, Src::kShortfallWindowS - 1.0e-9, 10.0e6) == 7UL) << "and so does one closing inside a sample";
        expect(Src::shortfallNextCheck(7UL, 0.0, 0.0) == 7UL) << "as does a rate of zero";
        expect(Src::shortfallNextCheck(7UL, 0.0, std::numeric_limits<double>::quiet_NaN()) == 7UL) << "or a rate that is not a number";
        expect(Src::shortfallNextCheck(7UL, 0.0, std::numeric_limits<double>::infinity()) > (1ULL << 61U)) << "an unbounded rate stays inside the type";
    });

    cases("controls.uhd-offers-only-the-controls-the-device-has", [] {
        const auto named = [](const std::vector<capture::ControlDesc>& cs, const char* id) { return std::ranges::find_if(cs, [id](const auto& c) { return c.id == id; }) != cs.end(); };
        const capture::TruthContext ctx{.deviceParams = "serial=X", .sampleRate = 2.0e6, .centerFreq = 100.0e6};

        // A B2xx: a filter with room in it, both frontend corrections, a programmable clock.
        capture::uhd::DeviceTruth rich;
        rich.bwMinHz          = 0.2e6;
        rich.bwMaxHz          = 56.0e6;
        rich.mclkMinHz        = 220.0e3;
        rich.mclkMaxHz        = 61.44e6;
        rich.hasAgc           = true;
        rich.hasDcOffsetCorr  = true;
        rich.hasIqBalanceCorr = true;
        const auto richControls = FloatSource::describeControls(rich, ctx);
        expect(named(richControls, "BANDWIDTH")) << "a filter with room in it is a control";
        expect(named(richControls, "DC_CORR")) << "and so is each correction the frontend carries";
        expect(named(richControls, "IQ_CORR"));
        expect(named(richControls, "MASTER_CLOCK")) << "a programmable clock is a control";
        expect(named(richControls, "WIRE_FORMAT")) << "the wire format is offered on every model";

        /*| frame: an N-series with a WBX: a fixed 40 MHz filter, a DC offset correction and
                no IQ balance one, and a clock that cannot be moved. */
        capture::uhd::DeviceTruth plain;
        plain.bwMinHz         = 40.0e6;
        plain.bwMaxHz         = 40.0e6;
        plain.bwCurHz         = 40.0e6;
        plain.mclkMinHz       = 100.0e6;
        plain.mclkMaxHz       = 100.0e6;
        plain.hasDcOffsetCorr = true;
        const auto plainControls = FloatSource::describeControls(plain, ctx);
        expect(!named(plainControls, "BANDWIDTH")) << "a filter with one width is not a control a caller can move";
        expect(named(plainControls, "DC_CORR")) << "the correction the tree carries is offered";
        expect(!named(plainControls, "IQ_CORR")) << "and the one it does not carry is not";
        expect(!named(plainControls, "MASTER_CLOCK")) << "a fixed clock is not a control";
        expect(named(plainControls, "WIRE_FORMAT"));

        // The wire format's options are the formats a streamer is built for, sc16 first.
        const auto wire = std::ranges::find_if(plainControls, [](const auto& c) { return c.id == "WIRE_FORMAT"; });
        expect(wire->kind == 3) << "an enum over the format list";
        expect(wire->options == std::vector<std::string>{"sc16", "sc8"});
        expect(wire->defValue == 0.0) << "sc16 by default, which keeps every sample's sixteen bits";
        expect(wire->label.find("dynamic range") != std::string::npos) << "and the label says what the narrow format costs";
    });

    cases("controls.uhd-states-when-each-control-applies", [] {
        /*| frame: a radio with every control the source can state: two gain elements, a
                filter with room in it, both corrections, a programmable clock, and the
                reference and timing lists of a unit carrying a GPSDO. */
        capture::uhd::DeviceTruth t;
        t.gains.push_back({"PGA", 0.0, 76.0, 1.0, 30.0});
        t.gains.push_back({"ADC-pga", 0.0, 6.0, 0.5, 3.0});
        t.bwMinHz          = 0.2e6;
        t.bwMaxHz          = 56.0e6;
        t.mclkMinHz        = 220.0e3;
        t.mclkMaxHz        = 61.44e6;
        t.hasDcOffsetCorr  = true;
        t.hasIqBalanceCorr = true;
        t.clockSources     = {"internal", "external", "mimo", "gpsdo"};
        t.clockSource      = "gpsdo";
        t.timeSources      = {"none", "external", "mimo", "gpsdo"};
        t.timeSource       = "gpsdo";
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 100.0e6};
        const auto                  surface = FloatSource::describeControls(t, ctx, 2.0e6);

        /*| frame: the five settings the start alone reads that a control reaches: the rate
                is written once the device is open, ahead of every other setting, the
                reference and timing selections before the stream is configured, the wire
                format when the streamer is built, and the converter clock as a key of the
                address the device is opened with. */
        const std::set<std::string> atStart{"CLOCK_SOURCE", "TIME_SOURCE", "WIRE_FORMAT", "MASTER_CLOCK", "SAMPLE_RATE"};
        std::set<std::string>       stated;
        for (const auto& c : surface) {
            stated.insert(c.id);
            const bool start = c.appliesAt == capture::AppliesAt::Start;
            expect(start == atStart.contains(c.id)) << c.id << " states the start exactly where the start alone reads its setting";
        }
        for (const std::string& id : atStart) {
            expect(stated.contains(id)) << "the surface offers " << id;
        }
        for (const char* id : {"PGA", "ADC-pga", "BANDWIDTH", "DC_CORR", "IQ_CORR", "LO_OFFSET", "DEVICE_TIME"}) {
            expect(stated.contains(id)) << "and " << id << ", which a running stream takes";
        }

        // The transmit surface holds one control that waits for a start, the rate.
        capture::uhd::DeviceTruth tx = t;
        tx.antennas                  = {"TX/RX", "CAL"};
        tx.antenna                   = "TX/RX";
        const auto sinkSurface = capture::uhd::Sink::describeControls(tx, ctx, 2.0e6);
        for (const auto& c : sinkSurface) {
            expect((c.appliesAt == capture::AppliesAt::Start) == (c.id == capture::kSampleRateControl)) << c.id << " on the sink states the start for the rate alone";
        }
        expect(capture::test::descriptorOf(sinkSurface, capture::kSampleRateControl).has_value()) << "the sink surface offers SAMPLE_RATE";
    });

    cases("controls.uhd-reference-selection-comes-from-the-device-list", [] {
        // An N210 with a GPSDO lists four clock sources; a B205mini lists two of them.
        constexpr std::size_t kSources = 4UZ;

        expect(FloatSource::optionIndexFor(0.0, kSources).value() == 0UZ) << "the value is an index into the device's own list";
        expect(FloatSource::optionIndexFor(3.0, kSources).value() == 3UZ) << "including its last entry";
        expect(FloatSource::optionIndexFor(1.4, kSources).value() == 1UZ) << "a value between two indices names the nearer";
        expect(FloatSource::optionIndexFor(1.6, kSources).value() == 2UZ);

        /*| frame: a stored index outlives the device it was stored against, so an index the
                next radio's list does not reach names nothing rather than its first entry or
                a position off the end of it. */
        expect(!FloatSource::optionIndexFor(4.0, kSources).has_value()) << "an index past the list names nothing";
        expect(!FloatSource::optionIndexFor(-1.0, kSources).has_value()) << "and neither does one below it";
        expect(!FloatSource::optionIndexFor(std::numeric_limits<double>::quiet_NaN(), kSources).has_value()) << "nor a value that is not a number";
        expect(!FloatSource::optionIndexFor(1.0e18, kSources).has_value()) << "nor one no index type holds";
        expect(!FloatSource::optionIndexFor(0.0, 0UZ).has_value()) << "a radio that listed no source offers no selection";

        // The reference control a host lays out starts at the source the unit runs on.
        capture::uhd::DeviceTruth onExternal;
        onExternal.clockSources = {"internal", "external", "gpsdo"};
        onExternal.clockSource  = "external";
        const auto reference    = capture::test::descriptorOf(FloatSource::describeControls(onExternal, {}), "CLOCK_SOURCE");
        expect(reference.has_value() && reference->defValue == 1.0) << "the reference control defaults to the source in force";
    });

    cases("controls.uhd-master-clock-ladder", [] {
        // A B205mini states 220 kHz to 61.44 MHz, which holds every pick.
        capture::uhd::DeviceTruth b205;
        b205.mclkMinHz    = 220.0e3;
        b205.mclkMaxHz    = 61.44e6;
        const auto ladder = capture::uhd::masterClockLadderMHz(b205);
        expect(ladder.front() == 0.0) << "the first entry is the choice UHD makes for itself";
        expect(ladder.back() == 61.44) << "and the last is the fastest clock the device states";
        expect(std::ranges::is_sorted(ladder)) << "ascending, in MHz";
        expect(std::ranges::find(ladder, 30.72) != ladder.end()) << "the clock 7.68 MS/s divides exactly";

        // A clock range that reaches none of the picks offers nothing at all rather than a
        // list with only the automatic entry in it.
        capture::uhd::DeviceTruth narrow = b205;
        narrow.mclkMaxHz               = 1.0e6;
        expect(capture::uhd::masterClockLadderMHz(narrow).empty()) << "no pick inside the range is no control";

        // A fixed clock is not a choice.
        capture::uhd::DeviceTruth fixed;
        fixed.mclkMinHz = 100.0e6;
        fixed.mclkMaxHz = 100.0e6;
        expect(capture::uhd::masterClockLadderMHz(fixed).empty()) << "a clock that cannot move offers nothing";
    });

    cases("controls.uhd-a-radio-stating-clocks-above-the-converter-picks", [] {
        using capture::uhd::Direction;
        const auto pointsOf = [](std::initializer_list<double> mhz) {
            TreeStandIn radio;
            radio.clockRange = ::uhd::meta_range_t();
            for (const double m : mhz) {
                radio.clockRange.push_back(::uhd::range_t(m * 1e6));
            }
            radio.clockHz = std::data(mhz)[mhz.size() - 1UZ] * 1e6;
            capture::uhd::DeviceTruth t;
            capture::uhd::readTruthInto(radio, t, Direction::Receive);
            return t;
        };
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 100.0e6};
        const auto clockOf = [&ctx](const capture::uhd::DeviceTruth& t) -> std::optional<capture::ControlDesc> {
            for (const auto& c : FloatSource::describeControls(t, ctx)) {
                if (c.id == "MASTER_CLOCK") {
                    return inMegahertz(c);
                }
            }
            return std::nullopt;
        };

        // A radio stating three separate clocks, the three the X3xx clock driver has modes for.
        const auto x3xx = pointsOf({120.0, 184.32, 200.0});
        expect(x3xx.mclkPoints == std::vector<double>{120.0e6, 184.32e6, 200.0e6}) << "the truth carries the stated clocks";
        expect(capture::uhd::masterClockLadderMHz(x3xx) == std::vector<double>{0.0, 120.0, 184.32, 200.0}) << "the ladder is those clocks after the automatic entry";
        const auto x3xxClock = clockOf(x3xx);
        expect(fatal(x3xxClock.has_value()));
        expect(!x3xxClock->anyInRange && x3xxClock->min == 0.0 && x3xxClock->max == 200.0) << "a list of points, no span between them";
        const auto x3xxRates = capture::uhd::sampleRatesFor(x3xx);
        expect(x3xxRates.size() >= 3UZ && x3xxRates.back() == 200.0e6) << "the offer reaches the fastest clock";
        expect(std::ranges::find(x3xxRates, 120.0e6) != x3xxRates.end() && std::ranges::find(x3xxRates, 184.32e6) != x3xxRates.end()) << "and carries each stated clock";
        expect(std::ranges::is_sorted(x3xxRates));

        // An N3xx-shaped radio of each daughterboard.
        const auto n310 = pointsOf({122.88, 125.0, 153.6});
        expect(capture::uhd::masterClockLadderMHz(n310) == std::vector<double>{0.0, 122.88, 125.0, 153.6}) << "an N310 offers its three clocks";
        expect(!clockOf(n310)->anyInRange);
        const auto n320 = pointsOf({200.0, 245.76, 250.0});
        expect(capture::uhd::masterClockLadderMHz(n320) == std::vector<double>{0.0, 200.0, 245.76, 250.0}) << "an N320 offers its three";
        const auto n320Rates = capture::uhd::sampleRatesFor(n320);
        expect(n320Rates.back() == 250.0e6 && std::ranges::find(n320Rates, 245.76e6) != n320Rates.end()) << "and its rates reach 250 MS/s";

        // A link ceiling UHD states cuts the stated clocks as it cuts the picks.
        auto linked          = x3xx;
        linked.linkBytesPerS = 500.0e6;
        const auto cut       = capture::uhd::sampleRatesFor(linked);
        expect(cut.back() == 125.0e6) << "the offer tops at 500 MB/s over four bytes";
        expect(std::ranges::find(cut, 120.0e6) != cut.end() && std::ranges::find(cut, 184.32e6) == cut.end()) << "120 MHz stays and 184.32 MHz goes";

        // A span that covers the clocks above the converter picks offers them too.
        capture::uhd::DeviceTruth span;
        span.mclkMinHz      = 5.0e6;
        span.mclkMaxHz      = 250.0e6;
        span.mclkContinuous = true;
        const auto spanLadder = capture::uhd::masterClockLadderMHz(span);
        expect(spanLadder.back() == 250.0 && std::ranges::find(spanLadder, 184.32) != spanLadder.end() && std::ranges::find(spanLadder, 61.44) != spanLadder.end()) << "the picks inside the span";

        // A B2xx span stops where its converter stops.
        capture::uhd::DeviceTruth b205;
        b205.mclkMinHz = 220.0e3;
        b205.mclkMaxHz = 61.44e6;
        expect(capture::uhd::masterClockLadderMHz(b205).back() == 61.44) << "no pick above 61.44 MHz on a B2xx";

        /*| frame: a radio stating one clock, 200 MHz, and no link rate, under a product name
                the table does not hold. The clock is fixed and offers no control; its rate offer
                climbs past the last static pick by the decimations of a power of two. */
        TreeStandIn fixed;
        fixed.clockRange = ::uhd::meta_range_t(200.0e6, 200.0e6, 0.0);
        fixed.clockHz    = 200.0e6;
        capture::uhd::DeviceTruth fixedTruth;
        capture::uhd::readTruthInto(fixed, fixedTruth, Direction::Receive);
        expect(fixedTruth.mclkPoints.empty() && capture::uhd::masterClockLadderMHz(fixedTruth).empty()) << "one clock is no choice";
        const auto fixedRates = capture::uhd::sampleRatesFor(fixedTruth);
        const auto at25       = std::ranges::find(fixedRates, 25.0e6);
        expect(fatal(at25 != fixedRates.end())) << "the last static pick";
        expect(std::vector<double>(at25, fixedRates.end()) == std::vector<double>{25.0e6, 50.0e6, 100.0e6, 200.0e6}) << "then decimations 4, 2 and 1";
    });

    cases("controls.uhd-a-product-table-offers-the-clocks-of-a-fixed-clock-radio", [] {
        using capture::uhd::Direction;
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 100.0e6};
        // A radio UHD states as one clock, named as UHD names the product, behind a frontend.
        const auto fixedAt = [](std::string_view product, double clockHz, std::string_view frontend = {}) {
            TreeStandIn radio;
            radio.clockRange = ::uhd::meta_range_t(clockHz, clockHz, 0.0);
            radio.clockHz    = clockHz;
            radio.mboardName = std::string(product);
            radio.mboardId   = std::string(product);
            radio.frontend   = std::string(frontend);
            capture::uhd::DeviceTruth t;
            capture::uhd::readTruthInto(radio, t, Direction::Receive);
            return t;
        };
        const auto clockOf = [&ctx](const capture::uhd::DeviceTruth& t) -> std::optional<capture::ControlDesc> {
            for (const auto& c : FloatSource::describeControls(t, ctx)) {
                if (c.id == "MASTER_CLOCK") {
                    return inMegahertz(c);
                }
            }
            return std::nullopt;
        };
        const auto ladderOf = [&clockOf, &fixedAt](std::string_view product, double clockHz) {
            const auto c = clockOf(fixedAt(product, clockHz));
            return c.has_value() ? c->listValues : std::vector<double>{};
        };

        // An X310 stating 200 MHz alone.
        const auto x310 = fixedAt("X310", 200.0e6);
        expect(capture::uhd::offersOneClockRate(x310)) << "the truth is a fixed clock";
        const auto x310Clock = clockOf(x310);
        expect(fatal(x310Clock.has_value())) << "a fixed clock the table knows is a control";
        expect(x310Clock->listValues == std::vector<double>{0.0, 184.32, 200.0}) << "the automatic entry and the X3xx clocks";
        expect(!x310Clock->anyInRange && x310Clock->min == 0.0 && x310Clock->max == 200.0) << "a list of points";
        expect(x310Clock->appliesAt == capture::AppliesAt::Start) << "applied at the next start";
        const auto x310Hz = capture::test::descriptorOf(FloatSource::describeControls(x310, ctx), "MASTER_CLOCK");
        expect(x310Hz.has_value() && x310Hz->setting == "master_clock_rate" && x310Hz->unit == "Hz") << "the descriptor names master_clock_rate, in its unit";
        expect(x310Clock->label == std::string("Master clock (200 MHz in force; a pick applies at the next start)")) << "the label names the clock in force: " << x310Clock->label;
        expect(ladderOf("X310", 184.32e6) == std::vector<double>{0.0, 184.32, 200.0}) << "the same list at the other clock";

        // The rate offer stays the ladder of the clock in force.
        auto unnamed    = x310;
        unnamed.model   = "";
        unnamed.product = "";
        const auto rateOf = [&ctx](const capture::uhd::DeviceTruth& t) {
            for (const auto& c : FloatSource::describeControls(t, ctx)) {
                if (c.id == "SAMPLE_RATE") {
                    return c;
                }
            }
            return capture::ControlDesc{};
        };
        expect(!clockOf(unnamed).has_value()) << "without a product the fixed clock has no control";
        expect(!rateOf(x310).listValues.empty() && rateOf(x310) == rateOf(unnamed)) << "the table moves no rate";

        // The ladder reads the information map's product where the truth read no motherboard name.
        auto byId  = fixedAt("", 200.0e6);
        byId.product = "X310";
        expect(byId.model.empty() && clockOf(byId).has_value() && clockOf(byId)->listValues == x310Clock->listValues) << "an X310 named by the map alone";

        // Each product of the table at a clock it takes.
        expect(ladderOf("X300", 200.0e6) == std::vector<double>{0.0, 184.32, 200.0});
        expect(ladderOf("NI-2974", 200.0e6) == std::vector<double>{0.0, 184.32, 200.0}) << "an X310 motherboard under its own name";
        expect(ladderOf("n300", 125.0e6) == std::vector<double>{0.0, 122.88, 125.0, 153.6});
        expect(ladderOf("n310", 153.6e6) == std::vector<double>{0.0, 122.88, 125.0, 153.6});
        expect(ladderOf("n320", 245.76e6) == std::vector<double>{0.0, 200.0, 245.76, 250.0});
        expect(ladderOf("x410", 250.0e6) == std::vector<double>{0.0, 245.76, 250.0}) << "an X410 on a 200 MHz image";
        expect(ladderOf("x410", 491.52e6) == std::vector<double>{0.0, 491.52, 500.0}) << "an X410 on a 400 MHz image";
        const std::vector<double> x440All{0.0, 125.0, 307.2, 327.68, 360.0, 368.64, 400.0, 500.0, 1000.0, 2000.0};
        expect(ladderOf("x440", 368.64e6) == x440All) << "an X440 clock two images take offers the clocks of both";
        expect(ladderOf("x440", 125.0e6) == x440All) << "and one every image takes offers the clocks of all three, so a pick of it keeps the control";
        expect(ladderOf("x440", 2000.0e6) == x440All) << "a clock of the xx_1600 image alone offers that image's set";

        // An X3xx behind a TwinRX takes 200 MHz alone.
        const auto twinRx = fixedAt("X310", 200.0e6, "TwinRX RX0");
        expect(twinRx.frontend == std::string("TwinRX RX0")) << "the truth reads the frontend's name";
        const auto twinRxClock = clockOf(twinRx);
        expect(fatal(twinRxClock.has_value())) << "the control stays";
        expect(twinRxClock->listValues == std::vector<double>{0.0, 200.0}) << "and offers 200 MHz alone";
        expect(clockOf(fixedAt("X310", 200.0e6, "UBX RX"))->listValues == x310Clock->listValues) << "another frontend keeps both clocks";

        // Outside the table: another product, or a clock no set of the product holds.
        expect(!clockOf(fixedAt("N210r4", 100.0e6)).has_value()) << "an N210 is still a fixed clock with no control";
        TreeStandIn n210;
        capture::uhd::DeviceTruth n210Truth;
        capture::uhd::readTruthInto(n210, n210Truth, Direction::Receive);
        expect(n210Truth.model == std::string("N210r4") && !clockOf(n210Truth).has_value()) << "as the truth reads it";
        expect(ladderOf("X310", 120.0e6).empty()) << "a clock outside the X3xx set offers nothing";
        expect(ladderOf("x410", 122.88e6).empty()) << "nor an X410 clock of an image the table does not name";
        expect(ladderOf("x310", 200.0e6).empty()) << "the name is matched as UHD spells it";

        // The B2xx path: a span of the converter's picks, labeled as before.
        capture::uhd::DeviceTruth b205;
        b205.model     = "B205mini";
        b205.mclkMinHz = 220.0e3;
        b205.mclkMaxHz = 61.44e6;
        b205.mclkHz    = 32.0e6;
        const auto b205Clock = clockOf(b205);
        expect(fatal(b205Clock.has_value()));
        expect(b205Clock->listValues == std::vector<double>{0.0, 5.0, 10.0, 16.0, 20.0, 30.72, 32.0, 40.0, 61.44}) << "the converter picks";
        expect(b205Clock->label == std::string("Master clock")) << "and the plain label";
    });

    cases("controls.uhd-a-start-names-each-value-the-device-does-not-run", [] {
        using capture::uhd::RunValues;
        using capture::uhd::runConflict;
        const RunValues running{.clockSource = "internal", .timeSource = "internal", .masterClockHz = 32.0e6, .rateHz = 2.0e6};

        expect(runConflict(running, running, false).empty()) << "a device running every value asked is no conflict";
        expect(runConflict(RunValues{}, running, true).empty()) << "nor is one where every value is automatic, whoever holds the device";
        expect(runConflict({.rateHz = 2.0e6 + 0.9}, running, false).empty()) << "a rate within UHD's one sample per second is met";

        const std::string clock = runConflict({.clockSource = "gpsdo"}, running, true);
        expect(!clock.empty()) << "a clock source another block runs against is refused";
        const std::string time = runConflict({.timeSource = "gpsdo"}, running, false);
        expect(!time.empty()) << "and so is a time source the device does not run";

        const std::string mclk = runConflict({.masterClockHz = 30.72e6}, running, true);
        expect(!mclk.empty()) << "and so is a master clock";

        const RunValues   snapped{.clockSource = "internal", .timeSource = "internal", .masterClockHz = 30.72e6, .rateHz = 1.92e6};
        const std::string rate = runConflict({.masterClockHz = 30.72e6, .rateHz = 2.0e6}, snapped, false);
        expect(!rate.empty()) << "a rate the clock in force does not divide is refused";
        const std::string shared = runConflict({.rateHz = 7.68e6}, {.masterClockHz = 32.0e6, .rateHz = 8.0e6}, true);
        expect(!shared.empty()) << "and so is a rate another block holds the clock against";

        const std::string both = runConflict({.clockSource = "gpsdo", .rateHz = 4.0e6}, running, true);
        expect(!both.empty()) << "and two values missed at once";

        expect(capture::uhd::automaticInForceLine({.masterClockHz = 0.0, .rateHz = 2.0e6}, running, "uhd::Source") == "[uhd::Source] the device runs clock source internal, time source internal, master clock 32000000 Hz")
            << "the values left automatic are stated";
        expect(capture::uhd::automaticInForceLine(running, running, "uhd::Source").empty()) << "and nothing where every value was asked for";
    });

    cases("controls.uhd-the-owner-count-is-read-on-a-b2xx-alone", [] {
        using capture::uhd::heldElsewhere;
        TreeStandIn usrp;
        usrp.mboardName = "B210";
        expect(!heldElsewhere(usrp)) << "a lone handle on a B210: the device object and the copy read";
        const auto other = usrp.device; // a second owner, as a second open adds
        expect(heldElsewhere(usrp)) << "a B210 another owner holds";
        for (const char* model : {"B200mini", "B205mini"}) {
            usrp.mboardName = model;
            expect(heldElsewhere(usrp)) << model << " reads the count as a B210 does";
        }
        for (const char* model : {"X310", "N310", "X410", "N210r4"}) {
            usrp.mboardName = model;
            expect(!heldElsewhere(usrp)) << model << " is not read, whatever the count";
        }
        expect(usrp.get_device().use_count() > 2) << "the count those models were not read on stays above a lone handle's";
    });

    cases("controls.uhd-a-rate-pair-past-the-automatic-clock-is-refused", [] {
        using capture::uhd::autoClockOverflow;
        using capture::uhd::Direction;
        using capture::uhd::DspRate;
        constexpr std::array<std::size_t, 1> first{0UZ};
        const double                          coerced = 61.44e6 / 31.0; // 2 MS/s on a 61.44 MHz clock, decimation 31
        const auto                            lcm64   = [](std::uint64_t a, std::uint64_t b) { return std::lcm(a, b); };
        expect(fatal(lcm64(1981935U, 7680000U) > std::numeric_limits<std::uint32_t>::max())) << "the pair overflows 32 bits";
        expect(fatal(lcm64(2000000U, 7680000U) <= std::numeric_limits<std::uint32_t>::max())) << "and the request beside the same rate does not";

        const std::vector<DspRate> sinkFirst{{.dir = Direction::Transmit, .channel = 0UZ, .hz = 7.68e6}, {.dir = Direction::Receive, .channel = 0UZ, .hz = coerced}};
        expect(autoClockOverflow(2.0e6, 2.0e6, Direction::Receive, first, sinkFirst).empty()) << "the write of 2 MS/s beside 7.68 MS/s passes";
        const std::string built = autoClockOverflow(2.0e6, coerced, Direction::Receive, first, sinkFirst);
        expect(!built.empty()) << "a rate whose common clock leaves the range is refused";

        const std::vector<DspRate> sourceFirst{{.dir = Direction::Receive, .channel = 0UZ, .hz = coerced}};
        const std::string          written = autoClockOverflow(7.68e6, 7.68e6, Direction::Transmit, first, sourceFirst);
        expect(!written.empty()) << "in either start order";
        expect(autoClockOverflow(7.68e6, 7.68e6, Direction::Receive, first, sourceFirst).empty()) << "the block's own channel is the rate it replaces";
        expect(!autoClockOverflow(7.68e6, 7.68e6, Direction::Receive, std::array<std::size_t, 1>{1UZ}, sourceFirst).empty()) << "and another channel of its direction is not";
        expect(autoClockOverflow(2.5e6, 61.44e6 / 25.0, Direction::Receive, first, sinkFirst).empty()) << "2.5 MS/s coerced to 2.4576 MS/s beside 7.68 MS/s passes";
        expect(autoClockOverflow(0.0, 0.0, Direction::Receive, first, sinkFirst).empty()) << "a rate nobody read back asks nothing";

        TreeStandIn usrp;
        usrp.mboardName = "B210";
        auto tree       = usrp.device->tree;
        expect(capture::uhd::autoClockRates(usrp).empty()) << "a tree without the automatic clock node";
        tree->create<bool>("/mboards/0/auto_tick_rate").set(false);
        for (const auto& [dsp, set, hz] : {std::tuple{"/mboards/0/rx_dsps/0", true, coerced}, std::tuple{"/mboards/0/rx_dsps/1", false, 1.0e6}, std::tuple{"/mboards/0/tx_dsps/0", true, 7.68e6}}) {
            tree->create<bool>(std::string(dsp) + "/rate/set").set(set);
            tree->create<double>(std::string(dsp) + "/rate/value").set(hz);
        }
        expect(capture::uhd::autoClockRates(usrp).empty()) << "a clock the open fixed";
        tree->access<bool>("/mboards/0/auto_tick_rate").set(true);
        const auto rates = capture::uhd::autoClockRates(usrp);
        expect(fatal(rates.size() == 2UZ)) << "the two DSPs whose rates were written, of " << rates.size();
        expect(rates[0].dir == Direction::Receive && rates[0].channel == 0UZ && rates[0].hz == coerced);
        expect(rates[1].dir == Direction::Transmit && rates[1].channel == 0UZ && rates[1].hz == 7.68e6);
        expect(autoClockOverflow(2.0e6, coerced, Direction::Receive, first, rates) == built) << "the tree read gives the same answer";
    });

    cases("controls.uhd-a-two-channel-rate-write-is-checked-before-each-channel", [] {
        using capture::uhd::Direction;
        /*| frame: a B210 on its automatic clock, which this stand-in holds at 61.44 MHz, so a
                rate lands on the nearest whole decimation of it, as a shared clock coerces a
                rate it does not reach. Each write is counted and lands in the property tree as
                UHD's does.
        */
        struct RateStandIn : TreeStandIn {
            int  writes = 0;
            void set_rx_rate(double hz, std::size_t ch) {
                ++writes;
                const std::string at = "/mboards/0/rx_dsps/" + std::to_string(ch) + "/rate";
                device->tree->access<bool>(at + "/set").set(true);
                device->tree->access<double>(at + "/value").set(clockHz / std::round(clockHz / hz));
            }
            double get_rx_rate(std::size_t ch) const { return device->tree->access<double>("/mboards/0/rx_dsps/" + std::to_string(ch) + "/rate/value").get(); }
            void   set_tx_rate(double, std::size_t) { throw std::runtime_error("the receive case writes no transmit rate"); }
            double get_tx_rate(std::size_t) const { return 0.0; }
        };
        const auto fresh = [] {
            RateStandIn usrp;
            usrp.mboardName = "B210";
            usrp.clockHz    = 61.44e6;
            usrp.clockRange = ::uhd::meta_range_t(220.0e3, 61.44e6, 0.0);
            usrp.device->tree->create<bool>("/mboards/0/auto_tick_rate").set(true);
            for (const char* dsp : {"/mboards/0/rx_dsps/0", "/mboards/0/rx_dsps/1"}) {
                usrp.device->tree->create<bool>(std::string(dsp) + "/rate/set").set(false);
                usrp.device->tree->create<double>(std::string(dsp) + "/rate/value").set(0.0);
            }
            return usrp;
        };
        static constexpr std::array<std::size_t, 2> both{0UZ, 1UZ};
        const auto guardOf = [](RateStandIn& usrp) { return [&usrp](std::size_t at, double hz) { return capture::uhd::autoClockRefusalOf(usrp, 2.0e6, hz, Direction::Receive, both, at); }; };

        RateStandIn guarded = fresh();
        const auto  written = capture::uhd::writeRate(guarded, Direction::Receive, 2.0e6, "qa", both, guardOf(guarded));
        expect(guarded.writes == 1) << "the first channel is written and the second is not, of " << guarded.writes << " writes";
        expect(!written.landed && std::abs(written.heldHz - 61.44e6 / 31.0) < 1.0) << "the rate is not landed, and the first channel holds the rate it was coerced to";
        expect(!written.refusal.empty()) << "and the write is refused";

        RateStandIn bare = fresh();
        const auto  open = capture::uhd::writeRate(bare, Direction::Receive, 2.0e6, "qa", both);
        expect(bare.writes == 2 && open.landed && open.refusal.empty()) << "with no guard both channels are written, the second beside the first's coerced rate";
    });

    cases("controls.uhd-a-rate-that-moves-the-shared-clock-is-refused", [] {
        using capture::uhd::autoClockChoice;
        using capture::uhd::autoClockRefusal;
        using capture::uhd::Direction;
        using capture::uhd::DspRate;
        constexpr double                      kMin = 220.0e3;
        constexpr double                      kMax = 61.44e6;
        static constexpr std::array<std::size_t, 1> one{0UZ};
        static constexpr std::array<std::size_t, 2> two{0UZ, 1UZ};
        expect(autoClockChoice(2.0e6, 1UZ, kMin, kMax) == 32.0e6 && autoClockChoice(2.0e6, 2UZ, kMin, kMax) == 16.0e6) << "one channel at 2 MS/s takes 32 MHz and two take 16 MHz";
        expect(autoClockChoice(6.0e6, 1UZ, kMin, kMax) == 48.0e6) << "2 and 3 MS/s together take 48 MHz";
        expect(autoClockChoice(16.0e6, 1UZ, kMin, kMax) == 16.0e6) << "a multiple of two is taken as one above the minimum";
        expect(autoClockChoice(192.0e6, 1UZ, kMin, kMax) == 0.0) << "a multiple past the top has no choice";

        const auto receive  = [](double hz, std::size_t ch = 0UZ) { return DspRate{.dir = Direction::Receive, .channel = ch, .hz = hz}; };
        const auto transmit = [](double hz, std::size_t ch = 0UZ) { return DspRate{.dir = Direction::Transmit, .channel = ch, .hz = hz}; };
        // An empty channel list stands for channel 0 alone.
        const auto sinkAt   = [&](double hz, std::span<const DspRate> set, double clock, std::span<const std::size_t> chans = {}, std::size_t at = 0UZ) {
            return autoClockRefusal(hz, hz, Direction::Transmit, chans.empty() ? std::span<const std::size_t>(one) : chans, at, set, clock, kMin, kMax);
        };
        const auto sourceAt = [&](double hz, std::span<const DspRate> set, double clock, std::span<const std::size_t> chans = {}, std::size_t at = 0UZ) {
            return autoClockRefusal(hz, hz, Direction::Receive, chans.empty() ? std::span<const std::size_t>(one) : chans, at, set, clock, kMin, kMax);
        };

        const std::vector<DspRate> source2{receive(2.0e6)};
        const std::string          moved = sinkAt(3.0e6, source2, 32.0e6);
        expect(!moved.empty()) << "3 MS/s beside 2 MS/s would move the 32 MHz clock";
        expect(sourceAt(2.0e6, std::vector<DspRate>{transmit(3.0e6)}, 48.0e6).empty()) << "the other order: 2 MS/s beside 3 MS/s is met at the 48 MHz clock in force";
        expect(!sinkAt(3.2e6, source2, 32.0e6).empty()) << "3.2 MS/s is met at 32 MHz, and UHD still moves the clock to 16 MHz";
        expect(sinkAt(2.0e6, source2, 32.0e6).empty() && sinkAt(1.0e6, source2, 32.0e6).empty()) << "a rate whose multiple keeps the clock passes";

        const std::string unmet = sourceAt(2.0e6, std::vector<DspRate>{transmit(7.68e6)}, 61.44e6);
        expect(!unmet.empty()) << "2 MS/s is not met at the 61.44 MHz clock in force";
        expect(!sinkAt(7.68e6, std::vector<DspRate>{receive(61.44e6 / 31.0)}, 31.71e6).empty()) << "a clock the two rates share only past its range is refused";

        const std::vector<DspRate> twoAt2{receive(2.0e6, 0UZ), receive(2.0e6, 1UZ)};
        expect(sinkAt(2.0e6, twoAt2, 16.0e6, two).empty()) << "two channels beside two channels at one rate keep 16 MHz";
        expect(sinkAt(1.0e6, twoAt2, 16.0e6).empty()) << "one channel beside two reads the count of the clock in force";
        expect(!sinkAt(2.0e6, source2, 32.0e6, two).empty()) << "a two-channel streamer beside one channel would move the clock when it is built";
        expect(!sourceAt(2.0e6, std::vector<DspRate>{transmit(7.68e6), receive(2.0e6, 1UZ)}, 61.44e6, two, 1UZ).empty()) << "the second channel's write is checked as the first's";

        expect(sinkAt(3.0e6, std::vector<DspRate>{transmit(2.0e6)}, 32.0e6).empty()) << "rates set on the block's own channels alone are no other block's";
        expect(sinkAt(3.0e6, {}, 32.0e6).empty()) << "nor is a device with no rate set";
    });

    cases("controls.uhd-the-receive-depth-is-stated-in-time", [] {
        using capture::uhd::recvDepthFor;
        expect(capture::uhd::uhdDefaultRecvFrames("B-Series Device") == 16UZ) << "a B2xx over USB";
        expect(capture::uhd::uhdDefaultRecvFrames("USRP2 / N-Series Device") == 32UZ) << "an N2xx over UDP";
        expect(capture::uhd::uhdDefaultRecvFrames("X-Series Device") == 0UZ) << "a kind whose default is not stated";

        // UHD's default on a B2xx at two rates: the samples stay, the time scales with the rate.
        const auto fast = recvDepthFor(0.0, 0.0, "B-Series Device", 2040UZ, 61.44e6, "sc16");
        const auto slow = recvDepthFor(0.0, 0.0, "B-Series Device", 2040UZ, 2.0e6, "sc16");
        expect(fast.frames == 16UZ && fast.framesDefault && fast.bufferBytes == 0.0);
        expect(std::abs(fast.framesSeconds() - 16.0 * 2040.0 / 61.44e6) < 1e-12) << "16 frames of 2040 samples over the rate";
        expect(std::abs(slow.framesSeconds() / fast.framesSeconds() - 61.44e6 / 2.0e6) < 1e-9) << "the time goes as the inverse of the rate";
        expect(fast.describe() == "16 frames of 2040 samples, 0.531 ms at 61.44 MS/s, UHD's default") << fast.describe();

        // The caller's frames replace the default.
        const auto set = recvDepthFor(256.0, 0.0, "B-Series Device", 2040UZ, 61.44e6, "sc16");
        expect(set.frames == 256UZ && !set.framesDefault && set.describe().ends_with(", as set")) << set.describe();

        // An N2xx carries the socket buffer UHD asks for, in time in the wire format in force.
        const auto n210 = recvDepthFor(0.0, 0.0, "USRP2 / N-Series Device", 363UZ, 25.0e6, "sc16");
        expect(n210.frames == 32UZ && n210.bufferDefault);
        expect(n210.bufferBytes == capture::uhd::uhdDefaultRecvBuffBytes("USRP2 / N-Series Device") && n210.bufferBytes > 0.0);
        expect(std::abs(n210.bufferSeconds() - n210.bufferBytes / (25.0e6 * 4.0)) < 1e-12) << "four bytes a sample in sc16";
        expect(std::abs(recvDepthFor(0.0, 0.0, "USRP2 / N-Series Device", 363UZ, 25.0e6, "sc8").bufferSeconds() / n210.bufferSeconds() - 2.0) < 1e-12) << "twice the time in sc8";
        expect(recvDepthFor(0.0, 4.0e6, "USRP2 / N-Series Device", 363UZ, 25.0e6, "sc16").bufferBytes == 4.0e6) << "a caller's buffer stands";
        expect(n210.describe() == "32 frames of 363 samples, 0.465 ms at 25 MS/s, UHD's default; socket buffer 50000000 bytes, 500 ms at 25 MS/s, UHD's request" || n210.bufferBytes != 50e6) << n210.describe();
        expect(recvDepthFor(0.0, 0.0, "USRP2 / N-Series Device", 363UZ, 12.5e6, "sc16").describe().ends_with("socket buffer 50000000 bytes, 1 s at 12.5 MS/s, UHD's request") || n210.bufferBytes != 50e6) << "a second or more is stated in seconds";

        // The reading leaves out a figure it does not know.
        const auto x3xx = recvDepthFor(0.0, 0.0, "X-Series Device", 1996UZ, 200.0e6, "sc16");
        expect(x3xx.frames == 0UZ && x3xx.framesSeconds() == 0.0) << "no default frame count for the kind";
        expect(x3xx.describe() == "frames of 1996 samples, as many as UHD chose") << x3xx.describe();
        expect(recvDepthFor(0.0, 0.0, "B-Series Device", 0UZ, 61.44e6, "sc16").describe().empty()) << "no streamer, no reading";
        expect(recvDepthFor(0.0, 0.0, "B-Series Device", 2040UZ, 0.0, "sc16").framesSeconds() == 0.0) << "no rate, no time";

        // The kind comes from the root of the property tree.
        TreeStandIn named;
        named.device->tree->create<std::string>("/name").set("B-Series Device");
        capture::uhd::DeviceTruth t;
        capture::uhd::readTruthInto(named, t, capture::uhd::Direction::Receive);
        expect(t.deviceKind == "B-Series Device");
        TreeStandIn               unnamed;
        capture::uhd::DeviceTruth none;
        capture::uhd::readTruthInto(unnamed, none, capture::uhd::Direction::Receive);
        expect(none.deviceKind.empty()) << "a tree that names no kind";

        // The frames the B2xx rule put in the address are named as the rule's.
        const auto ruled = recvDepthFor(216.0, 0.0, "B-Series Device", 4086UZ, 44.0e6, "sc16", true);
        expect(ruled.frames == 216UZ && ruled.framesByRule && ruled.describe().ends_with(", the B2xx rule")) << ruled.describe();
        expect(ruled.framesHeldSamples() == 216UZ * 4086UZ) << "the frames hold 216 frames of samples";
        expect(n210.framesHeldSamples() == 32UZ * 363UZ) << "an N2xx's socket buffer adds nothing to the window's samples";

        // A B2xx frame carries one channel: two channels share the frames, so each has half.
        const auto two = recvDepthFor(432.0, 0.0, "B-Series Device", 4086UZ, 44.0e6, "sc16", true, 2UZ);
        expect(two.framesHeldSamples() == 216UZ * 4086UZ && std::abs(two.framesSeconds() - ruled.framesSeconds()) < 1e-12) << "two channels over twice the frames hold the time of one";
        expect(recvDepthFor(0.0, 0.0, "USRP2 / N-Series Device", 363UZ, 25.0e6, "sc16", false, 2UZ).framesHeldSamples() == 32UZ * 363UZ) << "another kind's frames are not shared";

        // A unit another block opened first runs on that block's transport.
        const auto joined = recvDepthFor(216.0, 0.0, "B-Series Device", 4086UZ, 44.0e6, "sc16", true, 1UZ, true);
        expect(joined.describe() == "joined: the transport of the block that opened the unit first" && joined.framesHeldSamples() == 0UZ) << joined.describe();
    });

    cases("controls.uhd-a-start-zeroes-the-edge-waits", [] {
        /*| frame: counts a stream before left on the block. The address is one UHD refuses to
                parse, so the start fails at the open after it has zeroed the counts, and no
                device is asked for.
        */
        expect(fatal(capture::uhd::test::uhdRefusesAddress())) << "UHD's parser refuses the address, so no device is asked for";
        FloatSource src{};
        src.settings.device_parameter = capture::uhd::test::kUnparsedAddress;
        src._edgeWaits.store(3U);
        src._edgeWaitNs.store(1'500'000'000U);
        src._edgeWaitMaxNs.store(900'000'000U);
        src._overflowsAfterWait.store(2U);
        const auto before = src.edgeWaits();
        expect(before.waits == 3UL && std::abs(before.seconds - 1.5) < 1e-12 && std::abs(before.longestSeconds - 0.9) < 1e-12 && before.overflowsAfterWait == 2UL) << "the counts read in seconds";
        std::ignore = src.changeStateTo(gr::lifecycle::State::INITIALISED);
        std::expected<void, gr::Error> started;
        std::ignore = stderrOf([&] { started = src.changeStateTo(gr::lifecycle::State::RUNNING); });
        expect(fatal(!started.has_value())) << "the start fails on the address";
        const auto after = src.edgeWaits();
        expect(after.waits == 0UL && after.seconds == 0.0 && after.longestSeconds == 0.0 && after.overflowsAfterWait == 0UL) << "a start zeroes all four";
    });

    cases("controls.uhd-the-b2xx-rule-sizes-the-transport-in-time", [] {
        using capture::uhd::b2xxRecvTransportFor;
        /*| frame: the rows are the figures the rule states: a frame of a millisecond up to the
                largest frame, which a rate from 4.086 MS/s up takes in sc16, 20 ms of frames,
                never fewer samples than UHD's own 16 frames of 2040, and no frame a multiple of
                512 bytes, the USB 2 transfer, of which the USB 3 transfer of 1024 is a multiple.
        */
        const auto slow = b2xxRecvTransportFor(250e3, "sc16");
        expect(slow.frameBytes == 1016UZ && slow.frameSamples == 250UZ) << "250 kS/s: a frame of 250 samples";
        expect(std::abs(slow.frameSeconds(250e3) - 0.001) < 1e-12) << "250 kS/s: a frame adds a millisecond";
        expect(slow.frames == 131UZ) << "250 kS/s: 131 frames, UHD's own 32640 samples and not 20 ms: " << slow.frames;
        expect(slow.frames * slow.frameSamples >= 16UZ * 2040UZ) << "250 kS/s: the depth is never under UHD's own";

        const auto one = b2xxRecvTransportFor(1e6, "sc16");
        expect(one.frameBytes == 4016UZ && one.frames == 33UZ) << "1 MS/s: 33 frames of 1000 samples, 33 ms: " << one.frames;
        const auto mid = b2xxRecvTransportFor(2e6, "sc16");
        expect(mid.frameBytes == 8016UZ && mid.frameSamples == 2000UZ && mid.frames == 20UZ) << "2 MS/s: 20 frames of 2000 samples";

        const auto usb2 = b2xxRecvTransportFor(380e3, "sc16");
        expect(usb2.frameBytes == 1528UZ && usb2.frameSamples == 378UZ) << "380 kS/s: 1536 bytes is three USB 2 transfers, so the frame steps down to 378 samples: " << usb2.frameBytes;
        expect(b2xxRecvTransportFor(252e3, "sc16").frameBytes == 1016UZ) << "252 kS/s: 1024 bytes steps down to 1016";

        const auto fast = b2xxRecvTransportFor(44e6, "sc16");
        expect(fast.frameBytes == 16360UZ && fast.frameSamples == 4086UZ) << "44 MS/s: the largest frame";
        expect(fast.frames == 216UZ && fast.depthSeconds(44e6) >= 0.020) << "44 MS/s: 216 frames hold at least 20 ms";
        // The largest size: 4 MiB of whole frames, the count rounded down, binds above about 52 MS/s in sc16.
        const auto capped = b2xxRecvTransportFor(61.44e6, "sc16");
        expect(capture::uhd::kB2xxFramesMaxBytes == 4194304UZ) << "4 MiB a direction";
        expect(capped.frames == 256UZ && capped.frames * capped.frameBytes <= 4194304UZ && (capped.frames + 1UZ) * capped.frameBytes > 4194304UZ) << "61.44 MS/s: 256 frames of 16360 bytes, the most 4 MiB holds: " << capped.frames;
        expect(capped.depthSeconds(61.44e6) > 0.0170 && capped.depthSeconds(61.44e6) < 0.0171) << "17 ms at 61.44 MS/s, not 20: " << capped.depthSeconds(61.44e6);
        expect(fast.frames * fast.frameBytes < 4194304UZ) << "44 MS/s is under the largest size and keeps its 20 ms";
        expect(b2xxRecvTransportFor(4.087e6, "sc16").frameBytes == 16360UZ) << "4.087 MS/s takes the largest frame";

        const auto two = b2xxRecvTransportFor(30.72e6, "sc16", 2UZ);
        expect(two.frames == 256UZ && two.depthSeconds(30.72e6, 2UZ) < 0.020) << "two channels at 30.72 MS/s carry 61.44 MS/s of samples and meet the largest size too: " << two.frames;
        expect(b2xxRecvTransportFor(20e6, "sc16", 2UZ).frames == 196UZ) << "two channels at 20 MS/s: 20 ms of both, under it";
        const auto narrowTop = b2xxRecvTransportFor(61.44e6, "sc8");
        expect(narrowTop.frames == 151UZ && narrowTop.depthSeconds(61.44e6) >= 0.020) << "sc8 at 61.44 MS/s: half the bytes a sample, so 20 ms fits in 2.5 MB: " << narrowTop.frames;
        const auto narrow = b2xxRecvTransportFor(44e6, "sc8");
        expect(narrow.frameBytes == 16360UZ && narrow.frameSamples == 8172UZ && narrow.frames == 108UZ) << "sc8: two bytes a sample, the same 20 ms";
        expect(b2xxRecvTransportFor(250e3, "sc8").frames * b2xxRecvTransportFor(250e3, "sc8").frameSamples >= 16UZ * 4080UZ) << "sc8: never under UHD's own 16 frames of 4080 samples";

        const auto given = b2xxRecvTransportFor(44e6, "sc16", 1UZ, 8176.0);
        expect(given.frameBytes == 8176UZ && given.frames == 432UZ) << "a given frame keeps its size, and the count holds 20 ms of it";

        const auto top = b2xxRecvTransportFor(250e6, "sc16");
        expect(top.frames == capture::uhd::kB2xxFramesMaxBytes / 16360UZ) << "250 MS/s: the largest size holds the count";
        const auto floorRate = b2xxRecvTransportFor(1e3, "sc16");
        expect(floorRate.frameSamples == 128UZ && floorRate.frames == 255UZ) << "1 kS/s: the floor frame, and UHD's own depth";

        for (const double rate : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
            const auto t = b2xxRecvTransportFor(rate, "sc16");
            expect(t.frames == 0UZ && t.frameBytes == 0UZ) << "a rate that is not a positive finite number asks nothing";
        }
        expect(b2xxRecvTransportFor(1e6, "sc16", 0UZ).frames == 0UZ) << "nor does a stream of no channel";

        std::size_t refused = 0UZ;
        for (const std::string_view format : {std::string_view("sc16"), std::string_view("sc8")}) {
            const std::size_t wire    = capture::uhd::wireBytesPerSample(format);
            const std::size_t uhdOwn  = 16UZ * ((8176UZ - 16UZ) / wire);
            for (double rate = 1e3; rate < 300e6; rate *= 1.003) {
                const auto t        = b2xxRecvTransportFor(rate, format);
                const bool size     = t.frameBytes >= 40UZ && t.frameBytes <= 16360UZ && t.frameBytes % 8UZ == 0UZ && t.frameBytes % 512UZ != 0UZ && t.frameBytes % 1024UZ != 0UZ;
                const bool capped   = t.frames == capture::uhd::kB2xxFramesMaxBytes / t.frameBytes;
                const bool depth    = t.frames * t.frameSamples >= uhdOwn && (capped || static_cast<double>(t.frames * t.frameSamples) >= rate * 0.020);
                const bool memory   = t.frames * t.frameBytes <= capture::uhd::kB2xxFramesMaxBytes;
                refused += size && depth && memory ? 0UZ : 1UZ;
            }
        }
        expect(refused == 0UZ) << "every rate from 1 kS/s to 300 MS/s in either format takes a frame UHD opens uncoerced on USB 2 and USB 3, 20 ms and UHD's own depth at least: " << refused;
    });

    cases("controls.uhd-the-b2xx-rule-goes-where-every-unit-found-is-a-b2xx", [] {
        using capture::uhd::withB2xxRecvTransport;
        const auto unit = [](std::string type, std::string serial) {
            ::uhd::device_addr_t a;
            a["type"]   = std::move(type);
            a["serial"] = std::move(serial);
            return a;
        };
        int        asked = 0;
        const auto finds = [&asked](::uhd::device_addrs_t units) {
            return [&asked, units](const std::string&) {
                ++asked;
                return units;
            };
        };
        const ::uhd::device_addrs_t b205{unit("b200", "30D3AB9")};

        // A serial alone and an empty string name a B2xx through what the unit answers.
        const auto bySerial = withB2xxRecvTransport("serial=30D3AB9", 44e6, "sc16", 1UZ, finds(b205));
        expect(bySerial.framesByRule && bySerial.sizeByRule) << "a serial alone gets both keys";
        expect(capture::kwargsValue(bySerial.kwargs, "num_recv_frames") == "216" && capture::kwargsValue(bySerial.kwargs, "recv_frame_size") == "16360") << bySerial.kwargs;
        expect(withB2xxRecvTransport("", 44e6, "sc16", 1UZ, finds(b205)).kwargs == "recv_frame_size=16360,num_recv_frames=216,type=b200") << "and so does the empty string";

        // The rule's address names the kind it found, so the find UHD's open makes asks the B2xx driver alone.
        expect(capture::kwargsValue(bySerial.kwargs, "type") == "b200") << "a serial alone opens with type=b200: " << bySerial.kwargs;
        const auto typed = withB2xxRecvTransport("type=b200,serial=30D3AB9", 44e6, "sc16", 1UZ, finds(b205));
        expect(typed.kwargs == "type=b200,serial=30D3AB9,recv_frame_size=16360,num_recv_frames=216") << "a type the address names stays the one type key: " << typed.kwargs;

        // The text of the address decides nothing: the units do.
        expect(withB2xxRecvTransport("type=b200", 44e6, "sc16", 1UZ, finds({})).kwargs == "type=b200") << "no unit answers, so UHD keeps its transport";
        const ::uhd::device_addrs_t n210{unit("usrp2", "E2R18S9UP")};
        const auto network = withB2xxRecvTransport("serial=E2R18S9UP", 25e6, "sc16", 1UZ, finds(n210));
        expect(network.kwargs == "serial=E2R18S9UP" && !network.framesByRule && !network.sizeByRule) << "an N2xx keeps UHD's transport";
        expect(withB2xxRecvTransport("", 8e6, "sc16", 1UZ, finds({unit("b200", "30D3AB9"), unit("usrp2", "E2R18S9UP")})).kwargs.empty()) << "and so does an address two kinds answer";

        // A given key wins, key by key.
        const auto count = withB2xxRecvTransport("serial=30D3AB9,num_recv_frames=64", 44e6, "sc16", 1UZ, finds(b205));
        expect(count.kwargs == "serial=30D3AB9,num_recv_frames=64" && !count.framesByRule && !count.sizeByRule) << "a typed count stands and the frame stays UHD's: " << count.kwargs;
        const auto size = withB2xxRecvTransport("serial=30D3AB9,recv_frame_size=8176", 44e6, "sc16", 1UZ, finds(b205));
        expect(capture::kwargsValue(size.kwargs, "recv_frame_size") == "8176" && capture::kwargsValue(size.kwargs, "num_recv_frames") == "432" && size.framesByRule && !size.sizeByRule) << "a typed frame stands and the count holds 20 ms of it: " << size.kwargs;
        asked = 0;
        std::ignore = withB2xxRecvTransport("num_recv_frames=64", 44e6, "sc16", 1UZ, finds(b205));
        expect(asked == 0) << "a typed count asks for no unit";
        const auto both = withB2xxRecvTransport("recv_frame_size=8176,num_recv_frames=16", 44e6, "sc16", 1UZ, finds(b205));
        expect(both.kwargs == "recv_frame_size=8176,num_recv_frames=16" && asked == 0) << "an address that sizes both asks for no unit";

        // The settings reach the address as keys before the rule reads it.
        FloatSource source{};
        source.settings.device_parameter = "serial=30D3AB9";
        source.settings.num_recv_frames  = 48.0;
        const auto set = withB2xxRecvTransport(source.openAddress().to_string(), 2e6, "sc16", 1UZ, finds(b205));
        expect(capture::kwargsValue(set.kwargs, "num_recv_frames") == "48" && capture::kwargsValue(set.kwargs, "recv_frame_size").empty()) << "a count setting stands and the frame stays UHD's: " << set.kwargs;

        expect(withB2xxRecvTransport("serial=30D3AB9", 0.0, "sc16", 1UZ, finds(b205)).kwargs == "serial=30D3AB9") << "a start with no rate keeps UHD's transport";
    });

    cases("controls.uhd-the-b2xx-rule-sizes-the-send-transport", [] {
        using capture::uhd::b2xxSendTransportFor;
        using capture::uhd::withB2xxTransport;
        constexpr auto kSend = capture::uhd::Direction::Transmit;
        /*| frame: the send rule holds the receive rule's 20 ms in UHD's own frame of 8176 bytes,
                2040 samples in sc16, at every rate, format and channel count, unless the
                caller gives a frame; its keys are the send spellings.
        */
        expect(capture::uhd::kB2xxSendDepthSeconds == 0.020) << "20 ms, the receive depth";
        const auto top = b2xxSendTransportFor(61.44e6, "sc16");
        expect(top.frameBytes == 8176UZ && top.frameSamples == 2040UZ && top.frames == 513UZ) << "61.44 MS/s: 513 frames of UHD's 2040 samples, the most 4 MiB holds: " << top.frames;
        expect(top.depthSeconds(61.44e6) > 0.0170 && top.depthSeconds(61.44e6) < 0.0171) << "17 ms at 61.44 MS/s, not 20";
        expect(b2xxSendTransportFor(30.72e6, "sc16", 2UZ).frames == 513UZ) << "two channels at 30.72 MS/s meet the largest size too";
        expect(b2xxSendTransportFor(61.44e6, "sc8").frames == 302UZ) << "sc8 at 61.44 MS/s: 20 ms fits under it";
        expect(b2xxSendTransportFor(61.44e6, "sc16", 1UZ, 16360.0).frames == 256UZ) << "a given frame keeps its size under the largest size";
        expect(b2xxSendTransportFor(44e6, "sc16").frames == 432UZ && b2xxSendTransportFor(2e6, "sc16").frames == 20UZ) << "44 MS/s: 432 frames; 2 MS/s: 20";
        expect(b2xxSendTransportFor(250e3, "sc16").frames == 16UZ) << "250 kS/s: UHD's own 16 frames, the floor";
        std::size_t differ = 0UZ;
        for (const std::string_view format : {std::string_view("sc16"), std::string_view("sc8")}) {
            for (const std::size_t channels : {1UZ, 2UZ}) {
                for (double rate = 1e3; rate < 300e6; rate *= 1.01) {
                    const auto send = b2xxSendTransportFor(rate, format, channels);
                    const auto recv = capture::uhd::b2xxRecvTransportFor(rate, format, channels, 8176.0);
                    differ += send.frames == recv.frames && send.frameBytes == 8176UZ && recv.frameBytes == 8176UZ && send.frameSamples == recv.frameSamples ? 0UZ : 1UZ;
                }
            }
        }
        expect(differ == 0UZ) << "the send rule is the receive rule's depth in UHD's own frame at every rate from 1 kS/s to 300 MS/s: " << differ;
        expect(b2xxSendTransportFor(44e6, "sc16", 1UZ, 16360.0).frames == 216UZ) << "a given frame keeps its size, and the count holds 20 ms of it";
        /*| frame: UHD opens a given send frame uncoerced, so a frame above the receive side's
                16360 bytes is the frame the count is sized for: count times frame stays within
                the largest size, and the count stays at or above UHD's own 16 frames, from
                UHD's frame up to 65536 bytes at 250 kS/s, 2, 20, 44 and 61.44 MS/s, one and
                two channels, sc16 and sc8.
        */
        std::size_t overCap  = 0UZ;
        std::size_t underOwn = 0UZ;
        std::size_t moved    = 0UZ;
        for (const std::string_view format : {std::string_view("sc16"), std::string_view("sc8")}) {
            for (const std::size_t channels : {1UZ, 2UZ}) {
                for (const double rate : {250e3, 2e6, 20e6, 44e6, 61.44e6}) {
                    for (std::size_t bytes = 8176UZ; bytes <= 65536UZ; bytes += 8UZ) {
                        const auto t = b2xxSendTransportFor(rate, format, channels, static_cast<double>(bytes));
                        overCap  += t.frames * bytes <= capture::uhd::kB2xxFramesMaxBytes ? 0UZ : 1UZ;
                        underOwn += t.frames >= capture::uhd::kB2xxUhdDefaultFrames ? 0UZ : 1UZ;
                        moved    += t.frameBytes == bytes ? 0UZ : 1UZ;
                    }
                }
            }
        }
        expect(overCap == 0UZ) << "count times frame within 4 MiB for every frame up to 65536 bytes: " << overCap;
        expect(underOwn == 0UZ) << "never under UHD's own 16 frames: " << underOwn;
        expect(moved == 0UZ) << "the count is sized for the frame given: " << moved;
        const auto large = b2xxSendTransportFor(61.44e6, "sc16", 1UZ, 65536.0);
        expect(large.frameBytes == 65536UZ && large.frames == 64UZ) << "61.44 MS/s, 65536 bytes: 64 frames, 4 MiB, not 256: " << large.frames;
        expect(b2xxSendTransportFor(250e3, "sc16", 1UZ, 65536.0).frames == 16UZ) << "250 kS/s, 65536 bytes: UHD's own 16 frames of it";
        const auto mib  = b2xxSendTransportFor(2e6, "sc16", 1UZ, 1048576.0);
        const auto most = b2xxSendTransportFor(2e6, "sc16", 1UZ, 4194304.0);
        expect(mib.frameBytes == 1048576UZ && mib.frames == 4UZ) << "1 MiB frames: the largest size holds 4, under UHD's own 16: " << mib.frames;
        expect(most.frameBytes == 4194304UZ && most.frames == 1UZ) << "4 MiB frames: the largest size holds 1: " << most.frames;

        const ::uhd::device_addrs_t b205{::uhd::device_addr_t("type=b200,serial=30D3AB9")};
        int        asked = 0;
        const auto finds = [&asked](::uhd::device_addrs_t units) {
            return [&asked, units](const std::string&) {
                ++asked;
                return units;
            };
        };
        const auto plain = withB2xxTransport(kSend, "serial=30D3AB9", 61.44e6, "sc16", 1UZ, finds(b205));
        expect(plain.kwargs == "serial=30D3AB9,send_frame_size=8176,num_send_frames=513,type=b200" && plain.framesByRule && plain.sizeByRule) << plain.kwargs;
        const auto beside = withB2xxTransport(kSend, "serial=30D3AB9,num_recv_frames=64,recv_frame_size=8176", 44e6, "sc16", 1UZ, finds(b205));
        expect(capture::kwargsValue(beside.kwargs, "num_send_frames") == "432" && capture::kwargsValue(beside.kwargs, "num_recv_frames") == "64") << "the receive keys decide nothing for the send: " << beside.kwargs;
        expect(withB2xxTransport(kSend, "serial=E2R18S9UP", 25e6, "sc16", 1UZ, finds({::uhd::device_addr_t("type=usrp2,serial=E2R18S9UP")})).kwargs == "serial=E2R18S9UP") << "an N2xx keeps UHD's transport";

        // A given key wins, key by key, as on the receive side.
        asked           = 0;
        const auto count = withB2xxTransport(kSend, "serial=30D3AB9,num_send_frames=64", 44e6, "sc16", 1UZ, finds(b205));
        expect(count.kwargs == "serial=30D3AB9,num_send_frames=64" && !count.framesByRule && asked == 0) << "a typed count stands, asks for no unit and leaves the frame to UHD: " << count.kwargs;
        const auto size = withB2xxTransport(kSend, "serial=30D3AB9,send_frame_size=16360", 44e6, "sc16", 1UZ, finds(b205));
        expect(capture::kwargsValue(size.kwargs, "send_frame_size") == "16360" && capture::kwargsValue(size.kwargs, "num_send_frames") == "216" && size.framesByRule && !size.sizeByRule) << "a typed frame stands and the count holds 20 ms of it: " << size.kwargs;
        const auto wide = withB2xxTransport(kSend, "serial=30D3AB9,send_frame_size=65536", 61.44e6, "sc16", 1UZ, finds(b205));
        expect(capture::kwargsValue(wide.kwargs, "send_frame_size") == "65536" && capture::kwargsValue(wide.kwargs, "num_send_frames") == "64") << "a typed frame above 16360 bytes gets the count 4 MiB holds of it: " << wide.kwargs;
        const auto over = withB2xxTransport(kSend, "serial=30D3AB9,send_frame_size=8388608", 2e6, "sc16", 1UZ, finds(b205));
        expect(capture::kwargsValue(over.kwargs, "send_frame_size") == "8388608" && capture::kwargsValue(over.kwargs, "num_send_frames") == "1") << "a typed frame above 4 MiB stands and gets one frame of it: " << over.kwargs;

        // The sink's settings reach its address as keys before the rule reads it.
        capture::uhd::Sink sink{};
        sink.settings.device_parameter = "serial=30D3AB9";
        sink.settings.num_send_frames  = 48.0;
        const auto set        = withB2xxTransport(kSend, sink.openAddress().to_string(), 2e6, "sc16", 1UZ, finds(b205));
        expect(capture::kwargsValue(set.kwargs, "num_send_frames") == "48" && capture::kwargsValue(set.kwargs, "send_frame_size").empty() && !set.framesByRule) << "a count setting stands: " << set.kwargs;
        capture::uhd::Sink framed{};
        framed.settings.device_parameter = "serial=30D3AB9";
        framed.settings.send_frame_size  = 16360.0;
        const auto sized        = withB2xxTransport(kSend, framed.openAddress().to_string(), 44e6, "sc16", 1UZ, finds(b205));
        expect(capture::kwargsValue(sized.kwargs, "send_frame_size") == "16360" && capture::kwargsValue(sized.kwargs, "num_send_frames") == "216") << "a frame setting is the frame the count is sized for: " << sized.kwargs;
    });

    cases("controls.uhd-the-send-depth-is-stated-in-time", [] {
        using capture::uhd::sendDepthFor;
        expect(capture::uhd::uhdDefaultSendFrames("B-Series Device") == 16UZ && capture::uhd::uhdDefaultSendFrames("USRP2 / N-Series Device") == 32UZ && capture::uhd::uhdDefaultSendFrames("X-Series Device") == 0UZ);
        const auto own = sendDepthFor(0.0, 0.0, "B-Series Device", 2040UZ, 61.44e6, "sc16");
        expect(own.describe() == "16 frames of 2040 samples, 0.531 ms at 61.44 MS/s, UHD's default") << own.describe();
        const auto ruled = sendDepthFor(513.0, 0.0, "B-Series Device", 2040UZ, 61.44e6, "sc16", true);
        expect(ruled.describe() == "513 frames of 2040 samples, 17 ms at 61.44 MS/s, the B2xx rule") << ruled.describe();
        const auto two = sendDepthFor(602.0, 0.0, "B-Series Device", 4086UZ, 30.72e6, "sc16", true, 2UZ);
        expect(std::abs(two.framesSeconds() - 602.0 * 4086.0 / (30.72e6 * 2.0)) < 1e-12) << "two channels share a B2xx's frames";
        const auto n210 = sendDepthFor(0.0, 0.0, "USRP2 / N-Series Device", 363UZ, 25.0e6, "sc16");
        expect(n210.frames == 32UZ && n210.bufferDefault && n210.bufferBytes == 1048576.0) << "an N2xx's send buffer is UHD's 1 MiB of SRAM";
        expect(n210.describe() == "32 frames of 363 samples, 0.465 ms at 25 MS/s, UHD's default; socket buffer 1048576 bytes, 10.5 ms at 25 MS/s, UHD's request") << n210.describe();
        expect(sendDepthFor(301.0, 0.0, "B-Series Device", 4086UZ, 61.44e6, "sc16", true, 1UZ, true).describe() == "joined: the transport of the block that opened the unit first") << "a joined unit names the first opener's transport";

        // The sink states the transport as a Status value, once a streamer gives it a frame.
        capture::uhd::Sink sink{};
        std::ignore = sink.check({});
        sink.publishReadings();
        const auto none = heldAs<double>(sink, "transport_depth");
        expect(none.has_value() && std::isnan(*none)) << "no streamer, no transport stated: NaN";
        sink._openTruth.deviceKind = "B-Series Device";
        sink._maxSendSamples       = 2040UZ;
        sink._rateActualHz         = 61.44e6;
        sink._sendFramesAsked      = 513.0;
        sink._sendFramesByRule     = true;
        sink.publishReadings();
        expect(heldAs<double>(sink, "transport_depth") == std::optional<double>{static_cast<double>(ruled.framesHeldSamples())} && ruled.framesHeldSamples() == 513UZ * 2040UZ) << "the status states the samples the frames hold";
        expect(heldAs<double>(sink, "socket_buffer") == std::optional<double>{0.0}) << "and a B2xx no socket buffer";
        sink._maxSendSamples = 0UZ; // the block's teardown owns no device here
    });

    cases("controls.uhd-a-drain-ends-by-duration-at-any-rate", [] {
        using Source = FloatSource;
        /*| frame: a stopped stream holding held samples, received 16384 at a time, and a clock
                that moves by the time each receive's samples take at the rate. A stream
                that keeps delivering never empties. No device is opened. */
        struct Transport {
            double      rateHz     = 0.0;
            std::size_t held       = 0UZ;
            bool        endOfBurst = false;
            bool        endless    = false;
            std::chrono::steady_clock::time_point clock{};
            std::size_t overflowAt = 0UZ; // a report with no samples once this many are taken
            std::size_t taken      = 0UZ;

            std::size_t recv(::uhd::rx_metadata_t& md) {
                md.reset();
                if (overflowAt != 0UZ && taken >= overflowAt) {
                    overflowAt    = 0UZ;
                    md.error_code = ::uhd::rx_metadata_t::ERROR_CODE_OVERFLOW;
                    return 0UZ;
                }
                const std::size_t n = endless ? 16384UZ : std::min<std::size_t>(16384UZ, held - taken);
                if (n == 0UZ) {
                    clock += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(Source::kDrainRecvS));
                    md.error_code = ::uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
                    return 0UZ;
                }
                taken += n;
                clock += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(static_cast<double>(n) / rateHz));
                md.end_of_burst = endOfBurst && !endless && taken == held;
                return n;
            }
        };
        const auto make = [](double rateHz, std::size_t held, bool endOfBurst, bool endless, std::size_t overflowAt) {
            Transport t;
            t.rateHz     = rateHz;
            t.held       = held;
            t.endOfBurst = endOfBurst;
            t.endless    = endless;
            t.overflowAt = overflowAt;
            return t;
        };
        const auto drain = [](Transport& t) {
            return Source::drainStopped([&t](::uhd::rx_metadata_t& md) { return t.recv(md); }, [&t] { return t.clock; }, Source::kDrainLimitS);
        };

        // A count of 64 receives of this size stops here at every rate.
        constexpr std::size_t kCountBound = 64UZ * 16384UZ;

        // UHD's default depth on a B2xx at 61.44 MS/s, and a transport holding 31 ms at 2 GS/s.
        for (const auto& [rate, held] : {std::pair{61.44e6, 32640UZ}, std::pair{2.0e9, 62'000'000UZ}}) {
            Transport  marked = make(rate, held, true, false, 0UZ);
            const auto m = drain(marked);
            expect(m.end == Source::DrainEnd::EndOfBurst && m.samples == held) << std::format("at {:g} S/s the drain takes all {} samples and ends on the marker", rate, held);
            expect(std::abs(m.seconds - static_cast<double>(held) / rate) < 1e-6) << "in the time those samples take at the rate";
            Transport  unmarked = make(rate, held, false, false, 0UZ);
            const auto u = drain(unmarked);
            expect(u.end == Source::DrainEnd::Empty && u.samples == held) << "without a marker it ends at the first receive that finds nothing";
        }
        expect(62'000'000UZ > kCountBound) << "the fast transport holds more than a count of receives takes";

        // A stream that never ends is cut at the duration, which takes the rate times the bound.
        for (const double rate : {61.44e6, 2.0e9}) {
            Transport  endless = make(rate, 0UZ, false, true, 0UZ);
            const auto e      = drain(endless);
            const double want = rate * Source::kDrainLimitS;
            expect(e.end == Source::DrainEnd::Deadline && e.seconds >= Source::kDrainLimitS) << std::format("at {:g} S/s the bound ends it", rate);
            expect(static_cast<double>(e.samples) >= want && static_cast<double>(e.samples) <= want + 16384.0) << std::format("{} samples, the rate times {} s", e.samples, Source::kDrainLimitS);
        }

        // An overflow report with no samples does not end the drain.
        Transport  reported = make(61.44e6, 32640UZ, true, false, 16384UZ);
        const auto r = drain(reported);
        expect(r.end == Source::DrainEnd::EndOfBurst && r.samples == 32640UZ) << "the packets behind the report are taken";
    });

    cases("controls.uhd-a-clock-span-takes-any-clock-in-it", [] {
        using capture::uhd::Direction;
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 100.0e6};
        const auto clockOf = [&ctx](const capture::uhd::DeviceTruth& t) -> std::optional<capture::ControlDesc> {
            for (const auto& c : FloatSource::describeControls(t, ctx)) {
                if (c.id == "MASTER_CLOCK") {
                    return inMegahertz(c);
                }
            }
            return std::nullopt;
        };

        // A B2xx states its converter's clock range as one span, 220 kHz to 61.44 MHz.
        TreeStandIn span;
        span.clockRange = ::uhd::meta_range_t(220.0e3, 61.44e6);
        span.clockHz    = 16.0e6;
        capture::uhd::DeviceTruth spanTruth;
        capture::uhd::readTruthInto(span, spanTruth, Direction::Receive);
        expect(spanTruth.mclkContinuous) << "one sub-range with room in it is a continuous clock range";
        const auto spanClock = clockOf(spanTruth);
        expect(fatal(spanClock.has_value())) << "the programmable clock is a control";
        expect(spanClock->kind == 4 && spanClock->listValues.front() == 0.0) << "a list whose first entry is the automatic one";
        expect(spanClock->anyInRange) << "which takes any clock in the span beside its entries";
        expect(spanClock->min == 0.22 && spanClock->max == 61.44) << "min and max state the span in MHz";
        expect(capture::controlFromMap(capture::controlToMap(*spanClock)).anyInRange) << "the property map carries the acceptance";
        expect(capture::controlFromMap(capture::controlToMap(*spanClock)) == *spanClock) << "with every other field as it was";

        // A span whose top is not an entry.
        capture::uhd::DeviceTruth wide = spanTruth;
        wide.mclkMaxHz                 = 50.0e6;
        const auto wideClock           = clockOf(wide);
        expect(fatal(wideClock.has_value()));
        expect(wideClock->listValues.back() == 40.0 && wideClock->max == 50.0) << "the span reaches past the last entry";

        // A radio stating separate clocks takes those alone.
        TreeStandIn points;
        points.clockRange = ::uhd::meta_range_t();
        points.clockRange.push_back(::uhd::range_t(30.72e6));
        points.clockRange.push_back(::uhd::range_t(61.44e6));
        points.clockHz = 30.72e6;
        capture::uhd::DeviceTruth pointsTruth;
        capture::uhd::readTruthInto(points, pointsTruth, Direction::Receive);
        expect(!pointsTruth.mclkContinuous) << "separate clocks are not a continuous range";
        const auto pointsClock = clockOf(pointsTruth);
        expect(fatal(pointsClock.has_value())) << "two clocks with entries between them are still a control";
        expect(!pointsClock->anyInRange) << "which offers its entries alone";
        expect(pointsClock->min == pointsClock->listValues.front() && pointsClock->max == pointsClock->listValues.back()) << "min and max are the ends of the list";

        // A radio stating one clock states no control.
        TreeStandIn one;
        capture::uhd::DeviceTruth oneTruth;
        capture::uhd::readTruthInto(one, oneTruth, Direction::Receive);
        expect(!oneTruth.mclkContinuous) << "one point is not a continuous range";
        expect(!clockOf(oneTruth).has_value()) << "and a single clock is not a control";

        // A clock written by hand makes the span a fixed clock until the next open.
        expect(!capture::uhd::ladderTruthFor(spanTruth, 30.72e6).mclkContinuous) << "a pinned clock is not a span";
        expect(capture::uhd::ladderTruthFor(spanTruth, 0.0).mclkContinuous) << "and no clock in force changes nothing";
    });

    cases("controls.uhd-device-time-from-the-pps", [] {
        // Which sources carry an edge a whole second can be latched on.
        expect(FloatSource::timeSourceHasPps("external"));
        expect(FloatSource::timeSourceHasPps("_external_")) << "UHD's own spelling of a reference it drives";
        expect(FloatSource::timeSourceHasPps("gpsdo")) << "the oscillator's own pulse";
        expect(FloatSource::timeSourceHasPps("mimo")) << "and the radio upstream's";
        expect(!FloatSource::timeSourceHasPps("internal")) << "a free-running clock has no edge to wait for";
        expect(!FloatSource::timeSourceHasPps("none"));

        constexpr std::uint64_t kHostNs = 1'789'936'968'500'000'000UL; // half a second past 1789936968

        // With a fix, the second after the one the oscillator reported, so the device clock
        // reads UTC rather than the host's idea of it.
        expect(FloatSource::ppsWholeSecond(true, 1'789'936'968L, kHostNs) == 1'789'936'969L) << "the GPS second plus one is latched on the next edge";

        // Without a fix the host is all there is, and the same edge takes its next second.
        expect(FloatSource::ppsWholeSecond(false, 1'789'936'968L, kHostNs) == 1'789'936'969L) << "an unlocked oscillator falls back to the host clock";
        expect(FloatSource::ppsWholeSecond(true, 0L, kHostNs) == 1'789'936'969L) << "and so does a GPS time of zero";
        expect(FloatSource::ppsWholeSecond(true, -1L, kHostNs) == 1'789'936'969L);

        // A GPS second far from the host's is still the one that is latched, because the
        // oscillator is the disciplined clock and the host is not.
        expect(FloatSource::ppsWholeSecond(true, 1'000'000'000L, kHostNs) == 1'000'000'001L) << "the oscillator wins where it has a fix";
    });

    cases("controls.uhd-reads-a-disciplined-second", [] {
        /*| frame: a GPSDO states its second as text. The accessor beside it is 32 bits
                wide, so a second past 2038-01-19 read through that accessor comes back
                negative or throws, and the block falls back to the host clock while the
                oscillator holds a disciplined second.
        */
        expect(FloatSource::wholeSecondsFrom("1789942087").value() == 1'789'942'087L) << "the second the oscillator reports today";
        expect(FloatSource::wholeSecondsFrom("2147483648").value() == 2'147'483'648L) << "one past the width of a 32-bit second, which 2038 reaches";
        expect(FloatSource::wholeSecondsFrom("4102444800").value() == 4'102'444'800L) << "and one in 2100";
        expect(FloatSource::wholeSecondsFrom(" 1789942087").value() == 1'789'942'087L) << "space around the value is not part of it";
        expect(FloatSource::wholeSecondsFrom("1789942087 s").value() == 1'789'942'087L) << "and neither is a unit after it";

        expect(!FloatSource::wholeSecondsFrom("").has_value()) << "an empty reading is no second";
        expect(!FloatSource::wholeSecondsFrom("unlocked").has_value()) << "and neither is a word";

        // The whole second latched on the next edge is taken from that reading.
        constexpr std::uint64_t kHostNs = 1'789'936'968'500'000'000UL;
        expect(FloatSource::ppsWholeSecond(true, FloatSource::wholeSecondsFrom("2147483648").value(), kHostNs) == 2'147'483'649L) << "the oscillator's own second, whatever its width";
    });

    cases("controls.uhd-device-listing-names-one-unit-each", [] {
        /*| frame: a selector is key=value pairs joined by commas, so a value carrying either
                separator parses back as something else: the reader finds a key where the
                value continues, and the selector then names another radio or none.
        */
        expect(FloatSource::deviceStringSafe("30D3AB9")) << "an ordinary serial";
        expect(FloatSource::deviceStringSafe("192.168.10.3")) << "and an address";
        expect(!FloatSource::deviceStringSafe("A,B")) << "a serial carrying the separator between two pairs is not spellable";
        expect(!FloatSource::deviceStringSafe("A=B")) << "and neither is one carrying the separator inside a pair";

        // A reader of the string makes this of such a value, which is why it is not offered.
        expect(capture::kwargsValue("driver=uhd,serial=A,B,type=b200", "type") == std::string("b200")) << "the reader takes the pairs it can";
        expect(capture::kwargsValue("driver=uhd,serial=A,B,type=b200", "serial") == std::string("A")) << "and a serial split by a comma names half a unit";
    });

    cases("controls.uhd-describes-the-unit", [] {
        capture::uhd::DeviceTruth n210;
        n210.product     = "N210r4";
        n210.model       = "N210r4";
        n210.serial      = "E2R18S9UP";
        n210.fwVersion   = "12.4";
        n210.fpgaVersion = "11.1";
        n210.linkBytesPerS = 125.0e6;
        expect(n210.describe() == std::string("N210r4 E2R18S9UP, firmware 12.4, FPGA 11.1, link 125 MB/s as UHD states it")) << "the model, the serial, both versions and UHD's link figure";

        // A model that states no versions says what it can.
        capture::uhd::DeviceTruth b205;
        b205.product = "B205mini";
        b205.model   = "B205mini";
        b205.serial  = "30D3AB9";
        b205.linkBytesPerS = 500.0e6;
        expect(b205.describe() == std::string("B205mini 30D3AB9, link 500 MB/s as UHD states it")) << "the model, the serial and the link alone";

        // The motherboard name where there is one, and the identifier otherwise.
        capture::uhd::DeviceTruth bare;
        bare.product = "USRP";
        expect(bare.describe() == std::string("USRP, link rate unknown")) << "the identifier stands in for a missing name, and a link UHD states nothing for is unknown";
        expect(capture::uhd::DeviceTruth{}.describe().empty()) << "a record of nothing describes nothing";

        // The frontend of the channel read, with the spec that chose it, after the versions.
        capture::uhd::DeviceTruth b210 = b205;
        b210.model    = "B210";
        b210.frontend = "FE-RX1";
        b210.subdev   = "A:B";
        expect(b210.describe() == std::string("B210 30D3AB9, frontend FE-RX1 at A:B, link 500 MB/s as UHD states it")) << "the frontend and its subdevice spec";
        b210.subdev.clear();
        expect(b210.describe() == std::string("B210 30D3AB9, frontend FE-RX1, link 500 MB/s as UHD states it")) << "a frontend whose spec the device does not state";
        b210.frontend.clear();
        b210.subdev = "A:0";
        expect(b210.describe() == std::string("B210 30D3AB9, frontend A:0, link 500 MB/s as UHD states it")) << "a spec whose frontend the device does not name";

        // The readings hold each fact alone: the model's name, and the rest under keys of their own.
        gr::property_map facts;
        const auto       collect = [&facts](std::string_view key, gr::pmt::Value value) { facts.insert_or_assign(std::pmr::string(key), std::move(value)); };
        capture::uhd::publishUnitFacts(n210, collect);
        expect(facts.at("device_model").value_or(std::string{}) == "N210r4") << "device_model is the model's name alone";
        expect(facts.at("serial").value_or(std::string{}) == "E2R18S9UP" && facts.at("firmware_version").value_or(std::string{}) == "12.4" && facts.at("fpga_version").value_or(std::string{}) == "11.1") << "the serial and both versions each a reading";
        expect(facts.at("link_speed").value_or(0.0) == 125.0e6) << "and the link a number in bytes per second";
        b210.frontend = "FE-RX1";
        capture::uhd::publishUnitFacts(b210, collect);
        expect(facts.at("device_model").value_or(std::string{}) == "B210" && facts.at("frontend").value_or(std::string{}) == "FE-RX1" && facts.at("fpga_version").value_or(std::string{"x"}).empty()) << "the frontend its own reading, a version the unit does not state empty";
        capture::uhd::publishUnitFacts(bare, collect);
        expect(facts.at("device_model").value_or(std::string{}) == "USRP" && std::isnan(facts.at("link_speed").value_or(0.0))) << "the identifier stands in for the name, and a link UHD states nothing for reads NaN";
    });

    cases("controls.uhd-parses-the-gps-servo-record", [] {
        // The records a B210's GPSDO gave: disciplined, just booted, and beginning to track.
        const auto locked = capture::uhd::gpsServoFrom("26-10-12 636 56399 -223.18 -3.35E-10 12 8 6 0x0");
        expect(locked.has_value()) << "a disciplined record parses";
        if (locked.has_value()) {
            expect(locked->trackingS == 636 && locked->state == 6 && locked->health == 0U) << "its tracking seconds, state and health";
            expect(std::abs(locked->phaseNs - -223.18) < 1e-9) << "and its phase in ns";
            const auto rows = capture::uhd::gpsServoReadings(*locked);
            expect(rows.size() == 4UZ && rows[0].id == "gps_servo_state" && rows[0].number == std::optional<double>{6.0} && rows[0].good) << "the state row is the number, good at health zero";
            expect(rows[1].id == "gps_servo_health" && rows[1].number == std::optional<double>{0.0} && rows[1].good) << "the health word a row of its own";
            expect(rows[2].id == "gps_phase_offset" && rows[2].number == std::optional<double>{-223.18} && rows[2].unit == "ns") << "the phase row a number in ns, as the record states it";
            expect(rows[3].id == "gps_servo_tracking" && rows[3].number == std::optional<double>{636.0} && rows[3].unit == "s") << "the tracking row a number in seconds";
            expect(std::ranges::none_of(rows, [](const capture::SensorReading& r) { return r.brief; })) << "and none is brief";
        }
        const auto booted = capture::uhd::gpsServoFrom("06-01-01 0 56367 0.00 1.00E-08 0 0 0 0x28");
        expect(booted.has_value() && booted->trackingS == 0 && booted->state == 0 && booted->health == 0x28U) << "a record from just after a boot";
        if (booted.has_value()) {
            expect(!capture::uhd::gpsServoReadings(*booted)[0].good) << "whose state row is not good";
        }
        const auto tracking = capture::uhd::gpsServoFrom("  26-10-12  16 58987 -14.20 -3.00E-10 9 6 2 0x8 ");
        expect(tracking.has_value() && tracking->state == 2 && tracking->health == 0x8U && tracking->trackingS == 16) << "spaces around the fields are no field";

        expect(!capture::uhd::gpsServoFrom("").has_value()) << "an empty record";
        expect(!capture::uhd::gpsServoFrom("26-10-12 636 56399 -223.18 -3.35E-10 12 8 6").has_value()) << "eight fields";
        expect(!capture::uhd::gpsServoFrom("26/10/12 636 56399 -223.18 -3.35E-10 12 8 6 0x0").has_value()) << "a first field that is no date";
        expect(!capture::uhd::gpsServoFrom("26-10-12 6x6 56399 -223.18 -3.35E-10 12 8 6 0x0").has_value()) << "tracking seconds that do not parse whole";
        expect(!capture::uhd::gpsServoFrom("26-10-12 636 56399 -223.1ns -3.35E-10 12 8 6 0x0").has_value()) << "a phase that does not parse whole";
        expect(!capture::uhd::gpsServoFrom("26-10-12 636 56399 -223.18 -3.35E-10 12 8 six 0x0").has_value()) << "a state that is no integer";
        expect(!capture::uhd::gpsServoFrom("26-10-12 636 56399 -223.18 -3.35E-10 12 8 6 0xzz").has_value()) << "a health word that is no hexadecimal";
    });

    cases("controls.uhd-a-subdevice-spec-is-written-before-the-surface", [] {
        using capture::uhd::Direction;
        /*| frame: a stand-in that records the specs written to each direction and refuses a
                spec naming a frontend it lacks, as a B2xx refuses "A:C". */
        struct SpecStandIn {
            std::vector<std::string> rx;
            std::vector<std::string> tx;
            static void refuse(const ::uhd::usrp::subdev_spec_t& spec) {
                for (const auto& pair : spec) {
                    if (pair.db_name != "A" || (pair.sd_name != "A" && pair.sd_name != "B")) {
                        throw ::uhd::value_error("no frontend " + pair.db_name + ":" + pair.sd_name);
                    }
                }
            }
            void set_rx_subdev_spec(const ::uhd::usrp::subdev_spec_t& spec, std::size_t) {
                refuse(spec);
                rx.push_back(spec.to_string());
            }
            void set_tx_subdev_spec(const ::uhd::usrp::subdev_spec_t& spec, std::size_t) {
                refuse(spec);
                tx.push_back(spec.to_string());
            }
        };
        SpecStandIn device;
        expect(capture::uhd::applySubdevSpec(device, Direction::Receive, "").empty()) << "an empty spec is no failure";
        expect(device.rx.empty() && device.tx.empty()) << "and writes nothing";
        expect(capture::uhd::applySubdevSpec(device, Direction::Receive, "A:B").empty()) << "a spec the device takes is no failure";
        expect(device.rx == std::vector<std::string>{"A:B"} && device.tx.empty()) << "and reaches the receive direction alone";
        expect(capture::uhd::applySubdevSpec(device, Direction::Transmit, "A:A").empty());
        expect(device.tx == std::vector<std::string>{"A:A"} && device.rx.size() == 1UZ) << "and a transmit spec the transmit direction alone";
        const std::string refused = capture::uhd::applySubdevSpec(device, Direction::Transmit, "A:C");
        expect(!refused.empty()) << "a spec the device refuses is a failure";
        expect(device.tx.size() == 1UZ) << "a refused spec is not recorded as written";

        // The spec read back is channel 0's pair, which the surface and the description carry.
        TruthStandIn b210;
        b210.spec = "A:B A:A";
        capture::uhd::DeviceTruth truth;
        capture::uhd::readTruthInto(b210, truth, Direction::Receive);
        expect(truth.subdev == "A:B") << "channel 0 of a two-channel spec";
    });

    cases("controls.uhd-reference-lock-wait-is-bounded", [] {
        // A reference that is there costs one poll.
        const auto [lockedAtOnce, quickMs] = capture::uhd::waitForRefLock([] { return true; }, 1500.0, 5.0);
        expect(lockedAtOnce) << "a reference already locked is not waited for";
        expect(quickMs < 100.0) << "and costs nothing";

        // The wait for a reference that locks after a few polls ends at the poll that sees it.
        int        polls = 0;
        const auto [lockedLate, lateMs] = capture::uhd::waitForRefLock([&polls] { return ++polls >= 4; }, 1500.0, 5.0);
        expect(lockedLate) << "a reference that comes up is caught";
        expect(polls == 4) << "on the poll it came up on";
        expect(lateMs < 500.0) << "without waiting out the limit";

        // A reference that never comes up costs the limit and no more, and the answer says
        // it did not lock, on which the caller starts the stream anyway.
        const auto [neverLocked, waitedMs] = capture::uhd::waitForRefLock([] { return false; }, 120.0, 5.0);
        expect(!neverLocked) << "a reference that is not there never locks";
        expect(waitedMs >= 120.0) << "the whole limit is spent";
        expect(waitedMs < 600.0) << "and not much beyond it";
    });

    cases("controls.uhd-tag-time-comes-from-the-device", [] {
        constexpr std::uint64_t kWallNs = 1'700'000'000'000'000'000UL;
        constexpr double        kRate   = 2.0e6;

        // With no device timestamp the wall clock is read at the drain and the block's own
        // duration comes off it: 16384 samples at 2 MS/s is 8.192 ms.
        const std::uint64_t host = FloatSource::blockTagNs(std::nullopt, kWallNs, 16384UZ, kRate);
        expect(host == kWallNs - 8'192'000UL) << "the block's duration comes off the reading";

        // A device timestamp names the first sample outright, so nothing comes off it.
        expect(FloatSource::blockTagNs(std::optional<std::int64_t>{1'789'903'354'000'835'419L}, kWallNs, 16384UZ, kRate) == 1'789'903'354'000'835'419UL) << "the device's own timestamp stands";

        // Two blocks a known distance apart in the stream are that distance apart in time.
        const std::uint64_t first  = FloatSource::blockTagNs(std::optional<std::int64_t>{1'000'000'000'000L}, kWallNs, 16384UZ, kRate);
        const std::uint64_t second = FloatSource::blockTagNs(std::optional<std::int64_t>{1'000'000'000'000L + 8'192'000L}, kWallNs, 16384UZ, kRate);
        expect(second - first == 8'192'000UL) << "16384 samples at 2 MS/s is 8.192 ms of device time";

        // A device whose clock was never set answers zero or below, and there the wall
        // clock is the only honest reading.
        expect(FloatSource::blockTagNs(std::optional<std::int64_t>{0L}, kWallNs, 16384UZ, kRate) == host) << "an unset device clock falls back";
        expect(FloatSource::blockTagNs(std::optional<std::int64_t>{-1L}, kWallNs, 16384UZ, kRate) == host) << "and so does one before its epoch";
    });

    cases("controls.uhd-a-gap-marker-names-its-cause", [] {
        using Source = FloatSource;
        // Two counted things make a hole in this stream and a reader has to tell them apart: a
        // buffer the radio ran over and a packet the link lost. The marker carries the name of
        // the one that made it.
        expect(std::string_view(Source::gapCauseName(Source::kGapLostPacket)) == std::string_view("lost packet")) << "a packet the link lost is named as one";
        expect(std::string_view(Source::gapCauseName(Source::kGapBufferOverrun)) == std::string_view("overflow")) << "and the radio's own overrun as one";
        expect(std::string_view(Source::gapCauseName(99)) == std::string_view("overflow")) << "a value naming neither reads as the radio's own overrun";
    });
    cases("controls.uhd-a-retune-tag-lands-on-the-first-sample-it-reached", [] {
        using Source = FloatSource;
        using Spec           = ::uhd::time_spec_t;
        constexpr double hz  = 2.0e6;
        const Spec       t0  = Spec(10, 0.5);
        const Spec       mid = t0 + Spec(1000.4 / hz);
        expect(Source::tuneTagOffset(mid, t0, hz, 2040UZ) == std::optional<std::size_t>(1001UZ)) << "the first sample stamped at or after the reading, never one before it";
        expect(Source::tuneTagOffset(t0 + Spec(1000.0 / hz), t0, hz, 2040UZ) == std::optional<std::size_t>(1000UZ)) << "a sample stamped at the reading carries it";
        expect(Source::tuneTagOffset(t0 - Spec(0.01), t0, hz, 2040UZ) == std::optional<std::size_t>(0UZ)) << "a block taken after the reading carries it on its first sample";
        expect(!Source::tuneTagOffset(t0 + Spec(2040.0 / hz), t0, hz, 2040UZ).has_value()) << "a block taken wholly before the reading carries nothing";
        expect(Source::tuneTagOffset(std::nullopt, t0, hz, 2040UZ) == std::optional<std::size_t>(0UZ)) << "a tune with no reading tags the next block";
        expect(Source::tuneTagOffset(mid, std::nullopt, hz, 2040UZ) == std::optional<std::size_t>(0UZ)) << "and so does a block with no stamp";
        expect(Source::tuneTagOffset(t0 + Spec(Source::kTuneTagLimitS + 1.0), t0, hz, 2040UZ) == std::optional<std::size_t>(0UZ)) << "a reading past the limit belongs to a clock that moved";
    });

    cases("controls.uhd-an-overflow-during-a-retune-is-named-for-it", [] {
        using Source = FloatSource;
        expect(Source::overflowCause(false, true) == Source::kGapRetune) << "an overflow while a tune is open is named for the tune";
        expect(std::string_view(Source::gapCauseName(Source::kGapRetune)) == std::string_view("retune")) << "under the word retune";
        expect(Source::overflowCause(false, false) == Source::kGapBufferOverrun) << "without one it is the radio's own overrun";
        expect(Source::overflowCause(true, true) == Source::kGapLostPacket) << "and a packet the link lost stays a lost packet";
    });

    cases("controls.uhd-a-shed-no-counter-explains-is-marked", [] {
        using Source = FloatSource;
        expect(Source::gapMarkerFor(false, Source::kGapBufferOverrun, 1068UL, false) == std::optional<int>(Source::kGapMissingSamples)) << "a shed no counter recorded is marked";
        expect(std::string_view(Source::gapCauseName(Source::kGapMissingSamples)) == std::string_view("missing samples")) << "under the words missing samples";
        expect(Source::gapMarkerFor(false, Source::kGapBufferOverrun, 1068UL, true) == std::optional<int>(Source::kGapRetune)) << "and under retune where a tune is open";
        expect(Source::gapMarkerFor(true, Source::kGapLostPacket, 1068UL, false) == std::optional<int>(Source::kGapLostPacket)) << "a gap a counter recorded names its counted cause";
        expect(Source::gapMarkerFor(true, Source::kGapLostPacket, 0UL, false) == std::optional<int>(Source::kGapLostPacket)) << "whether or not the stamps measure a shed";
        expect(!Source::gapMarkerFor(false, Source::kGapBufferOverrun, 0UL, true).has_value()) << "a block that follows the last without a gap carries no marker";
    });

    cases("controls.uhd-a-gap-marker-counts-what-the-stamps-measure", [] {
        using Source = FloatSource;
        using Spec           = ::uhd::time_spec_t;
        constexpr double hz  = 2.0e6;
        const Spec       end = Spec(10, 0.5);
        // The block's stamp says 1068 samples are missing after the end of the one before it.
        const std::uint64_t shed = Source::shedForBlock(true, false, hz, hz, end, end + Spec(1068.0 / hz));
        expect(shed == 1068UL) << "the stamps measure the shed";
        expect(Source::markerCountFor(true, true, false, hz, hz, shed) == std::optional<std::uint64_t>(shed)) << "and the marker carries what they measure";
        expect(Source::markerCountFor(true, true, false, hz, hz, 0UL) == std::optional<std::uint64_t>(0UL)) << "an overflow the stamps show lost nothing carries a count of zero";
        expect(!Source::markerCountFor(false, true, false, hz, hz, shed).has_value()) << "a block with no stamp carries no count";
        expect(!Source::markerCountFor(true, false, false, hz, hz, shed).has_value()) << "nor the first block of a stream";
        expect(!Source::markerCountFor(true, true, true, hz, hz, shed).has_value()) << "nor a block while a device-clock set is in flight";
        expect(!Source::markerCountFor(true, true, false, hz, 1.0e6, shed).has_value()) << "nor one measured against another rate";
    });

    cases("controls.uhd-stamps-off-the-sample-grid-count-only-lost-samples", [] {
        using Block = StampedStream::Block;
        using Spec  = ::uhd::time_spec_t;
        /*| frame: the 8 MS/s stamps a B205mini handed over with its master clock at 32 MHz. The
                first sample of each block sat 2 of 4 ticks off that rate's grid, half a sample.
                Each block holds 16384 samples and follows the one before it with none lost.
        */
        constexpr double    kClock = 32.0e6;
        constexpr long long kFast  = 226'929'306LL;
        constexpr long long kStep  = 16'384LL * 4;
        const auto          upTo   = [](long long fastBlocks) {
            std::vector<Block> blocks;
            for (long long k = 0; k < fastBlocks; ++k) {
                blocks.push_back({8.0e6, kFast + k * kStep, 16'384UZ});
            }
            return blocks;
        };
        const auto ticksAt = [](long long masterTicks) { return Spec::from_ticks(masterTicks, kClock).to_ticks(8.0e6); };

        // UHD rounds each stamp to the 8 MS/s grid on its own, and the half goes both ways:
        // blocks 19 and 20 of the run, one straight after the other, round 16385 samples apart.
        expect(ticksAt(kFast + 20 * kStep) - ticksAt(kFast + 19 * kStep) == 16'385LL) << "the fixture's stamps round apart";
        const auto clean = runStamped(kClock, 8.0e6, upTo(40));
        expect(clean.shed == 0UL) << "forty blocks with no sample between them shed none, not" << std::to_string(clean.shed);
        expect(clean.missing == 0UZ) << "and carry no missing-samples marker";

        // One sample lost after block 16, whose stamp UHD rounds up, before a block it rounds
        // down; and one lost after block 19, rounded down, before a block rounded up.
        const long long upThenDown = kFast + 16 * kStep + (16'384LL + 1) * 4;
        const long long downThenUp = kFast + 19 * kStep + (16'384LL + 1) * 4;
        expect(ticksAt(upThenDown) - ticksAt(kFast + 16 * kStep) == 16'384LL) << "rounded one by one, the first lost sample reads as none";
        expect(ticksAt(downThenUp) - ticksAt(kFast + 19 * kStep) == 16'386LL) << "and the second as two";
        auto early = upTo(17);
        early.push_back({8.0e6, upThenDown, 16'384UZ});
        const auto first = runStamped(kClock, 8.0e6, std::move(early));
        expect(first.shed == 1UL) << "a sample lost between a stamp rounded up and one rounded down counts one, not" << std::to_string(first.shed);
        expect(first.missing == 1UZ) << "and carries one missing-samples marker";
        auto late = upTo(20);
        late.push_back({8.0e6, downThenUp, 16'384UZ});
        const auto second = runStamped(kClock, 8.0e6, std::move(late));
        expect(second.shed == 1UL) << "a sample lost between a stamp rounded down and one rounded up counts one, not" << std::to_string(second.shed);
        expect(second.missing == 1UZ) << "and carries one missing-samples marker";
    });

    cases("controls.uhd-a-receive-asks-for-whole-frames", [] {
        using Source = FloatSource;
        constexpr std::size_t kB205 = 2040UZ; // the frames a B205mini and an N210 carry
        constexpr std::size_t kN210 = 363UZ;
        constexpr std::size_t kWide = 1UZ << 22; // an edge far longer than any window here
        const auto capOf = [](double rateHz, std::size_t frame) { return static_cast<std::size_t>(rateHz * Source::kRecvWindowS) / frame * frame; };

        // The window binds where the edge has more room than it.
        expect(Source::recvRequest(kWide, kWide, kB205, 1.0e6) == capOf(1.0e6, kB205)) << "a roomy edge takes the window's whole frames at 1 MS/s";
        expect(Source::recvRequest(kWide, kWide, kN210, 1.0e6) == capOf(1.0e6, kN210)) << "and at an N210's frame";
        expect(capOf(1.0e6, kB205) <= static_cast<std::size_t>(1.0e6 * Source::kRecvWindowS)) << "the window rounds down, never up";

        // A share of the edge binds where the window is longer, so one receive lands while the
        // reader takes the others.
        constexpr std::size_t kEdge  = 65'536UZ;
        constexpr std::size_t kShare = kEdge / Source::kRecvEdgeShares;
        expect(Source::kRecvEdgeShares == 4UZ) << "a receive takes at most a quarter of the edge";
        expect(capOf(8.0e6, kB205) > kShare) << "20 ms at 8 MS/s is longer than a quarter of a 64 Ki edge";
        expect(Source::recvRequest(kEdge, kEdge, kB205, 8.0e6) == kShare / kB205 * kB205) << "so an empty edge asks for a quarter of itself in whole frames";
        expect(Source::recvRequest(kEdge, kEdge, kB205, 30.0e6) == Source::recvRequest(kEdge, kEdge, kB205, 8.0e6)) << "at any rate whose window is longer";

        // The room binds where it holds less than both.
        constexpr std::size_t kRoom = 10UZ * kB205 + kB205 - 1UZ;
        expect(Source::recvRequest(kRoom, kWide, kB205, 30.0e6) == 10UZ * kB205) << "the room's whole frames are the request, a part frame adding nothing";

        // Below one frame of room nothing is asked for, and the loop waits.
        expect(Source::recvRequest(kB205 - 1UZ, kEdge, kB205, 8.0e6) == 0UZ) << "room for less than one frame asks for nothing";
        expect(Source::recvRequest(0UZ, kEdge, kB205, 8.0e6) == 0UZ) << "and a full edge asks for nothing";
        expect(Source::recvRequest(kB205, kEdge, kB205, 8.0e6) == kB205) << "room for exactly one frame asks for that frame";

        // A window or a share of the edge shorter than one frame still asks for one.
        constexpr double kSlow = 50.0e3;
        expect(kSlow * Source::kRecvWindowS < static_cast<double>(kB205)) << "20 ms at 50 kS/s is shorter than a frame";
        expect(Source::recvRequest(kEdge, kEdge, kB205, kSlow) == kB205) << "so the request is one frame";
        expect(Source::recvRequest(kEdge, kEdge, kB205, 0.0) == kB205) << "and so it is for a rate of zero";
        expect(Source::recvRequest(kEdge, kEdge, kB205, std::numeric_limits<double>::quiet_NaN()) == kB205) << "or a rate that is not a number";
        expect(Source::recvRequest(4UZ * kB205, 4UZ * kB205 + 1UZ, kB205, 8.0e6) == kB205) << "and for an edge whose quarter holds one frame";
        expect(Source::recvRequest(kB205, kB205, kB205, 8.0e6) == kB205) << "or less than one";
        expect(Source::recvRequest(kEdge, kEdge, kB205, std::numeric_limits<double>::infinity()) == Source::recvRequest(kEdge, kEdge, kB205, 8.0e6)) << "an unbounded rate is bounded by the edge";

        // A streamer that states no frame asks for nothing.
        expect(Source::recvRequest(kEdge, kEdge, 0UZ, 8.0e6) == 0UZ) << "a frame of zero asks for nothing";

        // Every answer is whole frames within the room, and within both caps or one frame.
        for (const std::size_t frame : {kN210, kB205, 4088UZ}) {
            for (const std::size_t edge : {4'096UZ, kEdge, kWide}) {
                for (const double rate : {0.2e6, 1.0e6, 8.0e6, 30.72e6, 61.44e6}) {
                    for (std::size_t room = 0UZ; room <= edge; room += edge / 61UZ + 1UZ) {
                        const std::size_t n = Source::recvRequest(room, edge, frame, rate);
                        expect(n % frame == 0UZ && n <= room && n <= std::max(std::min(capOf(rate, frame), edge / Source::kRecvEdgeShares), frame)) << "frame" << frame << "edge" << edge << "rate" << rate << "room" << room;
                        expect((n == 0UZ) == (room < frame)) << "nothing is asked for only below one frame of room";
                    }
                }
            }
        }
    });

    cases("controls.uhd-a-reader-of-the-whole-edge-gets-it", [] {
        /*| frame: a reader on its own thread takes the whole edge at a time, as a transform of that
                length does. Whole frames of 4086 samples leave 160 of the default edge empty, and an
                edge of 1024 holds none.
        */
        for (const std::size_t edge : {65'536UZ, 1'024UZ}) {
            RunningSource<CF32>                   src{};
            gr::PortIn<std::complex<float>> reader;
            const auto                      stream = std::make_shared<NumberedStream>(8.0e6);
            openEdge(src, reader, edge, stream);
            const std::size_t wanted  = 4UZ * edge;
            std::size_t       taken   = 0UZ;
            bool              inOrder = true;
            {
                const std::jthread host([&] {
                    const auto giveUp = std::chrono::steady_clock::now() + std::chrono::seconds(10);
                    while (taken < wanted && std::chrono::steady_clock::now() < giveUp) {
                        if (reader.streamReader().available() < edge) {
                            std::this_thread::sleep_for(std::chrono::microseconds(100));
                            continue;
                        }
                        {
                            auto data = reader.streamReader().get(edge);
                            for (const std::complex<float>& s : data) {
                                inOrder = inOrder && s.real() == static_cast<float>(taken++);
                            }
                            std::ignore = data.consume(edge);
                        }
                        src.progress->incrementAndGet();
                        src.progress->notify_all();
                    }
                    src._consumer.requestStop();
                });
                src.consumerLoop();
            }
            src.markState(gr::lifecycle::State::STOPPED);
            src._stream.reset();
            expect(taken == wanted) << "a reader of" << edge << "samples on an edge of as many took" << taken;
            expect(inOrder) << "each sample once and in order";
        }
    });

    cases("controls.uhd-a-reader-that-keeps-up-gets-whole-frames", [] {
        // The reader takes everything ahead of each receive, on the default edge.
        RunningSource<CF32>                   src{};
        gr::PortIn<std::complex<float>> reader;
        const auto                      stream = std::make_shared<NumberedStream>(8.0e6);
        openEdge(src, reader, 65'536UZ, stream);
        stream->ahead = [&] {
            auto data   = reader.streamReader().get(reader.streamReader().available());
            std::ignore = data.consume(data.size());
            if (stream->sizes.size() == 20UZ) {
                src._consumer.requestStop();
            }
        };
        src.consumerLoop();
        src.markState(gr::lifecycle::State::STOPPED);
        src._stream.reset();
        expect(std::ranges::all_of(stream->sizes, [](std::size_t n) { return n == 16'344UZ; })) << "every receive is four frames, a quarter of the edge";
    });

    cases("controls.uhd-a-sensor-sweep-merges-into-the-held-set", [] {
        /*| frame: the cache holds a scripted sweep in place of a device, and a publish call that
                records each held set it is given. No device is opened.
        */
        using Sweep = capture::uhd::SensorSweep;
        std::mutex                                       gate;
        std::condition_variable                          landed;
        std::vector<std::vector<capture::SensorReading>> published; // under gate
        bool                                             locked = false;
        const auto value = [](const std::vector<capture::SensorReading>& readings, std::string_view id) {
            const auto at = std::ranges::find_if(readings, [id](const capture::SensorReading& r) { return r.id == id; });
            return at == readings.end() ? std::string{} : at->value;
        };
        capture::uhd::SensorCache cache;
        cache.start(
            "case",
            [&](std::vector<capture::SensorReading>& out, Sweep kind) {
                out.push_back({.id = "gps_locked", .label = "GPS lock", .value = locked ? "locked" : "unlocked", .good = locked, .brief = true});
                if (kind == Sweep::Full) {
                    out.push_back({.id = "gps_time", .label = "GPS epoch time", .value = "1790000000 seconds", .good = true, .brief = true});
                }
                return true;
            },
            [&](const std::vector<capture::SensorReading>& held) {
                {
                    std::lock_guard lock(gate);
                    published.push_back(held);
                }
                landed.notify_all();
            });
        expect(cache.fill(Sweep::Full)) << "a fill sweeps on the calling thread";
        locked = true;
        expect(cache.fill(Sweep::Brief));
        {
            std::lock_guard lock(gate);
            expect(fatal(published.size() == 2UZ)) << "each fill publishes the held set";
            expect(value(published.back(), "gps_locked") == "locked") << "the brief sweep's newer lock reading replaces the whole sweep's";
            expect(value(published.back(), "gps_time") == "1790000000 seconds") << "beside the whole sweep's own rows";
        }
        cache.request(Sweep::Brief);
        {
            std::unique_lock lock(gate);
            expect(fatal(landed.wait_for(lock, std::chrono::seconds(5), [&published] { return published.size() == 3UZ; }))) << "a request lands a sweep";
        }
        cache.stop();

        // The block's status carries the held set as text by id.
        const gr::property_map sensors = capture::uhd::sensorsSetting(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "true", .good = true, .brief = true}});
        expect(sensors.size() == 1UZ && sensors.contains("ref_locked")) << "one entry per reading";
    });

    cases("controls.uhd-a-refused-clock-range-keeps-the-clock", [] {
        using capture::uhd::masterClockFrom;
        // The range and the rate are two device calls and either raises on a model that does
        // not carry it. The rate names the clock a stated ladder was read at, so a refused
        // range may not take it with it.
        const std::optional<std::pair<double, double>> range   = std::pair{220.0e3, 61.44e6};
        const std::optional<std::pair<double, double>> noRangeRead;
        const std::optional<double>                    rate = 16.0e6;
        const std::optional<double>                    noRateRead;

        const capture::uhd::MasterClock both = masterClockFrom(range, rate);
        expect(both.minHz == 220.0e3 && both.maxHz == 61.44e6 && both.hz == 16.0e6) << "a device that states both states both";

        const capture::uhd::MasterClock noRange = masterClockFrom(noRangeRead, rate);
        expect(noRange.hz == 16.0e6) << "a device that states no range still states the clock it runs";
        expect(noRange.minHz == 0.0 && noRange.maxHz == 0.0) << "with no range behind it";

        const capture::uhd::MasterClock noRate = masterClockFrom(range, noRateRead);
        expect(noRate.minHz == 220.0e3 && noRate.maxHz == 61.44e6) << "and a device that refuses the rate still states the range";
        expect(noRate.hz == 0.0) << "with no rate behind it";
    });

    cases("controls.uhd-the-transport-keys-follow-the-direction", [] {
        using capture::uhd::Direction;
        using capture::uhd::withDeviceArgs;
        // One body writes the address keys for both halves of the radio, so the receive block
        // and the transmit block spell the master clock alike and their three transport keys
        // apart. The four are read once when the device opens and never again.
        const std::string rx = withDeviceArgs("type=b200", 16.0e6, Direction::Receive, 8000.0, 64.0, 2.0e6);
        expect(rx == std::string("type=b200,master_clock_rate=16000000,recv_frame_size=8000,num_recv_frames=64,recv_buff_size=2000000")) << "the receive half spells recv";

        const std::string tx = withDeviceArgs("type=b200", 16.0e6, Direction::Transmit, 8000.0, 64.0, 2.0e6);
        expect(tx == std::string("type=b200,master_clock_rate=16000000,send_frame_size=8000,num_send_frames=64,send_buff_size=2000000")) << "and the transmit half spells send";

        expect(withDeviceArgs("recv_frame_size=1472", 0.0, Direction::Receive, 8000.0, 0.0, 0.0) == std::string("recv_frame_size=1472")) << "a key the caller typed is left alone";
        expect(withDeviceArgs("", 0.0, Direction::Transmit, 0.0, 0.0, 0.0).empty()) << "and nothing above zero adds nothing";
    });

    cases("controls.uhd-the-overall-gain-writes-through-its-setting", [] {
        // A source whose device is up with no handle behind it: the hook bounds what it is
        // given by the range the open read and writes no device.
        FloatSource source{};
        source._openTruth.gainMinDb = 0.0;
        source._openTruth.gainMaxDb = 76.0;
        source._openTruth.gains.push_back({"PGA", 0.0, 76.0, 1.0, 10.0});
        markUp(source);
        expect(fatal(source.set(gr::property_map{{"gains", std::vector<double>{20.0}}}).has_value())) << "a host sets the overall gain";
        expect(source.settings.gains->size() == 1UZ && source.settings.gains->front() == 20.0) << "and gains holds it";
        expect(fatal(source.set(gr::property_map{{"gains", std::vector<double>{200.0}}}).has_value()));
        expect(source.settings.gains->front() == 76.0) << "a gain past the range is assigned at the range the device states";
        expect(!source.set(gr::property_map{{"gains", std::vector<double>{std::numeric_limits<double>::quiet_NaN()}}}).has_value()) << "and one that is not a number is refused";
        source._deviceUp.store(false);
    });

    cases("controls.uhd-an-element-gain-is-written-through-its-setting", [] {
        // As for the overall gain, with the unit's element named by the open the check reads.
        FloatSource source{};
        source._openTruth.gains.push_back({"PGA", 0.0, 76.0, 1.0, 10.0});
        const auto pga = capture::test::descriptorOf(FloatSource::describeControls(source._openTruth, {}), "PGA");
        expect(pga.has_value() && pga->setting == "gain_elements" && pga->element == "PGA") << "the element's descriptor names its setting and its key";
        markUp(source);
        source._probed = {.probed = true, .truth = source._openTruth, .coverage = {}, .rateHz = 0.0};
        expect(fatal(source.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA", 30.0}}}}).has_value())) << "a host sets the element";
        expect(fatal(source.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA", 90.0}}}}).has_value()));
        const auto held = source.get<gr::property_map>("gain_elements");
        expect(held.has_value() && capture::uhd::numbersIn(held->at("PGA")) == std::optional<std::vector<double>>{std::vector<double>{76.0}}) << "a gain past the element's range is assigned at its end, as a list of one";
        expect(keyRefused(source.set(gr::property_map{{"gain_elements", gr::property_map{{"NOPE", 1.0}}}}), "gain_elements")) << "an element the unit does not name is refused";
        expect(source.settings.gain_elements.value.contains("PGA")) << "and the elements in force stay";
        source._deviceUp.store(false);
    });
    cases("controls.uhd-states-the-antennas-the-unit-names", [] {
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 915.0e6};
        const auto                  antenna = [](const std::vector<capture::ControlDesc>& cs) { return std::ranges::find_if(cs, [](const auto& c) { return c.id == "ANTENNA"; }); };

        // The unit's own list, read through the truth reader, with TX/RX in force.
        TruthStandIn              device;
        capture::uhd::DeviceTruth read;
        capture::uhd::readTruthInto(device, read, capture::uhd::Direction::Receive);
        const auto surface = FloatSource::describeControls(read, ctx);
        const auto stated  = antenna(surface);
        expect(stated != surface.end()) << "the receive surface states the connector";
        expect(stated != surface.end() && stated->kind == 3 && !stated->isGain) << "as an enum";
        expect(stated != surface.end() && stated->options == std::vector<std::string>{"TX/RX", "RX2"}) << "one option per name the unit gives, in its order";
        expect(stated != surface.end() && stated->min == 0.0 && stated->max == 1.0 && stated->defValue == 0.0) << "defaulting to the connector in force";
        expect(stated != surface.end() && stated->appliesAt == capture::AppliesAt::Runtime) << "and a running stream takes it";

        capture::uhd::DeviceTruth onRx2 = read;
        onRx2.antenna                   = "RX2";
        const auto second               = FloatSource::describeControls(onRx2, ctx);
        expect(antenna(second) != second.end() && antenna(second)->defValue == 1.0) << "a unit on RX2 defaults to RX2";

        capture::uhd::DeviceTruth one = read;
        one.antennas                  = {"RX2"};
        one.antenna                   = "RX2";
        const auto single             = FloatSource::describeControls(one, ctx);
        expect(antenna(single) == single.end()) << "a single connector states no control, as on the sink";

        TruthStandIn silent;
        silent.refuse = {"antennas"};
        capture::uhd::DeviceTruth none;
        capture::uhd::readTruthInto(silent, none, capture::uhd::Direction::Receive);
        const auto bare = FloatSource::describeControls(none, ctx);
        expect(none.antennas.empty() && antenna(bare) == bare.end()) << "a unit stating no connector states no control";
    });

    cases("controls.uhd-the-antenna-writes-through-its-setting", [] {
        // A source whose device is up with no handle behind it, as for the overall gain.
        FloatSource source{};
        source._openTruth.antennas = {"TX/RX", "RX2"};
        source._openTruth.antenna  = "TX/RX";
        const auto antenna         = capture::test::descriptorOf(FloatSource::describeControls(source._openTruth, {}), "ANTENNA");
        expect(antenna.has_value() && antenna->setting == "input" && antenna->choices == std::vector<std::string>{"TX/RX", "RX2"}) << "the connector control names its setting and the words it takes";
        markUp(source);
        source._probed = {.probed = true, .truth = source._openTruth, .coverage = {}, .rateHz = 0.0};
        expect(fatal(source.set(gr::property_map{{"input", std::vector<std::string>{"RX2"}}}).has_value())) << "a host sets a connector the unit lists";
        expect(source.settings.input->size() == 1UZ && source.settings.input->front() == "RX2") << "and input holds it";
        expect(!source.set(gr::property_map{{"input", std::vector<std::string>{"RX9"}}}).has_value()) << "a name the unit does not list is refused before the hook";
        expect(source.settings.input->front() == "RX2") << "and the connector stays";
        source._deviceUp.store(false);
    });
    cases("controls.uhd-the-lo-offset-control-writes-through-its-setting", [] {
        // The LO_OFFSET descriptor states lo_offset in its own unit, so a host writes the value
        // it lays out.
        constexpr double            kRate = 2.0e6;
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = kRate, .centerFreq = 0.0};
        const auto                  offset = capture::test::descriptorOf(FloatSource::describeControls(capture::uhd::DeviceTruth{}, ctx), "LO_OFFSET");
        expect(fatal(offset.has_value()));
        expect(offset->setting == "lo_offset" && offset->unit == "Hz") << "the descriptor names lo_offset, in hertz";
        expect(offset->min == -kRate / 2.0 && offset->max == kRate / 2.0) << "bounded by half the rate either side";
        FloatSource source{};
        markUp(source);
        expect(fatal(source.set(gr::property_map{{"lo_offset", std::vector<double>{kRate / 4.0}}}).has_value())) << "a host sets the offset";
        expect(source._tuneRequests.load() == 1U) << "and posts a retune of the center to the control thread";
        expect(!source.set(gr::property_map{{"lo_offset", std::vector<double>{std::numeric_limits<double>::infinity()}}}).has_value()) << "an offset that is not finite is refused";
        source._deviceUp.store(false);
    });

    cases("controls.uhd-a-start-fails-on-a-refused-tune", [] {
        /*| frame: the frequency applier of a start, called on a source that holds a placeholder
                handle for that call. A tune the coverage refuses calls no device, and neither
                does a tune the tuner already holds.
        */
        constexpr double                             kRate = 8.0e6;
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};
        const double                                 top = coverage.front().second;

        FloatSource refused{};
        refused._freqRanges   = coverage;
        refused._rateActualHz = kRate;
        FloatSource::Settings asked;
        asked.frequency           = std::vector<double>{top - kRate / 8.0};
        asked.lo_offset           = std::vector<double>{kRate / 4.0};
        const std::string refusal = capture::uhd::test::withPlaceholderHandle(refused, [&refused, &asked] {
            std::lock_guard lock(refused._ctrlMutex);
            return refused.applyFrequencyLocked(asked);
        });
        expect(!refusal.empty()) << "a center whose offset leaves the coverage fails the start";
        expect(refused._requestedFreqHz == 0.0) << "and is no request a later move retunes from";

        FloatSource held{};
        held._freqRanges        = coverage;
        held._rateActualHz      = kRate;
        held._freqWrittenHz     = 2440.0e6;
        held._loOffsetWrittenHz = std::vector<double>{kRate / 4.0};
        held._appliedFreqHz     = 2440.0e6;
        asked.frequency         = std::vector<double>{2440.0e6};
        expect(capture::uhd::test::withPlaceholderHandle(held, [&held, &asked] {
            std::lock_guard lock(held._ctrlMutex);
            return held.applyFrequencyLocked(asked);
        }).empty())
            << "a tune the tuner holds starts";
        expect(held._requestedFreqHz == 2440.0e6) << "and becomes the request a clock move retunes from";
    });
    cases("controls.uhd-a-refused-retune-keeps-the-held-request", [] {
        /*| frame: a source holding a center and no offset. A retune the coverage refuses runs
                with a placeholder handle and calls no device. The LO_OFFSET write after it runs
                with no handle, where a tune that asks for a write is refused.
        */
        constexpr double                             kRate = 8.0e6;
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};
        const double                                 heldHz = 2440.0e6;
        const double                                 refusedHz = coverage.front().second - kRate / 8.0;

        FloatSource src{};
        src._deviceUp.store(true);
        src._freqRanges        = coverage;
        src._rateActualHz      = kRate;
        src._requestedFreqHz   = heldHz;
        src._freqWrittenHz     = heldHz;
        src._loOffsetWrittenHz = std::vector<double>{0.0};
        src._appliedFreqHz     = heldHz;
        capture::uhd::test::withPlaceholderHandle(src, [&src, refusedHz] { src.retune(1U, std::vector<double>{refusedHz}, 0.0, std::vector<double>{kRate / 4.0}); });
        expect(src._requestedFreqHz == heldHz) << "a retune the coverage refuses leaves the request on the held center";
        expect(src._loOffsetHz.empty()) << "and the offset in force where it was";

        {
            std::lock_guard lock(src._ctrlMutex);
            expect(src.tuneWithOffsetLocked(std::vector<double>{heldHz}, 0.0, std::vector<double>{0.0}) == FloatSource::TuneOutcome::Held) << "a tune of the held center with no offset needs no write";
        }
        expect(src._freqWrittenHz == std::optional<double>{heldHz}) << "and the tuner stays on it";
        src._deviceUp.store(false);
    });

    cases("controls.uhd-a-correction-retunes-a-running-source-on-its-tune", [] {
        /*| frame: a source that reads as streaming, its control thread running, with a
                placeholder handle. The tuner holds 100 MHz under a correction of 10 ppm, so the
                retune finds the tune in force and calls no device.
        */
        constexpr double                             kRate = 8.0e6;
        constexpr double                             kTune = 100.0e6;
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};

        FloatSource src{};
        expect(fatal(src.set(gr::property_map{{"frequency", std::vector<double>{kTune}}}).has_value()));
        markUp(src);
        src._freqRanges        = coverage;
        src._rateActualHz      = kRate;
        src._freqWrittenHz     = capture::uhd::tuneFrequencyFor(kTune, 10.0, coverage);
        src._loOffsetWrittenHz = std::vector<double>{0.0};
        src._appliedFreqHz     = kTune;
        src._control.start("uhdctl", "qa");
        capture::uhd::test::withPlaceholderHandle(src, [&src] {
            expect(fatal(src.set(gr::property_map{{"frequency", std::vector<double>{}}, {"frequency_correction", 10.0}}).has_value()));
            src._control.settle();
        });
        src._control.stop();
        expect(src._tuneRequests.load() == 1U) << "a correction beside an empty frequency asks for a retune";
        expect(src._requestedFreqHz == kTune && src._ppmApplied == 10.0) << "of the tune in force under the new correction";
        expect(heldAs<std::vector<double>>(src, "frequency") == std::optional<std::vector<double>>{std::vector<double>{kTune}}) << "and the frequency reads the tune in force";
        src._deviceUp.store(false);
    });

    cases("controls.uhd-describes-the-model-it-drives", [] {
        /*| frame: the description of a closed source, then of the same source with the record
                of a stand-in unit in its probed domain, as a start leaves it, then after the
                stop gives the unit up, and after a read of another unit. No device is opened.
        */
        using Source = FloatSource;
        Source src{};
        expect(fatal(src.check({}).has_value())) << "the setup";
        const std::string unread = capture::test::descriptionOf(src);
        capture::test::keepDescription("uhd-source-unread.yaml", unread);
        expect(unread == Source::closedRadio() && unread == capture::description::render(src.radioDescription())) << "a block no open has run serves the description before a read";
        expect(unread.contains("direction: in\ntitle: \"USRP receiver\"\n")) << "which names no model";
        expect(!unread.contains("ranges: [[0, 7200000000]]") && !unread.contains("choices: [0, 1, 2, 3]")) << "the frequency and the channels state no figure" << unread;
        expect(unread.contains("  \"1\":\n") && !unread.contains("  \"2\":\n")) << "and two channel groups, the outputs the block streams";
        expect(!unread.contains("rx_") && !unread.contains("  device:\n") && !unread.contains("radio_lists")) << "no prefixed key and no family name";
        const auto built = capture::test::builtWith<Source>(gr::property_map{{"name", std::string("usrp_rx")}, {"gain_mode", std::vector<bool>{true}}, {"frequency", std::vector<double>{915.0e6}}});
        expect(fatal(built->check({}).has_value()));
        expect(capture::test::descriptionOf(*built) == unread) << "a block built with other settings serves the same text";
        expect(fatal(src.set(gr::property_map{{"gains", std::vector<double>{20.0}}, {"lo_offset", std::vector<double>{1.0e5}}}).has_value()));
        expect(capture::test::descriptionOf(src) == unread) << "and so does a block set while stopped";

        TruthStandIn              device;
        capture::uhd::DeviceTruth truth;
        capture::uhd::readTruthInto(device, truth, capture::uhd::Direction::Receive);
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = truth, .coverage = capture::uhd::statedFrequencyRanges(truth, truth.freqRanges), .rateHz = 2.0e6, .channels = 1UZ};
        }
        src.publishRadio(); // as start() does right after the open
        const std::string n210 = capture::test::descriptionOf(src);
        capture::test::keepDescription("uhd-source-n210-wbx.yaml", n210);
        expect(n210 == capture::description::render(src.radioDescription()) && n210 != unread) << "the start publishes the description of the unit it read";
        expect(n210.contains("title: \"USRP N210r4 receiver\"\n") && !n210.contains("  \"1\":\n")) << "which names the model and its one channel";
        expect(n210.contains("      ranges: [[50000000, 2200000000]]\n")) << "the range the unit states for its frontend" << n210;
        expect(n210.contains("      choices: [\"TX/RX\", \"RX2\"]\n")) << "and its connectors";
        expect(n210.contains("    ranges: [[0, 0], [200000, 56000000]]\n")) << "and zero or a width of its filter";
        expect(fatal(src.set(gr::property_map{{"frequency_correction", 100.0}}).has_value()));
        expect(capture::test::descriptionOf(src) == n210) << "a set moves nothing";

        const Source::ProbedDomain b210{.probed = true, .truth = b210Truth(), .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        const std::string          two  = capture::description::render(Source::descriptionFor(b210));
        capture::test::keepDescription("uhd-source-b210.yaml", two);
        expect(two.contains("  \"1\":\n") && !two.contains("  \"2\":\n")) << "a B210 states its two receive channels";
        src.stop();
        expect(capture::test::descriptionOf(src) == n210 && capture::description::render(src.radioDescription()) == n210) << "the stop keeps the text of the unit read";
        expect(!src.check(gr::property_map{{"input", std::vector<std::string>{"J1"}}}).has_value()) << "and the check keeps the unit read, as the text names it";
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = b210;
        }
        src.publishRadio(); // as the next start does after reading another unit
        expect(capture::test::descriptionOf(src) == two) << "the next read of another unit replaces it";
    });

    cases("controls.uhd-a-b205mini-states-and-takes-the-range-uhd-reports", [] {
        /*| frame: a source that reads the B205mini stand-in, whose frontend UHD reports as 50 MHz
                to 6 GHz and whose coverage the digital converter widens with the rate, and keeps
                the unit as a start keeps it, at 4 MS/s and then at 2 MS/s. The start's writes
                run with a placeholder handle on a center that fails before any device call.
        */
        using Source = FloatSource;
        capture::uhd::test::B205miniUnit unit;
        Source                           src{};
        expect(fatal(src.check({}).has_value()));
        Source::Settings cfg;
        for (const double rate : {4.0e6, 2.0e6}) {
            unit.rateHz = rate;
            capture::uhd::readTruthInto(unit, src._openTruth, capture::uhd::Direction::Receive);
            src._freqRanges   = src._openTruth.freqRanges;
            src._rateActualHz = rate;
            cfg.sample_rate   = rate;
            src.publishTakenAtOpen(cfg);
            src.publishRadio();
            const std::string text = capture::test::descriptionOf(src);
            expect(text.contains("ranges: [[50000000, 6000000000]]\n")) << "the text states the frontend's range UHD reports, at" << rate << text;
        }
        const std::string text = capture::test::descriptionOf(src);
        capture::test::keepDescription("uhd-source-b205mini.yaml", text);
        expect(text.contains("ranges: [[0, 0], [200000, 56000000]]\n")) << "and the filter it reports";

        const auto below = src.check(gr::property_map{{"frequency", std::vector<double>{49.5e6}}});
        expect(!below.has_value()) << "49.5 MHz, inside the widened coverage and below the frontend, is refused";
        expect(src.check(gr::property_map{{"frequency", std::vector<double>{50.0e6}}}).has_value()) << "50 MHz is taken";
        expect(src.set(gr::property_map{{"frequency", std::vector<double>{60.0e6}}}).has_value()) << "60 MHz is taken";
        std::size_t taken = 0UZ;
        for (int i = 0; i < 100; ++i) {
            taken += src.set(gr::property_map{{"gains", std::vector<double>{static_cast<double>(i % 70)}}}).has_value() ? 1UZ : 0UZ;
        }
        expect(taken == 100UZ) << "and every later batch beside it is taken";
        expect(heldAs<std::vector<double>>(src, "frequency") == std::optional<std::vector<double>>{std::vector<double>{60.0e6}}) << "with 60 MHz still held";

        const auto refused = src.check(gr::property_map{{"frequency", std::vector<double>{40.0e6}}});
        expect(!refused.has_value()) << "40 MHz is refused";
        expect(src.set(gr::property_map{{"gains", std::vector<double>{10.0}}}).has_value()) << "once: the next batch is taken";
        const auto offset = src.check(gr::property_map{{"frequency", std::vector<double>{5999.5e6}}, {"lo_offset", std::vector<double>{1.0e6}}});
        expect(!offset.has_value()) << "a center whose offset carries the frontend past 6 GHz is refused";

        cfg.frequency           = std::vector<double>{40.0e6};
        const std::string start = capture::uhd::test::withPlaceholderHandle(src, [&src, &cfg] { return src.writeSettingsAtOpen(cfg); });
        expect(!start.empty()) << "a start held at 40 MHz fails before it tunes";
    });

    cases("controls.uhd-a-b2xx-holds-one-filter-and-correction-for-the-direction", [] {
        /*| frame: a B210 with both corrections, read by a source set for two channels before the
                read, beside an X310 with two channels, whose chains each hold their own.
        */
        using Source = FloatSource;
        const auto groupsHold = [](const capture::description::Document& doc, std::string_view key) {
            return std::ranges::count_if(doc.channel, [key](const capture::description::Channel& c) { return std::ranges::any_of(c.settings, [key](const auto& s) { return s.key == key; }); });
        };
        const auto wholeHolds = [](const capture::description::Document& doc, std::string_view key) {
            return std::ranges::any_of(doc.whole, [key](const capture::description::Setting& s) { return s.key == key && s.shared; });
        };
        capture::uhd::DeviceTruth b210 = b210Truth();
        b210.hasDcOffsetCorr           = true;
        b210.hasIqBalanceCorr          = true;
        Source src{};
        expect(fatal(src.set(channelDefaults(2UZ, {{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 100.0e6}}, {"gains", std::vector<double>{35.0, 35.0}}})).has_value()));
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = b210, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        }
        const capture::description::Document doc = src.radioDescription();
        for (const char* key : {"bandwidth", "dc_offset_correction", "iq_balance_correction"}) {
            expect(wholeHolds(doc, key) && groupsHold(doc, key) == 0) << key << "stands under common on a B210, shared by both chains";
        }
        for (const char* key : {"gain_mode", "gains", "input"}) {
            expect(!wholeHolds(doc, key) && groupsHold(doc, key) == 2) << key << "stays in each channel group";
        }
        expect(src.check(gr::property_map{{"gains", std::vector<double>{36.0, 36.0}}}).has_value()) << "the lists set before the read stand beside a batch that leaves them";
        expect(src.set(gr::property_map{{"bandwidth", std::vector<double>{20.0e6}}, {"dc_offset_correction", std::vector<bool>{false}}, {"iq_balance_correction", std::vector<bool>{true}}}).has_value())
            << "one entry for two channels is taken";
        for (const auto& [key, value] : {std::pair<const char*, gr::pmt::Value>{"bandwidth", std::vector<double>{20.0e6, 10.0e6}}, {"bandwidth", std::vector<double>{20.0e6, 20.0e6}},
                 {"dc_offset_correction", std::vector<bool>{true, false}}, {"iq_balance_correction", std::vector<bool>{true, true}}}) {
            const auto refused = src.check(gr::property_map{{key, value}});
            expect(!refused.has_value()) << "two entries of" << key << "are refused";
            if (!refused.has_value()) {
                const auto& reason = refused.error().front().reason;
                std::printf("uhd source: two entries of %s on a B210 answer: %s\n", key, reason.c_str());
            }
        }

        capture::uhd::DeviceTruth x310 = b210;
        x310.model                     = "X310";
        Source other{};
        expect(fatal(other.set(channelDefaults(2UZ, {{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 100.0e6}}, {"gains", std::vector<double>{35.0, 35.0}}})).has_value()));
        {
            std::lock_guard lock(other._probedMutex);
            other._probed = {.probed = true, .truth = x310, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        }
        const capture::description::Document own = other.radioDescription();
        for (const char* key : {"bandwidth", "dc_offset_correction", "iq_balance_correction"}) {
            expect(!wholeHolds(own, key) && groupsHold(own, key) == 2) << key << "stays in each channel group of an X310";
        }
        expect(other.set(gr::property_map{{"bandwidth", std::vector<double>{20.0e6, 10.0e6}}}).has_value()) << "which takes a width per channel";
        expect(!other.check(gr::property_map{{"bandwidth", std::vector<double>{20.0e6}}}).has_value()) << "and refuses one for two channels";
        expect(capture::uhd::differingEntriesRefusal("bandwidth", std::vector<double>{20.0e6, 10.0e6}, b210).has_value()) << "a start on a B210 refuses a held list whose entries differ";
        expect(!capture::uhd::differingEntriesRefusal("dc_offset_correction", std::vector<bool>{true, true}, b210).has_value()) << "and writes one whose entries agree";
    });

    cases("controls.uhd-a-held-value-is-tested-only-where-a-call-changes-it", [] {
        /*| frame: a source set to 40 MHz before any read, then read as a B210 whose coverage UHD
                states as 49 MHz to 6001 MHz.
        */
        using Source = FloatSource;
        const std::vector<std::pair<double, double>> stated{{49.0e6, 6001.0e6}};
        Source                                       src{};
        expect(fatal(src.set(gr::property_map{{"frequency", std::vector<double>{40.0e6}}}).has_value())) << "a closed source takes 40 MHz";
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = b210Truth(), .coverage = stated, .rateHz = 2.0e6, .channels = 2UZ};
        }
        expect(src.check(gr::property_map{{"gains", std::vector<double>{40.0}}}).has_value()) << "a gain batch beside the held 40 MHz is taken";
        expect(src.set(gr::property_map{{"input", std::vector<std::string>{"RX2"}}}).has_value()) << "and so is a connector";
        const auto refused = src.check(gr::property_map{{"frequency", std::vector<double>{45.0e6}}});
        expect(!refused.has_value()) << "a batch that moves the frequency to 45 MHz is refused";
        if (!refused.has_value()) {
            std::printf("uhd source: 45 MHz on a B210 answers: %s\n", refused.error().front().reason.c_str());
        }
        expect(!src.check(gr::property_map{{"input", std::vector<std::string>{"J1"}}}).has_value()) << "and one that changes the connector to one the unit lacks";
        const auto start = capture::uhd::heldValuesRefusal(std::vector<double>{40.0e6}, 0.0, std::vector<double>{0.0}, std::vector<double>{0.0}, 2.0e6, b210Truth(), stated);
        expect(start.has_value()) << "a start refuses the held 40 MHz in the limits UHD states";
        expect(!capture::uhd::heldValuesRefusal(std::vector<double>{60.0e6}, 0.0, std::vector<double>{0.0}, std::vector<double>{0.0}, 2.0e6, b210Truth(), stated).has_value()) << "and writes 60 MHz";
        const auto wide = capture::uhd::heldValuesRefusal(std::vector<double>{60.0e6}, 0.0, std::vector<double>{0.0}, std::vector<double>{60.0e6}, 2.0e6, b210Truth(), stated);
        expect(wide.has_value()) << "and refuses a filter past the 56 MHz UHD states";
        expect(!capture::uhd::heldValuesRefusal(std::vector<double>{40.0e6}, 0.0, std::vector<double>{0.0}, std::vector<double>{0.0}, 2.0e6, b210Truth(), {}).has_value()) << "a unit that states no coverage is left to the tune";
    });

    cases("controls.uhd-a-b2xx-holds-one-lo-for-the-direction", [] {
        /*| frame: a B210 read by a source set for two channels before the read, beside an X310,
                whose chains each tune on their own.
        */
        using Source = FloatSource;
        const auto place = [](const capture::description::Document& doc, std::string_view key) {
            const bool whole  = std::ranges::any_of(doc.whole, [key](const capture::description::Setting& s) { return s.key == key && s.shared; });
            const auto groups = std::ranges::count_if(doc.channel, [key](const capture::description::Channel& c) { return std::ranges::any_of(c.settings, [key](const auto& s) { return s.key == key; }); });
            return std::pair{whole, groups};
        };
        const gr::property_map two = channelDefaults(2UZ, {{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 100.0e6}}, {"gains", std::vector<double>{35.0, 35.0}}});
        Source                 src{};
        expect(fatal(src.set(two).has_value()));
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = b210Truth(), .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        }
        const capture::description::Document doc = src.radioDescription();
        for (const char* key : {"frequency", "lo_offset"}) {
            expect(place(doc, key) == std::pair{true, std::ptrdiff_t{0}}) << key << "stands under common on a B210";
        }
        expect(src.check(gr::property_map{{"frequency", std::vector<double>{101.0e6}}}).has_value()) << "one frequency for two channels is taken";
        expect(src.check(gr::property_map{{"lo_offset", std::vector<double>{100.0e3}}}).has_value()) << "and one LO offset";
        for (const auto& [key, value] : {std::pair<const char*, gr::pmt::Value>{"frequency", std::vector<double>{100.0e6, 2.0e9}}, {"lo_offset", std::vector<double>{0.0, 100.0e3}}}) {
            const auto refused = src.check(gr::property_map{{key, value}});
            expect(!refused.has_value()) << "two entries of" << key << "are refused";
            if (!refused.has_value()) {
                std::printf("uhd source: two entries of %s on a B210 answer: %s\n", key, refused.error().front().reason.c_str());
            }
        }
        capture::uhd::DeviceTruth x310 = b210Truth();
        x310.model                     = "X310";
        Source other{};
        expect(fatal(other.set(two).has_value()));
        {
            std::lock_guard lock(other._probedMutex);
            other._probed = {.probed = true, .truth = x310, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ};
        }
        expect(place(other.radioDescription(), "frequency") == std::pair{false, std::ptrdiff_t{2}}) << "an X310 states a frequency in each channel group";
        expect(other.check(gr::property_map{{"frequency", std::vector<double>{100.0e6, 2.0e9}}}).has_value()) << "and takes one per channel";
    });

    cases("controls.uhd-an-unread-source-states-no-figure-of-the-unit", [] {
        using Source = FloatSource;
        Source                                src{};
        const capture::description::Document doc     = src.radioDescription();
        const auto                            noBound = [](const capture::description::Setting* s) { return s != nullptr && s->takes.kind == capture::description::Domain::Kind::text && s->takes.entryKeys.empty(); };
        const auto                            find    = [](const std::vector<capture::description::Setting>& in, std::string_view key) -> const capture::description::Setting* {
            const auto it = std::ranges::find(in, key, &capture::description::Setting::key);
            return it == in.end() ? nullptr : &*it;
        };
        for (const char* key : {"sample_rate", "channels"}) {
            expect(noBound(find(doc.whole, key))) << key << "states no domain before a read";
        }
        expect(fatal(!doc.channel.empty()));
        for (const char* key : {"frequency", "bandwidth"}) {
            expect(noBound(find(doc.channel.front().settings, key))) << key << "states no domain before a read";
        }
        expect(src.check(gr::property_map{{"channels", std::vector<gr::Size_t>{5U}}}).has_value()) << "channel 5, which an X440 has, is taken before a read";
        expect(src.check(gr::property_map{{"frequency", std::vector<double>{8.0e9}}}).has_value()) << "and so is 8 GHz, which the start tests against the unit";
    });

    cases("controls.uhd-a-subdev-batch-is-not-held-to-the-old-channel-count", [] {
        /*| frame: an X310 last read under a subdevice spec of one channel. */
        using Source = FloatSource;
        capture::uhd::DeviceTruth x310 = b210Truth();
        x310.model                     = "X310";
        Source src{};
        expect(fatal(src.check({}).has_value()));
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = x310, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 1UZ};
        }
        const gr::property_map two = channelDefaults(2UZ, {{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 100.0e6}}, {"gains", std::vector<double>{35.0, 35.0}}});
        expect(!src.check(two).has_value()) << "two channels under the spec read are refused";
        gr::property_map spec = two;
        spec.insert_or_assign("subdev", std::string("A:0 B:0"));
        expect(src.check(spec).has_value()) << "and taken in the batch that changes the spec, which the start tests";
    });

    cases("controls.uhd-a-value-inside-its-widest-domain-is-taken-or-refused", [] {
        using Source = FloatSource;
        capture::test::InsideTally tally;
        Source                     unread{};
        expect(fatal(unread.check({}).has_value()));
        capture::test::expectDeclares<Source::Settings, Source::Status>(unread.radioDescription(), "an unread USRP source");
        capture::test::expectWidestIsChecked(unread, unread.radioDescription(), "an unread USRP source", tally);
        expect(unread.check(gr::property_map{{"frequency", std::vector<double>{7.2e9 + 1.0}}}).has_value()) << "a frequency no figure bounds is taken before a read";
        expect(unread.check(gr::property_map{{"channels", std::vector<gr::Size_t>{7U}}}).has_value()) << "and so is a channel";
        expect(!unread.check(gr::property_map{{"frequency", std::vector<double>{std::numeric_limits<double>::quiet_NaN()}}}).has_value()) << "a frequency that is no number is refused";
        expect(!unread.check(gr::property_map{{"time_tag_interval", 1.0e6 + 1.0}}).has_value()) << "and a tag interval past eleven days";

        // Running on the stand-in N210, and on a B210 streaming both channels.
        TruthStandIn              device;
        capture::uhd::DeviceTruth n210;
        capture::uhd::readTruthInto(device, n210, capture::uhd::Direction::Receive);
        // The stand-in N210 lists its two locks and its WBX the LO lock, and a B210 with no GPSDO
        // its reference lock, temp, rssi and the LO lock: each text leaves every other sensor out.
        for (const auto& [who, domain, channels, lacks] :
            {std::tuple{"a running N210 source", Source::ProbedDomain{.probed = true, .truth = n210, .coverage = {{48.75e6, 2201.25e6}}, .rateHz = 2.0e6, .channels = 1UZ}, std::vector<gr::Size_t>{0U}, gpsdoKeysAnd({"rssi", "temp"})},
                std::tuple{"a running two-channel B210 source", Source::ProbedDomain{.probed = true, .truth = b210Truth(), .coverage = {{50.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 2UZ}, std::vector<gr::Size_t>{0U, 1U},
                    gpsdoKeysAnd({"mimo_locked"})}}) {
            Source src{};
            expect(fatal(src.set(channelDefaults(channels.size(), {{"channels", channels}, {"frequency", std::vector<double>(channels.size(), 100.0e6)}, {"gains", std::vector<double>(channels.size(), 35.0)}})).has_value()));
            {
                std::lock_guard lock(src._probedMutex);
                src._probed = domain;
            }
            src.publishRadio(); // as start() does after the read
            src._deviceUp.store(true);
            capture::test::expectDeclares<Source::Settings, Source::Status>(src.radioDescription(), who, lacks);
            capture::test::expectWidestIsChecked(src, src.radioDescription(), who, tally);
            src._deviceUp.store(false);
            // Stopped, the unit given up: the text of the unit read stays, and the check and the
            // hook keep its domains, stopped-only settings included. Tried on one channel, since
            // a list of channels alone beside two-entry lists is refused for them.
            expect(fatal(src.set(channelDefaults(1UZ, {{"channels", std::vector<gr::Size_t>{0U}}, {"frequency", std::vector<double>{100.0e6}}, {"gains", std::vector<double>{35.0}}})).has_value()));
            expect(capture::description::render(src.radioDescription()) == capture::description::render(Source::descriptionFor(domain))) << "the stopped" << who << "states the unit read";
            capture::test::expectWidestIsChecked(src, src.radioDescription(), std::string("stopped after ") + who, tally);
        }
        tally.expectEachTaken("a USRP source");
    });

    cases("controls.uhd-the-lo-offset-default-is-the-offset-in-force", [] {
        constexpr double            kRate = 2.0e6;
        capture::uhd::DeviceTruth   t;
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = kRate, .centerFreq = 0.0};
        const auto defaultAt = [&t, &ctx](double offsetHz) {
            for (const auto& c : FloatSource::describeControls(t, ctx, 0.0, std::nullopt, {}, 1UZ, offsetHz)) {
                if (c.id == "LO_OFFSET") {
                    return std::optional<double>{c.defValue};
                }
            }
            return std::optional<double>{};
        };
        expect(defaultAt(0.0) == std::optional<double>{0.0}) << "no offset defaults to zero";
        expect(defaultAt(kRate / 4.0) == std::optional<double>{kRate / 4.0}) << "an offset in force is the default, in hertz";
        expect(defaultAt(-kRate) == std::optional<double>{-kRate / 2.0}) << "inside the descriptor's own bound";

        // A running block publishes the offset a tune took.
        FloatSource source{};
        source._rateActualHz = kRate;
        source._loOffsetHz   = std::vector<double>{kRate / 4.0};
        source.publishSurfaceLocked();
        double shown = 0.0;
        for (const auto& c : source.controlSurface()) {
            if (c.id == "LO_OFFSET") {
                shown = c.defValue;
            }
        }
        expect(shown == kRate / 4.0) << "and its surface defaults LO_OFFSET to it";
    });

    cases("controls.uhd-an-offset-past-the-frontend-is-refused", [] {
        /*| frame: an overall coverage that reaches 16 MHz past the frontend's own at each end,
                as a B205mini's does on a wide filter.
        */
        using capture::uhd::tuneFrequencyFor;
        const std::vector<std::pair<double, double>> overall{{34.0e6, 6016.0e6}};
        const std::vector<std::pair<double, double>> frontend{{50.0e6, 6000.0e6}};
        constexpr double                             kOffset = 1.0e6;
        const double                                 center  = frontend.front().second - kOffset / 2.0;

        expect(!tuneFrequencyFor(center, 0.0, overall, kOffset, frontend).has_value()) << "a frontend past its own top is refused";
        expect(tuneFrequencyFor(center, 0.0, overall, -kOffset, frontend) == std::optional<double>{center}) << "the same center with the frontend below it tunes";
        expect(tuneFrequencyFor(center, 0.0, overall, kOffset) == std::optional<double>{center}) << "and with no frontend coverage stated the overall one decides";
        expect(tuneFrequencyFor(frontend.front().second + kOffset, 0.0, overall, 0.0, frontend).has_value()) << "a center with no offset is UHD's to place";

        // The source tests its tunes against the frontend coverage its record states. Its
        // marks say the tuner took that center and that offset, which UHD reports for a
        // frontend it held at its end.
        FloatSource src{};
        src._freqRanges               = overall;
        src._openTruth.frontendRanges = frontend;
        src._rateActualHz             = 2.0 * kOffset;
        src._freqWrittenHz            = center;
        src._loOffsetWrittenHz        = std::vector<double>{kOffset};
        std::lock_guard lock(src._ctrlMutex);
        expect(src.tuneWithOffsetLocked(std::vector<double>{center}, 0.0, std::vector<double>{kOffset}) == FloatSource::TuneOutcome::Refused) << "the source refuses the offset";
        expect(src._loOffsetHz.empty()) << "and keeps the offset in force";
    });

    cases("controls.uhd-the-filter-widens-by-the-lo-offset", [] {
        using capture::uhd::offsetBandwidthFor;
        constexpr double kRate = 2.0e6, kMin = 0.2e6, kMax = 56.0e6;
        expect(offsetBandwidthFor(kRate, 0.0, kMin, kMax) == capture::uhd::bandwidthFor(kRate, kMin, kMax)) << "no offset asks for the rate";
        expect(offsetBandwidthFor(kRate, kRate / 2.0, kMin, kMax) == 2.0 * kRate) << "an offset of half the rate asks for twice the rate";
        expect(offsetBandwidthFor(kRate, -kRate / 2.0, kMin, kMax) == 2.0 * kRate) << "on either side";
        expect(offsetBandwidthFor(kMax, kMax / 2.0, kMin, kMax) == kMax) << "inside the range the device states";
    });

    cases("controls.uhd-a-bounded-gain-is-written-back", [] {
        // A B205mini's receive and transmit ranges, with no handle behind either block: the
        // bound reads the range the device stated and nothing else.
        expect(capture::uhd::boundedGainDb(96.0, 0.0, 76.0) == 76.0) << "the source's gain is held at its ceiling";
        expect(capture::uhd::boundedGainDb(40.0, 0.0, 76.0) == 40.0) << "and a gain inside the range is left as asked";

        capture::uhd::Sink sink{};
        sink._openTruth.gainMinDb = 0.0;
        sink._openTruth.gainMaxDb = 89.75;
        std::lock_guard lock(sink._ctrlMutex);
        expect(sink.applyGainLocked({100.0}).empty());
        expect(sink._gainsWritten.first == std::optional<double>{89.75}) << "the sink holds the ceiling, which the hook assigns";
        expect(sink.applyGainLocked({std::numeric_limits<double>::quiet_NaN()}).empty());
        expect(sink._gainsWritten.first == std::optional<double>{0.0}) << "and a gain that is not a number holds the floor";
    });
    cases("controls.uhd-the-stated-coverage-is-the-coverage-in-force", [] {
        // What a B205mini states at the open against what it states at 2 MS/s on a 2 MHz filter,
        // where UHD clips a request below 49 MHz to 49 MHz.
        const std::vector<std::pair<double, double>> atOpen{{42.0e6, 6008.0e6}};
        const std::vector<std::pair<double, double>> inForce{{49.0e6, 6001.0e6}};
        FloatSource source{};
        source._openTruth.freqRanges = atOpen;
        source._freqRanges           = inForce;
        expect(source.deviceTruth().freqRanges == inForce) << "the source states the coverage a tune is tested against";
        capture::uhd::Sink sink{};
        sink._openTruth.freqRanges = atOpen;
        sink._freqRanges           = inForce;
        sink._deviceUp.store(true);
        expect(sink.deviceTruth().freqRanges == inForce) << "and so does the sink";
        sink._deviceUp.store(false);
    });

    cases("controls.uhd-the-probe-reads-the-surface-the-block-runs-on", [] {
        /*| frame: the stand-in's settable filter states its coverage as UHD does, the tuner's
                50 MHz floor widened by half the filter. */
        struct ProbeStandIn : TruthStandIn {
            double              rateHz = 0.0;
            double              bwHz   = 56.0e6;
            void                set_rx_rate(double r, std::size_t) { rateHz = r; }
            double              get_rx_rate(std::size_t) const { return rateHz; }
            void                set_rx_bandwidth(double b, std::size_t) { bwHz = b; }
            double              get_rx_bandwidth(std::size_t) const { return bwHz; }
            void                set_tx_rate(double r, std::size_t c) { set_rx_rate(r, c); }
            double              get_tx_rate(std::size_t c) const { return get_rx_rate(c); }
            void                set_tx_bandwidth(double b, std::size_t c) { set_rx_bandwidth(b, c); }
            ::uhd::freq_range_t get_rx_freq_range(std::size_t) const { return ::uhd::freq_range_t(50.0e6 - bwHz / 2.0, 6000.0e6 + bwHz / 2.0, 0.0); }
        };
        ProbeStandIn               device;
        capture::uhd::DeviceTruth truth;
        capture::uhd::readSurfaceAtRate(device, 2.0e6, truth, capture::uhd::Direction::Receive, "", "case");
        expect(device.bwHz == 2.0e6) << "the probe writes the filter the rate applier derives from the rate";
        expect(truth.bwCurHz == 2.0e6) << "before the surface is read";
        expect(!truth.freqRanges.empty() && truth.freqRanges.front().first == 49.0e6) << "so the coverage offered is the one a tune at that rate reaches";

        // The stand-in divides a fixed 100 MHz clock, as an N210 does.
        ProbeStandIn n210;
        capture::uhd::readSurfaceAtRate(n210, 8.0e6, truth, capture::uhd::Direction::Receive, "", "case");
        expect(std::abs(n210.rateHz - 100.0e6 / 12.0) < 1.0) << "8 MS/s is written as the block writes it, decimation 12, rather than as UHD would reach it";
    });

    cases("controls.uhd-a-settings-pass-never-waits-on-a-tune", [] {
        /*| frame: the block reads as streaming and holds no device, and a controls subscriber is
                registered on the block's own list: a Subscribe to a block that has not started
                answers from a probe, which opens the unit the device string names, any attached
                USRP for an empty one. A rate write then moves the surface, since the
                LO offset is bounded by the rate. The block's control thread runs a stand-in
                tune, which holds the control mutex until the case lets it go, as a retune holds
                that mutex across the device's tune. A settings pass carrying a frequency runs on
                a thread of the case's own, which stands for the consumer thread, and the case
                waits at most a second for it. No device is opened.
        */
        using Source = FloatSource;
        Source src{};
        src._control.start("uhdctl", "case");
        markUp(src);
        {
            std::lock_guard lock(src._controlProperties.mutex);
            src._controlProperties.controlsClients.insert("watch");
        }
        const auto offersOffset = [](const std::vector<capture::ControlDesc>& surface) { return std::ranges::any_of(surface, [](const capture::ControlDesc& c) { return c.id == "LO_OFFSET"; }); };
        expect(!offersOffset(src._controlProperties.lastSurface)) << "a block with no rate in force states no LO offset";
        {
            std::lock_guard lock(src._ctrlMutex);
            src.applyRateWith([](double hz) { return capture::uhd::RateWrite{.landed = true, .heldHz = hz}; });
        }

        std::promise<void>       tuning;
        std::promise<void>       letGo;
        std::shared_future<void> release = letGo.get_future().share();
        src._control.post(99, [&src, &tuning, release] {
            std::lock_guard lock(src._ctrlMutex);
            tuning.set_value();
            std::ignore = release.wait_for(std::chrono::seconds(5));
        });
        expect(fatal(tuning.get_future().wait_for(std::chrono::seconds(2)) == std::future_status::ready)) << "the stand-in tune holds the control mutex";

        std::promise<void> passed;
        std::future<void>  pass = passed.get_future();
        std::thread        consumer([&src, &passed] {
            std::ignore = src.set(gr::property_map{{"frequency", std::vector<double>{433.0e6}}});
            passed.set_value();
        });
        const bool returnedWhileHeld = pass.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
        letGo.set_value();
        consumer.join();
        src._control.settle();
        expect(returnedWhileHeld) << "the settings pass returns while a tune holds the control mutex";
        std::lock_guard lock(src._controlProperties.mutex);
        expect(offersOffset(src._controlProperties.lastSurface)) << "and it sent the subscriber the surface the rate write moved";
        src._deviceUp.store(false, std::memory_order_release);
    });

    cases("controls.uhd-states-its-rate-and-frequency-from-the-truth", [] {
        using capture::uhd::DeviceTruth;
        using capture::uhd::Sink;
        using Source = FloatSource;
        const capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 915.0e6};

        // A programmable clock over one continuous span on a USB 3 link, as a B2xx states it.
        DeviceTruth b2xx;
        b2xx.mclkMinHz      = 220.0e3;
        b2xx.mclkMaxHz      = 61.44e6;
        b2xx.mclkContinuous = true;
        b2xx.mclkHz         = 16.0e6;
        b2xx.linkBytesPerS  = 500.0e6;
        b2xx.freqRanges     = {{70.0e6, 6000.0e6}};
        const std::pair<double, double> clockSpan{220.0e3 / 256.0, 61.44e6};
        capture::test::expectRateAndFrequency(Source::describeControls(b2xx, ctx), capture::uhd::sampleRatesFor(b2xx), clockSpan, b2xx.freqRanges, "a programmable clock");

        // A radio stating its frontend's own range apart from the widened coverage states the frontend's.
        DeviceTruth frontend    = b2xx;
        frontend.freqRanges     = {{49.0e6, 6001.0e6}};
        frontend.frontendRanges = {{50.0e6, 6000.0e6}};
        capture::test::expectRateAndFrequency(Source::describeControls(frontend, ctx), capture::uhd::sampleRatesFor(frontend), clockSpan, frontend.frontendRanges, "the frontend's own range");

        // The same radio on a USB 2 link: the link ceiling in the wire format named ends the span.
        DeviceTruth usb2   = b2xx;
        usb2.linkBytesPerS = 53.248e6;
        capture::test::expectRateAndFrequency(Source::describeControls(usb2, ctx), capture::uhd::sampleRatesFor(usb2, "sc16"), std::pair{clockSpan.first, 13.312e6}, usb2.freqRanges, "sc16 over USB 2");
        capture::test::expectRateAndFrequency(Source::describeControls(usb2, ctx, 0.0, std::nullopt, "sc8"), capture::uhd::sampleRatesFor(usb2, "sc8"), std::pair{clockSpan.first, 26.624e6}, usb2.freqRanges, "sc8 over USB 2");

        // A clock a write pinned is a fixed clock: the list of that clock's rates and no span.
        capture::test::expectRateAndFrequency(Source::describeControls(b2xx, ctx, 0.0, 30.72e6), capture::uhd::sampleRatesFor(capture::uhd::ladderTruthFor(b2xx, 30.72e6)), std::nullopt, b2xx.freqRanges, "a pinned clock");

        // A fixed clock stating its own ladder, with a coverage of two spans.
        DeviceTruth fixed;
        fixed.mclkMinHz     = 100.0e6;
        fixed.mclkMaxHz     = 100.0e6;
        fixed.mclkHz        = 100.0e6;
        fixed.linkBytesPerS = 125.0e6;
        for (int n = 4; n <= 512; n += 2) {
            fixed.rates.emplace_back(100.0e6 / n, 100.0e6 / n);
        }
        fixed.freqRanges = {{2300.0e6, 2900.0e6}, {50.0e6, 2200.0e6}};
        capture::test::expectRateAndFrequency(Source::describeControls(fixed, ctx), capture::uhd::sampleRatesFor(fixed), std::nullopt, fixed.freqRanges, "a fixed clock");
        capture::test::expectRateAndFrequency(Sink::describeControls(fixed, ctx), capture::uhd::sampleRatesFor(fixed), std::nullopt, fixed.freqRanges, "a transmit block on a fixed clock");

        // A truth stating no coverage states the rate picks and no frequency.
        const auto bare = Source::describeControls(DeviceTruth{}, ctx);
        expect(capture::test::descriptorOf(bare, capture::kSampleRateControl).has_value()) << "the picks for a caller holding no probe";
        expect(!capture::test::descriptorOf(bare, capture::kFrequencyControl).has_value()) << "and no frequency range the device has not stated";
    });

    cases("controls.uhd-states-its-filter-and-its-gain-mode", [] {
        using capture::uhd::DeviceTruth;
        using Source = FloatSource;
        capture::TruthContext ctx{.deviceParams = {}, .sampleRate = 2.0e6, .centerFreq = 100.0e6};

        // A frontend whose property tree carries the loop's enable, as a B2xx's does.
        DeviceTruth withLoop;
        withLoop.hasAgc = true;
        for (const bool on : {false, true}) {
            ctx.gainMode    = on;
            const auto mode = capture::test::descriptorOf(Source::describeControls(withLoop, ctx), capture::kGainModeControl);
            expect(mode.has_value() && mode->kind == 2 && !mode->isGain) << "a frontend with an AGC states GAIN_MODE, a toggle and not a gain";
            expect(mode.has_value() && mode->defValue == (on ? 1.0 : 0.0)) << "at the mode the context holds";
        }
        expect(!capture::test::descriptorOf(Source::describeControls(DeviceTruth{}, ctx), capture::kGainModeControl).has_value()) << "a frontend without one states none";
        expect(!capture::test::descriptorOf(capture::uhd::Sink::describeControls(withLoop, ctx), capture::kGainModeControl).has_value()) << "and a transmit block states none";

        // An unstarted source states the mode it holds staged.
        gr::BlockWrapper<Source> model;
        model.init(std::make_shared<gr::Sequence>());
        auto& src = model.blockRef();
        expect(!capture::detail::stagedContext(src).gainMode) << "the setting's default is off";
        expect(src.set(gr::property_map{{"gain_mode", std::vector<bool>{true}}}).has_value());
        expect(capture::detail::stagedContext(src).gainMode) << "a mode set for the next start reaches the context the probe is given";

        // A source's settings hook moves the default its surface states.
        Source running{};
        running._openTruth = withLoop;
        running.publishSurfaceLocked();
        expect(fatal(running.set(gr::property_map{{"gain_mode", std::vector<bool>{true}}}).has_value()));
        const auto held = capture::test::descriptorOf(running.controlSurface(), capture::kGainModeControl);
        expect(held.has_value() && held->defValue == 1.0) << "the hook's mode is the one the block's surface states";
    });

    cases("controls.uhd-states-its-readings-as-status", [] {
        // A source with no device: each reading goes out by publish() and reads back by get().
        FloatSource src{};
        std::ignore = src.check({});
        src._bwCurHz = 40.0e6;
        src._overflows.store(3U);
        src._seqErrors.store(2U);
        src._dropped.store(1068U);
        src.publishReadings();
        expect(heldAs<double>(src, "current_bandwidth") == std::optional<double>{40.0e6}) << "the filter the device settled on, in hertz, under current_bandwidth";
        expect(!src.get("analog_bandwidth").has_value()) << "and under no other name";
        expect(heldAs<std::uint64_t>(src, "overflows") == std::optional<std::uint64_t>{3U}) << "the overflow reports";
        expect(heldAs<std::uint64_t>(src, "sequence_errors") == std::optional<std::uint64_t>{2U}) << "the packets the link lost";
        capture::test::expectLossStatus(src, 1068U, 0U, "a USRP");
        src.streamStateIs(capture::stream_state::kStreaming);
        expect(heldAs<std::string>(src, capture::kStreamStateSensor) == std::optional<std::string>{std::string(capture::stream_state::kStreaming)}) << "the stream state";
        src._channels = {0UZ, 1UZ};
        src._rssiStated.store(true); // as a start leaves both on a frontend that lists rssi and its lock
        src._loLockStated.store(true);
        src.publishSensors(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "locked", .good = true, .brief = true},
            {.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true}, {.id = "lo_locked#1", .label = "LO lock", .value = "unlocked", .good = false, .brief = true},
            {.id = "clock_source", .label = "Clock source", .value = "internal", .good = true, .brief = false}});
        expect(heldAs<std::string>(src, "ref_locked") == std::optional<std::string>{"unread"}) << "a reading with no state is unread";
        const auto temp = heldAs<double>(src, "temp");
        expect(temp.has_value() && std::isnan(*temp) && heldAs<std::string>(src, "gpsdo") == std::optional<std::string>{"unread"}) << "and a sensor no sweep read NaN or unread";
        src.publishSensors(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "locked", .good = true, .brief = true, .state = true},
            {.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true}, {.id = "lo_locked#1", .label = "LO lock", .value = "unlocked", .good = false, .brief = true, .state = false},
            {.id = "rssi#1", .label = "RSSI", .value = "-40.25 dB", .number = -40.25, .unit = "dB"},
            {.id = "temp", .label = "Temperature", .value = "41.5 C", .number = 41.5, .unit = "C"},
            {.id = "time_last_pps", .label = "Device time at last PPS", .value = "12.500000 s", .number = 12.5, .unit = "s"},
            {.id = "gps_time", .label = "GPS time", .value = "1790000000", .number = 1790000000.0},
            {.id = "gps_gpgga", .label = "GPGGA", .value = "$GPGGA,,,,,,0,,,,,,,,*66"},
            {.id = "fan", .label = "Fan", .value = "3000 rpm", .number = 3000.0, .unit = "rpm"},
            {.id = "clock_source", .label = "Clock source", .value = "internal", .good = true, .brief = false}});
        expect(heldAs<std::string>(src, "ref_locked") == std::optional<std::string>{"locked"}) << "a lock of the unit a word under its own key";
        expect(heldAs<std::vector<std::string>>(src, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{"locked", "unlocked"}}) << "and a channel's a list of words in channel order";
        const auto rssi = heldAs<std::vector<double>>(src, "rssi");
        expect(rssi.has_value() && rssi->size() == 2UZ && std::isnan(rssi->front()) && rssi->back() == -40.25) << "a channel number a list of numbers, NaN where a channel states none";
        expect(heldAs<double>(src, "temp") == std::optional<double>{41.5} && heldAs<double>(src, "time_last_pps") == std::optional<double>{12.5}) << "a quantity a number, as the device states it";
        expect(heldAs<double>(src, "gps_time") == std::optional<double>{1790000000.0}) << "a count of seconds a number";
        expect(heldAs<std::string>(src, "gps_gpgga") == std::optional<std::string>{"$GPGGA,,,,,,0,,,,,,,,*66"}) << "a sentence the device gives its text";
        const auto board = heldAs<gr::property_map>(src, "board_sensors");
        expect(board.has_value() && board->contains("fan")) << "a sensor named at run time in the board map";
        if (board.has_value() && board->contains("fan")) {
            const auto* fan = board->at("fan").get_if<gr::property_map>();
            expect(fan != nullptr && fan->contains("value") && fan->at("value").value_or(0.0) == 3000.0 && fan->at("unit").value_or(std::string{}) == "rpm") << "its number a number, its unit beside it";
        }
        expect(heldAs<std::string>(src, "clock_source") == std::optional<std::string>{std::string{}}) << "a reading no sensor states leaves the setting of its name alone";
        src._channels = {0UZ};
        expect(!src.set(gr::property_map{{"overflows", std::uint64_t{5}}}).has_value()) << "a host reads a count and never sets it";
    });

    cases("controls.uhd-a-start-clears-the-readings-of-the-stream-before", [] {
        // A source that ran two channels on a unit with rssi and a fan, then the publish a
        // start makes on one channel, ahead of the first sweep.
        FloatSource src{};
        std::ignore   = src.check({}); // the setup, which a Status value waits for
        src._channels = {0UZ, 1UZ};
        src._rssiStated.store(true); // as a start leaves both on a frontend that lists rssi and its lock
        src._loLockStated.store(true);
        src.publishSensors(std::vector<capture::SensorReading>{{.id = "rssi", .label = "RSSI", .value = "-40.25 dB", .number = -40.25, .unit = "dB"},
            {.id = "rssi#1", .label = "RSSI", .value = "-41 dB", .number = -41.0, .unit = "dB"}, {.id = "fan", .label = "Fan", .value = "3000 rpm", .number = 3000.0, .unit = "rpm"}});
        const auto before = heldAs<std::vector<double>>(src, "rssi");
        const auto fan    = heldAs<gr::property_map>(src, "board_sensors");
        expect(fatal(before.has_value() && before->size() == 2UZ && before->back() == -41.0 && fan.has_value() && fan->contains("fan"))) << "the stream before left a list of two and a board map";
        src._channels = {0UZ};
        src.publishSensors({});
        const auto rssi  = heldAs<std::vector<double>>(src, "rssi");
        const auto board = heldAs<gr::property_map>(src, "board_sensors");
        expect(rssi.has_value() && rssi->size() == 1UZ && std::isnan(rssi->front())) << "rssi is one NaN per running channel, not the list of the stream before";
        expect(board.has_value() && board->empty()) << "and the board map is empty, not the map of the unit before";

        // A transmit channel states no rssi, and the sink holds no such reading.
        gr::property_map published;
        capture::uhd::publishSensorReadings({}, std::vector<std::size_t>{0UZ}, capture::uhd::Direction::Transmit, {.loLocked = true}, [&published](std::string_view key, gr::pmt::Value value) { published.insert_or_assign(std::pmr::string(key), std::move(value)); });
        expect(!published.contains("rssi") && published.contains("lo_locked")) << "the sink's publish carries the lock alone";
        expect(published.contains("board_sensors") && published.at("board_sensors") == gr::pmt::Value(gr::property_map{})) << "and an empty board map";
    });

    cases("controls.uhd-a-stop-waits-for-a-start-behind-its-open", [] {
        /*| frame: no device is opened and no start runs: the open is UHD's own, so no start of
                this binary passes it. The case holds _startMutex as a start does from behind
                the open on, on a block that reads starting, and reads the word 50 ms after a
                stop on a second thread raised its flag.
            trap: the 50 ms bound what the case can tell, never whether it passes. A stop that
                does not wait writes stopped within them.
        */
        using namespace std::chrono;
        FloatSource src{};
        std::ignore = src.check({}); // the setup, which a Status value waits for
        std::ignore = src.changeStateTo(gr::lifecycle::State::INITIALISED);
        src.streamStateIs(capture::stream_state::kStarting);
        expect(!capture::stopArrivedInStart(src._stopping, src.state())) << "a block no stop reached lets its start go on";
        std::unique_lock held(src._startMutex);
        std::thread      stopper([&src] { src.stop(); });
        const auto       deadline = steady_clock::now() + seconds(5);
        while (!src._stopping.load() && steady_clock::now() < deadline) {
            std::this_thread::sleep_for(milliseconds(1));
        }
        expect(src._stopping.load()) << "the stop raises its flag first, which ends the start's reference wait";
        std::this_thread::sleep_for(milliseconds(50));
        expect(src.get<std::string>(capture::kStreamStateSensor) == std::string(capture::stream_state::kStarting)) << "and writes no word while a start holds the mutex";
        held.unlock();
        stopper.join();
        expect(src.get<std::string>(capture::kStreamStateSensor) == std::string(capture::stream_state::kStopped)) << "the last word is the stop's";
        expect(capture::stopArrivedInStart(src._stopping, src.state())) << "and a start that tests behind the stop finds it";
        src.endStartForAStop();
        expect(src._usrp == nullptr && src.get<std::string>(capture::kStreamStateSensor) == std::string(capture::stream_state::kStopped)) << "which it ends with the handle released and stopped stated";
    });

    cases("controls.uhd-a-stop-reads-not-stated", [] {
        /*| frame: no device is opened. The source states the readings of a two-channel stream
                through its own publishing members, then stop() runs on a block that holds no
                unit, as it does behind a failed start, and runs again. A PublishOrder takes
                the key of each publish across the first stop; overflows stands for the counts,
                which one call publishes.
        */
        FloatSource src{};
        std::ignore = src.check({}); // the setup, which a Status value waits for
        const auto isNan = [](const std::optional<double>& held) { return held.has_value() && std::isnan(*held); };
        src._channels             = {0UZ, 1UZ};
        src._rssiStated.store(true); // as a start leaves both on a frontend that lists rssi and its lock
        src._loLockStated.store(true);
        src._openTruth.serial     = "30F1234";
        src._openTruth.deviceKind = "B-Series Device";
        src._maxRecvSamples       = 2040UZ;
        src._rateActualHz         = 61.44e6;
        src._bwCurHz              = 40.0e6;
        src._overflows.store(3U);
        src._dropped.store(1068U);
        src.publishUnit();
        src.publishReadings();
        src.publishSensors(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "locked", .good = true, .brief = true, .state = true},
            {.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true}, {.id = "lo_locked#1", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true},
            {.id = "rssi", .label = "RSSI", .value = "-40.25 dB", .number = -40.25, .unit = "dB"}, {.id = "rssi#1", .label = "RSSI", .value = "-41 dB", .number = -41.0, .unit = "dB"},
            {.id = "temp", .label = "Temperature", .value = "41.5 C", .number = 41.5, .unit = "C"}, {.id = "gps_gpgga", .label = "GPGGA", .value = "$GPGGA,,,,,,0,,,,,,,,*66"},
            {.id = "gpsdo", .label = "GPSDO", .value = "present", .good = true, .state = true}, {.id = "fan", .label = "Fan", .value = "3000 rpm", .number = 3000.0, .unit = "rpm"}});
        src.streamStateIs(capture::stream_state::kStreaming);
        const auto depthBefore = heldAs<double>(src, "transport_depth");
        const auto rssiBefore  = heldAs<std::vector<double>>(src, "rssi");
        const auto boardBefore = heldAs<gr::property_map>(src, "board_sensors");
        expect(fatal(heldAs<double>(src, "current_bandwidth") == std::optional<double>{40.0e6} && depthBefore.has_value() && *depthBefore > 0.0 && heldAs<double>(src, "socket_buffer") == std::optional<double>{0.0}))
            << "the stream stated its filter and its transport";
        expect(fatal(heldAs<std::string>(src, "ref_locked") == std::optional<std::string>{"locked"} && heldAs<std::string>(src, "gpsdo") == std::optional<std::string>{"present"} &&
                     heldAs<double>(src, "temp") == std::optional<double>{41.5} && rssiBefore.has_value() && rssiBefore->size() == 2UZ && rssiBefore->back() == -41.0 && boardBefore.has_value() && boardBefore->contains("fan")))
            << "and its sensors";

        {
            capture::test::PublishOrder order(src);
            src.stop();
            expect(order.aheadOfEach(capture::kStreamStateSensor, {"overflows", "current_bandwidth", "transport_depth", "socket_buffer", "ref_locked", "gpsdo", "lo_locked", "rssi", "temp", "gps_gpgga", "board_sensors"})) << "the stop writes the state word ahead of the counts and of each reading it puts back: " << order.keys();
        }
        expect(isNan(heldAs<double>(src, "current_bandwidth")) && isNan(heldAs<double>(src, "transport_depth")) && isNan(heldAs<double>(src, "socket_buffer"))) << "a stopped source states no filter and no transport";
        expect(src.analogBandwidthHz() == 40.0e6) << "while the accessor keeps the last width for a stopped radio's surface";
        expect(heldAs<std::string>(src, "ref_locked") == std::optional<std::string>{"unread"} && heldAs<std::string>(src, "gpsdo") == std::optional<std::string>{"unread"}) << "each word reads unread";
        expect(isNan(heldAs<double>(src, "temp")) && heldAs<std::string>(src, "gps_gpgga") == std::optional<std::string>{std::string{}}) << "a number NaN and a text empty";
        const auto locks = heldAs<std::vector<std::string>>(src, "lo_locked");
        const auto rssi  = heldAs<std::vector<double>>(src, "rssi");
        const auto board = heldAs<gr::property_map>(src, "board_sensors");
        expect(locks.has_value() && locks->empty()) << "the locks of the channels that ran are the empty list";
        expect(rssi.has_value() && rssi->empty()) << "and so is their rssi";
        expect(!src._rssiStated.load() && !src._loLockStated.load()) << "the block holds no unit whose frontend lists either";
        expect(board.has_value() && board->empty()) << "and the board map empty";
        capture::test::expectStreamStateAlone(src, capture::stream_state::kStopped, "a stopped USRP source");
        capture::test::expectLossStatus(src, 1068U, 0U, "a stopped USRP source");
        expect(heldAs<std::uint64_t>(src, "overflows") == std::optional<std::uint64_t>{3U}) << "the counts of the run that ended stay";
        expect(heldAs<std::string>(src, "serial") == std::optional<std::string>{"30F1234"}) << "and so do the unit's facts";

        src.publishSensors({}); // a publish with no reading, as one behind the stop would make
        expect(heldAs<std::vector<std::string>>(src, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{}} && heldAs<std::vector<double>>(src, "rssi") == std::optional<std::vector<double>>{std::vector<double>{}})
            << "a publish behind the stop keeps both lists empty";
        src.stop();
        expect(heldAs<std::vector<std::string>>(src, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{}} && heldAs<std::vector<double>>(src, "rssi") == std::optional<std::vector<double>>{std::vector<double>{}})
            << "a second stop reads the same two empty lists";
        expect(isNan(heldAs<double>(src, "current_bandwidth")) && isNan(heldAs<double>(src, "temp")) && heldAs<std::string>(src, "ref_locked") == std::optional<std::string>{"unread"}) << "and the same not-stated values";
    });

    cases("controls.uhd-a-block-never-started-reads-not-stated", [] {
        /*| frame: no device is opened and no start runs. The block reads what a host reads
                between its construction and its first start.
        */
        FloatSource blk{};
        std::ignore = blk.check({}); // the setup, which a Status value waits for
        for (const char* key : {"transport_depth", "socket_buffer", "current_bandwidth", "link_speed", "gps_time", "gps_servo_state", "gps_servo_health", "gps_servo_tracking", "gps_phase_offset", "time_last_pps", "temp"}) {
            const auto held = heldAs<double>(blk, key);
            expect(held.has_value() && std::isnan(*held)) << key << "reads NaN, as a stop leaves it, and no 0 a host would take for a stated value";
        }
        expect(heldAs<std::string>(blk, "ref_locked") == std::optional<std::string>{"unread"} && heldAs<std::string>(blk, "gpsdo") == std::optional<std::string>{"unread"}) << "each word reads unread";
        expect(heldAs<std::vector<std::string>>(blk, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{}} && heldAs<std::vector<double>>(blk, "rssi") == std::optional<std::vector<double>>{std::vector<double>{}})
            << "and the two lists of a channel are empty";
        capture::test::expectStreamStateAlone(blk, capture::stream_state::kStopped, "a USRP source never started");
        capture::test::expectLossStatus(blk, 0U, 0U, "a USRP source never started");
        expect(heldAs<std::uint64_t>(blk, "overflows") == std::optional<std::uint64_t>{0U} && heldAs<double>(blk, "edge_wait_time") == std::optional<double>{0.0} && heldAs<double>(blk, "edge_wait_longest") == std::optional<double>{0.0})
            << "a count or a time of the block's own run reads 0";
    });

    cases("controls.uhd-a-start-that-fails-at-its-open-reads-not-stated", [] {
        /*| frame: UHD's parser refuses the address before any device is asked for: the start
                ends inside its open, with no device opened. The case calls start() itself: no
                stop() follows, and the block reads what a host reads while an open waits. The
                block states each number first and reads streaming, as a run that no stop
                followed leaves it. The local type opens the block's publish() to the case and
                adds nothing else. A PublishOrder takes the key of each publish across the
                start.
        */
        struct StatedSource : FloatSource {
            using FloatSource::publish;
        };
        const auto threw = [](auto& started) {
            try {
                started.start();
            } catch (const capture::StartFailure&) {
                return true;
            }
            return false;
        };
        StatedSource blk{};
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
            expect(order.aheadOfEach(capture::kStreamStateSensor, {"current_bandwidth", "transport_depth", "socket_buffer", "ref_locked", "gpsdo", "lo_locked", "rssi", "temp", "gps_gpgga", "board_sensors"})) << "the start writes the state word ahead of each reading it puts back: " << order.keys();
        }
        expect(heldAs<std::string>(blk, capture::kStreamStateSensor) == std::optional<std::string>{std::string(capture::stream_state::kStarting)}) << "the stream state reads starting, as it does for the length of an open";
        for (const char* key : numbers) {
            const auto held = heldAs<double>(blk, key);
            expect(held.has_value() && std::isnan(*held)) << key << "reads NaN, and not the value stated ahead of the start";
        }
        expect(heldAs<std::string>(blk, "ref_locked") == std::optional<std::string>{"unread"} && heldAs<std::string>(blk, "gpsdo") == std::optional<std::string>{"unread"}) << "each word reads unread";
        expect(heldAs<std::vector<std::string>>(blk, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{}} && heldAs<std::vector<double>>(blk, "rssi") == std::optional<std::vector<double>>{std::vector<double>{}})
            << "and the two lists of a channel are empty: no unit was read";
    });

    cases("controls.uhd-a-start-that-throws-behind-a-dead-stream-reads-stopped", [] {
        /*| frame: no device is opened. The dead flag is set by its member, as the consumer
                thread leaves it behind a stream that died, and the channel list is one the
                start refuses ahead of its open, written to the Settings member past the check
                that refuses it at a set. The lifecycle runs the start and, behind its throw,
                stop(). The address is one UHD's parser refuses, should the list ever pass.
        */
        using gr::lifecycle::State;
        expect(fatal(capture::uhd::test::uhdRefusesAddress())) << "UHD's parser refuses the address, so no device is asked for";
        FloatSource blk{};
        std::ignore                   = blk.check({}); // the setup, which a Status value waits for
        blk.settings.device_parameter = capture::uhd::test::kUnparsedAddress;
        blk.settings.channels         = std::vector<gr::Size_t>{0U, 1U, 2U};
        std::ignore                   = blk.changeStateTo(State::INITIALISED);
        blk._streamDead.store(true);
        std::expected<void, gr::Error> started;
        std::ignore = stderrOf([&] { started = blk.changeStateTo(State::RUNNING); });
        expect(fatal(!started.has_value())) << "the start throws at its channel list";
        expect(blk.state() == State::ERROR) << "and the block is left in ERROR";
        capture::test::expectStreamStateAlone(blk, capture::stream_state::kStopped, "a USRP source whose start threw behind a run whose stream died");
    });

    cases("controls.uhd-a-frontend-without-rssi-states-and-reads-none", [] {
        /*| frame: no device is opened. A stand-in lists the sensors of a receive frontend the
                way a WBX and an AD936x do, read as an open reads it. A source that streamed two channels with rssi then
                holds the record of the stand-in N210 with a WBX, as a start leaves it, and
                states its readings through its own publishing members.
        */
        using Source = FloatSource;
        const auto listsRssi = [](TruthStandIn& device) {
            capture::uhd::DeviceTruth truth;
            capture::uhd::readTruthInto(device, truth, capture::uhd::Direction::Receive);
            return truth.listsChannelSensor("rssi");
        };
        TruthStandIn wbx; // lists its lock alone
        TruthStandIn ad936x;
        ad936x.rxSensors = {"temp", "rssi", "lo_locked"};
        TruthStandIn refusing;
        refusing.rxSensors = {"rssi"};
        refusing.refuse    = {"frontend_sensor_names"};
        expect(!listsRssi(wbx) && listsRssi(ad936x)) << "the frontend's own list says whether it states rssi";
        expect(!listsRssi(refusing)) << "and a list the device refuses states none";

        const auto sensorOf = [](const std::vector<capture::description::Sensor>& list, std::string_view key) -> const capture::description::Sensor* {
            const auto it = std::ranges::find(list, key, &capture::description::Sensor::key);
            return it == list.end() ? nullptr : &*it;
        };
        Source src{};
        expect(fatal(src.check({}).has_value())) << "the setup";
        const capture::description::Document unread = src.radioDescription();
        expect(fatal(unread.channel.size() == 2UZ)) << "the setup: two channel groups before a read";
        expect(sensorOf(unread.channel[0].sensors, "rssi") != nullptr && sensorOf(unread.channel[1].sensors, "rssi") != nullptr) << "before an open each channel lists rssi, which a unit may state";
        const auto fresh = heldAs<std::vector<double>>(src, "rssi");
        expect(fresh.has_value() && fresh->empty()) << "a block no start has run reads the empty list";
        const std::string& listText = sensorOf(unread.channel[0].sensors, "rssi")->details;
        expect(listText.ends_with(capture::description::kNotStatedEntry) && listText.ends_with(capture::description::kNotStatedList) && !listText.contains(capture::description::kNotStatedNumber)) << "and the details of rssi say so of a list:" << listText;
        const capture::description::Sensor* lock = sensorOf(unread.channel[0].sensors, "lo_locked");
        expect(fatal(lock != nullptr)) << "before an open each channel lists its lock";
        expect(lock->details.starts_with(capture::description::kNotStatedWord) && lock->details.ends_with("The list is empty until a start has read the unit and from a stop on.")) << "and the details of lo_locked say what unread means and when the list is empty:" << lock->details;

        src._channels = {0UZ, 1UZ};
        src._rssiStated.store(true);
        src._loLockStated.store(true);
        src.publishSensors(std::vector<capture::SensorReading>{{.id = "rssi", .label = "RSSI", .value = "-40.25 dB", .number = -40.25, .unit = "dB"},
            {.id = "rssi#1", .label = "RSSI", .value = "-41 dB", .number = -41.0, .unit = "dB"}});
        const auto before = heldAs<std::vector<double>>(src, "rssi");
        expect(fatal(before.has_value() && before->size() == 2UZ && before->back() == -41.0)) << "the stream before left a list of two";

        TruthStandIn              device;
        capture::uhd::DeviceTruth n210;
        capture::uhd::readTruthInto(device, n210, capture::uhd::Direction::Receive);
        // What start() does at its entry and once the open has read the unit, on one channel.
        src._channels = {0UZ};
        src.publishNotStated();
        src._rssiStated.store(n210.listsChannelSensor("rssi"));
        src._loLockStated.store(n210.listsChannelSensor("lo_locked"));
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = n210, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6, .channels = 1UZ};
        }
        src.publishSensors({});
        src.publishRadio();
        const auto atStart = heldAs<std::vector<double>>(src, "rssi");
        expect(atStart.has_value() && atStart->empty()) << "the start leaves the empty list: no value of the unit before and no NaN a channel";
        src.publishSensors(std::vector<capture::SensorReading>{{.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true}});
        const auto swept = heldAs<std::vector<double>>(src, "rssi");
        expect(swept.has_value() && swept->empty()) << "a sweep of the frontend's sensors publishes no rssi";
        expect(heldAs<std::vector<std::string>>(src, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{"locked"}}) << "beside the lock it does state";

        const capture::description::Document doc = src.radioDescription();
        expect(fatal(doc.channel.size() == 1UZ)) << "the setup: the unit's one channel";
        expect(sensorOf(doc.channel[0].sensors, "rssi") == nullptr && sensorOf(doc.channel[0].sensors, "lo_locked") != nullptr) << "the description of the unit lists the lock and no rssi";
        expect(!capture::test::descriptionOf(src).contains("rssi")) << "and the text the block serves names it nowhere";
        capture::test::expectDeclares<Source::Settings, Source::Status>(doc, "a source on a frontend without rssi", gpsdoKeysAnd({"rssi", "temp"}));

        src.stop();
        const auto stopped = heldAs<std::vector<double>>(src, "rssi");
        expect(stopped.has_value() && stopped->empty()) << "and a stop leaves the list empty";
        expect(sensorOf(src.radioDescription().channel[0].sensors, "rssi") == nullptr) << "while the text keeps the unit read";
    });

    cases("controls.uhd-a-b2xx-states-the-sensors-of-its-model", [] {
        /*| frame: no device is opened. The description of the receive side of the records of
                the five B2xx models, an X310 and a unit behind the frontend UHD names E3xx,
                each listing the sensors of a B210 with no GPSDO: what the model fixes and the
                unit's list cannot say.
        */
        using Source = FloatSource;
        const auto described = [](const capture::uhd::DeviceTruth& truth) { return Source::descriptionFor({.probed = true, .truth = truth, .coverage = {{70.0e6, 6.0e9}}, .rateHz = 2.0e6, .channels = 1UZ}); };
        const auto sensorOf  = [](const std::vector<capture::description::Sensor>& list, std::string_view key) -> const capture::description::Sensor* {
            const auto it = std::ranges::find(list, key, &capture::description::Sensor::key);
            return it == list.end() ? nullptr : &*it;
        };
        for (const std::string_view model : {"B200", "B210", "B200mini", "B205mini", "B206mini"}) {
            capture::uhd::DeviceTruth truth = b210Truth();
            truth.model                     = std::string(model);
            expect(capture::uhd::holdsOneFrontendPerDirection(truth)) << model << "holds one frontend for the direction";
            const capture::description::Document doc  = described(truth);
            const capture::description::Sensor*  rssi = sensorOf(doc.channel.front().sensors, "rssi");
            expect(fatal(rssi != nullptr)) << model << "lists rssi";
            expect(rssi->resolution == std::optional<double>{0.25} && rssi->unit == "dB") << model << "states rssi in steps of 0.25 dB";
            expect(rssi->details.contains("0.25 dB") && !rssi->details.contains("differs by frontend")) << model << "says so of its own transceiver:" << rssi->details;
            const capture::description::Sensor* temp = sensorOf(doc.sensors, "temp");
            expect(temp != nullptr && temp->details.contains("AD936x transceiver")) << model << "says whose temperature temp is";
            capture::test::expectDeclares<Source::Settings, Source::Status>(doc, model, gpsdoKeysAnd({"mimo_locked"}));
        }

        capture::uhd::DeviceTruth x310 = b210Truth();
        x310.model                     = "X310";
        x310.deviceKind                = "X-Series Device";
        const capture::description::Document wide = described(x310);
        expect(sensorOf(wide.channel.front().sensors, "rssi")->resolution == std::optional<double>{1.0}) << "the rssi of an X310's daughterboard keeps the family's step";
        expect(sensorOf(wide.sensors, "temp") != nullptr && !sensorOf(wide.sensors, "temp")->details.contains("AD936x")) << "and its temp names no transceiver";

        capture::uhd::DeviceTruth e31x = b210Truth();
        e31x.model                     = "ni-e31x-31A2B3C";
        e31x.frontend                  = "E3xx";
        const capture::description::Document embedded = described(e31x);
        expect(sensorOf(embedded.channel.front().sensors, "rssi")->resolution == std::optional<double>{0.25}) << "a unit UHD names after its host is known by its frontend's name, and states 0.25 dB";
        expect(sensorOf(embedded.sensors, "temp") != nullptr && !sensorOf(embedded.sensors, "temp")->details.contains("AD936x")) << "and its temp keeps the family's text";
    });

    cases("controls.uhd-an-unknown-model-keeps-the-familys-sensors", [] {
        /*| frame: no device is opened. The record of the stand-in N210, a model the block
                names nowhere, with a GPSDO the open found and behind a frontend that lists
                temp, rssi and its lock: a unit that lists every sensor a USRP may state,
                against the description before any open.
        */
        using Source = FloatSource;
        TruthStandIn device;
        device.mboardSensors.insert(device.mboardSensors.end(), kGpsdoSensors.begin(), kGpsdoSensors.end());
        device.rxSensors = {"temp", "rssi", "lo_locked"};
        capture::uhd::DeviceTruth n210;
        capture::uhd::readTruthInto(device, n210, capture::uhd::Direction::Receive);
        const capture::description::Document family = Source::descriptionFor({});
        const capture::description::Document doc    = Source::descriptionFor({.probed = true, .truth = n210, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6, .channels = 1UZ});
        const auto same = [](const std::vector<capture::description::Sensor>& a, const std::vector<capture::description::Sensor>& b) {
            return std::ranges::equal(a, b, [](const capture::description::Sensor& x, const capture::description::Sensor& y) {
                return x.key == y.key && x.description == y.description && x.details == y.details && x.unit == y.unit && x.type == y.type && x.choices == y.choices && x.resolution == y.resolution;
            });
        };
        expect(same(doc.sensors, family.sensors)) << "every sensor of the whole unit reads as before an open";
        expect(same(doc.channel.front().sensors, family.channel.front().sensors)) << "and so does each of a channel";
        const auto sensorOf = [](const std::vector<capture::description::Sensor>& list, std::string_view key) -> const capture::description::Sensor* {
            const auto it = std::ranges::find(list, key, &capture::description::Sensor::key);
            return it == list.end() ? nullptr : &*it;
        };
        const capture::description::Sensor* rssi = sensorOf(doc.channel.front().sensors, "rssi");
        expect(fatal(rssi != nullptr)) << "the frontend lists rssi";
        expect(rssi->resolution == std::optional<double>{1.0} && rssi->details.starts_with("The step differs by frontend")) << "at the family's step of 1 dB, with the family's sentence";
        expect(sensorOf(doc.sensors, "mimo_locked") != nullptr && sensorOf(doc.sensors, "gpsdo") != nullptr && sensorOf(doc.sensors, "temp") != nullptr) << "with the MIMO lock, the GPSDO and the temperature a USRP may state";
        for (const std::string_view key : {"gps_servo_state", "gps_servo_health"}) {
            const capture::description::Sensor* servo = sensorOf(doc.sensors, key);
            expect(fatal(servo != nullptr)) << key << "is listed";
            expect(servo->unit.empty() && servo->type == std::optional{capture::description::SensorType::number} && servo->resolution == std::optional<double>{1.0}) << key << "is a number of resolution 1 with no unit";
            expect(servo->details.contains("field of the servo record") && servo->details.contains(capture::description::kNotStatedNumber)) << key << "says which field of the record it is:" << servo->details;
        }
        for (const capture::description::Document& stated : {FloatSource::descriptionFor({}), capture::uhd::Sink::descriptionFor({})}) {
            const capture::description::Sensor* filter = sensorOf(stated.sensors, "current_bandwidth");
            expect(fatal(filter != nullptr)) << stated.title << "lists the filter reading";
            expect(filter->details == capture::description::kNotStatedNumber) << stated.title << "says what NaN means in it, and that a block never started reads it";
        }
        const std::string text = capture::description::render(doc);
        expect(!text.contains("unit: \"state\"") && !text.contains("unit: state") && !text.contains("unit: code") && !text.contains("unit: \"code\"")) << "and the text carries neither word as a unit";
    });

    cases("controls.uhd-a-unit-states-the-sensors-it-lists", [] {
        /*| frame: no device is opened. Stand-ins list the sensors of a motherboard and of a
                receive frontend, and the shared reader reads each as an open does. One source
                holds the record and the readings of a unit that lists every sensor, then the
                record of the stand-in N210 with a WBX, which lists no temperature, no GPSDO
                and no rssi, as a start leaves it, then that of a frontend with no sensor.
        */
        using Source = FloatSource;
        const auto readOf = [](auto& device) {
            capture::uhd::DeviceTruth truth;
            capture::uhd::readTruthInto(device, truth, capture::uhd::Direction::Receive);
            return truth;
        };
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
        // The source as its start() leaves it behind the read of a unit, on one channel.
        const auto opened = [](Source& src, const capture::uhd::DeviceTruth& truth) {
            src._channels = {0UZ};
            src.publishNotStated();
            src._rssiStated.store(truth.listsChannelSensor("rssi"));
            src._loLockStated.store(truth.listsChannelSensor("lo_locked"));
            {
                std::lock_guard lock(src._probedMutex);
                src._probed = {.probed = true, .truth = truth, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6, .channels = 1UZ};
            }
            src.publishSensors({});
            src.publishRadio();
        };
        const capture::description::Document family = Source::descriptionFor({});

        TruthStandIn every;
        every.mboardSensors.insert(every.mboardSensors.end(), kGpsdoSensors.begin(), kGpsdoSensors.end());
        every.rxSensors = {"temp", "rssi", "lo_locked"};
        const capture::uhd::DeviceTruth full = readOf(every);
        expect(full.mboardSensors == every.mboardSensors && full.frontendSensors == every.rxSensors) << "the record holds the two lists the unit states";
        Source src{};
        expect(fatal(src.check({}).has_value())) << "the setup";
        opened(src, full);
        capture::description::Document doc = src.radioDescription();
        expect(keysOf(doc.sensors) == keysOf(family.sensors) && keysOf(doc.channel.front().sensors) == keysOf(family.channel.front().sensors)) << "a unit that lists every sensor states the full list, the family's";
        expect(gps(keysOf(doc.sensors)) == 10) << "the ten readings of its GPSDO among them";
        src.publishSensors(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "locked", .good = true, .brief = true, .state = true},
            {.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true}, {.id = "rssi", .label = "RSSI", .value = "-40.25 dB", .number = -40.25, .unit = "dB"},
            {.id = "temp", .label = "Temperature", .value = "41.5 C", .number = 41.5, .unit = "C"}, {.id = "gps_time", .label = "GPS time", .value = "1790000000 s", .number = 1790000000.0, .unit = "s"},
            {.id = "gps_gpgga", .label = "GPGGA", .value = "$GPGGA,,,,,,0,,,,,,,,*66"}, {.id = "gpsdo", .label = "GPSDO", .value = "present", .good = true, .state = true}});
        expect(fatal(heldAs<double>(src, "temp") == std::optional<double>{41.5} && heldAs<double>(src, "gps_time") == std::optional<double>{1790000000.0} && heldAs<std::string>(src, "gpsdo") == std::optional<std::string>{"present"}))
            << "the setup: the first unit stated its temperature and its GPSDO";
        expect(fatal(heldAs<std::vector<std::string>>(src, "lo_locked") == std::optional<std::vector<std::string>>{std::vector<std::string>{"locked"}})) << "and its lock";

        TruthStandIn                    plain; // an N210 with no GPSDO found, behind a WBX
        const capture::uhd::DeviceTruth n210 = readOf(plain);
        opened(src, n210);
        doc                                = src.radioDescription();
        const std::vector<std::string> own = keysOf(doc.sensors);
        expect(!has(own, "temp")) << "a unit that lists no temperature sensor states none in its description";
        expect(gps(own) == 0) << "nor any reading of a GPSDO it does not carry";
        expect(has(own, "ref_locked") && has(own, "mimo_locked")) << "it states the two locks its motherboard lists";
        expect(has(own, "time_last_pps") && has(own, "board_sensors")) << "and the two readings no list names";
        expect(keysOf(doc.channel.front().sensors) == std::vector<std::string>{"lo_locked", "current_frequency", "current_lo_offset"}) << "its channel states the lock the frontend lists, beside the tune and the offset it holds";
        const std::string text = capture::test::descriptionOf(src);
        expect(!text.contains("temp:") && !text.contains("gps_") && !text.contains("rssi")) << "and the text the block serves names none of them";
        capture::test::expectDeclares<Source::Settings, Source::Status>(doc, "a source on a unit with no temperature sensor", gpsdoKeysAnd({"temp", "rssi"}));
        expect(isNan(heldAs<double>(src, "temp")) && isNan(heldAs<double>(src, "gps_time"))) << "the start leaves NaN under the key of a number the unit before stated";
        expect(heldAs<std::string>(src, "gpsdo") == std::optional<std::string>{"unread"} && heldAs<std::string>(src, "gps_gpgga") == std::optional<std::string>{std::string{}}) << "unread under a word's and the empty text under a sentence's";
        src.publishSensors(std::vector<capture::SensorReading>{{.id = "ref_locked", .label = "Reference lock", .value = "locked", .good = true, .brief = true, .state = true},
            {.id = "lo_locked", .label = "LO lock", .value = "locked", .good = true, .brief = true, .state = true}});
        expect(isNan(heldAs<double>(src, "temp")) && heldAs<std::string>(src, "ref_locked") == std::optional<std::string>{"locked"}) << "and a sweep of the sensors it lists leaves the temperature not stated";

        TruthStandIn bare; // a frontend that lists no sensor, as a BasicRX
        bare.rxSensors.clear();
        const capture::uhd::DeviceTruth basic = readOf(bare);
        opened(src, basic);
        expect(keysOf(src.radioDescription().channel.front().sensors) == std::vector<std::string>{"current_frequency", "current_lo_offset"}) << "a channel whose frontend lists no sensor states none of the unit's";
        const auto locks = heldAs<std::vector<std::string>>(src, "lo_locked");
        expect(locks.has_value() && locks->empty()) << "and the lock reads the empty list, no word of the unit before";

        TruthStandIn refusing;
        refusing.refuse = {"mboard_sensor_names"};
        const capture::uhd::DeviceTruth unlisted = readOf(refusing);
        expect(unlisted.mboardSensors.empty() && unlisted.frontendSensors.empty()) << "a unit that refuses a list has none, as the sweep reads none";
        const capture::description::Document silent = Source::descriptionFor({.probed = true, .truth = unlisted, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6, .channels = 1UZ});
        expect(!has(keysOf(silent.sensors), "ref_locked") && has(keysOf(silent.sensors), "time_last_pps") && has(keysOf(silent.sensors), "board_sensors")
                && keysOf(silent.channel.front().sensors) == std::vector<std::string>{"current_frequency", "current_lo_offset"})
            << "and its description states the two readings no list names";

        // A GPSDO the EEPROM names and the open did not find: gpsdo reads absent, and no sensor of it is listed.
        TreeStandIn                  named;
        ::uhd::usrp::mboard_eeprom_t eeprom;
        eeprom["gpsdo"] = "internal";
        named.device->tree->create<::uhd::usrp::mboard_eeprom_t>("/mboards/0/eeprom").set(eeprom);
        const capture::uhd::DeviceTruth missing = readOf(named);
        expect(missing.gpsdoNamed && !missing.listsGps()) << "the record holds the GPSDO the EEPROM names";
        const std::vector<std::string> undetected = keysOf(Source::descriptionFor({.probed = true, .truth = missing, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6, .channels = 1UZ}).sensors);
        expect(has(undetected, "gpsdo") && gps(undetected) == 1) << "a unit whose GPSDO the open did not find states gpsdo and none of its sensors";
        expect(!readOf(plain).gpsdoNamed) << "and a unit with no EEPROM node names none";
    });

    cases("controls.uhd-the-socket-buffer-is-nan-where-none-is-known", [] {
        using capture::uhd::recvDepthFor;
        expect(std::isnan(capture::uhd::TransportDepth{}.bufferReading()) && std::isnan(capture::uhd::TransportDepth{}.framesReading())) << "no stream, no figure";
        expect(std::isnan(recvDepthFor(216.0, 0.0, "B-Series Device", 4086UZ, 44.0e6, "sc16", true, 1UZ, true).bufferReading())) << "a joined unit's buffer is the first opener's";
        expect(std::isnan(recvDepthFor(0.0, 0.0, "X-Series Device", 1996UZ, 200.0e6, "sc16").bufferReading())) << "a network unit whose buffer the block does not know";
        expect(recvDepthFor(0.0, 4.0e6, "X-Series Device", 1996UZ, 200.0e6, "sc16").bufferReading() == 4.0e6) << "the buffer the caller's address states";
        expect(recvDepthFor(0.0, 0.0, "B-Series Device", 2040UZ, 61.44e6, "sc16").bufferReading() == 0.0) << "a USB unit has no socket buffer: 0, a stated value";
        expect(recvDepthFor(0.0, 0.0, "USRP2 / N-Series Device", 363UZ, 25.0e6, "sc16").bufferReading() == capture::uhd::uhdDefaultRecvBuffBytes("USRP2 / N-Series Device")) << "an N2xx the buffer UHD asks for";
    });

    cases("controls.uhd-the-check-refuses-what-the-unit-does-not-take", [] {
        // Before an open the check tests only what no unit takes; after one, the unit's domain.
        FloatSource src{};
        expect(!src.set(gr::property_map{{"frequency_correction", 2000.0}}).has_value()) << "a correction past 1000 ppm";
        expect(!src.set(gr::property_map{{"bandwidth", std::vector<double>{-1.0}}}).has_value()) << "a negative width";
        expect(!src.set(gr::property_map{{"channels", std::vector<gr::Size_t>{0U, 1U, 2U}}}).has_value()) << "three channels";
        expect(!src.set(gr::property_map{{"wire_format", std::string("sc12")}}).has_value()) << "a format the family does not name";
        expect(src.set(gr::property_map{{"gain_mode", std::vector<bool>{true}}, {"bandwidth", std::vector<double>{80.0e6}}, {"frequency", std::vector<double>{7.0e9}}}).has_value()) << "an unprobed block tests no unit's domain";
        capture::uhd::DeviceTruth n210;
        n210.hasAgc   = false;
        n210.bwMinHz  = 40.0e6;
        n210.bwMaxHz  = 40.0e6;
        n210.bwCurHz  = 40.0e6;
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = n210, .coverage = {{50.0e6, 2200.0e6}}, .rateHz = 2.0e6};
        }
        const auto refusedFor = [&src](gr::property_map map) { return !src.check(std::move(map)).has_value(); };
        expect(src.set(gr::property_map{{"gain_mode", std::vector<bool>{false}}}).has_value()) << "the values held from before the read stand beside a batch that leaves them";
        expect(refusedFor({{"gain_mode", std::vector<bool>{true}}, {"bandwidth", std::vector<double>{0.0}}, {"frequency", std::vector<double>{100.0e6}}})) << "an automatic gain mode on a frontend without one";
        expect(refusedFor({{"gain_mode", std::vector<bool>{false}}, {"bandwidth", std::vector<double>{20.0e6}}, {"frequency", std::vector<double>{100.0e6}}})) << "a width on a fixed filter";
        expect(refusedFor({{"gain_mode", std::vector<bool>{false}}, {"bandwidth", std::vector<double>{0.0}}, {"frequency", std::vector<double>{3.0e9}}})) << "a frequency outside the coverage";
        expect(!refusedFor({{"gain_mode", std::vector<bool>{false}}, {"bandwidth", std::vector<double>{0.0}}, {"frequency", std::vector<double>{100.0e6}}})) << "and what the unit takes passes";
    });

    cases("controls.uhd-a-per-channel-list-holds-one-entry-per-channel", [] {
        // The check holds every per-channel list to the channel list of the batch.
        FloatSource src{};
        expect(keyRefused(src.set(gr::property_map{{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 101.0e6}}, {"gains", std::vector<double>{10.0, 20.0}}}), "gain_mode"))
            << "two channels beside one automatic gain mode are refused";
        expect(fatal(src.set(channelDefaults(2UZ, {{"channels", std::vector<gr::Size_t>{0U, 1U}}, {"frequency", std::vector<double>{100.0e6, 101.0e6}}, {"gains", std::vector<double>{10.0, 20.0}}})).has_value()))
            << "two channels take two centers, two gains and two of each other list";
        expect(src.settings.frequency.value == std::vector<double>{100.0e6, 101.0e6} && src.settings.gains.value == std::vector<double>{10.0, 20.0}) << "and hold one entry each";
        expect(keyRefused(src.set(gr::property_map{{"frequency", std::vector<double>{100.0e6}}}), "frequency")) << "one center for two channels is refused";
        expect(keyRefused(src.set(gr::property_map{{"gains", std::vector<double>{10.0, 20.0, 30.0}}}), "gains")) << "and three gains";
        expect(keyRefused(src.set(gr::property_map{{"input", std::vector<std::string>{"RX2"}}}), "input")) << "and one connector";
        expect(src.set(gr::property_map{{"input", std::vector<std::string>{"RX2", "TX/RX"}}}).has_value()) << "a connector per channel passes";
        for (const char* key : {"lo_offset", "bandwidth"}) {
            expect(keyRefused(src.set(gr::property_map{{key, std::vector<double>{0.0}}}), key)) << "one" << key << "for two channels is refused";
            expect(src.set(gr::property_map{{key, std::vector<double>{0.0, 0.0}}}).has_value()) << "and one per channel passes";
        }
        for (const char* key : {"gain_mode", "dc_offset_correction", "iq_balance_correction"}) {
            expect(keyRefused(src.set(gr::property_map{{key, std::vector<bool>{false}}}), key)) << "one" << key << "for two channels is refused";
            expect(src.set(gr::property_map{{key, std::vector<bool>{false, true}}}).has_value()) << "and one per channel passes";
        }
        expect(keyRefused(src.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA", 10.0}}}}), "gain_elements")) << "an element gain for one channel of two is refused";
        expect(src.set(gr::property_map{{"gain_elements", gr::property_map{{"PGA", std::vector<double>{10.0, 20.0}}}}}).has_value()) << "and a list of one per channel passes";
        expect(src.set(gr::property_map{{"gain_elements", gr::property_map{}}, {"gain_mode", std::vector<bool>{false, false}}}).has_value());
        expect(keyRefused(src.set(gr::property_map{{"channels", std::vector<gr::Size_t>{0U}}}), "frequency")) << "and a channel list the lists no longer fit is refused";
        expect(src.settings.channels->size() == 2UZ) << "leaving the two channels";
    });

    cases("controls.uhd-both-gain-settings-are-read-after-a-gain-write", [] {
        /*| frame: a stand-in for the gain reads of a B2xx chain, which carries one element, PGA,
                so the overall gain is the element's gain. Each channel holds its own.
        */
        struct OneElementChains {
            std::vector<double> pga{60.0, 10.0};
            bool                refuse = false;
            double              get_rx_gain(std::size_t ch) const { return read(ch); }
            double              get_rx_gain(const std::string& name, std::size_t ch) const { return name == "PGA" ? read(ch) : -1.0; }
            double              get_tx_gain(std::size_t ch) const { return read(ch) + 0.25; }
            double              get_tx_gain(const std::string& name, std::size_t ch) const { return name == "PGA" ? read(ch) + 0.25 : -1.0; }
            double              read(std::size_t ch) const {
                if (refuse) {
                    throw std::runtime_error("gain read refused");
                }
                return pga.at(ch);
            }
        };
        using capture::uhd::Direction;
        capture::uhd::DeviceTruth b2xx;
        b2xx.gains.push_back({"PGA", 0.0, 76.0, 1.0, 0.0});
        OneElementChains                device;
        const std::vector<std::size_t> both{0UZ, 1UZ};
        const auto                     held = capture::uhd::gainsHeldBy(device, Direction::Receive, both, b2xx, gr::property_map{{"PGA", 0.0}, {"NOPE", 5.0}});
        expect(fatal(held.has_value()));
        expect(held->overall == std::vector<double>{60.0, 10.0}) << "the overall gain of each channel, from the device";
        expect(capture::detail::numberIn(held->elements.at("PGA")) == std::optional<double>{60.0}) << "an element the map names, read on the first channel";
        expect(capture::detail::numberIn(held->elements.at("NOPE")) == std::optional<double>{5.0}) << "and an entry naming no element stays as given";
        const auto tx = capture::uhd::gainsHeldBy(device, Direction::Transmit, std::vector<std::size_t>{1UZ}, b2xx, gr::property_map{{"PGA", 0.0}});
        expect(tx.has_value() && tx->overall == std::vector<double>{10.25} && capture::detail::numberIn(tx->elements.at("PGA")) == std::optional<double>{10.25}) << "the transmit reads on the channel listed";
        device.refuse = true;
        expect(!capture::uhd::gainsHeldBy(device, Direction::Receive, both, b2xx, {}).has_value()) << "a read that throws reads nothing";

        // A block with no device keeps the bounded values it wrote.
        FloatSource source{};
        source._openTruth = b2xx;
        markUp(source);
        expect(!source.gainsHeldLocked({}).has_value()) << "no device, no reading";
        source._deviceUp.store(false);
    });

    cases("controls.uhd-an-element-write-leaves-the-overall-gain-to-be-written", [] {
        // Both blocks' writers on one B2xx channel: 10 dB, the element at 60 dB, then 10 dB again.
        using capture::uhd::Direction;
        using Write = GainWriteStandIn::Write;
        const std::vector<std::size_t> one{0UZ};
        for (const Direction dir : {Direction::Transmit, Direction::Receive}) {
            GainWriteStandIn           device;
            capture::uhd::GainsWritten written;
            expect(capture::uhd::writeOverallGains(device, dir, one, std::vector<double>{10.0}, written).empty());
            expect(capture::uhd::writeOverallGains(device, dir, one, std::vector<double>{10.0}, written).empty());
            expect(device.writes.size() == 1UZ) << "a gain in force is not written again";
            expect(capture::uhd::writeElementGains(device, dir, one, gr::property_map{{"PGA", 60.0}}, written).empty());
            expect(device.pga.front() == 60.0) << "the element write moves the overall gain";
            expect(capture::uhd::writeOverallGains(device, dir, one, std::vector<double>{10.0}, written).empty());
            expect(device.writes.size() == 3UZ && device.writes.back() == Write{"", 10.0, 0UZ}) << "the same overall gain after an element write is written again";
            expect(device.pga.front() == 10.0) << "and the radio holds the gain asked, not the element's 60 dB";
        }
    });

    cases("controls.uhd-a-gain-write-refused-part-way-is-written-back", [] {
        // Two channels at 10 dB; 50 dB is asked and the second channel refuses it.
        using capture::uhd::Direction;
        using Write = GainWriteStandIn::Write;
        const std::vector<std::size_t> both{0UZ, 1UZ};
        for (const Direction dir : {Direction::Transmit, Direction::Receive}) {
            GainWriteStandIn           device;
            capture::uhd::GainsWritten written;
            expect(fatal(capture::uhd::writeOverallGains(device, dir, both, std::vector<double>{10.0, 10.0}, written).empty()));
            device.refuseOn = 1UZ;
            expect(!capture::uhd::writeOverallGains(device, dir, both, std::vector<double>{50.0, 50.0}, written).empty()) << "the refusal is answered";
            expect(device.pga == std::vector<double>{50.0, 10.0}) << "with the first channel left at the new gain";
            device.refuseOn.reset();
            device.writes.clear();
            expect(capture::uhd::writeOverallGains(device, dir, both, std::vector<double>{10.0, 10.0}, written).empty());
            expect(device.writes == std::vector<Write>{{"", 10.0, 0UZ}, {"", 10.0, 1UZ}}) << "the write-back of the old gains writes every channel";
            expect(device.pga == std::vector<double>{10.0, 10.0});
            device.refuseOn = 0UZ;
            expect(!capture::uhd::writeElementGains(device, dir, both, gr::property_map{{"PGA", 30.0}}, written).empty()) << "an element write refused";
            device.refuseOn.reset();
            device.writes.clear();
            expect(capture::uhd::writeOverallGains(device, dir, both, std::vector<double>{10.0, 10.0}, written).empty());
            expect(device.writes.size() == 2UZ) << "leaves no overall gain in force either";
        }
    });

    cases("controls.uhd-a-stop-keeps-the-unit-read-until-the-device-changes", [] {
        // A source that ran on a unit with one channel, one connector and one element is stopped.
        FloatSource src{};
        expect(fatal(src.check({}).has_value()));
        capture::uhd::DeviceTruth one;
        one.model        = "N210r4";
        one.antennas     = {"RX2"};
        one.clockSources = {"internal", "external"};
        one.timeSources  = {"none", "external"};
        one.mclkMinHz    = 100.0e6;
        one.mclkMaxHz    = 100.0e6;
        one.gains.push_back({"PGA", 0.0, 76.0, 1.0, 0.0});
        {
            std::lock_guard lock(src._probedMutex);
            src._probed = {.probed = true, .truth = one, .coverage = {}, .rateHz = 0.0, .channels = 1UZ};
        }
        src.publishRadio(); // as start() does after the read
        const std::string read = capture::test::descriptionOf(src);
        expect(keyRefused(src.set(gr::property_map{{"input", std::vector<std::string>{"J1"}}}), "input")) << "a probed unit refuses a connector it does not list";
        std::ignore = src.hardwareTeardown();
        expect(capture::test::descriptionOf(src) == read) << "the stop keeps the text of the unit read";
        expect(keyRefused(src.set(gr::property_map{{"input", std::vector<std::string>{"J1"}}}), "input")) << "and the check keeps its connectors";
        expect(keyRefused(src.set(gr::property_map{{"gain_elements", gr::property_map{{"LNA", 10.0}}}}), "gain_elements")) << "and its elements";
        expect(keyRefused(src.set(gr::property_map{{"channels", std::vector<gr::Size_t>{1U}}}), "channels")) << "a channel the unit does not offer is refused while stopped";
        expect(keyRefused(src.set(gr::property_map{{"clock_source", std::string("gpsdo")}}), "clock_source")) << "and a reference it does not list";
        expect(keyRefused(src.set(gr::property_map{{"time_source", std::string("gpsdo")}}), "time_source")) << "and a timing edge it does not list";
        expect(keyRefused(src.set(gr::property_map{{"master_clock_rate", 50.0e6}}), "master_clock_rate")) << "and a clock outside its range";
        expect(src.set(gr::property_map{{"clock_source", std::string("external")}, {"master_clock_rate", 100.0e6}}).has_value()) << "what it lists passes";
        expect(fatal(src.set(gr::property_map{{"device_parameter", std::string("serial=other")}}).has_value())) << "another device is set";
        expect(src.set(gr::property_map{{"input", std::vector<std::string>{"J1"}}, {"gain_elements", gr::property_map{{"LNA", 10.0}}}, {"channels", std::vector<gr::Size_t>{1U}}, {"clock_source", std::string("gpsdo")}}).has_value())
            << "the check reads no unit at once: the next unit's connector, element, channel and reference pass until its open";
        expect(capture::test::descriptionOf(src) == read) << "the text stays until a start, since the hook publishes nothing";
        src.forgetOtherUnit(); // as start() does at its entry
        expect(capture::test::descriptionOf(src) == FloatSource::closedRadio()) << "where it goes back to no unit";
        expect(fatal(src.set(gr::property_map{{"device_parameter", std::string{}}}).has_value()));
        expect(src.check(gr::property_map{{"gain_elements", gr::property_map{{"PGA0", 10.0}}}}).has_value()) << "and the unit forgotten stays forgotten under the first device_parameter";
    });

    cases("controls.uhd-a-refused-retune-states-the-offset-in-force", [] {
        /*| frame: a source holding a center and no offset, whose host sets an offset. The retune
                the settings pass posts is run here with a placeholder handle, and the coverage
                refuses it before any device call.
        */
        constexpr double                             kRate = 8.0e6;
        const std::vector<std::pair<double, double>> coverage{{49.0e6, 6001.0e6}};
        const double                                 heldHz = coverage.front().second - kRate / 8.0;

        FloatSource src{};
        markUp(src);
        src._current.open(); // as the open does
        src._freqRanges        = coverage;
        src._rateActualHz      = kRate;
        src._requestedFreqHz   = heldHz;
        src._freqWrittenHz     = heldHz;
        src._loOffsetWrittenHz = std::vector<double>{0.0};
        src._loOffsetHeldHz    = std::vector<double>{0.0};
        src._appliedFreqHz     = heldHz;
        expect(fatal(src.set(gr::property_map{{"frequency", std::vector<double>{heldHz}}, {"lo_offset", std::vector<double>{kRate / 4.0}}}).has_value()));
        expect(fatal(src._tuneRequests.load() == 1U)) << "the offset posts a retune";
        capture::uhd::test::withPlaceholderHandle(src, [&src, heldHz] { src.retune(1U, std::vector<double>{heldHz}, 0.0, std::vector<double>{kRate / 4.0}); });
        expect(src._loOffsetHz.empty()) << "the coverage refuses the offset, and the offset in force stays";
        expect(src.get<std::vector<double>>("current_lo_offset").value_or(std::vector<double>{}) == std::vector<double>{0.0}) << "and current_lo_offset states the offset in force";
        expect(src.get<std::vector<double>>("current_frequency").value_or(std::vector<double>{}) == std::vector<double>{heldHz}) << "beside current_frequency, the tune in force";
        expect(src.settings.lo_offset.value == std::vector<double>{kRate / 4.0}) << "while the setting keeps the request";
        src._deviceUp.store(false);
    });

    cases("controls.uhd-a-reading-carries-the-device-figure-and-its-reason-past-the-tolerance", [] {
        /*| frame: a source set to 2.4 MS/s, 433,920,123 Hz and a 500 kHz LO offset, whose
                device holds what a B205mini answered for them: the rate, the center and the
                LO's distance from it each a fraction of a hertz off. The start's statement of
                the readings runs on those figures, then on figures further than the tolerance
                from the values set.
        */
        constexpr double kRate   = 2.4e6;
        constexpr double kTune   = 433'920'123.0;
        constexpr double kOffset = 500.0e3;
        constexpr double kPast   = 1.5 * capture::kReadingToleranceHz;

        FloatSource src{};
        std::ignore = src.check({}); // the setup, which a Status value waits for
        expect(fatal(src.set(gr::property_map{{"sample_rate", kRate}, {"frequency", std::vector<double>{kTune}}, {"lo_offset", std::vector<double>{kOffset}}}).has_value()));
        src._current.open(); // as the open does
        src._requestedFreqHz = kTune;
        const auto stateAsTheStartDoes = [&src](double rateHz, double tuneHz, double offsetHz) {
            std::lock_guard lock(src._ctrlMutex);
            src._rateActualHz   = rateHz;
            src._appliedFreqHz  = tuneHz;
            src._loOffsetHeldHz = std::vector<double>{offsetHz};
            src.stateRateLocked(src.settings);
            src.stateTuneLocked(src.settings.frequency.value, src.settings.lo_offset.value, {});
        };
        const auto reasonOf = [&src](std::string_view key) {
            const auto read = src.get(key);
            return read.has_value() ? read->reason : std::string("unread");
        };

        stateAsTheStartDoes(2'399'999.992520, 433'920'123.003711, 499'999.655715);
        expect(heldAs<double>(src, "current_sample_rate") == std::optional<double>{2'399'999.992520}) << "current_sample_rate states the rate the device runs";
        expect(heldAs<std::vector<double>>(src, "current_frequency") == std::optional<std::vector<double>>{std::vector<double>{433'920'123.003711}}) << "current_frequency the center it holds";
        expect(heldAs<std::vector<double>>(src, "current_lo_offset") == std::optional<std::vector<double>>{std::vector<double>{499'999.655715}}) << "and current_lo_offset the LO's distance from it";
        expect(reasonOf("current_sample_rate").empty() && reasonOf("current_frequency").empty() && reasonOf("current_lo_offset").empty()) << "each within the tolerance of the value set, with no reason";

        stateAsTheStartDoes(kRate - kPast, kTune + kPast, kOffset - kPast);
        expect(heldAs<double>(src, "current_sample_rate") == std::optional<double>{kRate - kPast} && reasonOf("current_sample_rate") == capture::text::kNearestRate) << "a rate past the tolerance carries the nearest rate";
        expect(heldAs<std::vector<double>>(src, "current_frequency") == std::optional<std::vector<double>>{std::vector<double>{kTune + kPast}} && reasonOf("current_frequency") == capture::text::kTuneInForce)
            << "a center past it the tune in force";
        expect(heldAs<std::vector<double>>(src, "current_lo_offset") == std::optional<std::vector<double>>{std::vector<double>{kOffset - kPast}} && reasonOf("current_lo_offset") == capture::text::kTuneInForce)
            << "and an LO offset past it the tune in force";
        expect(src.settings.sample_rate.value == kRate && src.settings.frequency.value == std::vector<double>{kTune} && src.settings.lo_offset.value == std::vector<double>{kOffset}) << "while the settings keep the values set";
    });

    cases("controls.uhd-a-refused-gain-mode-leaves-the-surface-mode", [] {
        // A frontend without an AGC: the hook's write of the mode on is refused before any device
        // call, with a placeholder handle standing for the device.
        FloatSource src{};
        markUp(src);
        src._agcSupported = false;
        const auto refused = capture::uhd::test::withPlaceholderHandle(src, [&src] { return src.set(gr::property_map{{"gain_mode", std::vector<bool>{true}}}); });
        expect(keyRefused(refused, "gain_mode")) << "the mode is refused";
        expect(!src._surfaceAgc.load()) << "and the surface keeps the gains manual";
        src._deviceUp.store(false);
    });

    cases("controls.uhd-out2-states-the-second-channels-frequency", [] {
        constexpr double kRate = 1.0e6;
        RunningSource<CF32> src{};
        gr::PortIn<std::complex<float>> first;
        gr::PortIn<std::complex<float>> second;
        expect(fatal(src.out.connect(first).has_value() && src.out2.connect(second).has_value()));
        src.settings.sample_rate = kRate;
        src._rateInForceHz.store(kRate);
        src._frequencyInForceHz.store(100.0e6);
        src._secondFrequencyInForceHz.store(101.0e6);
        src._channels = {0UZ, 1UZ};
        src._outputState.rateTagOwed.store(true);
        const auto stream = std::make_shared<TwoChannelStream<CF32>>(src, 2UZ, kRate);
        src._stream       = stream;
        src.markState(gr::lifecycle::State::RUNNING);
        src._consumer.clearStop();
        src.consumerLoop();
        src.markState(gr::lifecycle::State::STOPPED);
        src._stream.reset();
        const auto frequencies = [](gr::PortIn<std::complex<float>>& reader) {
            std::vector<double> hz;
            auto data   = reader.streamReader().get(reader.streamReader().available());
            std::ignore = data.consume(data.size());
            auto tags   = reader.tagReader().get();
            for (const gr::Tag& tag : tags) {
                if (const auto it = tag.map.find(std::pmr::string(gr::tag::FREQUENCY.key())); it != tag.map.end()) {
                    hz.push_back(capture::detail::numberIn(it->second).value_or(0.0));
                }
            }
            std::ignore = tags.consume(tags.size());
            return hz;
        };
        expect(frequencies(first) == std::vector<double>{100.0e6}) << "out carries the first channel's center";
        expect(frequencies(second) == std::vector<double>{101.0e6}) << "and out2 the second's";
    });

    cases("controls.uhd-an-unstarted-source-states-the-ladder-of-its-staged-format", [] {
        using capture::uhd::DeviceTruth;
        using Source = FloatSource;
        // A programmable clock on a USB 2 link, whose ceiling differs between the formats.
        DeviceTruth usb2;
        usb2.mclkMinHz      = 220.0e3;
        usb2.mclkMaxHz      = 61.44e6;
        usb2.mclkContinuous = true;
        usb2.mclkHz         = 16.0e6;
        usb2.linkBytesPerS  = 53.248e6;
        usb2.freqRanges     = {{70.0e6, 6000.0e6}};
        const double floorHz = 220.0e3 / 256.0;
        expect(fatal(capture::uhd::sampleRatesFor(usb2, "sc8") != capture::uhd::sampleRatesFor(usb2, "sc16"))) << "the two formats cut two ladders";

        gr::BlockWrapper<Source> model(gr::property_map{{"sample_rate", 2.0e6}});
        model.init(std::make_shared<gr::Sequence>());
        auto&      src        = model.blockRef();
        const auto wireFormat = [](const std::vector<capture::ControlDesc>& surface) { return capture::test::descriptorOf(surface, "WIRE_FORMAT").value_or(capture::ControlDesc{}).defValue; };

        const capture::TruthContext held = capture::detail::stagedContext(src);
        expect(held.wireFormat == "sc16") << "the context carries the format the block holds set";
        const auto sc16 = Source::describeControls(usb2, held);
        capture::test::expectRateAndFrequency(sc16, capture::uhd::sampleRatesFor(usb2, "sc16"), std::pair{floorHz, 13.312e6}, usb2.freqRanges, "sc16 held");
        expect(wireFormat(sc16) == 0.0) << "and WIRE_FORMAT states sc16";

        expect(src.set(gr::property_map{{"wire_format", std::string("sc8")}}).has_value());
        const capture::TruthContext staged = capture::detail::stagedContext(src);
        expect(staged.wireFormat == "sc8") << "a staged format reaches the context the probe is given";
        const auto sc8 = Source::describeControls(usb2, staged);
        capture::test::expectRateAndFrequency(sc8, capture::uhd::sampleRatesFor(usb2, "sc8"), std::pair{floorHz, 26.624e6}, usb2.freqRanges, "sc8 staged");
        expect(wireFormat(sc8) == 1.0) << "and WIRE_FORMAT states sc8";
        const auto sink = capture::test::descriptorOf(capture::uhd::Sink::describeControls(usb2, staged), capture::kSampleRateControl);
        expect(sink.has_value() && sink->listValues == capture::uhd::sampleRatesFor(usb2, "sc8")) << "a transmit block's ladder follows the context's format too";
        const auto running = capture::test::descriptorOf(Source::describeControls(usb2, staged, 0.0, std::nullopt, "sc16"), capture::kSampleRateControl);
        expect(running.has_value() && running->listValues == capture::uhd::sampleRatesFor(usb2, "sc16")) << "and the format a running block names outranks the context's";
    });

    cases("controls.uhd-a-channel-list-is-checked-before-the-open", [] {
        using capture::uhd::channelsRefusal;
        using List = std::vector<std::uint32_t>;
        expect(!channelsRefusal(List{0U}, false, "out2").has_value()) << "one channel is taken";
        expect(!channelsRefusal(List{1U}, false, "out2").has_value()) << "and so is the second channel alone";
        expect(!channelsRefusal(List{0U, 1U}, true, "out2").has_value()) << "two channels with both ports read are taken";
        expect(!channelsRefusal(List{1U, 0U}, false, "out2").has_value()) << "in either order, and out2 may stay unconnected";
        const auto third = channelsRefusal(List{0U, 1U, 2U}, true, "out2");
        expect(third.has_value()) << "a third channel is refused";
        expect(channelsRefusal(List{}, false, "out2").has_value()) << "and so is a list of none";
        const auto twice = channelsRefusal(List{1U, 1U}, true, "out2");
        expect(twice.has_value()) << "a channel listed twice is refused";
        const auto unfed = channelsRefusal(List{0U}, true, "out2");
        expect(unfed.has_value()) << "a connected second port needs a second channel";
        const auto beyond = channelsRefusal(List{0U, 1U}, true, "out2", 1UZ);
        expect(beyond.has_value()) << "a channel past the device's count is refused once the device is known";
        expect(!channelsRefusal(List{0U, 1U}, true, "out2", 2UZ).has_value()) << "and a device of two channels takes both";

        // The refusal ends the start. UHD cannot parse the address, so the start reaches no
        // device whichever check stops it.
        expect(fatal(capture::uhd::test::uhdRefusesAddress())) << "UHD's parser refuses the address, so no device is asked for";
        using gr::lifecycle::State;
        FloatSource three{};
        three.settings.device_parameter = capture::uhd::test::kUnparsedAddress;
        three.settings.channels         = std::vector<gr::Size_t>{0U, 1U, 2U};
        std::ignore            = three.changeStateTo(State::INITIALISED);
        std::expected<void, gr::Error> threeStart;
        std::ignore = stderrOf([&] { threeStart = three.changeStateTo(State::RUNNING); });
        expect(fatal(!threeStart.has_value())) << "the start fails";
        FloatSource one{};
        one.settings.device_parameter = capture::uhd::test::kUnparsedAddress;
        std::ignore          = one.changeStateTo(State::INITIALISED);
        std::expected<void, gr::Error> oneStart;
        std::ignore = stderrOf([&] { oneStart = one.changeStateTo(State::RUNNING); });
        expect(fatal(!oneStart.has_value())) << "the default list passes the check and the address fails the start";
    });

    cases("controls.uhd-two-channels-share-the-ladder", [] {
        // A B210 on USB 3: one continuous clock range, the converter's 61.44 MHz at the top.
        capture::uhd::DeviceTruth b210;
        b210.mclkMinHz      = 220'000.0;
        b210.mclkMaxHz      = 61'440'000.0;
        b210.mclkContinuous = true;
        const auto one      = FloatSource::sampleRatesFor(b210, "sc16", 1UZ);
        const auto two      = FloatSource::sampleRatesFor(b210, "sc16", 2UZ);
        expect(one.back() == 61.44e6) << "one channel reaches the converter's top clock";
        expect(two.back() == 30.72e6) << "two channels reach half of it";
        expect(two == std::vector<double>(one.begin(), one.end() - 2)) << "the two-channel ladder is the one-channel ladder up to that top";
        expect(capture::uhd::rateToWrite(40.0e6, b210, 0.0, "sc16", capture::uhd::Direction::Receive, "test", 2UZ) == 30.72e6) << "a two-channel request above the top is snapped to it";
        expect(capture::uhd::rateToWrite(40.0e6, b210, 0.0, "sc16", capture::uhd::Direction::Receive, "test", 1UZ) == 40.0e6) << "and one channel passes it as it stands";

        // A link UHD states is shared between the channels.
        capture::uhd::DeviceTruth usb2 = b210;
        usb2.linkBytesPerS             = 53.248e6;
        expect(FloatSource::sampleRatesFor(usb2, "sc16", 1UZ).back() == 13.312e6) << "one channel takes the whole link";
        expect(FloatSource::sampleRatesFor(usb2, "sc16", 2UZ).back() == 6.656e6) << "two channels take half each";

        // A fixed clock keeps its ladder, and the link alone is shared.
        capture::uhd::DeviceTruth fixed;
        fixed.mclkMinHz     = 100.0e6;
        fixed.mclkMaxHz     = 100.0e6;
        fixed.linkBytesPerS = 100.0e6;
        for (int n = 1; n <= 512; ++n) {
            const double r = 100.0e6 / static_cast<double>(n);
            fixed.rates.emplace_back(r, r);
        }
        expect(capture::uhd::reachableRatesFor(fixed, "sc16", 1UZ).back() == 25.0e6) << "one channel of a 100 MB/s link carries 25 MS/s";
        expect(capture::uhd::reachableRatesFor(fixed, "sc16", 2UZ).back() == 12.5e6) << "and two channels 12.5 MS/s each";
        expect(capture::uhd::channelTruthFor(fixed, 2UZ).mclkMaxHz == 100.0e6) << "the fixed clock does not move";
    });

    cases("controls.uhd-a-two-channel-start-is-timed", [] {
        using Source = FloatSource;
        const auto settled = Source::alignedStartTime(std::nullopt, ::uhd::time_spec_t(5.25));
        expect(std::abs(settled.get_real_secs() - (5.25 + Source::kAlignedStartLeadS)) < 1e-9) << "a settled clock starts the lead past now";
        const auto latched = Source::alignedStartTime(1'791'834'694LL, ::uhd::time_spec_t(12.0));
        expect(latched.get_full_secs() == 1'791'834'694LL) << "a pending latch starts past the latched second, whatever the old count reads";
        expect(std::abs(latched.get_frac_secs() - Source::kAlignedStartLeadS) < 1e-9) << "by the lead";
    });

    cases("controls.uhd-each-channel-takes-its-own-antenna", [] {
        using Names = std::vector<std::string>;
        expect(capture::uhd::antennaPerChannel(Names{"TX/RX", "RX2"}, 2UZ) == Names{"TX/RX", "RX2"}) << "each listed channel takes the name at its place";
        expect(capture::uhd::antennaPerChannel(Names{"RX2"}, 2UZ) == Names{"RX2", "RX2"}) << "one name applies to both";
        expect(capture::uhd::antennaPerChannel(Names{"TX/RX", "RX2"}, 1UZ) == Names{"TX/RX"}) << "a name past the channels is not used";
        expect(capture::uhd::antennaPerChannel(Names{"", "RX2"}, 2UZ) == Names{"", "RX2"}) << "an empty name leaves its channel alone";

        // The applier refuses a name the unit does not offer on any channel.
        RunningSource<CF32> src{};
        src._channels          = {0UZ, 1UZ};
        src._openTruth.antennas = Names{"TX/RX", "RX2"};
        std::lock_guard lock(src._ctrlMutex);
        expect(!src.applyAntennasLocked(Names{"RX2", "RX9"}).empty()) << "a second name outside the list is refused";
        expect(src.applyAntennasLocked(Names{"RX2", "TX/RX"}).empty()) << "two listed names are taken";
    });

    cases("controls.uhd-the-truth-is-read-on-the-channel-named", [] {
        TruthStandIn usrp;
        usrp.spec = "A:A A:B";
        for (const auto dir : {capture::uhd::Direction::Receive, capture::uhd::Direction::Transmit}) {
            capture::uhd::DeviceTruth first;
            capture::uhd::DeviceTruth second;
            capture::uhd::readTruthInto(usrp, first, dir);
            capture::uhd::readTruthInto(usrp, second, dir, 1UZ);
            expect(first.subdev == "A:A" && first.antenna == "TX/RX") << "channel 0 reads the first pair and its connector";
            expect(second.subdev == "A:B" && second.antenna == "RX2") << "channel 1 reads the second pair and its own connector";
            expect(second.describe().contains("A:B")) << "and the record names the second pair: " << second.describe();
        }
        TruthStandIn single;
        single.spec = "A:A";
        capture::uhd::DeviceTruth past;
        capture::uhd::readTruthInto(single, past, capture::uhd::Direction::Receive, 1UZ);
        expect(past.subdev.empty()) << "a channel past the spec names no pair";
    });

    cases("controls.uhd-the-streamer-hands-over-the-samples-of-the-form", [] {
        for (const std::string wire : {"sc16", "sc8"}) {
            const auto floats = capture::uhd::Source<CF32>::streamArgsFor(wire, {0UZ, 1UZ});
            const auto codes  = capture::uhd::Source<CI16>::streamArgsFor(wire, {0UZ, 1UZ});
            expect(floats.cpu_format == "fc32") << "the float form asks libuhd for float host samples";
            expect(codes.cpu_format == "sc16") << "and the 16-bit form for 16-bit ones";
            expect(floats.otw_format == wire && codes.otw_format == wire) << "over the wire format set";
            expect(floats.channels == std::vector<std::size_t>{0UZ, 1UZ} && codes.channels == floats.channels) << "from the channels listed";
            expect(::uhd::convert::get_bytes_per_item(floats.cpu_format) == sizeof(CF32) && ::uhd::convert::get_bytes_per_item(codes.cpu_format) == sizeof(CI16)) << "each as wide as the samples of its port";
        }
    });

    cases("controls.uhd-an-sc8-wire-reads-at-the-level-of-sc16", [] {
        // Two samples in one word of the sc8 wire: 127 and -128, then 1 and -1. The streamer of
        // a B2xx has the scalar 256/32767, that of the USRP1 1/127.
        const std::vector<CI16> level{{127 * 256, -128 * 256}, {256, -256}};
        auto item32 = converted<CI16>("sc8_item32_le", std::vector<std::uint32_t>{0x7F80'01FFU}, 2UZ, 256.0 / 32767.0);
        capture::uhd::shiftLeft(item32, capture::uhd::hostShiftFor("B-Series Device", "sc8"));
        expect(item32 == level) << "libuhd's converter gives the level of the sc16 wire";
        auto usrp1 = converted<CI16>("sc8_item16_usrp1", std::vector<std::uint16_t>{0x807FU, 0xFF01U}, 2UZ, 1.0 / 127.0);
        expect(usrp1 == std::vector<CI16>{{127, -128}, {1, -1}}) << "the USRP1's copies the 8-bit parts";
        capture::uhd::shiftLeft(usrp1, capture::uhd::hostShiftFor("USRP1 Device", "sc8"));
        expect(usrp1 == level) << "and the shift puts them at the same level";
        expect(capture::uhd::hostShiftFor("USRP1 Device", "sc16") == 0 && capture::uhd::hostShiftFor("B-Series Device", "sc16") == 0) << "sc16 needs none";

        // The receive shifts both channels where the streamer in force needs it.
        constexpr double kRate = 1.0e6;
        RunningSource<CI16> src{};
        gr::PortIn<CI16>    first;
        gr::PortIn<CI16>    second;
        expect(fatal(src.out.connect(first).has_value() && src.out2.connect(second).has_value()));
        src.settings.sample_rate = kRate;
        src._rateInForceHz.store(kRate);
        src._channels     = {0UZ, 1UZ};
        src._hostShift    = capture::uhd::hostShiftFor("USRP1 Device", "sc8");
        const auto stream = std::make_shared<TwoChannelStream<CI16>>(src, 2UZ, kRate);
        src._stream       = stream;
        src.markState(gr::lifecycle::State::RUNNING);
        src._consumer.clearStop();
        src.consumerLoop();
        src.markState(gr::lifecycle::State::STOPPED);
        src._stream.reset();
        const PortTake a = takeFrom(first, CI16{256, 0});
        const PortTake b = takeFrom(second, CI16{512, 0});
        expect(a.samples == stream->handedOver && a.samples > 0UZ && a.allEqual) << "out at the level of the sc16 wire";
        expect(b.samples == stream->handedOver && b.allEqual) << "and out2";
    });

    cases("controls.uhd-two-channels-reach-both-ports", [] {
        inBothForms([]<typename T> {
            constexpr double      kRate     = 1.0e6;
            constexpr std::size_t kReceives = 12UZ;
            {
                RunningSource<T> src{};
                gr::PortIn<T> first;
                gr::PortIn<T> second;
                expect(fatal(src.out.connect(first).has_value() && src.out2.connect(second).has_value())) << "both ports reach a reader";
                src.settings.sample_rate = kRate;
                src._rateInForceHz.store(kRate);
                src.settings.time_tag_interval = 0.0f;
                src._channels    = {0UZ, 1UZ};
                src._outputState.rateTagOwed.store(true);
                // As many receives as half the smaller edge holds, so neither reader has to take any.
                const std::size_t edge   = std::min(src.out.streamWriter().buffer().size(), src.out2.streamWriter().buffer().size());
                const std::size_t count  = std::min(kReceives, edge / 2UZ / 1000UZ);
                expect(fatal(count >= 2UZ)) << "the edges hold two receives";
                const auto        stream = std::make_shared<TwoChannelStream<T>>(src, count, kRate);
                src._stream       = stream;
                src.markState(gr::lifecycle::State::RUNNING);
                src._consumer.clearStop();
                src.consumerLoop();
                src.markState(gr::lifecycle::State::STOPPED);
                src._stream.reset();
                expect(stream->notTwoBuffs == 0UZ) << "every receive handed the stream two buffers";
                const PortTake a = takeFrom(first, T{1, 0});
                const PortTake b = takeFrom(second, T{2, 0});
                expect(a.samples == stream->handedOver && b.samples == stream->handedOver) << "both ports carry every sample received: " << a.samples << " and " << b.samples << " of " << stream->handedOver;
                expect(a.allEqual && b.allEqual) << "out carries the first channel and out2 the second";
                expect(fatal(!a.tags.empty())) << "the ports carry tags";
                expect(std::ranges::equal(a.tags, b.tags)) << "at the same samples, with the same keys";
                expect(a.tags.front().first == 0UZ && a.tags.front().second.contains(std::string(gr::tag::SAMPLE_RATE.key()) + ";")) << "the rate on the first sample of each";
                expect(std::ranges::count_if(a.tags, [](const auto& t) { return t.second.contains(std::string(gr::tag::TRIGGER_TIME.key()) + ";"); }) == static_cast<std::ptrdiff_t>(count)) << "and a timing tag on every block";
            }
            {
                // With out2 unconnected the second channel is received and dropped.
                RunningSource<T> src{};
                gr::PortIn<T> first;
                expect(fatal(src.out.connect(first).has_value()));
                src.settings.sample_rate   = kRate;
                src._rateInForceHz.store(kRate);
                src._channels     = {0UZ, 1UZ};
                const auto stream = std::make_shared<TwoChannelStream<T>>(src, std::min(kReceives, src.out.streamWriter().buffer().size() / 2UZ / 1000UZ), kRate);
                src._stream       = stream;
                src.markState(gr::lifecycle::State::RUNNING);
                src._consumer.clearStop();
                src.consumerLoop();
                src.markState(gr::lifecycle::State::STOPPED);
                src._stream.reset();
                expect(stream->notTwoBuffs == 0UZ) << "the stream still receives two channels";
                const PortTake a = takeFrom(first, T{1, 0});
                expect(a.samples == stream->handedOver && a.allEqual) << "and out carries the first in full";
            }
        });
    });

    return cases.report();
}
