/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <capture/common/ControlDesc.hpp>
#include <capture/common/Description.hpp>
#include <capture/common/Texts.hpp>
#include <capture/common/Device.hpp>

#include <gnuradio-4.0/LifeCycle.hpp>
#include <gnuradio-4.0/Tag.hpp>

#include <uhd/device.hpp>
#include <uhd/property_tree.hpp>
#include <uhd/types/device_addr.hpp>
#include <uhd/types/sensors.hpp>
#include <uhd/usrp/mboard_eeprom.hpp>
#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/usrp/subdev_spec.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <format>
#include <functional>
#include <iterator>
#include <limits>
#include <memory_resource>
#include <mutex>
#include <numeric>
#include <optional>
#include <ranges>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

/*| role: what a USRP is, which units are attached, and the reads and writes both blocks make.
    why: the receive block and the transmit block probe the same record and offer a caller the
        same device list. Both live here so that neither family has to include the other and
        neither can drift from the other's spelling.
    frame: a body that differs between the two blocks only in whether it says rx or tx takes
        the direction as an argument and lives here once.
*/
namespace capture::uhd {

// The half of a USRP a body asks about.
enum class Direction { Receive, Transmit };

/*| role: probed device truth for a UHD device, with owning strings.
    why: a USRP's control surface is only knowable by asking the device, not from a static
        table: gain elements and their ranges, antennas, tuning ranges and analog bandwidth
        all differ per model and daughterboard. A caller probes once per
        device selection, while stopped and so holding exclusive access, and caches the result.
    frame: one record per direction. The block that filled it asked the device about its own
        direction, so a receive record and a transmit record of one unit differ in every field
        the daughterboard states separately. The measured figures below are the receive side's.
*/
struct DeviceTruth {
    struct GainElement {
        std::string name; // UHD gain element (e.g. B2xx "PGA"); doubles as the config key
        double      min = 0.0, max = 0.0, step = 1.0, current = 0.0;
    };
    std::vector<GainElement> gains;
    /*| frame: the overall gain range, which UHD distributes across the elements above. On a
            model with several elements it is their sum and not any one of them.
        measured: 0 to 76 dB step 1 on a B205mini, whose one element is that range; 0 to 38 dB
            step 0.5 on an N210 with a WBX, whose three elements are 0 to 31.5, 0 to 6 and 0
            to 0.5.
    */
    double                                 gainMinDb = 0.0, gainMaxDb = 0.0, gainStepDb = 1.0;
    std::vector<std::string>               antennas;
    std::string                            antenna; // current selection at probe time
    std::vector<std::pair<double, double>> freqRanges;
    /*| frame: the coverage of the RF frontend alone, without the reach of the digital
            converter that freqRanges adds. A tune under an LO offset is tested against it.
        measured: a B205mini states 50 MHz to 6 GHz.
    */
    std::vector<std::pair<double, double>> frontendRanges;
    /*| frame: the analog filter range and the width in force. Equal ends are a fixed filter,
            which takes no write: the width the device came up with is the width it keeps.
        measured: 200 kHz to 56 MHz on a B205mini; 40 MHz to 40 MHz on a WBX.
    */
    double bwMinHz = 0.0, bwMaxHz = 0.0, bwCurHz = 0.0;
    /*| frame: the rate sub-ranges the device states for the direction probed, in the order it
            gives them. A sub-range whose ends are equal is one reachable rate; a sub-range with
            room between them is a span.
        trap: on a radio whose master clock is programmable this states the ladder of the
            clock in force, and the ladder moves with the rate, so it is not the set of rates
            the radio can reach. mclkMinHz and mclkMaxHz say which kind of radio this is.
        measured: a B205mini states 256 single points, 31.25 kHz to 16 MHz at a 16 MHz master
            clock and 120 kHz to 61.44 MHz at a 61.44 MHz one.
    */
    std::vector<std::pair<double, double>> rates;
    /*| frame: the master clock range get_master_clock_rate_range states. Equal ends are a
            fixed clock, and under a fixed clock the stated rate set is the radio's own
            ladder rather than one setting's ladder.
        measured: 220 kHz to 61.44 MHz on a B205mini.
    */
    double                   mclkMinHz = 0.0, mclkMaxHz = 0.0;
    /*| frame: whether that range is one continuous span, a single sub-range whose start is
            below its stop, which lets the device run any clock between mclkMinHz and
            mclkMaxHz. Several sub-ranges, the separate clocks a radio offers, or one sub-range
            that is a single point leave it false.
        verified-by: controls.uhd-a-clock-span-takes-any-clock-in-it
    */
    bool                     mclkContinuous = false;
    /*| frame: the separate clocks the range states, in Hz and ascending, where every sub-range
            of it is a single point and there are two or more. Empty for a continuous span and
            for a single clock.
        frame: UHD 4.9's own radios state a single clock or a span. An X3xx, an N3xx or an
            X4xx states the one clock it was opened at, and productClocksMHz states the clocks
            such a radio takes at the next open.
        verified-by: controls.uhd-a-radio-stating-clocks-above-the-converter-picks
    */
    std::vector<double>      mclkPoints;
    double                   mclkHz = 0.0; // the master clock in force
    /*| frame: whether UHD chooses the master clock for the device as it is open now, read from
            the motherboard's own auto_tick_rate node, and empty where the property tree carries
            no such node. A B2xx creates it.
        why: UHD hands a second open in one process the device already open, with the first
            open's keys, so the address one block opened with does not say whether the clock is
            fixed; the node does.
    */
    std::optional<bool>      autoTickRate;
    std::vector<std::string> clockSources;
    std::string              clockSource; // current selection at probe time
    std::vector<std::string> timeSources;
    std::string              timeSource;
    std::string              product; // e.g. "B210"
    /*| frame: the name UHD gives the frontend of the channel read, the information map's
            rx_subdev_name or tx_subdev_name, "TwinRX RX0" on a TwinRX. Empty where the map
            states none.
    */
    std::string              frontend;
    /*| frame: the subdevice spec of the channel read, as "A:B": the daughterboard slot, then
            the frontend on it. Empty where the device states none.
        measured: a B210 opens on "A:A A:B", so channel 0 is "A:A", frontend "FE-RX2" on
            receive and "FE-TX2" on transmit; "A:B" is "FE-RX1" and "FE-TX1".
    */
    std::string              subdev;
    /*| frame: the device kind UHD names at the root of its property tree: "B-Series Device"
            for a B2xx or a B100, "USRP2 / N-Series Device" for an N2xx, "X-Series Device" for an
            X3xx. Empty where the tree names none.
    */
    std::string              deviceKind;
    /*| frame: what the unit says it is. model is the motherboard name, serial its own, and
            the two versions are the firmware and the FPGA image it is running.
        measured: "B205mini" / "30D3AB9" on a B2xx; "N210r4" / "E2R18S9UP" with firmware 12.4
            and FPGA 11.1 on an N-series.
    */
    std::string model;
    std::string serial;
    std::string fwVersion;
    std::string fpgaVersion;
    /*| frame: which of the frontend's optional facilities this unit carries, read from the
            property tree rather than assumed. A model without one takes the write and ignores
            it, logging a warning, so a control offered for it would do nothing.
        measured: a B205mini carries all three; an N210 with a WBX carries the DC offset
            correction alone.
    */
    bool hasAgc           = false;
    bool hasDcOffsetCorr  = false;
    bool hasIqBalanceCorr = false;
    /*| frame: the sensor names the unit lists, as readTruthInto() reads them: the
            motherboard's, and those of the frontend of the channel read in the record's
            direction. Both are empty where the device refuses either. gpsdoNamed says whether
            the EEPROM names a GPSDO, "internal" or "onboard", which an open may not have found.
        measured: an N210 at an open that found no GPSDO lists mimo_locked and ref_locked.
        frame: UHD's B2xx driver lists ref_locked on the motherboard, and temp, rssi and
            lo_locked on the receive frontend, temp and lo_locked on the transmit one.
    */
    std::vector<std::string> mboardSensors;
    std::vector<std::string> frontendSensors;
    bool                     gpsdoNamed = false;
    /*| frame: the bytes per second UHD states for the link between the radio and the host,
            or zero where UHD states none. One link carries both directions, so both records
            state it. It cuts the top off a fixed-clock radio's ladder at the rate UHD's own
            check allows, and a zero cuts nothing: the ladder then reaches the radio's own
            fastest rate.
        measured: a B205mini over USB 3 states 500 MB/s and an N210 125 MB/s.
    */
    double linkBytesPerS = 0.0;

    /*| contract: whether the frontend of the channel read lists the sensor: lo_locked, rssi.
            The sweep reads a channel sensor of every running channel by the first one's list.
        verified-by: controls.uhd-a-unit-states-the-sensors-it-lists
    */
    bool listsChannelSensor(std::string_view id) const { return std::ranges::find(frontendSensors, id) != frontendSensors.end(); }

    /*| contract: whether the unit lists the sensor under either list, the two the sweep reads
            a reading of that id from.
    */
    bool listsSensor(std::string_view id) const { return std::ranges::find(mboardSensors, id) != mboardSensors.end() || listsChannelSensor(id); }

    // Whether the motherboard lists a sensor of a GPSDO, a name that begins with gps_.
    bool listsGps() const { return std::ranges::any_of(mboardSensors, [](const std::string& n) { return n.starts_with("gps_"); }); }

    /*| contract: the fastest rate the radio states for itself: the top of its master-clock
            range, or of its stated rate set where that is higher. Zero where it states neither.
    */
    double topRateHz() const {
        double top = mclkMaxHz;
        for (const auto& r : rates) {
            top = std::max(top, r.second);
        }
        return top;
    }

    // The model's name alone: the motherboard's, or the product identifier where it states none.
    std::string modelName() const { return model.empty() ? product : model; }

    /*| contract: one line naming the unit for a log or a record: the model, the serial, the
            firmware and FPGA versions where it states them, the frontend of the channel read and its subdevice
            spec where it states either, and the link. The link part states the rate UHD
            gives for it, or says the link rate is unknown and names the ceiling the ladder
            takes instead, the radio's own fastest rate. Empty where nothing was probed.
        verified-by: uhd.hardware-information
        verified-by: controls.uhd-describes-the-unit
        verified-by: controls.uhd-an-mpm-device-is-cut-at-its-own-rate
    */
    std::string describe() const {
        if (model.empty() && serial.empty() && product.empty()) {
            return {};
        }
        std::string out = model.empty() ? product : model;
        if (!serial.empty()) {
            out += " " + serial;
        }
        if (!fwVersion.empty()) {
            out += std::format(", firmware {}", fwVersion);
        }
        if (!fpgaVersion.empty()) {
            out += std::format(", FPGA {}", fpgaVersion);
        }
        if (!frontend.empty() && !subdev.empty()) {
            out += std::format(", frontend {} at {}", frontend, subdev);
        } else if (!frontend.empty() || !subdev.empty()) {
            out += std::format(", frontend {}", frontend.empty() ? subdev : frontend);
        }
        if (linkBytesPerS > 0.0) {
            out += std::format(", link {:g} MB/s as UHD states it", linkBytesPerS / 1e6);
        } else {
            out += topRateHz() > 0.0 ? std::format(", link rate unknown, ceiling {:g} MS/s from the radio", topRateHz() / 1e6) : std::string(", link rate unknown");
        }
        return out;
    }
};

/*| contract: publish(key, value) for each fact of the unit the record holds, each a reading
        of its own: device_model, the model's name alone; serial, firmware_version, fpga_version
        and frontend as the device states them, empty where it states none; and link_speed, the
        bytes per second UHD states for the link, NaN where it states none.
    verified-by: controls.uhd-describes-the-unit
*/
template <typename PublishFn>
void publishUnitFacts(const DeviceTruth& t, PublishFn&& publish) {
    publish("device_model", gr::pmt::Value(t.modelName()));
    publish("serial", gr::pmt::Value(t.serial));
    publish("firmware_version", gr::pmt::Value(t.fwVersion));
    publish("fpga_version", gr::pmt::Value(t.fpgaVersion));
    publish("frontend", gr::pmt::Value(t.frontend));
    publish("link_speed", gr::pmt::Value(t.linkBytesPerS > 0.0 ? t.linkBytesPerS : description::kNotRead));
}

/*| frame: what a running block's control surface is computed from: the record of the open
        device, the rate in force, the width the analog filter holds and the LO offset in
        force. A block publishes these through a Snapshot, and its controlSurface() reads
        them from there.
*/
struct SurfaceValues {
    DeviceTruth truth;
    double      rateHz     = 0.0;
    double      filterHz   = 0.0;
    double      clockHz    = 0.0; // the master clock in force, zero where UHD chooses
    std::string wireFormat = "sc16";
    std::size_t channelCount = 1UZ; // the channels one streamer carries
    double      loOffsetHz   = 0.0; // the LO offset in force
};

/*| contract: a value may be put into a device string only where it carries neither the
        separator between two pairs nor the one between a key and a value.
    why: a selector is assembled by joining key=value pairs with commas, and a value carrying
        either character parses back as something else: the reader of the string finds a key
        where the value continues, and the selector then names another radio or none.
    verified-by: sink.uhd-listing-pairs-are-the-sources
*/
inline bool deviceStringSafe(std::string_view value) { return value.find(',') == std::string_view::npos && value.find('=') == std::string_view::npos; }

/*| role: one entry of a USRP listing: what a caller sees, what it selects the unit with, and
        the identity two transports answering for one unit share.
    contract: unspellableKey names the address key whose value cannot go into a device string,
        and is empty for an entry a listing keeps.
    trap: the identity is built from every address key an entry carries, rather than from the
        serial and the model. Two units of one model that state no serial share that pair, and
        keying on it lists one of them and drops the other with nothing said.
    verified-by: sink.uhd-listing-pairs-are-the-sources
*/
struct ListingEntry {
    std::string label;
    std::string deviceString;
    std::string identity;
    std::string unspellableKey;
};

inline ListingEntry listingEntryFor(const ::uhd::device_addr_t& addr) {
    ListingEntry   entry;
    const std::string serial  = addr.get("serial", "");
    const std::string product = addr.get("product", addr.get("type", "USRP"));
    entry.deviceString        = "driver=uhd";
    for (const char* key : {"type", "serial", "addr", "name", "resource"}) {
        if (!addr.has_key(key) || addr[key].empty()) {
            continue;
        }
        if (!deviceStringSafe(addr[key])) {
            /*| invariant: an entry the listing drops carries neither an identity nor a
                    selector. Half a spelling would shadow the next unit whose keys begin the
                    same way. */
            entry.unspellableKey = key;
            entry.identity.clear();
            entry.deviceString.clear();
            return entry;
        }
        entry.deviceString += std::format(",{}={}", key, addr[key]);
        entry.identity += std::format("{}={},", key, addr[key]);
    }
    entry.label = serial.empty() ? std::format("USRP {}", product) : std::format("USRP {} {}", product, serial);
    return entry;
}

/*| contract: (label, device string) pairs for a caller's device list, one entry per unit even
        where several transports answer for it. libuhd is asked with the empty hint.
    why: UHD 4.9.0's search for MPM devices and for an X3xx over Ethernet starts DPDK only for a
        hint that carries use_dpdk, so a radio reached only through DPDK is not listed. A
        device string that carries use_dpdk=1 opens such a radio: the open passes every key of
        device_parameter to libuhd.
*/
inline std::vector<std::pair<std::string, std::string>> deviceList() {
    std::vector<std::pair<std::string, std::string>> out;
    try {
        std::set<std::string> seen;
        for (const ::uhd::device_addr_t& addr : ::uhd::device::find(::uhd::device_addr_t{})) {
            const ListingEntry entry = listingEntryFor(addr);
            if (!entry.unspellableKey.empty()) {
                std::fprintf(stderr, "[uhd] a USRP whose %s is \"%s\" is left out of the listing: a device string cannot spell a value carrying a comma or an equals sign\n",
                             entry.unspellableKey.c_str(), addr[entry.unspellableKey].c_str());
                continue;
            }
            if (!seen.insert(entry.identity).second) {
                continue;
            }
            out.emplace_back(entry.label, entry.deviceString);
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[uhd] enumerate: %s\n", e.what());
    }
    return out;
}

/*| contract: whether a value has to reach the device. A value never written does; a value
        already in force does not.
    why: a hook batch can carry a value already in force, and a second rate or frequency write
        disturbs a running radio for nothing.
    frame: the cache each applier keeps is per open device and start() empties it, because a
        fresh multi_usrp holds none of the previous device's state.
*/
template <typename T>
bool writeNeeded(const std::optional<T>& lastWritten, const T& value) {
    return !lastWritten.has_value() || !(*lastWritten == value);
}

// The wire formats these blocks build a streamer for, in descriptor-option order.
inline const std::vector<std::string>& wireFormats() {
    static const std::vector<std::string> formats{"sc16", "sc8"};
    return formats;
}

// The wire format named, where a streamer is built for it, and sc16 otherwise.
inline std::string validWireFormat(const std::string& wanted) { return std::ranges::find(wireFormats(), wanted) == wireFormats().end() ? std::string("sc16") : wanted; }

/*| contract: the left shift that puts the sc16 host samples of a receive streamer at the level
        of the sc16 wire format: eight for a USRP1 on the sc8 wire, zero for every other pair.
    frame: libuhd's converter from an sc8 wire to sc16 host samples multiplies each part by the
        streamer's scalar times 32767, which is 256 times the correction of the DSP's gain, for
        every radio but the USRP1. The converter of the USRP1 copies the 8-bit part.
    verified-by: controls.uhd-an-sc8-wire-reads-at-the-level-of-sc16
*/
inline int hostShiftFor(std::string_view deviceKind, std::string_view wireFormat) { return deviceKind == "USRP1 Device" && wireFormat == "sc8" ? 8 : 0; }

inline void shiftLeft(std::span<std::complex<std::int16_t>> samples, int shift) {
    for (std::complex<std::int16_t>& s : samples) {
        s = {static_cast<std::int16_t>(s.real() << shift), static_cast<std::int16_t>(s.imag() << shift)};
    }
}

/*| contract: the center frequency to state for a tuner that reads heldHz, under the correction
        in force. It is the read-back carried back into the frame the caller asks in, so the two
        agree where no correction is set, and it is the inverse of capture::correctedTuneHz.
    why: UHD coerces a tune to the nearest frequency its synthesizer reaches and says so through
        the read-back, which is the number a caller's frequency axis has to carry. Forwarding
        that read-back unchanged would put the scaled value into the frequency setting and the
        next write of it would scale it a second time: 100 kHz at 1 GHz and 100 ppm.
    verified-by: controls.uhd-forwards-the-frequency-the-tuner-holds
*/
inline double tunedFrequencyFrom(double heldHz, double ppm) { return heldHz * capture::referenceScale(ppm); }

/*| contract: an LO offset bounded to half the rate either side, the band the host sees. A
        rate that is not a positive number leaves no bound to apply, and an offset that is
        not a number answers zero.
    why: ControlDesc states the bound as the family's as well as the caller's, and a caller
        holding a block directly applies none.
    verified-by: controls.uhd-bounds-the-lo-offset
*/
inline double boundedLoOffsetHz(double offsetHz, double rateHz) {
    if (offsetHz != offsetHz || !(rateHz > 0.0)) { // a value that is not a number fails the first test
        return offsetHz == offsetHz ? offsetHz : 0.0;
    }
    const double edge = rateHz / 2.0;
    return std::clamp(offsetHz, -edge, edge);
}

/*| contract: a request the coverage does not reach, the LO offset beside the ranges where
        one is in force: "6100000000 Hz out of range (70 MHz to 6 GHz; LO offset 1000000 Hz)".
*/
inline std::string coverageRefusal(double requestHz, std::span<const std::pair<double, double>> ranges, double loOffsetHz) {
    if (loOffsetHz == 0.0 || !std::isfinite(requestHz)) {
        return text::hzOutOfRange(requestHz, ranges);
    }
    return text::outOfRange(std::format("{:.0f} Hz", requestHz), std::format("{}; LO offset {:.0f} Hz", text::hzRanges(ranges), loOffsetHz));
}

/*| contract: the frequencies a read unit states, and that the check and the start test the
        frontend's frequency against: the RF frontend's own ranges UHD reports, which do not
        move with the rate, or the coverage where the unit states no frontend range.
    why: the coverage UHD reports is the frontend's widened by the digital converter's reach,
        which follows the rate, so a refusal in its limits names limits that hold the value
        refused under an offset.
    measured: a B205mini states 50 MHz to 6 GHz for its frontend, and a coverage of 49 MHz to
        6001 MHz at 2 MS/s and 48 MHz to 6002 MHz at 4 MS/s.
    verified-by: controls.uhd-a-b205mini-states-and-takes-the-range-uhd-reports,
        sink.uhd-a-b205mini-states-and-takes-the-range-uhd-reports
*/
inline std::vector<std::pair<double, double>> statedFrequencyRanges(const DeviceTruth& t, std::span<const std::pair<double, double>> coverage) {
    if (!t.frontendRanges.empty()) {
        return t.frontendRanges;
    }
    return {coverage.begin(), coverage.end()};
}

/*| contract: the frequency to hand the tuner for a request, where the coverage the device
        states holds it, and nothing where no range does. The correction is folded in first,
        because the tuner has to reach the scaled value. loOffsetHz moves the RF frontend away
        from the center, and zero moves it nowhere. The frontend under an offset is tested
        against frontendRanges, or against ranges where those are empty.
    why: refused and not clamped. UHD coerces a request past an edge to the nearest frequency
        it reaches and reports success: a 40 MHz request on a radio whose coverage starts at
        49 MHz tunes 49 MHz.
    frame: the ranges are the ones read at the rate and the filter in force. A USRP's coverage
        widens by half the analog filter at each end, within the digital converter's reach.
    trap: the correction is exact for the center alone. The same reference sets the converter
        clock. A stream stated at a nominal rate therefore runs at that rate times one plus the
        fraction. A receive caller reading its axis from the nominal rate places a component of
        true offset b at b divided by one plus the fraction: 100 Hz short at 1 MHz and 100 ppm.
        A component a transmit caller placed at b leaves at b times one plus the fraction.
        Neither block scales the rate it states.
    measured: an N210 at 6.25 MS/s states a bottom of 48.75 MHz, and a direct open asked for
        47.75 MHz lands on 48.75 MHz. A B205mini at 8 MS/s states 34 MHz and does the same.
    measured: a B205mini states 49 to 6001 MHz at 2 MS/s and 42 to 6008 MHz at 16 MS/s.
    verified-by: controls.uhd-frequency-out-of-range-refused
*/
inline std::optional<double> tuneFrequencyFor(double requestHz, double ppm, std::span<const std::pair<double, double>> ranges, double loOffsetHz = 0.0,
                                              std::span<const std::pair<double, double>> frontendRanges = {}) {
    const auto center = frequencyInRange(capture::correctedTuneHz(requestHz, ppm), ranges);
    if (!center.has_value() || loOffsetHz == 0.0) {
        return center;
    }
    /*| trap: with an LO offset the synthesizer has to reach the center plus the offset. The
            overall coverage reaches past the frontend's own. UHD holds a frontend asked past
            its end at that end and lets the digital converter cover the rest, which shrinks the
            offset in force.
        measured: a B205mini at 2 MS/s asked for 5999.5 MHz under a 1 MHz offset lands the
            center with its frontend at 6 GHz, an offset of 0.5 MHz.
        verified-by: controls.uhd-an-offset-past-the-frontend-is-refused
    */
    return frequencyInRange(*center + loOffsetHz, frontendRanges.empty() ? ranges : frontendRanges).has_value() ? center : std::nullopt;
}

/*| contract: the device address to open with: the caller's own selector, plus the master clock
        rate and the three transport sizes where they are above zero. A key the caller already
        spelled is left alone, because a device string a person typed says what they meant.
    frame: UHD reads all four when the device is opened and never again, so they are address
        keys rather than controls. The frame size is the bytes one transport frame holds, the
        frame count how many of them the ring has, and the buffer size the bytes the socket
        buffer holds; zero leaves each to UHD. The direction picks the recv or the send
        spelling of the three keys.
    frame: each block has seven settings its start reads and no applier writes: the wire
        format, the stream argument; the master clock rate and the three transport sizes, the
        address keys written here; and the reference and the timing selection, which
        applyReferenceSources writes before anything else is configured. A change to any of
        them reaches the radio at the next start.
    measured: an N210's default socket buffer absorbs a 300 ms stall at 7.7 MS/s without losing
        a sample; the same stall with recv_buff_size at 2 MB loses them.
*/
inline std::string withDeviceArgs(std::string kwargs, double masterClockHz, Direction dir, double frameSize, double numFrames, double buffSize) {
    const char* const frameKey  = dir == Direction::Receive ? "recv_frame_size" : "send_frame_size";
    const char* const countKey  = dir == Direction::Receive ? "num_recv_frames" : "num_send_frames";
    const char* const bufferKey = dir == Direction::Receive ? "recv_buff_size" : "send_buff_size";
    for (const auto& [key, value] : {std::pair{"master_clock_rate", masterClockHz}, std::pair{frameKey, frameSize}, std::pair{countKey, numFrames}, std::pair{bufferKey, buffSize}}) {
        if (value <= 0.0 || !kwargsValue(kwargs, key).empty()) {
            continue;
        }
        if (!kwargs.empty()) {
            kwargs += ",";
        }
        kwargs += std::format("{}={:.0f}", key, value);
    }
    return kwargs;
}

// The master clock figures a device states: the range it offers and the rate it is running.
struct MasterClock {
    double minHz = 0.0;
    double maxHz = 0.0;
    double hz    = 0.0;
};

/*| contract: those figures from the range read and the rate read taken apart. A device that
        states no range still states the clock it is running, and one that states a range but
        refuses the rate still states the range.
    why: the two are separate device calls and either raises on a model that does not carry it,
        so neither may lose the other. Taken under one try, a refused range left the rate at
        zero, and the rate names the clock a stated ladder was read at.
    verified-by: controls.uhd-a-refused-clock-range-keeps-the-clock
*/
constexpr MasterClock masterClockFrom(const std::optional<std::pair<double, double>>& range, const std::optional<double>& rateHz) {
    return {.minHz = range.has_value() ? range->first : 0.0, .maxHz = range.has_value() ? range->second : 0.0, .hz = rateHz.value_or(0.0)};
}

// ---- the rate ladder ---------------------------------------------------------------------

// The picks offered on a radio whose master clock is programmable, every one of which UHD
// reaches by choosing a clock for it.
inline std::vector<double> programmableClockRates() { return {250e3, 500e3, 1000e3, 2000e3, 4000e3, 8000e3, 16000e3, 30720e3, 56000e3, 61440e3}; }

/*| role: discrete rate picks per USRP kind, taken from the type= key of the device string.
    why: static truth rather than a probe: probing from a caller's own thread would freeze it
        on a replugged USRP while firmware loads, and the answer is a property of the model
        rather than of the unit.
    frame: an N2xx, type=usrp2, has one 100 MHz master clock, an integer decimator on receive
        and an integer interpolator on transmit, so every reachable rate is 100 MHz / N. An even
        N turns a halfband on and an N divisible by four turns both on; an odd N runs the CIC
        alone and droops across the passband, in either direction. The ladder is therefore
        restricted to even divisors. The ceiling is the link and not the FPGA: UHD states
        125 MB/s for the kind's Gigabit Ethernet link, which carries 31.25 MS/s at the four
        bytes an sc16 sample takes, and the highest even divisor under that is 25 MS/s, while
        the decimator itself reaches 50 MS/s. Hence 250 k to 25 M, every entry exact and
        halfband-filtered.
    trap: every other kind gets the picks of a programmable master clock, the B2xx's and the
        E3xx's, whose converter tops out at 61.44 MHz. UHD snaps a pick to the nearest rate the
        radio reaches. Only a probe states the rates of an X3xx, an N3xx or an X4xx.
    why: this is the answer for a caller holding no probe. Where a probe exists,
        sampleRatesFor() states the ladder from what the device itself said.
*/
inline std::vector<double> sampleRates(const std::string& kwargs) {
    if (kwargsValue(kwargs, "type") == "usrp2") {
        return {250e3, 500e3, 1000e3, 2000e3, 2500e3, 5000e3, 6250e3, 10000e3, 12500e3, 25000e3};
    }
    return programmableClockRates();
}

// The deepest decimation a USRP's digital down-converter runs. It sets the lowest rate a
// given master clock reaches.
inline constexpr int kMaxDecimation = 256;

// Bytes one I/Q sample takes on the wire in the format named. sc8 is the only format narrower
// than the sc16 default, and it carries eight bits per part instead of sixteen.
constexpr std::size_t wireBytesPerSample(std::string_view wireFormat) { return wireFormat == "sc8" ? 2UZ : 4UZ; }

/*| contract: the fastest rate per channel a link of linkBytesPerS carries in the wire format
        named: the bytes per second over the bytes one sample takes, with nothing taken off.
    why: UHD compares the same two figures. Where a motherboard's property tree holds
        link_max_rate as a double, _check_link_rate in UHD 4.9.0.1's host/lib/usrp/multi_usrp.cpp
        warns when a streamer is made whose channels' summed rate passes link_max_rate over the
        wire bytes per sample. A stream of several channels shares the link among them, as
        channelTruthFor states.
    verified-by: controls.uhd-the-link-ceiling-is-the-rate-uhd-states
*/
inline double linkCeilingHz(std::string_view wireFormat, double linkBytesPerS) { return linkBytesPerS / static_cast<double>(wireBytesPerSample(wireFormat)); }

/*| contract: the receive frames UHD 4.9 opens a data transport with where the open address
        states no num_recv_frames, for the device kind the root of the property tree names: 16
        for a B2xx or a B100 over USB, 32 for an N2xx over UDP, and zero for every other kind.
    frame: b200_impl.cpp and b100_impl.cpp take 16 where the address states none, and
        usrp2_impl.cpp's DEFAULT_NUM_FRAMES is 32. An X3xx and an MPM device size their frames
        from the link and the socket buffer, which this function does not state.
    verified-by: controls.uhd-the-receive-depth-is-stated-in-time
*/
inline std::size_t uhdDefaultRecvFrames(std::string_view deviceKind) {
    if (deviceKind == "B-Series Device") {
        return 16UZ;
    }
    return deviceKind == "USRP2 / N-Series Device" ? 32UZ : 0UZ;
}

/*| contract: the receive socket buffer UHD 4.9 asks for where the open address states no
        recv_buff_size: for an N2xx, 50e6 bytes on Linux and Windows and 1e6 on macOS and BSD,
        as usrp2_impl.cpp sets it. Zero for every other kind.
    trap: the system may grant less than a socket buffer asks for, and UHD then warns at the
        open. The figure is the request.
*/
inline double uhdDefaultRecvBuffBytes(std::string_view deviceKind) {
    if (deviceKind != "USRP2 / N-Series Device") {
        return 0.0;
    }
#if defined(__APPLE__) || defined(__FreeBSD__) || defined(__NetBSD__) || defined(__OpenBSD__)
    return 1e6;
#else
    return 50e6;
#endif
}

/*| contract: the send frames UHD 4.9 opens a data transport with where the open address states
        no num_send_frames: the receive count for the same kind, 16 for a B2xx or a B100 and 32
        for an N2xx, and zero for every other kind.
    frame: b200_impl.cpp and b100_impl.cpp take 16 for num_send_frames as for num_recv_frames,
        and usrp2_impl.cpp's DEFAULT_NUM_FRAMES sizes both.
    verified-by: controls.uhd-the-send-depth-is-stated-in-time
*/
inline std::size_t uhdDefaultSendFrames(std::string_view deviceKind) { return uhdDefaultRecvFrames(deviceKind); }

/*| contract: the send socket buffer UHD 4.9 asks for where the open address states no
        send_buff_size: for an N2xx the 1 MiB of the unit's SRAM, USRP2_SRAM_BYTES in
        usrp2_impl.cpp, on every platform. Zero for every other kind.
*/
inline double uhdDefaultSendBuffBytes(std::string_view deviceKind) { return deviceKind == "USRP2 / N-Series Device" ? 1048576.0 : 0.0; }

/*| role: the depth of a transport in use, receive or send, in frames and in time at a rate.
    contract: frames is the num_recv_frames or num_send_frames of the open address, or UHD's
        default for the kind where uhdDefaultRecvFrames or uhdDefaultSendFrames states one, or
        zero. framesByRule says the block's B2xx rule put the count in the address. bufferBytes
        is the address's recv_buff_size or send_buff_size or UHD's default for the kind, or
        zero. channels is the stream's channels where the unit is a B2xx, whose frame carries
        one channel, and one otherwise. The times are the depth over the rate: frames of
        frameSamples each shared among the channels, and the socket buffer's bytes over the
        wire bytes a sample takes. joined says another block opened the unit, so the transport
        is that block's and the figures here are not of this address. usb says the unit is a
        B2xx or a B100, whose transport is USB frames and has no socket buffer.
    frame: UHD's default holds 16 x 2040 samples on a B2xx at its default frame size in sc16,
        32640 samples: 0.53 ms at 61.44 MS/s and 16 ms at 2 MS/s.
    verified-by: controls.uhd-the-receive-depth-is-stated-in-time
    verified-by: controls.uhd-the-send-depth-is-stated-in-time
*/
struct TransportDepth {
    std::size_t frames        = 0UZ;
    bool        framesDefault = false;
    bool        framesByRule  = false;
    std::size_t frameSamples  = 0UZ;
    double      bufferBytes   = 0.0;
    bool        bufferDefault = false;
    double      rateHz        = 0.0;
    std::size_t wireBytes     = 4UZ;
    std::size_t channels      = 1UZ;
    bool        joined        = false;
    bool        usb           = false;

    double framesSeconds() const { return rateHz > 0.0 && channels > 0UZ ? static_cast<double>(frames * frameSamples) / (rateHz * static_cast<double>(channels)) : 0.0; }
    double bufferSeconds() const { return rateHz > 0.0 ? bufferBytes / (rateHz * static_cast<double>(wireBytes)) : 0.0; }
    /*| contract: the samples of one channel the frames hold, zero where the count or the frame
            is not known. A socket buffer is not counted: a unit with one holds its samples there
            as well, and the figure is the frames' alone.
    */
    std::size_t framesHeldSamples() const { return channels > 0UZ ? frames * frameSamples / channels : 0UZ; }

    // The socket buffer's bytes, zero where none is known or the unit was joined.
    std::uint64_t socketBufferBytes() const { return joined || bufferBytes <= 0.0 ? 0U : static_cast<std::uint64_t>(std::llround(bufferBytes)); }

    /*| contract: the two readings of the transport. framesReading() is framesHeldSamples()
            and NaN where it is zero: no stream, a count the block does not know, or a joined
            unit. bufferReading() is the socket buffer's bytes, and 0 on a USB unit, whose
            transport has none. It is NaN with no stream, on a joined unit, whose buffer is the
            first opener's, and on a network unit whose buffer the block does not know.
        verified-by: controls.uhd-the-socket-buffer-is-nan-where-none-is-known
    */
    double framesReading() const { return framesHeldSamples() > 0UZ ? static_cast<double>(framesHeldSamples()) : description::kNotRead; }
    double bufferReading() const { return frameSamples == 0UZ || joined || (bufferBytes <= 0.0 && !usb) ? description::kNotRead : static_cast<double>(socketBufferBytes()); }

    /*| contract: the reading's text: the frames, their samples and the time they hold at the
            rate, then the socket buffer where one is known. Empty where no frame size is known.
            A joined unit reads as the first opener's transport and states no figure of this
            address.
    */
    std::string describe() const {
        if (frameSamples == 0UZ) {
            return {};
        }
        if (joined) {
            return "joined: the transport of the block that opened the unit first";
        }
        const std::string at   = rateHz > 0.0 ? std::format(" at {:g} MS/s", rateHz / 1e6) : std::string();
        const auto        time = [](double seconds) { return seconds < 1.0 ? std::format("{:.3g} ms", seconds * 1e3) : std::format("{:.3g} s", seconds); };
        std::string       out = frames > 0UZ ? std::format("{} frames of {} samples", frames, frameSamples) : std::format("frames of {} samples, as many as UHD chose", frameSamples);
        if (frames > 0UZ && rateHz > 0.0) {
            out += std::format(", {}{}", time(framesSeconds()), at);
        }
        if (frames > 0UZ) {
            out += framesDefault ? ", UHD's default" : framesByRule ? ", the B2xx rule" : ", as set";
        }
        if (bufferBytes > 0.0) {
            out += std::format("; socket buffer {:.0f} bytes", bufferBytes);
            if (rateHz > 0.0) {
                out += std::format(", {}{}", time(bufferSeconds()), at);
            }
            out += bufferDefault ? ", UHD's request" : ", as set";
        }
        return out;
    }
};

// The depth from the two address keys of the direction as the open used them, zero or less
// leaving each to UHD.
inline TransportDepth transportDepthFor(Direction dir, double askedFrames, double askedBuffBytes, std::string_view deviceKind, std::size_t frameSamples, double rateHz, std::string_view wireFormat,
                                        bool framesByRule = false, std::size_t channels = 1UZ, bool joined = false) {
    const bool     rx = dir == Direction::Receive;
    TransportDepth out;
    out.frameSamples = frameSamples;
    out.joined       = joined;
    out.usb          = deviceKind == "B-Series Device";
    out.channels     = out.usb && channels > 0UZ ? channels : 1UZ;
    out.framesByRule = framesByRule && askedFrames >= 1.0;
    out.rateHz       = rateHz > 0.0 ? rateHz : 0.0;
    out.wireBytes    = wireBytesPerSample(wireFormat);
    if (joined) {
        return out; // the first opener's transport: no count, no buffer of this address
    }
    if (askedFrames >= 1.0 && std::isfinite(askedFrames)) {
        out.frames = static_cast<std::size_t>(askedFrames);
    } else {
        out.frames        = rx ? uhdDefaultRecvFrames(deviceKind) : uhdDefaultSendFrames(deviceKind);
        out.framesDefault = out.frames > 0UZ;
    }
    if (askedBuffBytes >= 1.0 && std::isfinite(askedBuffBytes)) {
        out.bufferBytes = askedBuffBytes;
    } else {
        out.bufferBytes   = rx ? uhdDefaultRecvBuffBytes(deviceKind) : uhdDefaultSendBuffBytes(deviceKind);
        out.bufferDefault = out.bufferBytes > 0.0;
    }
    return out;
}

inline TransportDepth recvDepthFor(double askedFrames, double askedBuffBytes, std::string_view deviceKind, std::size_t frameSamples, double rateHz, std::string_view wireFormat,
                                   bool framesByRule = false, std::size_t channels = 1UZ, bool joined = false) {
    return transportDepthFor(Direction::Receive, askedFrames, askedBuffBytes, deviceKind, frameSamples, rateHz, wireFormat, framesByRule, channels, joined);
}

inline TransportDepth sendDepthFor(double askedFrames, double askedBuffBytes, std::string_view deviceKind, std::size_t frameSamples, double rateHz, std::string_view wireFormat,
                                   bool framesByRule = false, std::size_t channels = 1UZ, bool joined = false) {
    return transportDepthFor(Direction::Transmit, askedFrames, askedBuffBytes, deviceKind, frameSamples, rateHz, wireFormat, framesByRule, channels, joined);
}

/*| role: the receive transport the source opens a B2xx with where the caller gives no count: the
        B2xx rule. A count the caller gives leaves the frame to UHD, and a frame the caller gives
        gets the count of 20 ms of it.
    why: UHD's own default is 16 frames of 2040 samples at every rate, 0.74 ms at 44 MS/s. That
        transport overflows while the receive loop has room on the output edge. The rule states
        the depth in time, and a frame holds a millisecond of samples where the frame range
        allows it, so the delay a frame adds stays near a millisecond at low rates.
    contract: the frames hold kB2xxRecvDepthSeconds of every channel the stream carries, and
        never fewer samples than UHD's own 16 frames of its default frame in the same wire
        format, in at most kB2xxFramesMaxBytes of frames, the count rounded down to fit. The
        largest size binds above about 52 MS/s in sc16: at 61.44 MS/s the frames hold 17 ms.
    frame: UHD 4.9's b200_impl.cpp takes a recv_frame_size from 40 to 16360 bytes, a multiple
        of 8 and not a multiple of the USB transfer, 1024 bytes on USB 3 and 512 on USB 2, and
        coerces any other with a warning. A frame carries a 16 byte header and the samples in
        the wire format. num_recv_frames has no limit in the code.
    why: the frames come out of the Linux USB memory pool, usbfs_memory_mb, 16 MiB by default
        and shared by every device and process. 4 MiB a direction leaves one unit used in both
        directions at half the pool.
    trap: a direction at the largest size takes 4 MiB of the pool's 16 MiB, where UHD's own 16
        frames of 8176 bytes take 131 KB, and the units' control transfers and other processes
        draw on the same pool. An open the pool cannot hold fails with the open's own error;
        the block does not retry with UHD's transport.
    measured: device_bench on a B205mini over USB 3, wide FM, one 60 s run a rate: UHD's default
        shed at 44, 56 and 61.44 MS/s, and 6 of 12 such runs shed; 20 ms of 4086-sample frames
        shed nothing at 44, 48, 56 and 61.44 MS/s, nor over 300 s at 61.44; 5 ms shed once at
        44.
    verified-by: controls.uhd-the-b2xx-rule-sizes-the-transport-in-time
*/
inline constexpr double      kB2xxRecvDepthSeconds       = 0.020;
inline constexpr double      kB2xxRecvFrameSeconds       = 0.001;
inline constexpr std::size_t kB2xxRecvFrameMinSamples    = 128UZ;
inline constexpr std::size_t kB2xxFrameHeaderBytes       = 16UZ;
inline constexpr std::size_t kB2xxRecvFrameMinBytes      = 40UZ;
inline constexpr std::size_t kB2xxRecvFrameMaxBytes      = 16360UZ;
inline constexpr std::size_t kB2xxUhdDefaultFrameBytes   = 8176UZ;
inline constexpr std::size_t kB2xxUhdDefaultFrames       = 16UZ;
inline constexpr std::size_t kB2xxUsbTransferBytes       = 512UZ;
inline constexpr std::size_t kB2xxFramesMaxBytes         = 4UZ << 20;

/*| role: the send transport the sink opens a B2xx with where the caller gives no count: the
        depth named here in UHD's own frame of 8176 bytes, or in the frame the caller gives.
    why: the send side fails the way the receive side does. UHD's own 16 frames of 2040
        samples hold 0.53 ms at 61.44 MS/s; a stall of about a millisecond in UHD's send path
        then empties the device while the sink's queue stands full. The depth is the receive
        rule's 20 ms. About 4 ms of frames took no underrun up to 61.44 MS/s; the rest is
        margin.
    trap: the frame is not the receive rule's. UHD 4.9's b200_io_impl.cpp sizes the packets of
        every B2xx transmit stream of a process from the send frame of the first one, a static
        local, and writes that many bytes into each frame of the transport in force: a later
        open with a smaller frame overruns its buffers. The receive rule's 2 MS/s frame of 8016
        bytes after a first stream on UHD's own 8176 corrupted the heap of hw_uhd's
        two-block case. Every frame this rule asks for is UHD's own, so the rule, a joined
        unit and a caller's count all meet one frame.
    frame: b200_impl.cpp passes send_frame_size and num_send_frames to the transport as the
        address states them, without the receive side's coercion.
    measured: tx_probe, a stored tone into the sink on a B205mini over USB 3, 60 s a run: UHD's
        default underran at 48, 56 and 61.44 MS/s, 1 to 3 times a minute, and 3 of 4 runs from
        48 MS/s up; 64 frames of 4086 samples (about 4 ms) and 320 (21 ms) underran in no run at
        44, 48, 56 or 61.44 MS/s, and 128 frames of 2040 not at 61.44, where 16 of 4086 did.
        Frames of 4086 samples would cut the drain's kernel time from 12.3 to 14.0 s a minute
        to 8.2 to 8.7 s at 61.44 MS/s, which the trap above rules out.
    verified-by: controls.uhd-the-b2xx-rule-sizes-the-send-transport
*/
inline constexpr double kB2xxSendDepthSeconds = kB2xxRecvDepthSeconds;

struct B2xxTransport {
    std::size_t frames       = 0UZ;
    std::size_t frameBytes   = 0UZ;
    std::size_t frameSamples = 0UZ;

    double frameSeconds(double rateHz) const { return rateHz > 0.0 ? static_cast<double>(frameSamples) / rateHz : 0.0; }
    double depthSeconds(double rateHz, std::size_t channels = 1UZ) const {
        return rateHz > 0.0 && channels > 0UZ ? static_cast<double>(frames * frameSamples) / (rateHz * static_cast<double>(channels)) : 0.0;
    }
};

/*| contract: the transport for rateHz per channel over channels in the wire format named, the
        frames holding depthSeconds of every channel and never more than kB2xxFramesMaxBytes
        of frames, header included, the count rounded down to fit, or all zero where the rate
        is not a positive finite number or no channel is named. A givenFrameBytes above zero is
        the caller's frame, which the count is sized for: held to 40 to 16360 bytes on
        receive, and taken as given on send from 40 bytes to 4 MiB; a larger send frame gets
        one frame of it, more than 4 MiB. Zero asks the rule for the frame as well. The count
        holds never fewer samples than UHD's own 16 frames of 8176 bytes, and on send never
        fewer than 16 frames of the frame given, unless the largest size holds fewer: 4 frames
        of 1 MiB, 1 of 4 MiB.
    why: the frame's bytes are a multiple of 8 and of no USB transfer size, so UHD opens with
        the size stated on USB 2 and USB 3 alike.
    frame: UHD 4.9's b200_impl.cpp coerces a recv_frame_size into 40 to 16360 bytes, and opens
        a send_frame_size as stated, 16 frames of it where no num_send_frames is stated. The
        send count is sized from the frame UHD opens: the largest size holds 64 frames of 65536
        bytes.
*/
inline B2xxTransport b2xxTransportFor(double depthSeconds, double rateHz, std::string_view wireFormat, std::size_t channels, double givenFrameBytes, Direction dir = Direction::Receive) {
    if (!(rateHz > 0.0) || !std::isfinite(rateHz) || channels == 0UZ) {
        return {};
    }
    const bool        rx    = dir == Direction::Receive;
    const std::size_t wire  = wireBytesPerSample(wireFormat);
    std::size_t       bytes = 0UZ;
    if (givenFrameBytes > 0.0 && std::isfinite(givenFrameBytes)) {
        const std::size_t most = rx ? kB2xxRecvFrameMaxBytes : kB2xxFramesMaxBytes;
        bytes                  = std::clamp(static_cast<std::size_t>(std::min(givenFrameBytes, static_cast<double>(most))), kB2xxRecvFrameMinBytes, most);
    } else {
        const std::size_t maxSamples = (kB2xxRecvFrameMaxBytes - kB2xxFrameHeaderBytes) / wire;
        const std::size_t samples    = std::clamp(static_cast<std::size_t>(std::min(rateHz * kB2xxRecvFrameSeconds, static_cast<double>(maxSamples))), kB2xxRecvFrameMinSamples, maxSamples);
        bytes                        = kB2xxFrameHeaderBytes + ((samples * wire) & ~std::size_t{7});
        if (bytes % kB2xxUsbTransferBytes == 0UZ) {
            bytes -= 8UZ;
        }
    }
    const std::size_t frameSamples    = (bytes - kB2xxFrameHeaderBytes) / wire;
    const std::size_t uhdFrameSamples = (kB2xxUhdDefaultFrameBytes - kB2xxFrameHeaderBytes) / wire;
    const std::size_t uhdOwnSamples   = kB2xxUhdDefaultFrames * (rx ? uhdFrameSamples : std::max(frameSamples, uhdFrameSamples));
    const double      heldSamples     = std::max(rateHz * static_cast<double>(channels) * depthSeconds, static_cast<double>(uhdOwnSamples));
    const double      wanted          = std::ceil(heldSamples / static_cast<double>(frameSamples));
    const std::size_t cap             = kB2xxFramesMaxBytes / bytes;
    return {wanted >= static_cast<double>(cap) ? cap : static_cast<std::size_t>(wanted), bytes, frameSamples};
}

inline B2xxTransport b2xxRecvTransportFor(double rateHz, std::string_view wireFormat, std::size_t channels = 1UZ, double givenFrameBytes = 0.0) {
    return b2xxTransportFor(kB2xxRecvDepthSeconds, rateHz, wireFormat, channels, givenFrameBytes);
}

inline B2xxTransport b2xxSendTransportFor(double rateHz, std::string_view wireFormat, std::size_t channels = 1UZ, double givenFrameBytes = 0.0) {
    const bool given = givenFrameBytes > 0.0 && std::isfinite(givenFrameBytes);
    return b2xxTransportFor(kB2xxSendDepthSeconds, rateHz, wireFormat, channels, given ? givenFrameBytes : static_cast<double>(kB2xxUhdDefaultFrameBytes), Direction::Transmit);
}

/*| contract: the address to open with, and whether the rule put the count and the frame size in
        it.
*/
struct TransportChoice {
    std::string kwargs;
    bool        framesByRule = false;
    bool        sizeByRule   = false;
};

/*| contract: the address a stream in the direction named opens with: kwargs, plus that
        direction's frame count and frame size of its B2xx rule where kwargs spells neither, or
        the count where it spells a frame size only, and every unit find returns for kwargs is a
        B2xx (type b200). A count kwargs spells keeps the frame to UHD, and a frame size it
        spells is the frame the count is sized for. Any other unit, an address no unit answers
        and one that spells a count keep kwargs, and find is asked only where no count is
        spelled. The other direction's keys decide nothing. Where the rule adds a key it also
        adds type=b200 to an address that spells no type. An exception from find goes to the
        caller. framesByRule and sizeByRule say which transport keys the rule added.
    why: the unit's kind comes from what the unit answers, never from the text of the address:
        a string a person typed, an empty one or a serial alone names a B2xx without a type
        key. UHD opens one of the units find returns, and the address goes to UHD with its
        transport, so the rule holds only where every one of them is a B2xx. A count the caller
        sized for UHD's frame of 2040 samples keeps that frame: the rule's frame runs from 128
        to 4086 samples, so a count sized for one is wrong for the other.
    why: UHD's make runs its own find of the address, and type=b200 limits that find to the
        B2xx driver.
    measured: a B205mini over USB 3, a source at 2 MS/s on serial=30D3AB9, three starts each:
        the first sample 2.79 to 2.94 s after the start without type=b200 and 1.94 to 2.00 s
        with it.
    verified-by: controls.uhd-the-b2xx-rule-goes-where-every-unit-found-is-a-b2xx
    verified-by: controls.uhd-the-b2xx-rule-sizes-the-send-transport
*/
template <typename Find>
TransportChoice withB2xxTransport(Direction dir, std::string kwargs, double rateHz, std::string_view wireFormat, std::size_t channels, Find&& find) {
    const bool        rx          = dir == Direction::Receive;
    TransportChoice   out{.kwargs = kwargs};
    const std::string givenFrames = kwargsValue(kwargs, rx ? "num_recv_frames" : "num_send_frames");
    const std::string givenSize   = kwargsValue(kwargs, rx ? "recv_frame_size" : "send_frame_size");
    if (!givenFrames.empty()) {
        return out;
    }
    const ::uhd::device_addrs_t found = find(kwargs);
    if (found.empty() || !std::ranges::all_of(found, [](const ::uhd::device_addr_t& a) { return a.has_key("type") && a["type"] == "b200"; })) {
        return out;
    }
    double sizeGiven = 0.0;
    if (!givenSize.empty()) {
        char* end = nullptr;
        sizeGiven = std::strtod(givenSize.c_str(), &end);
        if (end != givenSize.c_str() + givenSize.size()) {
            sizeGiven = 0.0;
        }
    }
    const B2xxTransport rule = rx ? b2xxRecvTransportFor(rateHz, wireFormat, channels, sizeGiven) : b2xxSendTransportFor(rateHz, wireFormat, channels, sizeGiven);
    if (rule.frames == 0UZ) {
        return out;
    }
    out.framesByRule = true;
    out.sizeByRule   = givenSize.empty();
    out.kwargs       = withDeviceArgs(std::move(kwargs), 0.0, dir, out.sizeByRule ? static_cast<double>(rule.frameBytes) : 0.0, static_cast<double>(rule.frames), 0.0);
    if (kwargsValue(out.kwargs, "type").empty()) {
        out.kwargs += out.kwargs.empty() ? "type=b200" : ",type=b200";
    }
    return out;
}

template <typename Find>
TransportChoice withB2xxRecvTransport(std::string kwargs, double rateHz, std::string_view wireFormat, std::size_t channels, Find&& find) {
    return withB2xxTransport(Direction::Receive, std::move(kwargs), rateHz, wireFormat, channels, std::forward<Find>(find));
}

/*| contract: the units UHD finds for an open address, of every family: the answer the rule reads.
        An address UHD refuses to parse throws before a unit is asked for.
*/
inline ::uhd::device_addrs_t findUnitsFor(const std::string& kwargs) { return ::uhd::device::find(::uhd::device_addr_t(kwargs), ::uhd::device::USRP); }

// One key of an open address as a number, zero where it is absent or not a number.
inline double addressNumber(const ::uhd::device_addr_t& address, const std::string& key) {
    if (!address.has_key(key)) {
        return 0.0;
    }
    try {
        return address.cast<double>(key, 0.0);
    } catch (const std::exception&) {
        return 0.0;
    }
}

/*| contract: the bytes per second UHD states for the link between the device and the host:
        the double on /mboards/0/link_max_rate, and zero where the node is missing or holds
        another type. The selector and the transport decide nothing here.
    frame: UHD 4.9.0.1 creates the node as a double for four kinds, each from its driver's own
        constant: 125 MB/s for a USRP2 or N2xx, 500 MB/s for a B2xx on USB 3 and 53.248 MB/s
        on USB 2, and 32 MB/s for a B100 or a USRP1. An X3xx creates no node. A device an MPM
        daemon runs (E3xx, N3xx, X4xx) creates it as a size_t holding 125000000 whatever its
        link, and no check of UHD's reads it. UHD's check reads the node as a double, and so
        does this read, which sets that node aside.
    measured: a B205mini over USB 3 states 500000000 and an N210 125000000.
    verified-by: controls.uhd-the-link-ceiling-is-the-rate-uhd-states
*/
template <typename Usrp>
double statedLinkBytesPerS(Usrp& usrp) {
    try {
        auto tree = usrp.get_device()->get_tree();
        if (tree->exists("/mboards/0/link_max_rate")) {
            return tree->template access<double>("/mboards/0/link_max_rate").get();
        }
    } catch (const std::exception&) { // no tree, or a node of another type
    }
    return 0.0;
}

/*| contract: the entry of ladder nearest requestHz, or the request itself where the ladder is
        empty.
    why: a fixed-clock radio reaches only its own divisors, and UHD lands a request between two
        of them on whichever it likes — 8 MS/s on a 100 MHz clock becomes 7.692 MS/s, decimation
        13, which is odd and runs the CIC alone. Snapping first puts the radio on a rate the
        block chose and a caller can be told about.
    verified-by: controls.uhd-rate-ladder-from-the-device
*/
inline double snapToLadder(double requestHz, std::span<const double> ladder) {
    if (ladder.empty()) {
        return requestHz;
    }
    double best = ladder.front();
    for (const double r : ladder) {
        if (std::abs(r - requestHz) < std::abs(best - requestHz)) {
            best = r;
        }
    }
    return best;
}

/*| contract: whether the radio offers exactly one master-clock rate, which makes it a
        fixed-clock radio: a stated clock range whose ends meet above zero. A range with room
        between its ends, continuous or several discrete rates, is a variable clock, and UHD
        chooses a clock for each request.
    frame: UHD 4.9.0 states the master-clock range of the first radio on the motherboard. An
        X4xx states the one rate it was opened at and keeps that rate while it runs; a B2xx and
        an E3xx state their converter's whole range.
    verified-by: controls.uhd-several-clock-rates-are-a-variable-clock
*/
inline bool offersOneClockRate(const DeviceTruth& t) { return t.mclkMinHz > 0.0 && t.mclkMaxHz <= t.mclkMinHz; }

// The channel list of a block that streams one channel, device channel 0.
inline constexpr std::array<std::size_t, 1> kFirstChannel{0UZ};

/*| contract: the most channels one block streams, each on a port of its own.
*/
inline constexpr std::size_t kMaxChannels = 2UZ;

/*| contract: why a block refuses the device channels it was given, or nothing where it takes
        them: one or two channels, no channel listed twice, each below deviceChannels, and a
        second channel wherever the block's second port, named secondPort, has a reader. The
        list is checked against the device where deviceChannels is given, and before any open
        otherwise.
    verified-by: controls.uhd-a-channel-list-is-checked-before-the-open
*/
inline std::optional<std::string> channelsRefusal(std::span<const std::uint32_t> channels, bool secondPortConnected, std::string_view secondPort, std::size_t deviceChannels = std::numeric_limits<std::size_t>::max()) {
    if (channels.empty() || channels.size() > kMaxChannels) {
        return text::entries("1 or 2", channels.size());
    }
    if (channels.size() == 2UZ && channels[0] == channels[1]) {
        return text::channelTwice(channels[0]);
    }
    for (const std::uint32_t ch : channels) {
        if (ch >= deviceChannels) {
            return text::channelAbsent(ch, deviceChannels);
        }
    }
    if (secondPortConnected && channels.size() < 2UZ) {
        return text::channelsForPort(secondPort, true, channels.size());
    }
    return std::nullopt;
}

/*| contract: the connector each of channelCount streaming channels takes from names: the
        name at the channel's place in the channels setting, and the first name for a place the
        names do not reach. An empty name leaves that channel's connector unwritten.
    verified-by: controls.uhd-each-channel-takes-its-own-antenna
*/
inline std::vector<std::string> antennaPerChannel(std::span<const std::string> names, std::size_t channelCount) {
    std::vector<std::string> out;
    for (std::size_t i = 0UZ; i < channelCount; ++i) {
        out.push_back(i < names.size() ? names[i] : (names.empty() ? std::string{} : names.front()));
    }
    return out;
}

/*| contract: the line refusing a connector the unit does not list, under blockTag, naming the
        ones it lists, and nothing for a connector it lists. A unit that states no list refuses
        nothing, and the device takes or refuses the name itself.
    verified-by: controls.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
    verified-by: sink.uhd-the-check-refuses-what-the-unit-does-not-take
*/
inline std::optional<std::string> connectorRefusal(std::span<const std::string> offered, const std::string& wanted) {
    if (offered.empty() || std::ranges::find(offered, wanted) != offered.end()) {
        return std::nullopt;
    }
    return text::invalid("antenna", wanted, text::join(offered));
}

/*| contract: why a per-channel list of entries values does not fit a stream of channelCount
        channels, or nothing. A list holds no entry, which writes nothing, or one entry per
        listed channel, in the order of the channels setting.
    verified-by: controls.uhd-a-per-channel-list-holds-one-entry-per-channel
*/
inline std::optional<std::string> perChannelRefusal(std::size_t entries, std::size_t channelCount) {
    if (entries == 0UZ || entries == channelCount) {
        return std::nullopt;
    }
    return text::entries(std::format("0 or {}", channelCount), entries);
}

/*| contract: the entry of a per-channel list for the channel at place i of the channels
        setting. The check keeps the list at one entry per channel; a shorter list gives its
        last entry, so no read leaves the list.
*/
inline double entryFor(std::span<const double> values, std::size_t i) { return values[std::min(i, values.size() - 1UZ)]; }

/*| contract: whether each channel's held figure holds the entry asked for it within
        kReadingToleranceHz, as entryFor reads a list of one or one per channel. An empty
        request matches nothing.
*/
inline bool eachHoldsAsSet(std::span<const double> held, std::span<const double> asked) {
    if (asked.empty()) {
        return false;
    }
    for (std::size_t i = 0UZ; i < held.size(); ++i) {
        if (!holdsAsSet(held[i], entryFor(asked, i))) {
            return false;
        }
    }
    return true;
}

// The same for a list of flags, which std::vector<bool> keeps outside std::span.
inline bool flagFor(const std::vector<bool>& flags, std::size_t i) { return flags[std::min(i, flags.size() - 1UZ)]; }

/*| contract: the numbers an entry of a per-channel map holds: a list of numbers as it
        stands, a single number as a list of one, and nothing for any other value.
*/
inline std::optional<std::vector<double>> numbersIn(const gr::pmt::Value& v) {
    if (const auto* list = v.get_if<gr::Tensor<double>>(); list != nullptr) {
        return std::vector<double>(list->begin(), list->end());
    }
    if (const auto* list = v.get_if<gr::Tensor<float>>(); list != nullptr) {
        return std::vector<double>(list->begin(), list->end());
    }
    if (const std::optional<double> n = capture::detail::numberIn(v); n.has_value()) {
        return std::vector<double>{*n};
    }
    return std::nullopt;
}

/*| contract: the element gains of a per-channel map for the channel at place i: each entry's
        number for that place, as entryFor gives it. An entry that holds no number, or an
        empty list, is left out.
*/
inline gr::property_map elementGainsAt(const gr::property_map& perChannel, std::size_t i) {
    gr::property_map at;
    for (const auto& [element, value] : perChannel) {
        if (const auto list = numbersIn(value); list.has_value() && !list->empty()) {
            at.insert_or_assign(element, entryFor(*list, i));
        }
    }
    return at;
}

/*| contract: the per-channel map of the element gains of each place in order: each element
        any place names holds the list of the numbers the places give it. A place that
        names no such element gives the entry of the place before it, or zero.
*/
inline gr::property_map elementGainsOf(std::span<const gr::property_map> each) {
    gr::property_map out;
    for (std::size_t i = 0UZ; i < each.size(); ++i) {
        for (const auto& [element, value] : each[i]) {
            if (!out.contains(element)) {
                out.insert_or_assign(element, std::vector<double>{});
            }
        }
    }
    for (auto& [element, value] : out) {
        std::vector<double> list;
        for (const gr::property_map& at : each) {
            const auto it = at.find(element);
            const std::optional<double> dB = it == at.end() ? std::nullopt : capture::detail::numberIn(it->second);
            list.push_back(dB.value_or(list.empty() ? 0.0 : list.back()));
        }
        value = std::move(list);
    }
    return out;
}

/*| contract: why a per-channel map of element gains does not fit a stream of channelCount
        channels, or nothing: each entry holds a number, which stands for a list of one, or a
        list of finite numbers that perChannelRefusal takes.
    verified-by: controls.uhd-a-per-channel-list-holds-one-entry-per-channel
*/
inline std::optional<std::string> elementListsRefusal(const gr::property_map& elements, std::size_t channelCount) {
    for (const auto& [element, value] : elements) {
        const std::optional<std::vector<double>> list = numbersIn(value);
        if (!list.has_value() || std::ranges::any_of(*list, [](double dB) { return !std::isfinite(dB); })) {
            return std::format("{} {}", std::string_view(element), text::kNotFinite);
        }
        if (const auto refusal = perChannelRefusal(list->size(), channelCount); refusal.has_value()) {
            return std::format("{} {}", std::string_view(element), *refusal);
        }
    }
    return std::nullopt;
}

/*| role: the gains a device holds on the listed channels after a gain write: the overall
        gain of each channel, in the order of the channels setting, and the gain of each
        element a map names, read on the first channel.
*/
struct GainsHeld {
    std::vector<double> overall;
    gr::property_map    elements;
};

/*| contract: read the gains the device holds in direction dir: the overall gain of each
        listed channel, and each entry of elements that names an element of the unit, read
        on the first channel. An entry naming no element stays as given. Nothing where a read
        throws, and the caller keeps the values it wrote.
    why: UHD distributes an overall gain across the elements, and an element write moves
        the overall gain. On a B2xx, whose chain has one element, an element of 60 dB is an
        overall gain of 60 dB, and an overall write then moves that element. The two
        settings state the device only where both are read after either write.
    verified-by: controls.uhd-both-gain-settings-are-read-after-a-gain-write
*/
template <typename Usrp>
std::optional<GainsHeld> gainsHeldBy(Usrp& usrp, Direction dir, std::span<const std::size_t> channels, const DeviceTruth& t, const gr::property_map& elements) {
    GainsHeld held;
    held.elements = elements;
    try {
        for (const std::size_t ch : channels) {
            held.overall.push_back(dir == Direction::Receive ? usrp.get_rx_gain(ch) : usrp.get_tx_gain(ch));
        }
        for (auto& [element, value] : held.elements) {
            const std::string name(element);
            if (!channels.empty() && std::ranges::any_of(t.gains, [&name](const DeviceTruth::GainElement& g) { return g.name == name; })) {
                value = dir == Direction::Receive ? usrp.get_rx_gain(name, channels.front()) : usrp.get_tx_gain(name, channels.front());
            }
        }
    } catch (const std::exception&) {
        return std::nullopt;
    }
    return held;
}

/*| contract: gainsHeldBy for each listed channel in turn, elements a per-channel map: the
        overall gain of each channel, and each element entry as the list of what each channel
        holds. Nothing where a read throws.
    verified-by: controls.uhd-both-gain-settings-are-read-after-a-gain-write
*/
template <typename Usrp>
std::optional<GainsHeld> gainsHeldEach(Usrp& usrp, Direction dir, std::span<const std::size_t> channels, const DeviceTruth& t, const gr::property_map& elements) {
    GainsHeld                     held;
    std::vector<gr::property_map> each;
    for (std::size_t i = 0UZ; i < channels.size(); ++i) {
        const std::optional<GainsHeld> one = gainsHeldBy(usrp, dir, channels.subspan(i, 1UZ), t, elementGainsAt(elements, i));
        if (!one.has_value()) {
            return std::nullopt;
        }
        held.overall.push_back(one->overall.front());
        each.push_back(one->elements);
    }
    held.elements = elements.empty() ? gr::property_map{} : elementGainsOf(each);
    return held;
}

/*| role: the overall gains a block last wrote and knows to be in force, the first listed
        channel's and each later channel's, or none.
*/
struct GainsWritten {
    std::optional<double> first;
    std::vector<double>   others; // each listed channel past the first

    void forget() {
        first.reset();
        others.clear();
    }
    void hold(std::span<const double> each) {
        first = each.front();
        others.assign(each.begin() + 1, each.end());
    }
    [[nodiscard]] bool holds(std::span<const double> each) const { return first.has_value() && *first == each.front() && std::ranges::equal(others, each.subspan(1)); }
    [[nodiscard]] std::vector<double> each() const {
        std::vector<double> all{first.value_or(0.0)};
        all.insert(all.end(), others.begin(), others.end());
        return all;
    }
};

/*| contract: write the overall gain of each listed channel in direction dir, each[i] to
        channels[i], and answer the refusal, or an empty string. each holds an entry per
        listed channel, at least one. Gains written holds the gains in force: the write is
        skipped where it holds each, it holds none while the writes run, and it holds each
        once every channel took its gain.
    why: a write that throws on a later channel leaves the earlier channels at the new gain,
        and a record still holding the old gains would skip the write-back of them.
    verified-by: controls.uhd-a-gain-write-refused-part-way-is-written-back
*/
template <typename Usrp>
std::string writeOverallGains(Usrp& usrp, Direction dir, std::span<const std::size_t> channels, std::span<const double> each, GainsWritten& written) {
    if (each.empty() || written.holds(each)) {
        return {};
    }
    written.forget();
    try {
        for (std::size_t i = 0UZ; i < channels.size(); ++i) {
            if (dir == Direction::Receive) {
                usrp.set_rx_gain(each[i], channels[i]); // overall gain, UHD distributes it across the elements
            } else {
                usrp.set_tx_gain(each[i], channels[i]);
            }
        }
    } catch (const std::exception& e) {
        return text::callFailed(dir == Direction::Receive ? "set_rx_gain" : "set_tx_gain", e.what());
    }
    written.hold(each);
    return {};
}

/*| contract: write each element gain of a bounded map to every listed channel in direction
        dir, and answer the refusal, or an empty string. An entry that holds no number writes
        nothing. Each element write leaves gains written holding none.
    why: an element write moves the overall gain off the one last written. The same overall
        gain asked after it is therefore written again. On a
        B2xx the one element is the overall gain: an overall gain of 10 dB, the element at
        60 dB, then 10 dB again leaves the radio at 60 dB where the last write is skipped.
    verified-by: controls.uhd-an-element-write-leaves-the-overall-gain-to-be-written
*/
template <typename Usrp>
std::string writeElementGains(Usrp& usrp, Direction dir, std::span<const std::size_t> channels, const gr::property_map& elements, GainsWritten& written) {
    for (const auto& [element, value] : elements) {
        const std::optional<double> dB = capture::detail::numberIn(value);
        if (!dB.has_value()) {
            continue;
        }
        written.forget();
        try {
            for (const std::size_t ch : channels) {
                if (dir == Direction::Receive) {
                    usrp.set_rx_gain(*dB, std::string(element), ch);
                } else {
                    usrp.set_tx_gain(*dB, std::string(element), ch);
                }
            }
        } catch (const std::exception& e) {
            return text::callFailed(dir == Direction::Receive ? "set_rx_gain" : "set_tx_gain", e.what());
        }
    }
    return {};
}

/*| contract: the truth the rate decisions read for a stream of the given number of channels:
        the link's bytes per second shared among them, and on a radio with one continuous clock
        range the top of that range over the channel count. One channel leaves the truth as it
        stands.
    why: UHD checks a streamer's summed rate against the link, so each of two channels carries
        half of it. An AD936x carries every channel over one data port: UHD's b200_impl.cpp
        refuses a master clock above 30.72 MHz, half the converter's 61.44 MHz, with two
        channels in use, and its ad936x_manager picks the clock under the same limit.
    verified-by: controls.uhd-two-channels-share-the-ladder
*/
inline DeviceTruth channelTruthFor(DeviceTruth truth, std::size_t channels) {
    if (channels <= 1UZ) {
        return truth;
    }
    const double count = static_cast<double>(channels);
    truth.linkBytesPerS /= count;
    if (truth.mclkContinuous && truth.mclkMaxHz > truth.mclkMinHz) {
        truth.mclkMaxHz = std::max(truth.mclkMinHz, truth.mclkMaxHz / count);
    }
    return truth;
}

/*| contract: every rate a fixed-clock radio reaches in the wire format named: the single points
        of its stated set whose decimation of the clock is even, cut at what the link carries
        where a link rate is known. Ascending, and empty for a radio whose clock is programmable
        or whose stated set holds no single point.
    why: an odd decimation runs the CIC alone, the halfband filter staying out of the chain, and
        the passband droops across its own width. An odd interpolation does the same on
        transmit: the transmit DSP turns both halfbands off for one and runs the CIC alone. UHD
        says as much on a programmable clock too, where it picks the clock to keep the division
        even.
    trap: a fixed-clock radio's decimator also states rates its link cannot carry, so the stated
        set is cut at the link ceiling for the wire format asked for. The format moves the
        ceiling: sc8 is half the bytes and so twice the rate.
    frame: a rate a caller states outright is snapped to the nearest entry here, while
        sampleRatesFor states the shorter list a caller chooses from.
    measured: an N210 states 255 sub-ranges up to 50 MS/s against a fixed 100 MHz clock, of
        which sc16 carries to 25 MS/s and sc8 to 50 MS/s.
    verified-by: controls.uhd-rate-ladder-from-the-device
*/
inline std::vector<double> reachableRatesFor(const DeviceTruth& truth, std::string_view wireFormat = "sc16", std::size_t channels = 1UZ) {
    const DeviceTruth   t = channelTruthFor(truth, channels);
    std::vector<double> out;
    if (!offersOneClockRate(t)) {
        return out;
    }
    const double ceiling = t.linkBytesPerS > 0.0 ? linkCeilingHz(wireFormat, t.linkBytesPerS) : std::numeric_limits<double>::max();
    for (const auto& [lo, hi] : t.rates) {
        if (lo != hi || lo <= 0.0 || lo > ceiling) {
            continue;
        }
        const double decimation = t.mclkMinHz / lo;
        const double whole      = std::round(decimation);
        if (std::abs(decimation - whole) < 1e-6 && (whole == 1.0 || std::fmod(whole, 2.0) == 0.0)) {
            out.push_back(lo);
        }
    }
    std::ranges::sort(out);
    return out;
}

/*| contract: the truth the rate decisions read: what the device said, with a converter clock an
        explicit write put on it standing in for the range it stated.
    why: a clock written by hand does not move again while the device stays open — UHD's own
        choice is cleared inside the driver and only a fresh open sets it — so the radio is a
        fixed-clock radio until then and its reachable rates are that clock's even decimations.
        Left on the stated range, the block takes the programmable branch, snaps nothing, and
        UHD reaches the request by whatever decimation it likes: 2 MS/s on a pinned 30.72 MHz
        clock lands on 2.048 MS/s, decimation 15, which runs the CIC alone and droops across
        its own passband.
    verified-by: controls.uhd-a-pinned-clock-is-a-fixed-clock
*/
inline DeviceTruth ladderTruthFor(DeviceTruth truth, double clockInForceHz) {
    if (clockInForceHz > 0.0) {
        truth.mclkMinHz      = clockInForceHz;
        truth.mclkMaxHz      = clockInForceHz;
        truth.mclkHz         = clockInForceHz;
        truth.mclkContinuous = false;
        truth.mclkPoints.clear();
    }
    return truth;
}

/*| contract: the rates to offer a caller for the radio a probe described, ascending. Empty only
        where the probe described nothing.
    frame: with a programmable master clock, the device states the ladder of the clock in
        force, and that ladder moves with the rate. The offer is the static picks from the
        slowest clock over the deepest decimation up to the fastest clock. The fastest clock is
        offered itself where no pick reaches it.
    frame: a link ceiling UHD states for the wire format named lowers the top to that ceiling,
        offered itself in the same way: 13.312 MS/s in sc16 for a B2xx on USB 2.
    trap: the picks stop at 61.44 MS/s, the top of a B2xx's or an E3xx's converter. A radio
        whose clock runs faster reaches its fastest clock at decimation 1. An offer cut at the
        last pick hides every rate above 61.44 MS/s. The offer adds the top and every separate
        clock the radio states up to it.
    frame: with a fixed master clock, the radio reaches every even decimation of it. On a
        100 MHz clock that is 191 entries between 195 kS/s and 25 MS/s, the ones below about
        1 MS/s less than a percent apart. The offer is the static picks for the kind that lie
        on that ladder, and the ladder's top. A rate a caller states outright snaps to the
        nearest entry of the whole ladder.
    why: the whole fixed-clock ladder is too dense to pick a rate from by hand.
    measured: a B205mini states 256 single points, 31.25 kHz to 16 MHz at a 16 MHz master clock
        and 120 kHz to 61.44 MHz at a 61.44 MHz one, against a master clock range of 220 kHz to
        61.44 MHz. Taking the stated set would cap that radio at whichever clock the probe
        happened to catch.
    verified-by: controls.uhd-rate-ladder-from-the-device
*/
inline std::vector<double> sampleRatesFor(const DeviceTruth& truth, std::string_view wireFormat = "sc16", std::size_t channels = 1UZ) {
    const DeviceTruth   t = channelTruthFor(truth, channels);
    std::vector<double> out;
    if (t.mclkMaxHz > t.mclkMinHz) {
        const double bottom = t.mclkMinHz / static_cast<double>(kMaxDecimation);
        const double top    = t.linkBytesPerS > 0.0 ? std::min(t.mclkMaxHz, linkCeilingHz(wireFormat, t.linkBytesPerS)) : t.mclkMaxHz;
        for (const double r : programmableClockRates()) {
            if (r >= bottom && r <= top) {
                out.push_back(r);
            }
        }
        // Each clock a radio states separately is a rate it reaches at decimation one.
        for (const double clock : t.mclkPoints) {
            if (clock <= top + 1.0 && std::ranges::none_of(out, [clock](double r) { return std::abs(r - clock) <= 1.0; })) {
                out.push_back(clock);
            }
        }
        std::ranges::sort(out);
        // Past the last pick by more than a hertz: a stated end carries the device's rounding.
        if (out.empty() || out.back() < top - 1.0) {
            out.push_back(top);
        }
        return out;
    }
    const auto reachable = reachableRatesFor(t, wireFormat);
    if (reachable.empty()) {
        return programmableClockRates();
    }
    for (const double pick : sampleRates("type=usrp2")) {
        // The device's own entry rather than the pick, and matched within a hertz: a stated
        // rate is a divisor of the clock and carries the device's rounding.
        if (const auto it = std::ranges::find_if(reachable, [pick](double r) { return std::abs(r - pick) <= 1.0; }); it != reachable.end()) {
            out.push_back(*it);
        }
    }
    /*| frame: above the last pick, the entries at a decimation of a power of two, up to the
            top of the ladder: 50, 100 and 200 MS/s on a 200 MHz clock that UHD states no link
            for.
    */
    const double lastPick = out.empty() ? 0.0 : out.back();
    for (const double r : reachable) {
        const double decimation = std::round(t.mclkMinHz / r);
        if (r > lastPick + 1.0 && decimation >= 1.0 && std::exp2(std::round(std::log2(decimation))) == decimation) {
            out.push_back(r);
        }
    }
    if (out.empty() || out.back() < reachable.back()) {
        out.push_back(reachable.back());
    }
    return out;
}

/*| contract: the SAMPLE_RATE and FREQUENCY descriptors for the radio a truth describes, at
        the master clock in force, zero where UHD chooses, and in the wire format named, empty
        for sc16. The ladder is the picks of sampleRatesFor. A device with a programmable clock
        takes every rate from the slowest clock over the deepest decimation to the fastest
        clock or the link ceiling, and the list is anyInRange over that span. The
        frequencies are the ones statedFrequencyRanges() gives. A truth that states no
        coverage adds no FREQUENCY. SAMPLE_RATE states the start, since sample_rate
        carries gr::StoppedOnly in both blocks.
    verified-by: controls.uhd-states-its-rate-and-frequency-from-the-truth,
        controls.uhd-states-when-each-control-applies
*/
inline void appendLadderAndCoverage(std::vector<ControlDesc>& out, const DeviceTruth& truth, double clockInForceHz, std::string_view wireFormat, double defaultRateHz, double defaultFrequencyHz, std::size_t channels = 1UZ) {
    const DeviceTruth                         t      = channelTruthFor(ladderTruthFor(truth, clockInForceHz), channels);
    const std::string_view                    format = wireFormat.empty() ? std::string_view("sc16") : wireFormat;
    std::optional<std::pair<double, double>> span;
    if (t.mclkMaxHz > t.mclkMinHz) {
        const double top = t.linkBytesPerS > 0.0 ? std::min(t.mclkMaxHz, linkCeilingHz(format, t.linkBytesPerS)) : t.mclkMaxHz;
        span             = std::pair{t.mclkMinHz / static_cast<double>(kMaxDecimation), top};
    }
    appendRateAndFrequency(out, sampleRatesFor(t, format), defaultRateHz, span, statedFrequencyRanges(t, t.freqRanges), defaultFrequencyHz, true);
    for (ControlDesc& c : out) {
        if (c.id == kSampleRateControl) {
            c.appliesAt = AppliesAt::Start;
        }
    }
}

/*| contract: the master clock the ladder is cut from once a device is open: the clock the device
        read at the open where the clock is fixed, and zero, which leaves the clock to UHD, where
        it is not. The device's own auto_tick_rate node says which where the truth carries it;
        for a device without the node, the address it was opened with says, a master_clock_rate
        key fixing the clock.
    why: the key fixes a B2xx's clock for as long as the device stays open. UHD 4.9's B200 turns
        its automatic clock off wherever the open address carries the key, and the device still
        states its whole clock range, so a ladder read from that range treats the clock as
        programmable and hands the device the request as it stands. UHD then divides the fixed
        clock by the nearest whole number: 2 MS/s at 30.72 MHz is a factor of 15, odd, on the CIC
        alone, in either direction. The key reaches the address from the setting or from the
        device string a caller typed.
    trap: the address alone is wrong for a second open in one process. UHD hands that open the
        device already open with the first open's keys, so a sink opened with the key beside a
        source opened without it runs on UHD's automatic clock, and a sink opened without it
        beside a source that fixed the clock runs on a fixed one.
    verified-by: sink.uhd-an-address-that-pins-the-clock-fixes-the-ladder
*/
inline double clockInForceAtOpen(const ::uhd::device_addr_t& openAddress, const DeviceTruth& truth) {
    if (truth.autoTickRate.has_value()) {
        return *truth.autoTickRate ? 0.0 : truth.mclkHz;
    }
    return openAddress.has_key("master_clock_rate") ? truth.mclkHz : 0.0;
}

// The master clock the device reads, and zero where the read fails.
template <typename Usrp>
double masterClockOf(Usrp& usrp) {
    try {
        return usrp.get_master_clock_rate(0);
    } catch (const std::exception&) {
        return 0.0;
    }
}

/*| contract: whether building a streamer moved the master clock: both reads above zero and more
        than a hertz apart. Where it did, a block writes again what the clock change resets,
        before the stream starts: its tune, its analog filter and a receiver's gain control.
    why: UHD 4.9's B2xx picks its automatic clock for the channels a streamer carries, and a
        rate written before any streamer exists is taken for one channel. A streamer of two
        channels then moves the clock, 32 to 16 MHz at 2 MS/s, and the radio leaves the center
        the tune before it set: the tuner reads back a hertz low, and a tone 250 kHz off the
        center is not received or sent until the frequency is written again.
    verified-by: uhd.tx-two-channels
*/
constexpr bool streamMovedClock(double beforeHz, double afterHz) { return beforeHz > 0.0 && afterHz > 0.0 && std::abs(afterHz - beforeHz) > 1.0; }

/*| contract: the rate to hand the device for a request. On a radio whose clock is programmable
        it is the request, UHD choosing a clock that reaches it, and the link ceiling UHD states
        in the wire format named where the request passes it; on a fixed clock, or one a write
        pinned (clockInForceHz above zero), it is the nearest entry of the ladder that clock and
        the link allow in the wire format named. A snap is named on standard error under
        blockTag.
    why: a fixed-clock radio reaches only its own divisors, and a request between two of them
        lands on whichever UHD likes, which can be an odd decimation running the CIC alone.
        Choosing the entry here means the rate the block states is one it picked.
    measured: on an N210 an 8 MS/s request lands on 7.692 MS/s, decimation 13, and a
        30.72 MS/s request on 33.33 MS/s, decimation 3, which the link cannot carry.
    verified-by: controls.uhd-rate-ladder-from-the-device
*/
inline double rateToWrite(double requestHz, const DeviceTruth& truth, double clockInForceHz, std::string_view wireFormat, Direction dir, std::string_view blockTag, std::size_t channels = 1UZ) {
    const DeviceTruth t = channelTruthFor(ladderTruthFor(truth, clockInForceHz), channels);
    if (!offersOneClockRate(t) || t.rates.empty()) {
        double ceiling = t.linkBytesPerS > 0.0 ? linkCeilingHz(wireFormat, t.linkBytesPerS) : 0.0;
        if (channels > 1UZ && t.mclkContinuous && t.mclkMaxHz > 0.0) {
            // The clock top channelTruthFor lowered, which UHD refuses to pass.
            ceiling = ceiling > 0.0 ? std::min(ceiling, t.mclkMaxHz) : t.mclkMaxHz;
        }
        if (ceiling > 0.0 && requestHz > ceiling) {
            std::fprintf(stderr, "[%s] rate %.0f snapped to %.0f, the link ceiling UHD states for %.0f bytes per second in %s\n", std::string(blockTag).c_str(), requestHz, ceiling, t.linkBytesPerS,
                         std::string(wireFormat).c_str());
            return ceiling;
        }
        return requestHz;
    }
    // The whole ladder rather than the shorter list a caller is offered: a rate stated
    // outright is snapped to the nearest rate the radio reaches.
    const auto   ladder = reachableRatesFor(t, wireFormat);
    const double picked = snapToLadder(requestHz, ladder);
    if (std::abs(picked - requestHz) > 0.5) {
        std::fprintf(stderr, "[%s] rate %.0f snapped to %.0f, %s %.0f, the nearest this radio's clock and link reach\n", std::string(blockTag).c_str(), requestHz, picked, dir == Direction::Receive ? "decimation" : "interpolation",
                     picked > 0.0 ? t.mclkMinHz / picked : 0.0);
    }
    return picked;
}

// What a rate write left on the device: whether the write went through, the rate the device
// answers afterwards, zero where it could not be asked either, and why a channel's write was
// not made, empty where every channel was written.
struct RateWrite {
    bool        landed = false;
    double      heldHz = 0.0;
    std::string refusal{};
};

/*| contract: write a rate through write and read what the device holds through readBack, each
        under its own guard. A write the device refuses is named on standard error under
        blockTag, and the rate is read back in either case; a read-back that fails is named in
        words of its own and states no rate.
    why: a refused write leaves the device on the rate it held, and the rate a block states has
        to be the rate the device runs. A receive stream counted at a rate the radio never took
        reads the difference as shed samples on every block, and a transmit queue sized for it
        holds the wrong length of time.
    verified-by: sink.uhd-a-refused-rate-write-reads-the-rate-back
*/
template <typename Write, typename ReadBack>
RateWrite writeRateWith(double hz, Write&& write, ReadBack&& readBack, Direction dir, std::string_view blockTag) {
    RateWrite out;
    try {
        write(hz);
        out.landed = true;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[%s] set_%s_rate(%.0f) failed: %s (the device keeps the rate it holds)\n", std::string(blockTag).c_str(), dir == Direction::Receive ? "rx" : "tx", hz, e.what());
    }
    try {
        out.heldHz = readBack();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[%s] get_%s_rate after the write failed: %s (no rate is read back)\n", std::string(blockTag).c_str(), dir == Direction::Receive ? "rx" : "tx", e.what());
    }
    return out;
}

/*| contract: whether a rate write settled the rate: the write landed and the device answered the
        rate it holds. A block records the rate as written only then, so a read-back that failed
        leaves the next replay owing a write, which reads the device again.
    why: a rate recorded as written with no rate read back is never asked for again: every later
        replay finds no write owed, and the block runs on with no rate in force, its queue at the
        floor, every play-out bound at the floor's half second and sample_rate on the request.
    verified-by: sink.uhd-a-rate-read-back-that-fails-states-no-rate
*/
constexpr bool rateWriteSettled(const RateWrite& written) { return written.landed && written.heldHz > 0.0; }

/*| contract: whether the analog filter follows a rate write: where the write settled the rate
        and the filter's range has room in it.
    why: the filter is derived from the rate the device holds, so a rate nobody could read back
        leaves nothing to derive it from, and a fixed filter takes no write at all.
    verified-by: sink.uhd-a-rate-read-back-that-fails-states-no-rate
*/
constexpr bool filterFollowsRate(const RateWrite& written, double bwMinHz, double bwMaxHz) { return rateWriteSettled(written) && bwMaxHz > bwMinHz; }

/*| contract: the same write on one open device, the direction choosing the receive or the
        transmit call. The rate goes to every channel listed, one at a time, and the first of
        them answers the read-back. guard(at, hz) runs before the write of channels[at] and
        answers why that write must not be made, or an empty string. A refusal ends the writes
        there, and the result carries it and states the rate as not landed.
    why: UHD takes each channel's write beside the rates every other channel holds at that
        moment, the channels this block wrote a moment before included, so the check has to
        run before each write and not once for the block.
    verified-by: controls.uhd-a-two-channel-rate-write-is-checked-before-each-channel
*/
template <typename Usrp, typename Guard = decltype([](std::size_t, double) { return std::string{}; })>
RateWrite writeRate(Usrp& usrp, Direction dir, double hz, std::string_view blockTag, std::span<const std::size_t> channels = kFirstChannel, Guard&& guard = {}) {
    std::string refusal;
    RateWrite   out = writeRateWith(
        hz,
        [&usrp, dir, channels, &guard, &refusal](double r) {
            for (std::size_t at = 0UZ; at < channels.size(); ++at) {
                refusal = guard(at, r);
                if (!refusal.empty()) {
                    return;
                }
                if (dir == Direction::Receive) {
                    usrp.set_rx_rate(r, channels[at]);
                } else {
                    usrp.set_tx_rate(r, channels[at]);
                }
            }
        },
        [&usrp, dir, channels] { return dir == Direction::Receive ? usrp.get_rx_rate(channels.front()) : usrp.get_tx_rate(channels.front()); }, dir, blockTag);
    if (!refusal.empty()) {
        out.landed  = false;
        out.refusal = std::move(refusal);
    }
    return out;
}

/*| contract: the entry an enum control's value selects out of a list of count options, and
        nothing where the value names none of them.
    why: a control carrying an index is only as good as the list it was drawn from, and a
        caller's stored index outlives the device it was stored against: the next radio lists
        other sources, or fewer. Bounded in the value's own domain, so a value that is not a
        number fails rather than casting into an index.
    verified-by: controls.uhd-reference-selection-comes-from-the-device-list
*/
inline std::optional<std::size_t> optionIndexFor(double value, std::size_t count) {
    const double at = std::round(value);
    if (!(at >= 0.0) || !(at < static_cast<double>(count))) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(at);
}

/*| contract: the clocks offered where a radio states a span, in MHz and ascending: the clocks
        a B2xx or an E3xx converter runs well at, to 61.44 MHz, and above that the clocks UHD
        4.9's X3xx clock driver has a mode for (120, 184.32 and 200 MHz), the clocks an N300 or
        N310 takes (122.88, 125 and 153.6 MHz) and the clocks an N320 takes (200, 245.76 and
        250 MHz).
    frame: the last three lists are x300_clock_ctrl.cpp's clocking modes,
        magnesium_constants.hpp's MAGNESIUM_RADIO_RATES and rhodium_constants.hpp's
        RHODIUM_RADIO_RATES.
*/
inline std::vector<double> masterClockPicksMHz() { return {5.0, 10.0, 16.0, 20.0, 30.72, 32.0, 40.0, 61.44, 120.0, 122.88, 125.0, 153.6, 184.32, 200.0, 245.76, 250.0}; }

/*| role: the master clocks a USRP takes at the open, by the product name UHD gives the unit,
        for the radios whose clock range UHD states as the one clock in force.
    frame: a product carries one set of clocks per kind of FPGA image, each in MHz and
        ascending. An X410 on a 200 MHz image takes 245.76 and 250 MHz, and one on a 400 MHz
        image takes 491.52 and 500 MHz. The X440 sets are the clocks the manual's table of
        validated clocks lists for the xx_200, xx_400 and xx_1600 images.
    frame: the product names are the ones get_mboard_name returns: "X300", "X310" and
        "NI-2974" from the X3xx driver, and the product the device's MPM daemon states for the
        rest, "n300", "n310", "n320", "x410" and "x440". An N321 states "n320".
    origin: the UHD 4.9.0.1 manual: usrp_x3x0.dox for the X300 and X310, usrp_n3xx.dox for
        the N300, N310 and N320, and usrp_x4xx.dox for the X410 and X440. The NI-2974 takes
        the X3xx set: x300_mboard_type.cpp classes it as an X310 motherboard, which the same
        driver and device arguments run. The N3xx sets match magnesium.py and rhodium.py,
        which check the clock at the open. The X410 clock policy of MPM also takes 122.88 and
        125 MHz and a 200 MHz legacy clock. The table leaves those out.
    why: UHD 4.9 states the clock range of these radios as the clock in force alone. The
        device cannot be asked which other clocks it takes. An X3xx and an X4xx keep the clock
        they were opened at for the whole session. An N3xx can change its clock while open.
        The block sets a clock only at the open, where it reads the rates it offers.
    trap: the table copies UHD's facts and drifts where a later UHD changes them. A clock the
        table offers and the UHD in use refuses fails the next open.
    trap: the X3xx clock driver has a 120 MHz mode, and UHD 4.9.0.1 refuses that clock at the
        open. The device arguments take 184.32 to 200 MHz, and the daughterboard clock is
        derived only inside that span.
*/
struct ProductClocks {
    std::string_view                 product;
    std::vector<std::vector<double>> imageSetsMHz;
};

inline const std::vector<ProductClocks>& productClockTable() {
    static const std::vector<ProductClocks> table{
        {"X300", {{184.32, 200.0}}},
        {"X310", {{184.32, 200.0}}},
        {"NI-2974", {{184.32, 200.0}}},
        {"n300", {{122.88, 125.0, 153.6}}},
        {"n310", {{122.88, 125.0, 153.6}}},
        {"n320", {{200.0, 245.76, 250.0}}},
        {"x410", {{245.76, 250.0}, {491.52, 500.0}}},
        {"x440", {{125.0}, {125.0, 307.2, 327.68, 360.0, 368.64, 400.0, 500.0}, {125.0, 307.2, 327.68, 360.0, 368.64, 400.0, 500.0, 1000.0, 2000.0}}},
    };
    return table;
}

/*| contract: the clocks the product may take at the next open, in MHz and ascending: every
        clock of the image sets of the product that hold clockHz. Empty where the table does
        not name the product or no set holds the clock.
    why: the clock in force names the image only up to the sets that hold it, and the offer
        keeps every clock of those sets. An X440 at 125 MHz runs any of its three images and
        is offered the clocks of all three. The next open refuses a clock the loaded image
        does not take, and the block then clears the pick, so a pick is never stuck. The
        intersection instead leaves a radio at a clock every set holds with one clock and no
        control, and a pick of that clock could not be taken back.
    verified-by: controls.uhd-a-product-table-offers-the-clocks-of-a-fixed-clock-radio
*/
inline std::vector<double> productClocksMHz(std::string_view product, double clockHz) {
    const auto& table = productClockTable();
    const auto  entry = std::ranges::find(table, product, &ProductClocks::product);
    if (entry == table.end()) {
        return {};
    }
    std::vector<double> out;
    for (const auto& set : entry->imageSetsMHz) {
        // Compared in hertz within one: the clock UHD reads back carries its own rounding.
        if (std::ranges::none_of(set, [clockHz](double mhz) { return std::abs(mhz * 1e6 - clockHz) < 1.0; })) {
            continue;
        }
        for (const double mhz : set) {
            if (std::ranges::find(out, mhz) == out.end()) {
                out.push_back(mhz);
            }
        }
    }
    std::ranges::sort(out);
    return out;
}

/*| contract: whether the frontend the truth names is a TwinRX, whose X3xx takes a 200 MHz
        master clock alone.
    frame: usrp_x3x0.dox states that only 200 MHz is available with a TwinRX. The X3xx
        derives the daughterboard clock as half the master clock, and twinrx_ctrl.cpp refuses
        a daughterboard clock that is not a multiple of 6.25 or 12.5 MHz, so a 184.32 MHz
        open fails. UHD names each TwinRX frontend "TwinRX RX0" or "TwinRX RX1".
    trap: the name is the frontend of the channel the truth read. An X3xx whose TwinRX sits
        behind another channel is not seen.
*/
inline bool frontendIsTwinRx(const DeviceTruth& t) { return t.frontend.starts_with("TwinRX"); }

// The one clock an X3xx with a TwinRX takes, in MHz.
inline constexpr double kTwinRxClockMHz = 200.0;

/*| contract: the master-clock picks to offer for a radio whose clock can be chosen, in MHz and
        ascending, the first entry a zero that means UHD chooses. A radio stating separate
        clocks is offered those clocks. A radio stating a span is offered the entries of
        masterClockPicksMHz inside it. A radio stating one clock is offered the clocks
        productClocksMHz states for its product at that clock, 200 MHz alone behind a TwinRX,
        and nothing where the table states none.
    frame: a span offers picks and not the whole range because a caller drawing a slider over
        it would offer clocks no rate needs.
    frame: the product is the motherboard name the truth read, or the product of the
        information map where no name was read.
    verified-by: controls.uhd-master-clock-ladder
    verified-by: controls.uhd-a-radio-stating-clocks-above-the-converter-picks
    verified-by: controls.uhd-a-product-table-offers-the-clocks-of-a-fixed-clock-radio
*/
inline std::vector<double> masterClockLadderMHz(const DeviceTruth& t) {
    if (t.mclkMaxHz <= t.mclkMinHz) {
        auto clocks = offersOneClockRate(t) ? productClocksMHz(t.model.empty() ? t.product : t.model, t.mclkMinHz) : std::vector<double>{};
        if (frontendIsTwinRx(t)) {
            std::erase_if(clocks, [](double mhz) { return mhz != kTwinRxClockMHz; });
        }
        if (clocks.empty()) {
            return {};
        }
        std::vector<double> out{0.0};
        out.insert(out.end(), clocks.begin(), clocks.end());
        return out;
    }
    std::vector<double> out{0.0};
    if (!t.mclkPoints.empty()) {
        for (const double hz : t.mclkPoints) {
            out.push_back(hz / 1e6);
        }
        return out;
    }
    for (const double mhz : masterClockPicksMHz()) {
        // Compared in MHz, so a pick that is exactly an end of the stated range is inside it:
        // scaling the pick up instead can miss by an ulp and drop the fastest clock.
        if (mhz >= t.mclkMinHz / 1e6 && mhz <= t.mclkMaxHz / 1e6) {
            out.push_back(mhz);
        }
    }
    return out.size() == 1UZ ? std::vector<double>{} : out;
}

// Run one read of the reader below. A read the device refuses leaves its field at the default.
template <typename Read>
void readOptional(Read&& read) {
    try {
        read();
    } catch (const std::exception&) { // a facility this model does not state
    }
}

// Whether the word a unit's EEPROM holds under gpsdo names a GPSDO.
inline bool namesGpsdo(std::string_view eepromGpsdo) { return eepromGpsdo == "internal" || eepromGpsdo == "onboard"; }

// The GPSDO the unit's EEPROM names; its body follows the sensor names below.
template <typename Usrp>
std::string eepromGpsdo(Usrp& usrp);

/*| contract: read one open device's control surface for one direction into truth, replacing
        it. Every read is optional, and every read but the firmware and FPGA version pair is
        guarded alone: a facility a model lacks leaves its field at the default, and a refused
        read costs its own field and no other. A gain element whose range or value is refused
        is left out, and the elements after it are read.
    frame: the one place that says what the truth is, so a probe of a stopped device and a
        running block's own record of the device it opened are the same record, and the receive
        record and the transmit record of one unit differ only where the daughterboard states
        the two separately. The receive block adds the three optional frontend facilities, which
        hang off the receive frontend alone. The sensor names are the two lists the sweep
        enumerates.
    trap: two reads under one guard lose the second when the first is refused. A filter range
        lost that way reads as a fixed filter and hides the BANDWIDTH control, and a gain
        element lost that way takes every element after it.
    verified-by: controls.uhd-a-refused-read-costs-its-own-field,
        controls.uhd-a-unit-states-the-sensors-it-lists
*/
template <typename Usrp>
void readTruthInto(Usrp& usrp, DeviceTruth& truth, Direction dir, std::size_t channel = 0UZ) {
    const bool rx       = dir == Direction::Receive;
    truth               = {};
    truth.linkBytesPerS = statedLinkBytesPerS(usrp);
    readOptional([&] {
        const auto info   = rx ? usrp.get_usrp_rx_info(channel) : usrp.get_usrp_tx_info(channel);
        truth.product     = info.get("mboard_id", "USRP");
        /*| trap: the named channel's frontend alone. A TwinRX in the other slot of an X3xx whose
                channel is another board is not seen, and a 184.32 MHz pick there fails one
                start, which then clears the pick. */
        truth.frontend    = info.get(rx ? "rx_subdev_name" : "tx_subdev_name", "");
        truth.serial      = info.get("mboard_serial", "");
        truth.fwVersion   = info.get("mboard_fw_version", "");
        truth.fpgaVersion = info.get("mboard_fpga_version", "");
    });
    readOptional([&] {
        const auto spec = rx ? usrp.get_rx_subdev_spec(0) : usrp.get_tx_subdev_spec(0);
        truth.subdev    = spec.size() <= channel ? std::string{} : spec.at(channel).db_name + ":" + spec.at(channel).sd_name;
    });
    readOptional([&] { truth.model = usrp.get_mboard_name(0); });
    /*| frame: the versions the information map leaves out. An N-series carries them on the
            motherboard node; a B2xx states them in the map above. */
    readOptional([&] {
        auto tree = usrp.get_device()->get_tree();
        for (const auto& [key, field] : {std::pair{"fw_version", &truth.fwVersion}, std::pair{"fpga_version", &truth.fpgaVersion}}) {
            const std::string path = std::string("/mboards/0/") + key;
            if (field->empty() && tree->exists(path)) {
                *field = tree->template access<std::string>(path).get();
            }
        }
    });
    std::vector<std::string> gainNames;
    readOptional([&] { gainNames = rx ? usrp.get_rx_gain_names(channel) : usrp.get_tx_gain_names(channel); });
    for (const std::string& g : gainNames) {
        readOptional([&] {
            const auto   r       = rx ? usrp.get_rx_gain_range(g, channel) : usrp.get_tx_gain_range(g, channel);
            const double current = rx ? usrp.get_rx_gain(g, channel) : usrp.get_tx_gain(g, channel);
            truth.gains.push_back({g, r.start(), r.stop(), r.step() > 0.0 ? r.step() : 1.0, current});
        });
    }
    readOptional([&] {
        const auto overall = rx ? usrp.get_rx_gain_range(channel) : usrp.get_tx_gain_range(channel);
        truth.gainMinDb    = overall.start();
        truth.gainMaxDb    = overall.stop();
        truth.gainStepDb   = overall.step() > 0.0 ? overall.step() : 1.0;
    });
    readOptional([&] { truth.antennas = rx ? usrp.get_rx_antennas(channel) : usrp.get_tx_antennas(channel); });
    readOptional([&] { truth.antenna = rx ? usrp.get_rx_antenna(channel) : usrp.get_tx_antenna(channel); });
    readOptional([&] {
        for (const auto& r : rx ? usrp.get_rx_freq_range(channel) : usrp.get_tx_freq_range(channel)) {
            truth.freqRanges.emplace_back(r.start(), r.stop());
        }
    });
    readOptional([&] {
        for (const auto& r : rx ? usrp.get_fe_rx_freq_range(channel) : usrp.get_fe_tx_freq_range(channel)) {
            truth.frontendRanges.emplace_back(r.start(), r.stop());
        }
    });
    readOptional([&] {
        const auto bw = rx ? usrp.get_rx_bandwidth_range(channel) : usrp.get_tx_bandwidth_range(channel);
        truth.bwMinHz = bw.start();
        truth.bwMaxHz = bw.stop();
    });
    readOptional([&] { truth.bwCurHz = rx ? usrp.get_rx_bandwidth(channel) : usrp.get_tx_bandwidth(channel); });
    std::optional<std::pair<double, double>> mclkRange;
    std::optional<double>                    mclkHz;
    readOptional([&] {
        const auto mclk      = usrp.get_master_clock_rate_range(0);
        mclkRange            = std::pair{mclk.start(), mclk.stop()};
        truth.mclkContinuous = mclk.size() == 1UZ && mclk.front().start() < mclk.front().stop();
        if (mclk.size() >= 2UZ && std::ranges::all_of(mclk, [](const ::uhd::range_t& r) { return r.start() == r.stop(); })) {
            for (const auto& r : mclk) {
                truth.mclkPoints.push_back(r.start());
            }
            std::ranges::sort(truth.mclkPoints);
        }
    });
    readOptional([&] {
        auto tree = usrp.get_device()->get_tree();
        if (tree->exists("/name")) {
            truth.deviceKind = tree->template access<std::string>("/name").get();
        }
    });
    readOptional([&] { mclkHz = usrp.get_master_clock_rate(0); });
    const auto clock = masterClockFrom(mclkRange, mclkHz);
    truth.mclkMinHz  = clock.minHz;
    truth.mclkMaxHz  = clock.maxHz;
    truth.mclkHz     = clock.hz;
    readOptional([&] {
        auto tree = usrp.get_device()->get_tree();
        if (tree->exists("/mboards/0/auto_tick_rate")) {
            truth.autoTickRate = tree->template access<bool>("/mboards/0/auto_tick_rate").get();
        }
    });
    readOptional([&] {
        for (const auto& r : rx ? usrp.get_rx_rates(channel) : usrp.get_tx_rates(channel)) {
            truth.rates.emplace_back(r.start(), r.stop());
        }
    });
    readOptional([&] { truth.clockSources = usrp.get_clock_sources(0); });
    readOptional([&] { truth.clockSource = usrp.get_clock_source(0); });
    readOptional([&] { truth.timeSources = usrp.get_time_sources(0); });
    readOptional([&] { truth.timeSource = usrp.get_time_source(0); });
    // One guard for the two lists, as sensorNamesOf() enumerates them: a refusal of either leaves the sweep no sensor.
    readOptional([&] {
        std::vector<std::string> mboard = usrp.get_mboard_sensor_names(0);
        truth.frontendSensors           = rx ? usrp.get_rx_sensor_names(channel) : usrp.get_tx_sensor_names(channel);
        truth.mboardSensors             = std::move(mboard);
        truth.gpsdoNamed                = namesGpsdo(eepromGpsdo(usrp));
    });
}

/*| role: the USRP handles this process has let go of and whose release has not finished.
    contract: releaseLater() takes the caller's references and drops them on a thread of its
        own. The caller returns at once. awaitReleases() returns once every release handed off
        before the call has ended, one that another caller is joining included.
    contract: every open in this process calls awaitReleases() first. A unit is exclusive, and
        two selectors can name one unit in different ways. A block's destructor returns
        without waiting. A caller that destroys the block at every stop gets the stop back as
        fast as a caller that keeps it.
    frame: a device is released when its last reference goes. A source and a sink sharing one
        unit through the vendor's own cache each hand their references here, and the unit is
        released once, by whichever thread drops the last one.
    measured: the release alone costs 1147 ms on an N210 and 16 ms on a B205mini, three runs
        each of the bench's open-time scenario.
    trap: the registry joins what is left when the process ends, and no release thread is
        destroyed while it runs. Every hand-off registers that join with std::atexit. The join
        then runs before the destructors of the vendor library's static objects, which the open
        behind the hand-off constructed after this registry. The registry's own destructor runs
        after theirs. A join left to it alone would run a release against a library already
        torn down.
    verified-by: sink.uhd-the-release-ends-before-the-library-at-exit
*/
class Releases {
public:
    static Releases& instance() {
        static Releases releases;
        return releases;
    }

    Releases()                           = default;
    Releases(const Releases&)            = delete;
    Releases& operator=(const Releases&) = delete;
    ~Releases() { awaitAll(); }

    template <typename... Handles>
    void releaseLater(Handles&&... handles) {
        {
            std::lock_guard lock(_mutex);
            _waiting.push_back({.number = _handedOff + 1U, .thread = std::thread([... held = std::move(handles)]() mutable { (held.reset(), ...); })});
            _unjoined.insert(++_handedOff);
        }
        std::atexit(+[] { Releases::instance().awaitAll(); });
    }

    /*| contract: join the releases no other caller has taken, then wait until every release
            numbered up to the last hand-off before the call has been joined, by this caller or
            by another.
        why: a caller that took the list and joins it holds releases a second caller cannot
            join. Returning on an empty list would let the second caller open a unit whose
            release is still running.
    */
    void awaitAll() {
        std::unique_lock    lock(_mutex);
        const std::uint64_t upTo  = _handedOff;
        std::vector<Release> taken = std::exchange(_waiting, {});
        lock.unlock();
        for (Release& r : taken) {
            r.thread.join();
        }
        lock.lock();
        for (const Release& r : taken) {
            _unjoined.erase(r.number);
        }
        _joined.notify_all();
        _joined.wait(lock, [this, upTo] { return _unjoined.empty() || *_unjoined.begin() > upTo; });
    }

private:
    struct Release {
        std::uint64_t number = 0U;
        std::thread   thread;
    };
    std::mutex              _mutex;
    std::condition_variable _joined;
    std::vector<Release>    _waiting;       // handed off and taken by no caller yet
    std::set<std::uint64_t> _unjoined;      // the numbers of the releases not yet joined
    std::uint64_t           _handedOff = 0U; // the number of the last hand-off
};

/*| contract: reset the given handles on a releasing thread and return at once. The caller's
        handles are empty afterwards. The thread resets them in the order given, the streamer
        before the device.
    verified-by: sink.uhd-a-release-runs-behind-the-stop
*/
template <typename... Handles>
void releaseLater(Handles&&... handles) {
    Releases::instance().releaseLater(std::move(handles)...);
}

/*| contract: return once every release this process handed off before the call has finished,
        whichever caller joins it. */
inline void awaitReleases() { Releases::instance().awaitAll(); }

/*| contract: put an open device on the rate a block writes for a request above zero, snapped
        by rateToWrite on the sc16 ladder the open address gives, and on the analog filter a
        block's rate applier derives from the rate held; then read the control surface of one
        direction into truth. A rate of zero leaves the device where it came up. A refused
        write is named on standard error under blockTag, and the surface is read where the
        device stands.
    why: UHD reaches a request a fixed clock does not divide by the nearest whole decimation
        and prints its own warning where that decimation is odd: an N210 asked for 8 MS/s
        runs 7.692 MS/s, decimation 13, where a block runs 8.333 MS/s.
    frame: a USRP states its coverage as the tuner's range widened by half the analog filter,
        within the digital converter's reach, and UHD clips a request outside it to the nearest
        edge. The filter therefore sets the coverage: a B205mini at 2 MS/s reaches 49 MHz on the
        2 MHz filter a block writes and 34 MHz on the 56 MHz filter the device comes up with.
    verified-by: controls.uhd-the-probe-reads-the-surface-the-block-runs-on
*/
template <typename Usrp>
void readSurfaceAtRate(Usrp& usrp, double sampleRateHz, DeviceTruth& truth, Direction dir, const std::string& kwargs, std::string_view blockTag) {
    const bool rx = dir == Direction::Receive;
    truth         = {};
    if (sampleRateHz > 0.0) {
        try {
            DeviceTruth atOpen;
            readTruthInto(usrp, atOpen, dir);
            const double want = rateToWrite(sampleRateHz, atOpen, clockInForceAtOpen(::uhd::device_addr_t(kwargs), atOpen), "sc16", dir, blockTag);
            if (rx) {
                usrp.set_rx_rate(want, 0);
            } else {
                usrp.set_tx_rate(want, 0);
            }
            const double held  = rx ? usrp.get_rx_rate(0) : usrp.get_tx_rate(0);
            const auto   range = rx ? usrp.get_rx_bandwidth_range(0) : usrp.get_tx_bandwidth_range(0);
            if (range.stop() > range.start()) {
                const double width = std::clamp(held, range.start(), range.stop());
                if (rx) {
                    usrp.set_rx_bandwidth(width, 0);
                } else {
                    usrp.set_tx_bandwidth(width, 0);
                }
            }
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[%s] probe set_%s_rate(%.0f): %s (the surface is read at the rate the device came up at)\n", std::string(blockTag).c_str(), rx ? "rx" : "tx", sampleRateHz, e.what());
        }
    }
    readTruthInto(usrp, truth, dir);
}

/*| contract: open the device briefly, while the graph is stopped, and read the control surface
        of one direction. False when the device cannot be opened. blockTag names the caller on
        standard error.
    frame: a rate above zero is written before the surface is read, so the tuner coverage and
        the rate ladder are the ones that will hold while the block runs. extra runs on the one
        open handle behind the shared read, for whatever a direction states beyond the shared
        record.
    trap: a USRP's coverage and its stated rate set both move with the master clock, and the
        master clock moves with the rate, so a probe taken at whatever rate the device came up
        at states limits the block will not honor. A B205mini states 42 to 6008 MHz at a 16 MHz
        master clock and 34 to 6016 MHz at a 32 MHz one.
*/
template <typename Extra = decltype([](::uhd::usrp::multi_usrp&, DeviceTruth&) {})>
bool probeTruth(const std::string& kwargs, double sampleRateHz, DeviceTruth& truth, Direction dir, std::string_view blockTag, Extra&& extra = {}) {
    try {
        awaitReleases();
        auto usrp = ::uhd::usrp::multi_usrp::make(::uhd::device_addr_t(kwargs));
        readSurfaceAtRate(*usrp, sampleRateHz, truth, dir, kwargs, blockTag);
        extra(*usrp, truth);
        return true;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[%s] probe(%s): %s\n", std::string(blockTag).c_str(), kwargs.c_str(), e.what());
        return false;
    }
}

/*| contract: write the reference and timing selections a caller asked for and leave the rest
        alone. Called with the block's control mutex held, from start() alone. blockTag names
        the caller on standard error.
    why: UHD states that reconfiguring the clock source affects the FPGA clocking and the
        timekeeping, that there should be no streaming operation while it happens, and that a
        device time set beforehand is most likely lost. Both writes therefore happen before the
        streamer exists and before the device time is set, and a write of either while the
        block runs is refused.
    trap: the device may move one selection when the other is written, so reading both back is
        the only certain statement of what the radio is running on.
*/
inline void applyReferenceSources(::uhd::usrp::multi_usrp& usrp, const std::string& wantClock, const std::string& wantTime, std::string_view blockTag) {
    for (const auto& [isClock, want] : {std::pair{true, wantClock}, std::pair{false, wantTime}}) {
        if (want.empty()) {
            continue;
        }
        try {
            if (isClock) {
                usrp.set_clock_source(want, 0);
            } else {
                usrp.set_time_source(want, 0);
            }
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[%s] set_%s_source(%s): %s (the device keeps the selection it had)\n", std::string(blockTag).c_str(), isClock ? "clock" : "time", want.c_str(), e.what());
        }
    }
}

/*| contract: whether the owner count of UHD's device object answers heldElsewhere on the
        motherboard named: true for a B2xx, the family the count is measured on, and false for
        every other model.
    measured: on a B210, the device object of a lone handle has two owners, counting the copy
        heldElsewhere reads. After a second open of the same unit, the first handle reads six
        and the second five.
    trap: an RFNoC radio (an X3xx, an N3xx or an X4xx) may hold more owners on a lone handle,
        and a count read there would take a lone block for one that shares the device. On those
        radios a block that shares the device is not detected. It writes its own reference and
        timing selection over the other block's, and the start compares only what the device
        runs afterwards.
    verified-by: controls.uhd-the-owner-count-is-read-on-a-b2xx-alone
*/
constexpr bool ownerCountMeasured(std::string_view model) { return model.starts_with("B2"); }

/*| contract: whether another handle in this process holds the device this handle opened, on a
        motherboard ownerCountMeasured names. False on every other motherboard and where the
        name cannot be read.
    trap: UHD hands a second open in one process the device already open, with the first open's
        keys, and the device runs the first open's master clock. A block on such a handle writes
        no reference or timing selection either: the device's selection belongs to the handle
        that opened it, and the start compares its own settings with what the device runs.
    trap: a probe of the control surface holds a handle of the same kind for the length of its
        open, and the count reads it as another block's.
    verified-by: controls.uhd-the-owner-count-is-read-on-a-b2xx-alone
*/
template <typename Usrp>
bool heldElsewhere(Usrp& usrp) {
    if constexpr (requires { usrp.get_device(); usrp.get_mboard_name(0); }) {
        try {
            return ownerCountMeasured(usrp.get_mboard_name(0)) && usrp.get_device().use_count() > 2;
        } catch (const std::exception&) {
            return false;
        }
    } else {
        return false;
    }
}

/*| contract: a rate or a master clock is met where the device runs it within this many hertz
        of the value asked.
    why: UHD's own test of a rate it did not meet is a difference of more than one sample per
        second, on which it warns. A rate is the master clock over a whole decimation, computed
        in double precision, so a met rate is equal to the request to far less than that.
*/
inline constexpr double kRunValueToleranceHz = 1.0;

/*| contract: the four values a start compares with what the device runs once the streamer
        exists: the reference and timing selections, the master clock and the rate. An empty
        selection and a zero clock are automatic and ask for nothing.
*/
struct RunValues {
    std::string clockSource{};
    std::string timeSource{};
    double      masterClockHz = 0.0;
    double      rateHz        = 0.0;
};

/*| contract: the values a device runs for one direction on the channel named. A selection the
        radio does not state reads empty, and a clock or rate it does not answer reads zero.
*/
template <typename Usrp>
RunValues runValuesOf(Usrp& usrp, Direction dir, std::size_t channel) {
    RunValues out;
    try {
        out.clockSource = usrp.get_clock_source(0);
    } catch (const std::exception&) {
    }
    try {
        out.timeSource = usrp.get_time_source(0);
    } catch (const std::exception&) {
    }
    out.masterClockHz = masterClockOf(usrp);
    try {
        out.rateHz = dir == Direction::Receive ? usrp.get_rx_rate(channel) : usrp.get_tx_rate(channel);
    } catch (const std::exception&) {
    }
    return out;
}

/*| contract: why a start fails where the device runs a value other than one the block asked
        for, or an empty string. Each value missed is named with the value asked and the value
        in force, busy where another block holds the device, and a value the device did not
        read is no conflict. joined is heldElsewhere of the block's handle.
    frame: a rate is asked for outright. A rate the block snapped to an entry of the clock's
        ladder misses the request and fails the start as well.
    verified-by: controls.uhd-a-start-names-each-value-the-device-does-not-run
*/
inline std::string runConflict(const RunValues& asked, const RunValues& running, bool joined) {
    std::string out;
    const auto  add = [&out](const std::string& line) { out += out.empty() ? line : "; " + line; };
    // A value another block runs is busy, one the device alone did not take is not supported.
    const auto missed = [joined](std::string_view name, std::string_view want, std::string_view have) {
        return joined ? std::format("{} {}: {}", name, want, text::busy(std::format("another block runs {}", have))) : std::format("{} {} {}", name, want, text::notSupported(std::format("device runs {}", have)));
    };
    for (const auto& [name, want, have] : {std::tuple{"clock_source", &asked.clockSource, &running.clockSource}, std::tuple{"time_source", &asked.timeSource, &running.timeSource}}) {
        if (!want->empty() && !have->empty() && *want != *have) {
            add(missed(name, *want, *have));
        }
    }
    if (asked.masterClockHz > 0.0 && running.masterClockHz > 0.0 && std::abs(asked.masterClockHz - running.masterClockHz) > kRunValueToleranceHz) {
        add(missed("master_clock_rate", std::format("{:.0f} Hz", asked.masterClockHz), std::format("{:.0f} Hz", running.masterClockHz)));
    }
    if (asked.rateHz > 0.0 && running.rateHz > 0.0 && std::abs(asked.rateHz - running.rateHz) > kRunValueToleranceHz) {
        add(missed("sample_rate", std::format("{:.0f} Hz", asked.rateHz), std::format("{:.0f} Hz at master clock {:.0f} Hz", running.rateHz, running.masterClockHz)));
    }
    return out;
}

/*| contract: a rate one DSP of the device has been set to: its direction, its channel and the
        rate.
*/
struct DspRate {
    Direction   dir     = Direction::Receive;
    std::size_t channel = 0UZ;
    double      hz      = 0.0;
};

/*| contract: the rates UHD's B2xx automatic master clock takes its least common multiple of:
        every receive and transmit DSP of the first motherboard whose rate has been written,
        read from the property tree. Empty where the device does not choose its own clock,
        where the tree states no such node and where the tree cannot be read.
    frame: UHD 4.9's b200_io_impl.cpp reads the same nodes, rate/set and rate/value under
        /mboards/0/rx_dsps and /mboards/0/tx_dsps. A rate stays set for as long as the device
        stays open, after the block that wrote it has stopped.
*/
template <typename Usrp>
std::vector<DspRate> autoClockRates(Usrp& usrp) {
    std::vector<DspRate> out;
    try {
        auto tree = usrp.get_device()->get_tree();
        if (!tree->exists("/mboards/0/auto_tick_rate") || !tree->template access<bool>("/mboards/0/auto_tick_rate").get()) {
            return out;
        }
        for (const Direction dir : {Direction::Receive, Direction::Transmit}) {
            const std::string root = dir == Direction::Receive ? "/mboards/0/rx_dsps" : "/mboards/0/tx_dsps";
            if (!tree->exists(root)) {
                continue;
            }
            for (const std::string& dsp : tree->list(root)) {
                const std::string path = root + "/" + dsp + "/rate";
                std::size_t       channel = 0UZ;
                if (std::from_chars(dsp.data(), dsp.data() + dsp.size(), channel).ec != std::errc{} || !tree->exists(path + "/set") || !tree->template access<bool>(path + "/set").get()) {
                    continue;
                }
                out.push_back({.dir = dir, .channel = channel, .hz = tree->template access<double>(path + "/value").get()});
            }
        }
    } catch (const std::exception&) {
        out.clear();
    }
    return out;
}

/*| contract: why a rate of hz on the block's channels in direction dir would overflow UHD's
        B2xx automatic master clock beside the rates set, or an empty string. The multiple takes
        hz and every rate set other than those of the block's own channels in dir, each rounded
        to a whole hertz as UHD rounds it, and is computed in 64 bits. asked is the block's
        request, named beside hz where the device coerced it. A zero hz asks nothing.
    why: UHD 4.9 takes that multiple in uint32_t when a rate is written and again when a
        streamer is built (b200_io_impl.cpp), and a library built with assertions aborts the
        process where it overflows. Two blocks of one graph can ask for such a pair, so the
        start fails with this message before UHD is asked. A 2 MS/s receive request beside a
        7.68 MS/s transmit rate passes at the write and is coerced to 1.981935 MS/s, whose
        multiple with 7.68 MS/s overflows when the streamer is built.
    frame: writeRate asks before each channel's write, with that channel alone in channels,
        so a channel the block wrote a moment before counts at the rate it landed on.
    verified-by: controls.uhd-a-rate-pair-past-the-automatic-clock-is-refused
    verified-by: uhd.a-rate-pair-past-the-automatic-clock-fails-the-start
*/
inline std::string autoClockOverflow(double asked, double hz, Direction dir, std::span<const std::size_t> channels, std::span<const DspRate> set) {
    constexpr std::uint64_t kLimit = std::numeric_limits<std::uint32_t>::max();
    const auto              whole  = [](double rate) { return static_cast<std::uint64_t>(std::floor(rate + 0.5)); };
    if (!(hz > 0.0) || whole(hz) > kLimit) {
        return {};
    }
    std::uint64_t multiple = whole(hz);
    std::string   beside;
    for (const DspRate& other : set) {
        if ((other.dir == dir && std::ranges::find(channels, other.channel) != channels.end()) || !(other.hz > 0.0) || whole(other.hz) > kLimit) {
            continue;
        }
        beside += std::format("{}{} rate {:.0f} Hz", beside.empty() ? "" : ", ", other.dir == Direction::Receive ? "receive" : "transmit", other.hz);
        if (multiple <= kLimit) {
            multiple = std::lcm(multiple, whole(other.hz));
        }
    }
    if (multiple <= kLimit) {
        return {};
    }
    const std::string rate = std::abs(hz - asked) > 0.5 ? std::format("{:.0f} Hz ({:.0f} Hz in force)", asked, hz) : std::format("{:.0f} Hz", asked);
    return std::format("sample_rate {} {}", rate, text::notSupported(std::format("{}; common master clock out of range", beside)));
}

/*| contract: the master clock UHD's B2xx picks for lcmHz, the least common multiple of the
        rates set, with n channels on a streamer: lcmHz times the largest power of two that
        keeps it at or below maxHz over n, where a power of two is taken as one once lcmHz
        reaches minHz. Zero where lcmHz passes maxHz over n, where UHD keeps the clock in force.
    frame: UHD 4.9's ad936x_manager get_auto_tick_rate, with the converter's clock range for
        minHz and maxHz.
    verified-by: controls.uhd-a-rate-that-moves-the-shared-clock-is-refused
*/
inline double autoClockChoice(double lcmHz, std::size_t n, double minHz, double maxHz) {
    const double top = maxHz / static_cast<double>(std::max(n, 1UZ));
    if (!(lcmHz > 0.0) || lcmHz > top + 0.1) {
        return 0.0;
    }
    std::int32_t multiplier = std::int32_t{1} << static_cast<std::int32_t>(std::log2(top / lcmHz));
    if (multiplier == 2 && lcmHz >= minHz) {
        multiplier = 1;
    }
    return lcmHz * multiplier;
}

/*| contract: why the write of hz to channels[at] in direction dir on a shared B2xx would leave
        the automatic master clock of clockHz unmet or moved, or an empty string. The rates set
        are read as autoClockRates reads them, and the clock range is the converter's. The
        overflow autoClockOverflow names comes first. A device whose rates set are all the
        block's own channels in dir holds no other block's rate, and is not checked.
    frame: UHD picks the clock for the rates set with as many channels as the widest streamer
        open on the device, and again for the block's own channel count when its streamer is
        built. The streamer channel count of another block is not read: it is the count whose
        choice for the rates set is the clock in force, and both counts where neither or both
        are. The write and the build are checked here, before anything is written.
    why: a write that moves the clock moves it under the block that runs on it, and the clock
        change resets that block's analog filter, its gain control and its tune. A rate the
        clock does not reach would be coerced and fail the start's comparison after the write.
    verified-by: controls.uhd-a-rate-that-moves-the-shared-clock-is-refused
    verified-by: uhd.a-rate-that-moves-the-shared-clock-fails-the-start
*/
inline std::string autoClockRefusal(double asked, double hz, Direction dir, std::span<const std::size_t> channels, std::size_t at, std::span<const DspRate> set, double clockHz, double minHz, double maxHz) {
    const std::size_t channel = channels[at];
    if (std::string overflow = autoClockOverflow(asked, hz, dir, std::span<const std::size_t>(&channel, 1UZ), set); !overflow.empty()) {
        return overflow;
    }
    const auto ownChannel = [dir, channels](const DspRate& r) { return r.dir == dir && std::ranges::find(channels, r.channel) != channels.end(); };
    if (!(clockHz > 0.0) || !(maxHz > 0.0) || !(hz > 0.0) || std::ranges::all_of(set, ownChannel)) {
        return {};
    }
    constexpr std::uint64_t kLimit   = std::numeric_limits<std::uint32_t>::max();
    const auto              whole    = [](double rate) { return static_cast<std::uint64_t>(std::floor(rate + 0.5)); };
    const auto              multiple = [&](bool withHz, auto&& skip) {
        std::uint64_t m = withHz ? whole(hz) : 1U;
        for (const DspRate& r : set) {
            if (!skip(r) && r.hz > 0.0 && m <= kLimit) {
                m = std::lcm(m, whole(r.hz));
            }
        }
        return m <= kLimit ? static_cast<double>(m) : 0.0;
    };
    const auto close = [clockHz](double hzOf) { return hzOf > 0.0 && std::abs(hzOf - clockHz) <= kRunValueToleranceHz; };

    std::vector<std::size_t> counts;
    const double             inForce = multiple(false, [](const DspRate&) { return false; });
    for (const std::size_t n : {1UZ, 2UZ}) {
        if (close(autoClockChoice(inForce, n, minHz, maxHz))) {
            counts.push_back(n);
        }
    }
    if (counts.empty()) {
        counts = {1UZ, 2UZ};
    }
    std::string beside;
    for (const DspRate& r : set) {
        if (!ownChannel(r) && r.hz > 0.0) {
            beside += std::format("{}{} rate {:.0f} Hz", beside.empty() ? "" : ", ", r.dir == Direction::Receive ? "receive" : "transmit", r.hz);
        }
    }
    const auto moved = [&](double to) {
        return std::format("sample_rate {:.0f} Hz on {} channel{}: {}", asked, channels.size(), channels.size() == 1UZ ? "" : "s",
                           text::busy(std::format("master clock {:.0f} Hz, needs {:.0f} Hz; {}", clockHz, to, beside)));
    };
    const double written = multiple(true, [dir, channel](const DspRate& r) { return r.dir == dir && r.channel == channel; });
    const double built   = multiple(true, ownChannel);
    for (const std::size_t n : counts) {
        if (const double to = autoClockChoice(written, n, minHz, maxHz); !(to > 0.0)) {
            return std::format("sample_rate {:.0f} Hz: {}", asked, text::busy(std::format("master clock {:.0f} Hz; {}", clockHz, beside)));
        } else if (!close(to)) {
            return moved(to);
        }
        if (const double to = autoClockChoice(built, std::max(channels.size(), n), minHz, maxHz); to > 0.0 && !close(to)) {
            return moved(to);
        }
    }
    return {};
}

/*| contract: autoClockRefusal over the device usrp holds: the rates set as autoClockRates
        reads them, the clock in force and the clock range the device states.
*/
template <typename Usrp>
std::string autoClockRefusalOf(Usrp& usrp, double asked, double hz, Direction dir, std::span<const std::size_t> channels, std::size_t at) {
    const std::vector<DspRate> set = autoClockRates(usrp);
    if (set.empty()) {
        return {};
    }
    double minHz = 0.0, maxHz = 0.0;
    try {
        const auto range = usrp.get_master_clock_rate_range(0);
        minHz            = range.start();
        maxHz            = range.stop();
    } catch (const std::exception&) {
        return {};
    }
    return autoClockRefusal(asked, hz, dir, channels, at, set, masterClockOf(usrp), minHz, maxHz);
}

/*| contract: the line naming the values in force that the block left automatic: an empty
        selection or a zero clock. Empty where the block asked for every one.
*/
inline std::string automaticInForceLine(const RunValues& asked, const RunValues& running, std::string_view blockTag) {
    std::string parts;
    const auto  add = [&parts](const std::string& part) { parts += parts.empty() ? part : ", " + part; };
    if (asked.clockSource.empty() && !running.clockSource.empty()) {
        add("clock source " + running.clockSource);
    }
    if (asked.timeSource.empty() && !running.timeSource.empty()) {
        add("time source " + running.timeSource);
    }
    if (!(asked.masterClockHz > 0.0) && running.masterClockHz > 0.0) {
        add(std::format("master clock {:.0f} Hz", running.masterClockHz));
    }
    return parts.empty() ? std::string{} : std::format("[{}] the device runs {}", blockTag, parts);
}

/*| contract: put channel 0 of one direction on the frontend a subdevice spec names, "A:B" for
        frontend B in slot A, and answer the failure the device gave, or an empty string. An
        empty spec writes nothing and leaves the device's own. Called with the block's control
        mutex held, from start() alone, after the reference sources and before the surface is
        read and the streamer is built.
    why: the spec decides which frontend every control call on channel 0 and every channel of
        a streamer reach. A surface read before the write states the frontend the device opened
        on, and a streamer built before it streams from that frontend.
    trap: a spec the device refuses fails the start. A start that went on would receive from,
        or transmit into, a connector the caller did not choose.
    verified-by: controls.uhd-a-subdevice-spec-is-written-before-the-surface
*/
template <typename Usrp>
std::string applySubdevSpec(Usrp& usrp, Direction dir, const std::string& spec) {
    if (spec.empty()) {
        return {};
    }
    const bool rx = dir == Direction::Receive;
    try {
        const ::uhd::usrp::subdev_spec_t parsed(spec);
        if (rx) {
            usrp.set_rx_subdev_spec(parsed, 0);
        } else {
            usrp.set_tx_subdev_spec(parsed, 0);
        }
    } catch (const std::exception& e) {
        return text::callFailed(std::format("set_{}_subdev_spec {}", rx ? "rx" : "tx", spec), e.what());
    }
    return {};
}

// ---- the control surface both directions state ---------------------------------------------

// The gain element names a truth record holds, joined with commas, for a refusal.
inline std::string gainElementNames(const DeviceTruth& t) {
    std::vector<std::string> names;
    for (const auto& g : t.gains) {
        names.push_back(g.name);
    }
    return names.empty() ? std::string("none") : text::join(names);
}

// The gain element names a truth record holds, as one printable list.
inline std::string gainElementList(const DeviceTruth& t) {
    std::string names;
    for (const auto& g : t.gains) {
        names += " " + g.name;
    }
    return names.empty() ? std::string(" none") : names;
}

/*| contract: whether a gain write may name element on a device stating truth: the empty name,
        which is the overall gain UHD distributes across the elements itself, and every element
        the device lists. A name the device does not list is refused and named on standard
        error under blockTag, beside the names the device gave.
    why: the element names are a property of the model and the daughterboard — one PGA on a
        B2xx, an ADC pair and a PGA0 on an N-series with a WBX — so a name written into a
        caller cannot be right for both, and UHD refuses the one that is wrong rather than
        doing something near it.
    verified-by: sink.uhd-the-check-refuses-what-the-unit-does-not-take
*/
inline bool gainElementNamed(const DeviceTruth& t, const std::string& element, std::string_view blockTag) {
    if (element.empty() || std::ranges::any_of(t.gains, [&element](const DeviceTruth::GainElement& g) { return g.name == element; })) {
        return true;
    }
    std::fprintf(stderr, "[%s] this radio has no gain element \"%s\"; it names%s\n", std::string(blockTag).c_str(), element.c_str(), gainElementList(t).c_str());
    return false;
}

/*| contract: a gain brought inside the range the open device states, and the low end of that
        range for a value that is not a number whatever range is stated. A finite request for a
        device stating no usable range, its ends equal or reversed, is left as it stands.
    frame: the low end is the one the truth record carries, and its default for a frontend that
        states no overall range is 0.0 rather than a figure the device gave. Every USRP frontend
        read here, in either direction, floors at 0 dB, so the two agree on this bench and the
        answer is the record's either way.
    why: UHD coerces a gain past the frontend's range without refusing it, so a request of
        200 dB reaches the device's maximum with only the read-back to say so. The family bounds
        a control at the device everywhere else.
    trap: the test for a value that is not a number comes first. A frontend stating no overall
        range and a gain element whose ends are equal — a fixed stage — both reach the
        unusable-range branch, and a NaN passed through it reaches the device.
    verified-by: sink.uhd-bounds-the-transmit-gain-at-the-device
*/
inline double boundedGainDb(double requestDb, double minDb, double maxDb) {
    if (requestDb != requestDb) {
        return minDb;
    }
    if (!(maxDb > minDb)) {
        return requestDb;
    }
    return std::clamp(requestDb, minDb, maxDb);
}

/*| contract: a gain write bounded by the range truth states for element, and by the overall
        range for the empty name, which is the overall gain. A write the bound moved is named
        on standard error under blockTag. A name the truth does not list is left as it stands:
        gainElementNamed refuses it.
    verified-by: controls.uhd-the-overall-gain-writes-through-its-setting
    verified-by: controls.uhd-an-element-gain-is-written-through-its-setting
    verified-by: controls.uhd-a-bounded-gain-is-written-back
*/
inline double boundedGainFor(const DeviceTruth& t, const std::string& element, double dB, std::string_view blockTag) {
    double lo = t.gainMinDb;
    double hi = t.gainMaxDb;
    if (!element.empty()) {
        const auto it = std::ranges::find_if(t.gains, [&element](const DeviceTruth::GainElement& g) { return g.name == element; });
        if (it == t.gains.end()) {
            return dB;
        }
        lo = it->min;
        hi = it->max;
    }
    const double bounded = boundedGainDb(dB, lo, hi);
    if (!(bounded == dB)) {
        std::fprintf(stderr, "[%s] the gain %.1f dB%s%s is outside this radio's %.1f to %.1f dB; %.1f dB is used\n", std::string(blockTag).c_str(), dB, element.empty() ? "" : " on ", element.c_str(), lo, hi, bounded);
    }
    return bounded;
}

/*| contract: one range control per gain element the truth names, each defaulting to what the
        element held when the device was read. Each names setting, the block's map of element
        gains, and the element's own name as its key there.
*/
inline std::vector<ControlDesc> gainElementControls(const DeviceTruth& t, std::string_view setting) {
    std::vector<ControlDesc> out;
    for (const auto& g : t.gains) {
        ControlDesc c;
        c.id       = g.name;
        c.label    = g.name;
        c.unit     = "dB";
        c.kind     = 0;
        c.min      = g.min;
        c.max      = g.max;
        c.step     = g.step;
        c.defValue = g.current;
        c.isGain   = true;
        c.setting  = std::string(setting);
        c.element  = g.name;
        out.push_back(std::move(c));
    }
    return out;
}

/*| contract: the analog filter width to ask for at a rate, inside the range the device states.
        A device stating no range, its ends equal or reversed, leaves the rate as it stands.
    verified-by: sink.uhd-antenna-and-bandwidth
*/
inline double bandwidthFor(double rateHz, double minHz, double maxHz) { return maxHz > minHz ? std::clamp(rateHz, minHz, maxHz) : rateHz; }

/*| contract: the analog filter width to ask for at a rate under an LO offset: the rate plus
        twice the offset's size, inside the range the device states. An offset of zero asks
        for the rate.
    why: the filter is centered on the RF frontend, and the band the host streams sits the
        offset away from it.
    measured: a B205mini at 2 MS/s and 915 MHz, on its terminated port at 70 dB, with a 2 MHz
        filter. Under a 1 MHz offset the noise floor of the half band away from the frontend
        fell 2.6 to 9.3 dB against no offset. With a 4 MHz filter it sat within 1.2 dB of the
        floor with no offset, outside the two bins beside the center, where the run with no
        offset carries the DC spur.
    verified-by: controls.uhd-the-filter-widens-by-the-lo-offset
*/
inline double offsetBandwidthFor(double rateHz, double loOffsetHz, double minHz, double maxHz) { return bandwidthFor(rateHz + 2.0 * std::abs(loOffsetHz), minHz, maxHz); }

/*| contract: the BANDWIDTH control for the analog filter truth states, in hertz, the unit of
        the bandwidth setting it names, or nothing for
        a fixed filter. heldBandwidthHz above zero carries the width the filter holds on a
        running block and becomes the default there; zero leaves the default at the
        rate-derived value the rate applier programs, the only value a caller drawing a surface
        for a stopped device has.
    frame: the analog filter is a control only where the frontend states a range with room in
        it. A range whose ends are equal is a fixed filter: the descriptor kinds carry no
        read-only form, so stating it would draw a slider a caller can move with nothing behind
        it. The width itself reaches a caller through the truth's bwCurHz and each block's
        analogBandwidthHz().
    measured: a WBX states 40 MHz to 40 MHz and holds 40 MHz whatever is written.
*/
inline std::optional<ControlDesc> bandwidthControl(const DeviceTruth& t, const TruthContext& ctx, double heldBandwidthHz) {
    if (!(t.bwMaxHz > t.bwMinHz)) {
        return std::nullopt;
    }
    ControlDesc c;
    c.id          = "BANDWIDTH";
    c.label       = "Analog BW";
    c.unit        = "Hz";
    c.kind        = 0;
    c.min         = t.bwMinHz;
    c.max         = t.bwMaxHz;
    c.step        = 1e5;
    c.isGain      = false;
    c.defValue    = heldBandwidthHz > 0.0 ? std::clamp(heldBandwidthHz, t.bwMinHz, t.bwMaxHz) : bandwidthFor(ctx.sampleRate, t.bwMinHz, t.bwMaxHz);
    c.rateDerived = true;
    c.setting     = "bandwidth";
    c.reading     = kCurrentBandwidthSensor;
    return c;
}

// ---- the appliers both directions run ------------------------------------------------------

/*| contract: write the analog filter through write where hz is not the value already in
        written, and keep what the device settled on, read through readBack, in heldHz. A write
        the device refuses is named on standard error under blockTag and leaves heldHz at zero,
        so the width a block states is none until a write lands, and written where it was.
    why: UHD coerces a bandwidth to the nearest valid value, so on a frontend whose filter
        ladder is stepped the device can settle below the request and a descriptor built from
        the request would state a filter the hardware does not have.
    trap: a throw let out of here reaches a settings handler, and an exception raised there
        becomes a scheduler exception that ends the graph over one refused control write.
    measured: a B205mini's filter is continuous from 200 kHz to 56 MHz. Its receive side takes
        0.5, 2 and 3.7 MHz exactly and its transmit side 200 kHz and 1 MHz, and 80 MHz settles
        at 56 MHz on both.
    verified-by: controls.uhd-a-refused-filter-write-states-no-width
*/
template <typename Write, typename ReadBack>
void applyBandwidthWith(double hz, std::optional<double>& written, double& heldHz, Write&& write, ReadBack&& readBack, Direction dir, std::string_view blockTag) {
    if (!writeNeeded(written, hz)) {
        return;
    }
    try {
        write(hz);
        written = hz;
        heldHz  = readBack();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[%s] set_%s_bandwidth(%.0f): %s (continuing)\n", std::string(blockTag).c_str(), dir == Direction::Receive ? "rx" : "tx", hz, e.what());
        heldHz = 0.0;
    }
}

// The same write on one open device as writeRate makes it, to every channel listed.
template <typename Usrp>
void applyBandwidth(Usrp& usrp, Direction dir, double hz, std::optional<double>& written, double& heldHz, std::string_view blockTag, std::span<const std::size_t> channels = kFirstChannel) {
    applyBandwidthWith(
        hz, written, heldHz,
        [&usrp, dir, channels](double w) {
            for (const std::size_t ch : channels) {
                if (dir == Direction::Receive) {
                    usrp.set_rx_bandwidth(w, ch);
                } else {
                    usrp.set_tx_bandwidth(w, ch);
                }
            }
        },
        [&usrp, dir, channels] { return dir == Direction::Receive ? usrp.get_rx_bandwidth(channels.front()) : usrp.get_tx_bandwidth(channels.front()); }, dir, blockTag);
}

/*| contract: replace ranges with the coverage the device states now for one direction, and keep
        the last statement when the device cannot be asked or states none.
    invariant: it runs behind every rate write, because a USRP's coverage moves with the rate and a
        request legal at one rate is outside the radio at another.
*/
template <typename Usrp>
void refreshFreqRanges(Usrp& usrp, Direction dir, std::vector<std::pair<double, double>>& ranges, std::string_view blockTag, std::size_t channel = 0UZ) {
    try {
        std::vector<std::pair<double, double>> stated;
        for (const auto& r : dir == Direction::Receive ? usrp.get_rx_freq_range(channel) : usrp.get_tx_freq_range(channel)) {
            stated.emplace_back(r.start(), r.stop());
        }
        if (!stated.empty()) {
            ranges = std::move(stated);
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[%s] get_%s_freq_range: %s (the coverage last stated is kept)\n", std::string(blockTag).c_str(), dir == Direction::Receive ? "rx" : "tx", e.what());
    }
}

/*| contract: whether a stop arrived while a start was opening the device: the block has left
        its active states and is not merely initialized. A start that reads true releases the
        device it opened and returns before it claims a streamer, so the teardown behind it
        stays trivial.
    frame: multi_usrp::make takes seconds, a B2xx loading its firmware and FPGA image, which is
        the window a stop request lands in.
*/
inline bool stopArrivedDuringOpen(gr::lifecycle::State state) { return !gr::lifecycle::isActive(state) && state != gr::lifecycle::State::INITIALISED; }

// ---- the reference -------------------------------------------------------------------------

// How long a start waits for an external reference to come up, in milliseconds.
inline constexpr double kRefLockLimitMs = 1500.0;

// A live predicate that never falls, for a wait nothing ends early.
struct AlwaysLive {
    bool operator()() const { return true; }
};

/*| contract: poll locked() until it answers true, the limit passes or live() answers false, and
        answer whether it locked and how long the wait took in milliseconds. live is read before
        every poll, so a stop ends the wait inside one poll.
    why: a stream started before the reference has come up is disciplined by nothing for its
        first samples, and the radio gives no other sign. The wait is bounded because a
        reference that is not there never arrives, and a stream refused for that is worse than
        one started unlocked and said so.
    measured: a B205mini told to run on an external reference with nothing attached never locks,
        so the wait costs its whole limit.
    verified-by: controls.uhd-reference-lock-wait-is-bounded
*/
template <typename Locked, typename Live = AlwaysLive>
std::pair<bool, double> waitForRefLock(Locked&& locked, double limitMs, double pollMs = 25.0, Live&& live = Live{}) {
    const auto start  = std::chrono::steady_clock::now();
    const auto waited = [&start] { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count(); };
    for (;;) {
        if (!live()) {
            return {false, waited()};
        }
        if (locked()) {
            return {true, waited()};
        }
        if (waited() >= limitMs) {
            return {false, waited()};
        }
        std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(pollMs));
    }
}

// What a start's wait for the reference found: whether it waited at all, whether the reference
// locked, whether a stop ended the wait, and how long the wait took in milliseconds.
struct ReferenceWait {
    bool   waited   = false;
    bool   locked   = false;
    bool   stopped  = false;
    double waitedMs = 0.0;
};

/*| contract: on a clock source other than internal, poll the device's ref_locked sensor for at
        most limitMs and say what happened on standard error under blockTag; on an internal
        clock, or a radio that states no clock source, do not wait at all. A live() that answers
        false ends the wait at the next poll, and the line says a stop ended it. Called from a
        start before the stream begins, off the graph thread, so the wait costs no sample.
    why: a transmitter started on an external reference that has not locked radiates off
        frequency for up to the lock time, with nothing said, as a receiver hears off
        frequency.
    verified-by: sink.uhd-waits-for-the-reference
    why: an internal clock is the radio's own and is locked by construction, and a reference
        sensor that reads unlocked there is reporting the absence of an external reference
        rather than a fault.
    measured: a B205mini on external with nothing attached spends the whole 1500 ms and streams
        anyway.
*/
template <typename Usrp, typename Live = AlwaysLive>
ReferenceWait waitForReference(Usrp& usrp, std::string_view blockTag, double limitMs = kRefLockLimitMs, double pollMs = 25.0, Live&& live = Live{}) {
    try {
        if (usrp.get_clock_source(0) == "internal") {
            return {};
        }
    } catch (const std::exception&) {
        return {}; // a radio that states no clock source has no reference to wait for
    }
    const auto [locked, waitedMs] = waitForRefLock(
        [&usrp]() -> bool {
            try {
                return usrp.get_mboard_sensor("ref_locked", 0).to_bool();
            } catch (const std::exception&) {
                return false;
            }
        },
        limitMs, pollMs, live);
    if (!locked && !live()) {
        std::fprintf(stderr, "[%s] a stop ended the wait for the reference after %.0f ms\n", std::string(blockTag).c_str(), waitedMs);
        return {.waited = true, .locked = false, .stopped = true, .waitedMs = waitedMs};
    }
    std::fprintf(stderr, "[%s] the reference %s after %.0f ms%s\n", std::string(blockTag).c_str(), locked ? "locked" : "did not lock", waitedMs, locked ? "" : "; the stream starts anyway");
    return {.waited = true, .locked = locked, .waitedMs = waitedMs};
}

// ---- the device's sensors ------------------------------------------------------------------

/*| contract: a person's name for a sensor UHD names tersely, by the sensor's id, and empty for
        every other id. A sensor this does not name keeps the name the device gives it.
*/
inline std::string_view operatorLabel(std::string_view id) {
    if (id == "ref_locked") {
        return "Reference lock";
    }
    if (id == "lo_locked") {
        return "LO lock";
    }
    if (id == "mimo_locked") {
        return "MIMO lock";
    }
    if (id == "gps_locked") {
        return "GPS lock";
    }
    if (id == "temp") {
        return "Temperature";
    }
    return {};
}

/*| frame: the fields of a GPSDO's gps_servo record that say how far its discipline has got:
        the seconds its servo has tracked, the phase of the oscillator against the GPS pulse in
        nanoseconds, the servo state and the health word. The record is nine fields separated
        by spaces: the date as YY-MM-DD, the tracking seconds, the DAC word, the phase in ns, the
        frequency error, two satellite counts, the state and the health word in hexadecimal.
    measured: the LC_XO GPSDO of a B210 reads "26-10-12 636 56399 -223.18 -3.35E-10 12 8 6 0x0"
        after more than ten minutes with no stream, "06-01-01 0 56367 0.00 1.00E-08 0 0 0 0x28"
        for tens of seconds after it boots, the date being its own epoch, and state 2 with health
        0x8 while it begins tracking. gps_locked reads true within seconds of a boot, so these
        fields alone say whether the warm-up is over.
*/
struct GpsServo {
    std::int64_t  trackingS = 0;
    double        phaseNs   = 0.0;
    int           state     = 0;
    std::uint32_t health    = 0;
};

/*| contract: the servo fields of a gps_servo record, or nothing where the text is not a
        record of nine fields whose first is a date and whose tracking seconds, phase, state and
        health parse whole.
    verified-by: controls.uhd-parses-the-gps-servo-record
*/
inline std::optional<GpsServo> gpsServoFrom(std::string_view text) {
    std::vector<std::string_view> fields;
    for (auto word : std::views::split(text, ' ')) {
        if (!word.empty()) {
            fields.emplace_back(word.begin(), word.end());
        }
    }
    if (fields.size() != 9UZ) {
        return std::nullopt;
    }
    const std::string_view date = fields[0];
    const bool isDate = date.size() == 8UZ && date[2] == '-' && date[5] == '-' && std::ranges::all_of(std::array{0, 1, 3, 4, 6, 7}, [date](int i) { return date[static_cast<std::size_t>(i)] >= '0' && date[static_cast<std::size_t>(i)] <= '9'; });
    const auto whole = [](std::string_view f, auto& into, int base = 10) {
        const auto [ptr, ec] = std::from_chars(f.data(), f.data() + f.size(), into, base);
        return ec == std::errc{} && ptr == f.data() + f.size();
    };
    GpsServo         servo;
    std::string_view health = fields[8];
    if (health.starts_with("0x") || health.starts_with("0X")) {
        health.remove_prefix(2);
    }
    const auto phase = std::from_chars(fields[3].data(), fields[3].data() + fields[3].size(), servo.phaseNs);
    if (!isDate || !whole(fields[1], servo.trackingS) || phase.ec != std::errc{} || phase.ptr != fields[3].data() + fields[3].size() || !whole(fields[7], servo.state) || !whole(health, servo.health, 16)) {
        return std::nullopt;
    }
    return servo;
}

/*| contract: the readings a parsed gps_servo record adds beside the record itself, each one
        field as a number: gps_servo_state, the state; gps_servo_health, the health word, both
        good where the health word is zero; gps_phase_offset in ns; and gps_servo_tracking in
        seconds. None of the four is brief, since the record they come from is not.
    verified-by: controls.uhd-parses-the-gps-servo-record
*/
inline std::vector<SensorReading> gpsServoReadings(const GpsServo& servo) {
    const bool healthy = servo.health == 0U;
    return {
        {.id = "gps_servo_state", .label = "GPS servo state", .value = std::format("{}", servo.state), .good = healthy, .brief = false, .number = static_cast<double>(servo.state)},
        {.id = "gps_servo_health", .label = "GPS servo health", .value = std::format("0x{:x}", servo.health), .good = healthy, .brief = false, .number = static_cast<double>(servo.health)},
        {.id = "gps_phase_offset", .label = "GPS phase offset", .value = std::format("{:.2f} ns", servo.phaseNs), .good = true, .brief = false, .number = servo.phaseNs, .unit = "ns"},
        {.id = "gps_servo_tracking", .label = "GPS servo tracking", .value = std::format("{} s", servo.trackingS), .good = true, .brief = false, .number = static_cast<double>(servo.trackingS), .unit = "s"},
    };
}

// One UHD sensor value as the generic reading the sensor seam publishes.
inline SensorReading toReading(const std::string& id, const ::uhd::sensor_value_t& sv) {
    SensorReading r;
    r.id                        = id;
    const std::string_view name = operatorLabel(id);
    r.label                     = name.empty() ? sv.name : std::string(name);
    // A boolean sensor carries its state word in unit ("locked"/"unlocked") and "true"/"false"
    // in value; every other type carries the quantity in value and a real unit beside it.
    if (sv.type == ::uhd::sensor_value_t::BOOLEAN) {
        r.value = sv.unit;
        r.good  = sv.to_bool();
        r.state = r.good;
    } else {
        r.value = sv.unit.empty() ? sv.value : sv.value + " " + sv.unit;
        r.unit  = sv.unit;
        if (sv.type == ::uhd::sensor_value_t::INTEGER) {
            r.number = static_cast<double>(sv.to_int());
        } else if (sv.type == ::uhd::sensor_value_t::REALNUM) {
            r.number = sv.to_real();
        }
    }
    // A free-form string sensor is a multi-field record (NMEA, servo status).
    r.brief = sv.type != ::uhd::sensor_value_t::STRING;
    return r;
}

/*| contract: append one reading per name, the motherboard set first, calling read(name,
        isMboard) for each and live() before each. A reading whose id is already in out is
        dropped. Returns whether the sweep ran to completion.
    invariant: the motherboard set goes first and so wins an id collision with a frontend
        sensor of the same id. One id always denotes one reading.
    trap: a read that throws is skipped rather than failing the sweep: a GPSDO that has just
        been unplugged should not blank the frontend's lock indicator. live() answering false
        abandons the sweep and empties out, because a reading set missing half its entries
        reads as sensors that have disappeared rather than as a sweep that was cut short.
    why: rechecking between every read, rather than once at the top, bounds a waiting caller's
        delay to one read instead of a whole sweep.
*/
template <typename ReadFn, typename LiveFn>
bool sweepSensors(std::vector<SensorReading>& out, const std::vector<std::string>& mboardNames, const std::vector<std::string>& frontendNames, ReadFn&& read, LiveFn&& live) {
    for (const auto* names : {&mboardNames, &frontendNames}) {
        const bool mboard = names == &mboardNames;
        for (const std::string& n : *names) {
            if (!live()) {
                out.clear();
                return false;
            }
            try {
                SensorReading r = read(n, mboard);
                if (std::ranges::none_of(out, [&r](const SensorReading& had) { return had.id == r.id; })) {
                    out.push_back(std::move(r));
                }
            } catch (const std::exception&) { // sensor gone or unreadable this tick
            }
        }
    }
    return true;
}

/*| frame: how long one sensor read may take and still belong in a sweep a caller repeats every
        second or two. Thirteen readings at this bound are a fifth of one poll.
*/
inline constexpr double kBriefSensorLimitMs = 5.0;

/*| frame: which sensors a sweep reads. Brief leaves out the ones the start measured as slow and
        reads the rest; Full reads every sensor the device publishes.
    why: a caller polling for a lock indicator wants a cheap answer several times a second, and
        a caller drawing a GPSDO's own records wants all of them and can afford to ask less
        often. One sweep cannot be both.
*/
enum class SensorSweep { Full, Brief };

// The sensor names one open device publishes, the motherboard's and one direction's frontend's,
// the ids among them one poll can afford, and whether a GPSDO the unit is fitted with is missing
// from them. A USRP's sensor set is fixed while it stays open.
struct SensorNames {
    std::vector<std::string> mboard;
    std::vector<std::string> frontend;
    std::vector<std::string> brief;
    bool                     gpsdoUndetected = false;
    std::size_t              channel         = 0UZ; // the channel the frontend sensors are read on
    std::vector<std::size_t> others{};              // each running channel past it, whose channel sensors are read too
};

/*| contract: whether the unit's EEPROM names a GPSDO, "internal" or "onboard", while the open
        device publishes no motherboard sensor whose name starts with gps_.
    why: UHD looks for an N-series GPSDO at the open only while the unit's firmware does not
        hold UHD's do-not-look mark. UHD writes that mark itself, after an open that found no
        GPSDO and after an open that could not identify the unit, and the mark stays until the
        unit is power-cycled. Every open until then comes up with no GPS sensor, with gpsdo
        among neither the clock nor the time sources, and with no line saying so.
    trap: the predicate holds in three states it cannot tell apart: UHD skipped the search,
        UHD searched and the GPSDO did not answer, or the EEPROM names a GPSDO the unit does
        not carry. UHD logs its GPSDO detection at an open that searches, and a power cycle
        makes it search again.
    trap: an open that could not identify the unit writes the mark as well. A GPSDO UHD found
        at every earlier open is then missing from every later one until the power cycle.
    measured: a read of sensorNamesOf and of the property tree through the source's own handle,
        on an N210 whose EEPROM names an internal GPSDO and at an open where UHD logged no GPSDO
        detection, listed mimo_locked and ref_locked alone as motherboard sensors, and
        internal, external and mimo as the clock sources.
    verified-by: sink.uhd-names-a-gpsdo-the-open-did-not-find
*/
inline bool gpsdoUndetected(std::string_view eepromGpsdo, std::span<const std::string> mboardSensors) {
    return namesGpsdo(eepromGpsdo) && std::ranges::none_of(mboardSensors, [](const std::string& n) { return n.starts_with("gps_"); });
}

// The GPSDO the unit's EEPROM names, and empty where the device keeps no such field or no tree.
template <typename Usrp>
std::string eepromGpsdo(Usrp& usrp) {
    if constexpr (requires { usrp.get_device(); }) {
        try {
            const auto eeprom = usrp.get_device()->get_tree()->template access<::uhd::usrp::mboard_eeprom_t>("/mboards/0/eeprom").get();
            return eeprom.has_key("gpsdo") ? eeprom["gpsdo"] : std::string{};
        } catch (const std::exception&) { // no tree, or no EEPROM node on this model
        }
    }
    return {};
}

// One frontend sensor of the direction and the channel named.
template <typename Usrp>
::uhd::sensor_value_t frontendSensor(Usrp& usrp, Direction dir, const std::string& name, std::size_t channel = 0UZ) {
    return dir == Direction::Receive ? usrp.get_rx_sensor(name, channel) : usrp.get_tx_sensor(name, channel);
}

/*| contract: the sensor names the open device publishes for one direction, with the ids one read
        of which fits a repeating poll, found by reading every sensor once and timing it against
        limitMs. A live() that answers false ends the timing, and the names found so far come
        back. An enumeration the device refuses is named on standard error under blockTag and
        leaves the names empty, and states nothing about a GPSDO. Where an enumeration succeeds
        and gpsdoUndetected holds, standard error names the GPSDO the EEPROM states under
        blockTag, with the power cycle that makes UHD search for it again.
    why: a sweep a caller repeats every second or two must cost a small part of that, and which
        sensors are slow is a property of the unit rather than of the model: a GPSDO answers
        gps_time from the next time sentence of the oscillator's 1 Hz serial link, while its
        other GPS records and every sensor of a radio without one answer in microseconds.
        Measuring beats a list of names, which would be wrong for the next radio.
    measured: on an N210 with a GPSDO, gps_time cost 999.6 ms a read, the other four GPS
        sensors 0.02 ms or less and the rest under 0.2 ms; a full sweep took 984 ms and a brief
        one 0.8 ms. On a B205mini the whole sweep is 4 ms.
*/
template <typename Usrp, typename Live = AlwaysLive>
SensorNames sensorNamesOf(Usrp& usrp, Direction dir, std::string_view blockTag, double limitMs = kBriefSensorLimitMs, Live&& live = Live{}, std::size_t channel = 0UZ) {
    SensorNames names;
    names.channel = channel;
    try {
        names.mboard   = usrp.get_mboard_sensor_names(0);
        names.frontend = dir == Direction::Receive ? usrp.get_rx_sensor_names(channel) : usrp.get_tx_sensor_names(channel);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[%s] sensor enumeration: %s (no sensors reported)\n", std::string(blockTag).c_str(), e.what());
        return names;
    }
    if (const std::string fitted = eepromGpsdo(usrp); gpsdoUndetected(fitted, names.mboard)) {
        names.gpsdoUndetected = true;
        std::fprintf(stderr, "[%s] the EEPROM names an %s GPSDO and the open published no GPS sensor; where UHD logged no GPSDO detection at this open, a power cycle of the unit makes it search again\n", std::string(blockTag).c_str(), fitted.c_str());
    }
    for (const auto* list : {&names.mboard, &names.frontend}) {
        const bool mboard = list == &names.mboard;
        for (const std::string& n : *list) {
            if (!live()) {
                return names;
            }
            const auto t0 = std::chrono::steady_clock::now();
            try {
                std::ignore = mboard ? usrp.get_mboard_sensor(n, 0) : frontendSensor(usrp, dir, n, channel);
            } catch (const std::exception&) {
                continue; // unreadable now, and so not one a poll can rely on
            }
            if (std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() <= limitMs) {
                names.brief.push_back(n);
            }
        }
    }
    return names;
}

/*| contract: the sensors a frontend states for each of its channels, which a block reports as
        a list with one entry per running channel. Every other reading is the whole unit's.
*/
inline constexpr std::array<std::string_view, 2> kChannelSensorIds{"lo_locked", "rssi"};

/*| contract: which of kChannelSensorIds the frontend of the unit a start read lists, as
        DeviceTruth::listsChannelSensor() answers for its record. Both are false while the block
        holds no unit a start has read, and on a frontend that lists neither.
*/
struct ListedChannelSensors {
    bool loLocked = false;
    bool rssi     = false;
};

// The id a channel sensor's reading carries on a running channel past the first.
inline std::string channelSensorId(std::string_view id, std::size_t channel) { return std::format("{}#{}", id, channel); }

/*| contract: the readings of the whole unit a block reports, each under its own status key.
        Every other reading of the unit goes into the map of kBoardSensors.
*/
inline constexpr std::array<std::string_view, 14> kUnitSensorIds{"ref_locked", "mimo_locked", "gps_locked", "gps_time", "gps_servo", "gps_servo_state", "gps_servo_health", "gps_phase_offset",
    "gps_servo_tracking", "gps_gpgga", "gps_gprmc", "gpsdo", "time_last_pps", "temp"};

// The readings of kUnitSensorIds a block holds as a lock word of description::lockWords(), and
// the one it holds as a word of description::presenceWords().
inline constexpr std::array<std::string_view, 3> kLockSensorIds{"ref_locked", "mimo_locked", "gps_locked"};
inline constexpr std::string_view                kPresenceSensorId = "gpsdo";
// The readings of kUnitSensorIds a block holds as text: the records and sentences the device gives.
inline constexpr std::array<std::string_view, 3> kTextSensorIds{"gps_servo", "gps_gpgga", "gps_gprmc"};

// The status key of the map that holds every reading of no id above, by its id.
inline constexpr std::string_view kBoardSensors = "board_sensors";

/*| contract: one reading as the value a block publishes: its state where it has one, else its
        number, else its text.
*/
inline gr::pmt::Value readingValue(const SensorReading& r) {
    if (r.state) {
        return gr::pmt::Value(*r.state);
    }
    if (r.number) {
        return gr::pmt::Value(*r.number);
    }
    return gr::pmt::Value(r.value);
}

/*| contract: publish(key, value) for each id of kUnitSensorIds under its status key: a lock
        word (kLockSensorIds), a presence word (kPresenceSensorId), a text (kTextSensorIds) or
        else a number in the unit its description states. An id with no reading in held, or
        with a reading that carries no state or no number, goes out as unread, the empty text
        or NaN. lo_locked goes out as a list of lock words and rssi as a list of numbers in dB,
        in the order of the running channels given, unread or NaN where a channel holds no
        reading. rssi goes out for Direction::Receive alone: a transmit channel has none.
        A channel sensor whose flag in listed is false goes out as the empty list: the
        frontend lists no such sensor, and the empty list holds no value of a unit read before.
        Every other reading goes into one map under kBoardSensors by its id, each entry a map
        of value, the reading's state, number or text as readingValue gives it, and unit, the
        unit the device states beside a number. Every key goes out at every call, the map
        empty where held has no other reading: an empty held replaces each reading a block
        holds from a stream before.
    verified-by: controls.uhd-states-its-readings-as-status,
        controls.uhd-a-start-clears-the-readings-of-the-stream-before,
        controls.uhd-a-frontend-without-rssi-states-and-reads-none,
        controls.uhd-a-unit-states-the-sensors-it-lists,
        sink.uhd-a-unit-states-the-sensors-it-lists
*/
template <typename PublishFn>
void publishSensorReadings(std::span<const SensorReading> held, std::span<const std::size_t> channels, Direction dir, ListedChannelSensors listed, PublishFn&& publish) {
    const auto valueOf = [held](std::string_view id) -> const SensorReading* {
        const auto it = std::ranges::find(held, id, &SensorReading::id);
        return it == held.end() ? nullptr : &*it;
    };
    const auto in = [](const auto& ids, std::string_view id) { return std::ranges::find(ids, id) != ids.end(); };
    const double   missing = description::kNotRead;
    const auto     word    = [](const SensorReading* r, const char* yes, const char* no) {
        return r == nullptr || !r->state ? std::string(description::kUnread) : std::string(*r->state ? yes : no);
    };
    for (const std::string_view id : kUnitSensorIds) {
        const SensorReading* r = valueOf(id);
        if (in(kLockSensorIds, id)) {
            publish(id, gr::pmt::Value(word(r, "locked", "unlocked")));
        } else if (id == kPresenceSensorId) {
            publish(id, gr::pmt::Value(word(r, "present", "absent")));
        } else if (in(kTextSensorIds, id)) {
            publish(id, gr::pmt::Value(r == nullptr ? std::string{} : r->value));
        } else {
            publish(id, gr::pmt::Value(r == nullptr ? missing : r->number.value_or(missing)));
        }
    }
    for (const std::string_view id : kChannelSensorIds) {
        std::vector<std::string> locks;
        std::vector<double>      numbers;
        for (std::size_t i = 0; i < channels.size(); ++i) {
            const SensorReading* r = valueOf(i == 0UZ ? std::string(id) : channelSensorId(id, channels[i]));
            locks.push_back(word(r, "locked", "unlocked"));
            numbers.push_back(r == nullptr ? missing : r->number.value_or(missing));
        }
        if (id == "lo_locked") {
            publish(id, gr::pmt::Value(listed.loLocked ? std::move(locks) : std::vector<std::string>{}));
        } else if (dir == Direction::Receive) {
            publish(id, gr::pmt::Value(listed.rssi ? std::move(numbers) : std::vector<double>{}));
        }
    }
    gr::property_map others;
    for (const SensorReading& r : held) {
        const std::string_view id   = r.id;
        const std::string_view base = id.substr(0, id.find('#'));
        if (!in(kUnitSensorIds, id) && !in(kChannelSensorIds, base)) {
            others.insert_or_assign(std::pmr::string(r.id), gr::pmt::Value(gr::property_map{{"value", readingValue(r)}, {"unit", r.unit}}));
        }
    }
    publish(kBoardSensors, gr::pmt::Value(std::move(others)));
}

/*| contract: whether a reading's pass or fail bears on the selection in force: ref_locked on a
        clock source other than internal, mimo_locked where the clock or the time source is
        mimo, and every other reading always. An empty clock source is a radio that states none.
    why: an internal clock is the radio's own, and its reference sensor reads unlocked for want
        of an external reference; a unit with no MIMO cable reads its MIMO lock unlocked. Marked
        by value, both show a fault on a healthy radio.
    verified-by: sink.uhd-marks-a-lock-only-where-it-applies
*/
inline bool lockReadingApplies(std::string_view id, std::string_view clockSource, std::string_view timeSource) {
    if (id == "ref_locked") {
        return !clockSource.empty() && clockSource != "internal";
    }
    if (id == "mimo_locked") {
        return clockSource == "mimo" || timeSource == "mimo";
    }
    return true;
}

/*| contract: append the sensors of one open device that names lists to out, the
        motherboard's and the direction's frontend's, and then the reference and timing state that is not a sensor
        but belongs beside them: clock_source, time_source and time_last_pps, all three brief
        false, the controls stating the two selections. Brief reads only the ids names.brief
        holds. False, with out emptied, where live() answers false before the sweep is through.
        A lock reading the selection in force does not use is published, marked good and kept
        off the glance rows, by lockReadingApplies. A gpsdo reading follows in both sweeps:
        state false, marked failed, where names.gpsdoUndetected holds, the EEPROM naming a
        GPSDO the open found no GPS sensor of; state true where the open found a motherboard
        sensor whose name starts with gps_; none otherwise. Where the sweep read a gps_servo
        record that parses, the four readings gpsServoReadings states follow.
    frame: every reading carries the id the unit gives it, a transmit frontend's as a receive
        frontend's, since each block reports its own direction. A reading of a channel sensor,
        one of kChannelSensorIds, on a running channel past the first carries the id
        channelSensorId() gives it. A label is operatorLabel's where it names the id, and the
        unit's own otherwise.
    frame: these are control-plane reads over the same transport the settings appliers use, so
        they are safe beside a running stream.
    verified-by: sink.uhd-reads-the-transmit-sensors
*/
template <typename Usrp, typename LiveFn>
bool readDeviceSensors(std::vector<SensorReading>& out, Usrp& usrp, const SensorNames& names, Direction dir, SensorSweep kind, LiveFn&& live) {
    const auto kept = [&names, kind](const std::vector<std::string>& list) -> std::vector<std::string> {
        if (kind == SensorSweep::Full) {
            return list;
        }
        std::vector<std::string> cheap;
        std::ranges::copy_if(list, std::back_inserter(cheap), [&names](const std::string& n) { return std::ranges::find(names.brief, n) != names.brief.end(); });
        return cheap;
    };
    const auto read = [&usrp, dir, channel = names.channel](const std::string& n, bool mboard) { return toReading(n, mboard ? usrp.get_mboard_sensor(n, 0) : frontendSensor(usrp, dir, n, channel)); };
    if (!sweepSensors(out, kept(names.mboard), kept(names.frontend), read, live)) {
        return false;
    }
    for (const std::size_t channel : names.others) {
        for (const std::string& n : kept(names.frontend)) {
            if (std::ranges::find(kChannelSensorIds, std::string_view(n)) == kChannelSensorIds.end() || !live()) {
                continue;
            }
            try {
                SensorReading r = toReading(n, frontendSensor(usrp, dir, n, channel));
                r.id            = channelSensorId(n, channel);
                out.push_back(std::move(r));
            } catch (const std::exception&) { // sensor gone or unreadable this tick
            }
        }
    }
    if (!live()) {
        out.clear();
        return false;
    }
    // The reference and the timing edge the radio runs on, which no sensor reports, and the
    // device clock latched at the last PPS edge.
    const auto appendPlain = [&out](const char* id, const char* label, std::string value, bool brief) {
        out.push_back({.id = id, .label = label, .value = std::move(value), .good = true, .brief = brief});
    };
    std::string clockSource;
    std::string timeSource;
    try {
        clockSource = usrp.get_clock_source(0);
        appendPlain("clock_source", "Clock source", clockSource, false);
        timeSource = usrp.get_time_source(0);
        appendPlain("time_source", "Time source", timeSource, false);
        const double pps = usrp.get_time_last_pps(0).get_real_secs();
        appendPlain("time_last_pps", "Device time at last PPS", std::format("{:.6f} s", pps), false);
        out.back().number = pps;
        out.back().unit   = "s";
    } catch (const std::exception&) {
    }
    if (names.gpsdoUndetected) {
        out.push_back({.id = "gpsdo", .label = "GPSDO", .value = "absent", .good = false, .brief = true, .state = false});
    } else if (std::ranges::any_of(names.mboard, [](const std::string& n) { return n.starts_with("gps_"); })) {
        out.push_back({.id = "gpsdo", .label = "GPSDO", .value = "present", .good = true, .brief = false, .state = true});
    }
    if (const auto record = std::ranges::find(out, std::string("gps_servo"), &SensorReading::id); record != out.end()) {
        if (const auto servo = gpsServoFrom(record->value); servo.has_value()) {
            std::ranges::move(gpsServoReadings(*servo), std::back_inserter(out));
        }
    }
    for (SensorReading& r : out) {
        if (!lockReadingApplies(r.id, clockSource, timeSource)) {
            r.good  = true;
            r.brief = false;
        }
    }
    return true;
}

/*| contract: the device readings a sweep brought, as a block's sensors status holds them: the
        value text of each reading by its id.
    verified-by: controls.uhd-states-its-readings-as-status
*/
inline gr::property_map sensorsSetting(std::span<const SensorReading> readings) {
    gr::property_map map;
    for (const SensorReading& r : readings) {
        map.insert_or_assign(std::pmr::string(r.id), r.value);
    }
    return map;
}

/*| role: the sensor readings a running block holds, and the thread of the block's own that
        sweeps the device for them.
    contract: request(kind) returns at once and queues a sweep of that kind on the cache's
        thread; a request for a kind already queued and not begun replaces it. Every sweep merges
        into one held set by id, so each reading held is the newest any sweep brought, and the
        merged set goes to the publish call the start gave. fill(kind) runs one sweep on the
        calling thread, merges and publishes what it read, and answers whether the sweep
        answered. start() takes the sweep and the publish call and runs the thread. stop() drops
        a queued sweep, waits for a running one, joins the thread and empties the cache.
    invariant: one fill runs at a time, so the sweeps merge in the order they ran.
    why: a whole sweep waits up to a second for a disciplined oscillator's epoch-time sensor,
        which no thread of the stream can wait for.
    trap: a whole sweep that kept its rows apart from a brief sweep's would hold lock readings
        one whole sweep old over newer ones, and a reader comparing successive values would see
        a lock lost and found again.
    verified-by: controls.uhd-a-sensor-sweep-merges-into-the-held-set
*/
class SensorCache {
public:
    using Sweep   = std::function<bool(std::vector<SensorReading>&, SensorSweep)>;
    using Publish = std::function<void(const std::vector<SensorReading>&)>;

    void start(std::string_view blockName, Sweep sweep, Publish publish) {
        _worker.stop();
        _sweep   = std::move(sweep);
        _publish = std::move(publish);
        _worker.start("uhdsens", blockName);
    }

    void stop() {
        _worker.stop();
        std::lock_guard sweeping(_sweepMutex);
        _held.clear();
    }

    bool fill(SensorSweep kind) {
        std::lock_guard            sweeping(_sweepMutex);
        std::vector<SensorReading> out;
        if (!_sweep || !_sweep(out, kind)) {
            return false;
        }
        for (SensorReading& r : out) {
            const auto at = std::ranges::find(_held, r.id, &SensorReading::id);
            if (at == _held.end()) {
                _held.push_back(std::move(r));
            } else {
                *at = std::move(r);
            }
        }
        if (_publish) {
            _publish(_held);
        }
        return true;
    }

    void request(SensorSweep kind) {
        _worker.post(kind == SensorSweep::Full ? kWholeKey : kBriefKey, [this, kind] { std::ignore = fill(kind); });
    }

private:
    static constexpr int kBriefKey = 0;
    static constexpr int kWholeKey = 1;

    std::mutex                 _sweepMutex; // one fill at a time, so the sweeps merge in the order they ran
    std::vector<SensorReading> _held;       // guarded by _sweepMutex
    Sweep                      _sweep;
    Publish                    _publish;
    ControlWorker              _worker;
};

} // namespace capture::uhd
