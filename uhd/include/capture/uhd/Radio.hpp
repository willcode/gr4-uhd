/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <capture/common/Description.hpp>
#include <capture/common/RadioSettings.hpp>
#include <capture/uhd/Device.hpp>

#include <gnuradio-4.0/Settings.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace capture::uhd {

/*| role: the parts of the static description the USRP source and sink state alike, each from
        the table its check and its hook read: the record of the unit an open read, the
        coverage at the rate in force and that rate.
    contract: a block passes the last unit an open read, or none before any read. A domain the unit states is the unit's once read, and otherwise
        the widest the family takes, or no bound where no figure covers every model.
*/
struct DescribedUnit {
    bool                                       probed = false;
    const DeviceTruth*                         truth  = nullptr;
    std::span<const std::pair<double, double>> coverage{};
    double                                     rateHz   = 0.0;
    std::size_t                                channels = 0UZ; // the channels the unit offers under the subdevice spec in force
};

// True for a B200, B210, B200mini, B205mini or B206mini, by the board name UHD gives.
inline bool isB2xx(const DeviceTruth& t) { return t.model == "B200" || t.model == "B210" || t.model == "B200mini" || t.model == "B205mini" || t.model == "B206mini"; }

/*| contract: whether the unit holds one local oscillator, one analog filter, one DC offset
        correction and one IQ balance correction for the whole direction: true for the
        models of isB2xx(). The description of such a unit states frequency,
        lo_offset, bandwidth and the two corrections under common, each a list of one entry
        that every channel takes.
    frame: the AD936x tunes both chains of a direction from one synthesizer, and UHD's
        driver writes the filter, the DC offset tracking and the IQ balance tracking to the
        direction, never to one chain.
    verified-by: controls.uhd-a-b2xx-holds-one-filter-and-correction-for-the-direction,
        controls.uhd-a-b2xx-holds-one-lo-for-the-direction,
        sink.uhd-a-b2xx-holds-one-lo-and-one-filter-for-the-direction
*/
inline bool holdsOneFrontendPerDirection(const DeviceTruth& t) { return isB2xx(t); }

/*| contract: why a list of a setting the unit holds once for the direction does not fit, or
        nothing: the list holds no entry or one. The check asks it only of a list the batch
        changes.
*/
template <typename T>
std::optional<std::string> directionListRefusal(const std::vector<T>& asked, const DeviceTruth& t) {
    if (asked.size() <= 1UZ) {
        return std::nullopt;
    }
    return std::format("{}: a {} holds one for the direction", text::entries("0 or 1", asked.size()), t.model);
}

/*| contract: why a start on a unit that holds the setting once for the direction cannot write
        the list held, or nothing: a list whose entries differ would leave the chains on the
        last entry written.
*/
template <typename T>
std::optional<std::string> differingEntriesRefusal(std::string_view key, const std::vector<T>& held, const DeviceTruth& t) {
    for (std::size_t i = 1UZ; i < held.size(); ++i) {
        if (held[i] != held[0]) {
            return std::format("{} holds {} different entries: a {} holds one for the direction", key, held.size(), t.model);
        }
    }
    return std::nullopt;
}

/*| contract: why a frequency does not fit the ranges given, or nothing: the frontend's
        frequency, the corrected center plus the LO offset, lies outside them. The text names
        the center, and the offset where one is in force: "5999500000 Hz with lo_offset
        1000000 Hz out of range (50 MHz to 6 GHz)", "40000000 Hz out of range (50 MHz to 6
        GHz)".
*/
inline std::optional<std::string> frontendRefusal(double hz, double ppm, double loOffsetHz, std::span<const std::pair<double, double>> ranges) {
    if (!std::isfinite(hz)) {
        return std::string(text::kNotFinite);
    }
    if (frequencyInRange(capture::correctedTuneHz(hz, ppm) + loOffsetHz, ranges).has_value()) {
        return std::nullopt;
    }
    if (loOffsetHz == 0.0) {
        return text::hzOutOfRange(hz, ranges);
    }
    return text::outOfRange(std::format("{:.0f} Hz with lo_offset {:.0f} Hz", hz, loOffsetHz), text::hzRanges(ranges));
}

/*| contract: why a start cannot write the frequencies and the filter widths the block holds
        to the unit it opened, or nothing: an entry whose frontend frequency under its LO
        offset lies outside statedFrequencyRanges(), as frontendRefusal() states, or a width
        outside the filter range UHD states. The start asks it of every held value before
        its writes, so the start refuses what the check refuses, in the check's limits and
        under the key: "frequency: 40000000 Hz out of range (50 MHz to 6 GHz)". A unit that
        states no range, or a fixed filter, is left to the appliers.
    verified-by: controls.uhd-a-held-value-is-tested-only-where-a-call-changes-it,
        sink.uhd-a-held-value-is-tested-only-where-a-call-changes-it,
        controls.uhd-a-b205mini-states-and-takes-the-range-uhd-reports
*/
inline std::optional<std::string> heldValuesRefusal(std::span<const double> frequency, double ppm, std::span<const double> loOffset, std::span<const double> bandwidth, double rateHz, const DeviceTruth& t,
    std::span<const std::pair<double, double>> coverage) {
    const std::vector<std::pair<double, double>> stated = statedFrequencyRanges(t, coverage);
    for (std::size_t i = 0UZ; i < frequency.size() && !stated.empty(); ++i) {
        const double offset = loOffset.empty() ? 0.0 : boundedLoOffsetHz(entryFor(loOffset, i), rateHz);
        if (const auto refusal = frontendRefusal(frequency[i], ppm, offset, stated); refusal.has_value()) {
            return std::format("frequency: {}", *refusal);
        }
    }
    for (const double hz : bandwidth) {
        if (hz > 0.0 && t.bwMaxHz > t.bwMinHz && (hz < t.bwMinHz || hz > t.bwMaxHz)) {
            return std::format("bandwidth: {}", text::zeroOrOutOfRange(hz, t.bwMinHz, t.bwMaxHz, "Hz"));
        }
    }
    return std::nullopt;
}

/*| contract: the channel groups a description states: one per channel the unit read offers,
        and before a read one per output the block streams, kStreamedChannels, the groups of
        the first and the second channel the channels setting lists.
    why: no figure in the tree bounds the channels of every USRP, so before a read the
        description states none, and the start refuses a channel the unit lacks.
*/
inline constexpr std::size_t kStreamedChannels = 2UZ;
inline std::size_t           describedChannels(const DescribedUnit& u) { return u.probed && u.channels > 0UZ ? u.channels : kStreamedChannels; }

/*| contract: the frequencies one channel takes: the ranges a read unit states, as
        statedFrequencyRanges() gives them, and no domain before, since no figure in the tree
        bounds every USRP's coverage.
*/
inline description::Domain frequencyDomain(const DescribedUnit& u) {
    if (u.probed && !u.coverage.empty()) {
        return description::Domain::rangesOf({u.coverage.begin(), u.coverage.end()});
    }
    return description::Domain::text();
}

// The overall gain range the unit states, or no bound before an open.
inline description::Domain gainDomain(const DescribedUnit& u) {
    if (!u.probed) {
        return description::Domain::rangeOf(std::nullopt, std::nullopt);
    }
    return description::Domain::rangeOf(u.truth->gainMinDb, u.truth->gainMaxDb, u.truth->gainStepDb > 0.0 ? std::optional<double>(u.truth->gainStepDb) : std::nullopt);
}

// The elements the unit names, each with its own range, as the entries of a map.
inline description::Domain elementsDomain(const DescribedUnit& u) {
    description::Domain d = description::Domain::text();
    if (u.probed) {
        for (const DeviceTruth::GainElement& g : u.truth->gains) {
            d.entryKeys.push_back(g.name);
            d.entryDomains.push_back(description::Domain::rangeOf(g.min, g.max, g.step > 0.0 ? std::optional<double>(g.step) : std::nullopt));
        }
    }
    return d;
}

// The connectors of one channel: a choice where the unit lists two or more, absent with one.
inline description::Domain pathDomain(const DescribedUnit& u, std::string_view word) {
    if (!u.probed || u.truth->antennas.empty()) {
        return description::Domain::text();
    }
    if (u.truth->antennas.size() == 1UZ) {
        return description::Domain::absent(std::format("The unit has one {}, {}.", word, u.truth->antennas.front()));
    }
    return description::Domain::namesOf(u.truth->antennas);
}

// The analog filter: zero, or a width inside the range a unit with a variable filter states; no domain before a read.
inline description::Domain bandwidthDomain(const DescribedUnit& u) {
    if (!u.probed) {
        return description::Domain::text();
    }
    if (!(u.truth->bwMaxHz > u.truth->bwMinHz)) {
        return description::Domain::choicesOf({0.0});
    }
    return description::Domain::rangesOf({{0.0, 0.0}, {u.truth->bwMinHz, u.truth->bwMaxHz}});
}

// The LO offset: half the rate in force either side once read, which each tune bounds it to.
inline description::Domain loOffsetDomain(const DescribedUnit& u) {
    if (!u.probed || !(u.rateHz > 0.0)) {
        return description::Domain::rangeOf(std::nullopt, std::nullopt);
    }
    return description::Domain::rangeOf(-u.rateHz / 2.0, u.rateHz / 2.0);
}

// A selection the unit lists, with the empty name that keeps the unit's own.
inline description::Domain sourcesDomain(const DescribedUnit& u, const std::vector<std::string>& listed) {
    if (!u.probed || listed.empty()) {
        return description::Domain::text();
    }
    std::vector<std::string> names{std::string{}};
    names.insert(names.end(), listed.begin(), listed.end());
    return description::Domain::namesOf(std::move(names));
}

// The rates the unit makes, from the lowest to the highest it lists, or no domain before an open.
inline description::Domain rateDomain(const DescribedUnit& u) {
    if (!u.probed || u.truth->rates.empty()) {
        return description::Domain::text();
    }
    const auto [lo, hi] = std::ranges::minmax(u.truth->rates | std::views::transform([](const auto& r) { return r.first; }));
    const double top    = std::ranges::max(u.truth->rates | std::views::transform([](const auto& r) { return r.second; }));
    return description::Domain::rangeOf(lo, std::max(hi, top));
}

// The master clock: zero, which leaves it to UHD, or the range the unit states.
inline description::Domain clockDomain(const DescribedUnit& u) {
    if (!u.probed || !(u.truth->mclkMaxHz > 0.0)) {
        return description::Domain::rangeOf(std::nullopt, std::nullopt);
    }
    return description::Domain::rangesOf({{0.0, 0.0}, {u.truth->mclkMinHz, u.truth->mclkMaxHz}});
}

// The channel indices the channels setting lists from, the unit's, or no domain before a read.
inline description::Domain channelsDomain(const DescribedUnit& u) {
    if (!u.probed || u.channels == 0UZ) {
        return description::Domain::text();
    }
    std::vector<double> indices;
    for (std::size_t i = 0; i < describedChannels(u); ++i) {
        indices.push_back(static_cast<double>(i));
    }
    description::Domain d = description::Domain::choicesOf(std::move(indices));
    d.multiple            = true;
    return d;
}

/*| contract: the value the hook of a stopped block lands v on in a range domain: the nearest
        step inside it, the lower on a tie, as an open unit would take it. Any other domain
        leaves v as it is.
*/
inline double landedIn(const description::Domain& d, double v) {
    if (d.kind != description::Domain::Kind::range) {
        return v;
    }
    const double c = std::clamp(v, d.lo.value_or(-std::numeric_limits<double>::infinity()), d.hi.value_or(std::numeric_limits<double>::infinity()));
    if (!d.step || !d.lo || !(*d.step > 0.0)) {
        return c;
    }
    const double below = *d.lo + std::floor((c - *d.lo) / *d.step) * *d.step;
    const double above = below + *d.step;
    return (d.hi && above > *d.hi) || c - below <= above - c ? below : above;
}

/*| contract: the hook of a stopped block that holds the unit u last read lands each value the
        description marks snap on the domain of that unit, as landedIn() states: the rate, each
        overall gain, each element gain and the LO offset, each entry of a per-channel list.
    verified-by: controls.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
    verified-by: sink.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
*/
template <typename TSettings>
void landedOnUnit(TSettings& s, const DescribedUnit& u) {
    const auto land = [](auto& held, const description::Domain& d) {
        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(held)>, double>) {
            held = landedIn(d, held);
        } else {
            for (double& v : held) {
                v = landedIn(d, v);
            }
        }
    };
    s.sample_rate.value = landedIn(rateDomain(u), s.sample_rate.value);
    land(s.lo_offset.value, loOffsetDomain(u));
    land(s.gains.value, gainDomain(u));
    const description::Domain elements = elementsDomain(u);
    for (auto& [element, value] : s.gain_elements.value) {
        const auto at = std::ranges::find(elements.entryKeys, std::string_view(element));
        if (at == elements.entryKeys.end()) {
            continue;
        }
        const description::Domain& d = elements.entryDomains[static_cast<std::size_t>(at - elements.entryKeys.begin())];
        if (const std::optional<double> dB = capture::detail::numberIn(value); dB.has_value()) {
            value = landedIn(d, *dB);
        } else if (std::optional<std::vector<double>> list = numbersIn(value); list.has_value()) {
            land(*list, d);
            value = std::move(*list);
        }
    }
}

/*| contract: refuse, against the unit last read, the stopped-only settings it does not
        take, each where the batch changes it from held, the settings the hook last left: a
        channel index past the channels it offers, unless the batch also changes subdev, a
        master clock other than zero outside the range it states, and a clock or time source
        it does not list. The block holds them while stopped; a start would fail on each.
    why: the channel count is the one read under the subdevice spec in force at the last
        open, which a batch that changes subdev leaves behind.
    verified-by: controls.uhd-a-stop-keeps-the-unit-read-until-the-device-changes,
        controls.uhd-a-subdev-batch-is-not-held-to-the-old-channel-count
    verified-by: sink.uhd-a-stop-keeps-the-unit-read-until-the-device-changes,
        sink.uhd-a-subdev-batch-is-not-held-to-the-old-channel-count
*/
template <typename TSettings>
std::optional<gr::Refused> stoppedOnlyRefusal(const TSettings& s, const TSettings& held, const DeviceTruth& t, std::size_t channels) {
    if (s.channels.value != held.channels.value && s.subdev.value == held.subdev.value) {
        for (const gr::Size_t channel : s.channels.value) {
            if (channels > 0UZ && channel >= channels) {
                return gr::Refused(s.channels, text::channelAbsent(channel, channels));
            }
        }
    }
    if (const double hz = s.master_clock_rate.value; hz != held.master_clock_rate.value && hz != 0.0 && t.mclkMaxHz > 0.0 && (hz < t.mclkMinHz || hz > t.mclkMaxHz)) {
        return gr::Refused(s.master_clock_rate, text::zeroOrOutOfRange(hz, t.mclkMinHz, t.mclkMaxHz, "Hz"));
    }
    if (s.clock_source.value != held.clock_source.value && !s.clock_source->empty() && !t.clockSources.empty() && std::ranges::find(t.clockSources, s.clock_source.value) == t.clockSources.end()) {
        return gr::Refused(s.clock_source, text::invalid("clock source", s.clock_source.value, text::join(t.clockSources)));
    }
    if (s.time_source.value != held.time_source.value && !s.time_source->empty() && !t.timeSources.empty() && std::ranges::find(t.timeSources, s.time_source.value) == t.timeSources.end()) {
        return gr::Refused(s.time_source, text::invalid("time source", s.time_source.value, text::join(t.timeSources)));
    }
    return std::nullopt;
}

// The title of a USRP block, with the model once an open has read it.
inline std::string titleOf(const DescribedUnit& u, std::string_view side) {
    return u.probed && !u.truth->model.empty() ? std::format("USRP {} {}", u.truth->model, side) : std::format("USRP {}", side);
}

/*| contract: what UHD fixes for the sensors of the unit read, by its model, and the unit's
        own list cannot say: the step of rssi, and whether temp is the transceiver's own. A
        unit no open read, and a model this does not name, keep the family's figures: no
        step, and a temperature of the board. The unit's own list says which sensors
        it states, never the model.
    frame: an AD936x states rssi as a nine-bit count of 0.25 dB, a relative figure, in
        UHD's driver of the transceiver. It is the frontend of the models of isB2xx() and
        of the frontend UHD names E3xx, an E31x's and an E320's: UHD names the motherboard
        of such a unit after its host name, so the frontend's name tells the transceiver.
    frame: a B2xx states the transceiver's temperature as the frontend sensor temp in both
        directions.
    verified-by: controls.uhd-a-b2xx-states-the-sensors-of-its-model,
        sink.uhd-a-b2xx-states-the-sensors-of-its-model
*/
struct ModelSensors {
    std::optional<double> rssiStepDb{};
    bool                  transceiverTemp = false;
};
inline ModelSensors modelSensors(const DescribedUnit& u) {
    ModelSensors m;
    if (!u.probed) {
        return m;
    }
    const DeviceTruth& t    = *u.truth;
    const bool         b2xx = isB2xx(t);
    if (b2xx || t.frontend == "E3xx") {
        m.rssiStepDb = 0.25;
    }
    m.transceiverTemp = b2xx;
    return m;
}

/*| contract: whether the description of the unit u lists the unit sensor of this key.
        Before an open every sensor a USRP may state is listed. Of a unit an open read, a
        sensor is listed where the unit lists it, on its motherboard or on the frontend of
        the channel read: the two locks, temp, and the GPSDO's time, lock, servo record and
        two sentences each by its own name. The four readings taken from the servo record
        follow gps_servo, and gpsdo is listed where the motherboard lists a sensor of a GPSDO
        or the EEPROM names one, the two cases the sweep states it in. time_last_pps and
        board_sensors are always listed: the first is a read of the device clock no list
        names, the second the map of every sensor no key names.
    verified-by: controls.uhd-a-unit-states-the-sensors-it-lists,
        sink.uhd-a-unit-states-the-sensors-it-lists
*/
inline bool listsUnitSensor(const DescribedUnit& u, std::string_view key) {
    if (!u.probed || key == "time_last_pps" || key == kBoardSensors) {
        return true;
    }
    const DeviceTruth& t = *u.truth;
    if (key == kPresenceSensorId) {
        return t.listsGps() || t.gpsdoNamed;
    }
    if (key.starts_with("gps_servo_") || key == "gps_phase_offset") {
        return t.listsSensor("gps_servo");
    }
    return t.listsSensor(key);
}

/*| contract: the facts of the unit both blocks report, each a reading of its own, as
        publishUnitFacts publishes them, after the shared device_model.
*/
inline std::vector<description::Sensor> unitFactSensors() {
    using ST = description::SensorType;
    return {
        {.key = "serial", .description = "Reports the serial number the unit states.", .type = ST::text},
        {.key = "firmware_version", .description = "Reports the version of the firmware the unit runs.", .details = "Empty where the unit states none.", .type = ST::text},
        {.key = "fpga_version", .description = "Reports the version of the FPGA image the unit runs.", .details = "Empty where the unit states none.", .type = ST::text},
        {.key = "frontend", .description = "Reports the name UHD gives the frontend of the first channel.", .details = "The subdevice spec it sits at is the setting `subdev`.", .type = ST::text},
        {.key = "link_speed", .description = "Reports the speed UHD states for the link between the unit and the host.", .details = std::string(description::kNotStatedNumber), .unit = "B/s", .type = ST::number, .resolution = 1.0},
    };
}

/*| contract: the readings of the transport a block reports: the samples of one channel its
        frames hold and its socket buffer.
*/
inline std::vector<description::Sensor> transportSensors(bool receive) {
    using ST = description::SensorType;
    using description::kNotStatedNumber;
    using description::notStated;
    return {
        {.key = "transport_depth", .description = receive ? "Reports the samples of one channel the receive frames hold." : "Reports the samples of one channel the send frames hold.",
         .details = notStated("NaN from a start until the stream exists, after a stop, on a unit whose frame count the block does not know, an X3xx or an MPM device, or where the block runs on the transport of a block that opened the unit first.", kNotStatedNumber),
         .unit = "samples", .type = ST::number, .resolution = 1.0},
        {.key = "socket_buffer", .description = "Reports the socket buffer the transport asked for.",
         .details = notStated("0 on a USB unit, whose transport has none. NaN from a start until the stream exists, after a stop, on a network unit whose buffer the block does not know, an X3xx or an MPM device, or where the block runs on another block's transport.", kNotStatedNumber), .unit = "B", .type = ST::number,
         .resolution = 1.0},
    };
}

/*| contract: the sensors of the whole unit both blocks report, one for each id of
        kUnitSensorIds, typed as publishSensorReadings publishes them, and board_sensors; and
        the sensors of each channel, one for each id of kChannelSensorIds. A lock is a word of
        description::lockWords(), gpsdo a word of description::presenceWords(), and a number
        a unit may lack, a whole one among them, a number that reads NaN where the unit did not
        state it. Of the unit u an open read, the list holds the sensors listsUnitSensor()
        answers for and leaves out every other, which the block still holds at its not-stated
        value. temp says whose temperature it is where the model fixes that.
    frame: a resolution here is the step the device's record states, as the GPS phase offset's
        two decimals, or 1 where the device states none. gps_servo_state and gps_servo_health
        are a state number and a word of flags the GPSDO defines, numbers with no unit.
    verified-by: controls.uhd-a-b2xx-states-the-sensors-of-its-model,
        sink.uhd-a-b2xx-states-the-sensors-of-its-model,
        controls.uhd-a-unit-states-the-sensors-it-lists,
        sink.uhd-a-unit-states-the-sensors-it-lists
*/
inline std::vector<description::Sensor> unitSensors(const DescribedUnit& u) {
    using ST = description::SensorType;
    using description::kNotStatedNumber;
    using description::kNotStatedWord;
    using description::notStated;
    const ModelSensors               model = modelSensors(u);
    std::vector<description::Sensor> out{
        {.key = "ref_locked", .description = "Reports whether the unit is locked to its frequency reference.",
         .details = notStated("On the internal reference the unit states no lock to an outside signal, which is no fault.", kNotStatedWord), .type = ST::choice, .choices = description::lockWords()},
        {.key = "mimo_locked", .description = "Reports whether the unit is locked over its MIMO cable.", .details = std::string(kNotStatedWord), .type = ST::choice, .choices = description::lockWords()},
        {.key = "gps_locked", .description = "Reports whether the GPSDO has a GPS fix.", .details = notStated("It reads locked within seconds of a boot. The servo readings say whether the warm-up is over.", kNotStatedWord),
         .type = ST::choice, .choices = description::lockWords()},
        {.key = "gps_time", .description = "Reports the GPS time in seconds since 1970.", .details = notStated("A read waits for the next time sentence of the GPSDO, up to a second.", kNotStatedNumber), .unit = "s",
         .type = ST::number, .resolution = 1.0},
        {.key = "gps_servo", .description = "Reports the servo record of the GPSDO as the GPSDO gives it.", .details = "Its fields are the readings that begin with gps_servo and gps_phase_offset. Empty where the unit states none.", .type = ST::text},
        {.key = "gps_servo_state", .description = "Reports the state number of the GPSDO servo.", .details = notStated("The eighth field of the servo record, a number the GPSDO defines and UHD passes on as it is. A GPSDO that tracks GPS reads 6.", kNotStatedNumber),
         .type = ST::number, .resolution = 1.0},
        {.key = "gps_servo_health", .description = "Reports the health word of the GPSDO servo.", .details = notStated("The value of the ninth field of the servo record, a word of flags the GPSDO writes in hexadecimal and UHD passes on as it is. 0 means the servo has nothing to report.", kNotStatedNumber),
         .type = ST::number, .resolution = 1.0},
        {.key = "gps_phase_offset", .description = "Reports the phase of the oscillator against the GPS pulse.", .details = notStated("Taken from the servo record, which states it to 0.01 ns.", kNotStatedNumber), .unit = "ns",
         .type = ST::number, .resolution = 0.01},
        {.key = "gps_servo_tracking", .description = "Reports the seconds the GPSDO servo has tracked GPS.", .details = notStated("Taken from the servo record.", kNotStatedNumber), .unit = "s", .type = ST::number, .resolution = 1.0},
        {.key = "gps_gpgga", .description = "Reports the last GPGGA sentence of the GPSDO.", .details = "Empty where the unit states none.", .type = ST::text},
        {.key = "gps_gprmc", .description = "Reports the last GPRMC sentence of the GPSDO.", .details = "Empty where the unit states none.", .type = ST::text},
        {.key = "gpsdo", .description = "Reports whether the GPSDO is present.",
         .details = notStated("It reads present where the open found the GPSDO's sensors, and absent where the EEPROM names a GPSDO the open did not find. UHD looks for it again after a power cycle of the unit.", kNotStatedWord),
         .type = ST::choice, .choices = description::presenceWords()},
        {.key = "time_last_pps", .description = "Reports the device time at the last PPS edge.", .details = std::string(kNotStatedNumber), .unit = "s", .type = ST::number, .resolution = 1.0},
        {.key = "temp", .description = "Reports the temperature the unit states for its board.",
         .details = notStated(model.transceiverTemp ? "On this model it is the temperature of the AD936x transceiver, which UHD states in degrees Celsius." : "UHD states it in degrees Celsius.", kNotStatedNumber), .unit = "C", .type = ST::number,
         .resolution = 1.0},
        {.key = "board_sensors", .description = "Reports every other sensor the unit states, by its name.",
         .details = "Each entry is a map of value and unit: a number as a number with the unit UHD states beside it, a two-state sensor as true or false, a record as its text, and unit empty where UHD states none. The map is empty from a start until the first sweep and where the unit states no other sensor.", .type = ST::text},
    };
    std::erase_if(out, [&u](const description::Sensor& r) { return !listsUnitSensor(u, r.key); });
    return out;
}

// The key of the reading that states the LO offset the source's tuner holds, and its sensor.
inline constexpr const char* kCurrentLoOffsetSensor = "current_lo_offset";
inline description::Sensor   currentLoOffsetSensor() {
    return {.key = kCurrentLoOffsetSensor, .description = {}, .details = std::format("A refused retune leaves the offset in force, and the setting keeps the offset set. {}", description::kNotStatedList), .unit = "Hz",
            .type = description::SensorType::number, .resolution = 1.0};
}

/*| contract: the sensors of one channel: its lock, and for a receive channel rssi. Before an
        open both are listed. Of the unit u an open read, each is listed only where the
        frontend lists the sensor, the record's listsChannelSensor(): a block on a frontend
        without one holds the empty list under its key. The resolution of rssi is the step
        modelSensors() gives for the model, and 1 with the family's text where it gives none.
        Each is a list, and its details say what a list reads where the unit states nothing:
        no entry until a start has read the unit and from a stop on, kNotStatedList, and for
        rssi NaN in an entry as well, kNotStatedEntry.
    verified-by: controls.uhd-a-frontend-without-rssi-states-and-reads-none,
        controls.uhd-a-b2xx-states-the-sensors-of-its-model,
        controls.uhd-a-unit-states-the-sensors-it-lists,
        sink.uhd-a-unit-states-the-sensors-it-lists
*/
inline std::vector<description::Sensor> channelSensors(bool receive, const DescribedUnit& u) {
    using ST = description::SensorType;
    std::vector<description::Sensor> out;
    if (!u.probed || u.truth->listsChannelSensor("lo_locked")) {
        out.push_back({.key = "lo_locked", .description = receive ? "Reports whether the receive local oscillator of the channel is locked." : "Reports whether the transmit local oscillator of the channel is locked.",
            .details = description::notStated(description::kNotStatedWord, description::kNotStatedList), .type = ST::choice, .choices = description::lockWords()});
    }
    if (receive && (!u.probed || u.truth->listsChannelSensor("rssi"))) {
        const std::optional<double> step = modelSensors(u).rssiStepDb;
        out.push_back({.key = "rssi", .description = "Reports the signal strength the frontend states for the channel.",
            .details = description::notStated(step ? "The AD936x transceiver states it in steps of 0.25 dB, a relative figure that no calibration ties to a power." : "The step differs by frontend: a B2xx states it in 0.25 dB steps.",
                description::kNotStatedEntry),
            .unit = "dB", .type = ST::number, .resolution = step.value_or(1.0)});
    }
    return out;
}

} // namespace capture::uhd
