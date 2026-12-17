/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

/*| role: the texts every block gives a refusal, a failed setting, a published value and a
        failed start, so that one fact reads alike in every family.
    contract: a text is the value where it helps, a standard phrase (out of range, invalid,
        not supported, not found, busy, timed out, read-only while running, <call> failed),
        and the limit in parentheses or the library's code after a colon. Core prints the
        key before a refusal's text.
    verified-by: texts.a-value-reads-in-scaled-units, texts.a-range-shares-its-unit
*/

namespace capture::text {

inline constexpr std::string_view kNotFinite            = "not finite";
inline constexpr std::string_view kReadOnlyWhileRunning = "read-only while running";
inline constexpr std::string_view kTimedOut             = "timed out";
inline constexpr std::string_view kStreamingStopped     = "streaming stopped";

// The reasons a block gives with a reading of a value the device holds in place of the one set.
inline constexpr std::string_view kNearestRate   = "nearest supported rate";
inline constexpr std::string_view kNearestFilter = "nearest supported filter";
inline constexpr std::string_view kTuneInForce   = "tune in force";
inline constexpr std::string_view kExplicitTune  = "center of the IF and LO pair";

// A number as a person writes it: whole values in full, others in the shortest form.
inline std::string number(double value) {
    if (std::isfinite(value) && value == std::trunc(value) && std::abs(value) < 1e15) {
        return std::format("{:.0f}", value);
    }
    return std::format("{}", value);
}

/*| contract: value in the largest of G, M and k that states it to a thousandth, else whole
        units: 1766000000 reads 1.766 GHz, 9000 reads 9 kHz, 0 reads 0 Hz.
*/
inline std::string scaled(double value, std::string_view unit) {
    constexpr std::array<std::pair<double, std::string_view>, 3> kPrefixes{{{1e9, "G"}, {1e6, "M"}, {1e3, "k"}}};
    for (const auto& [factor, prefix] : kPrefixes) {
        const double thousandths = value / factor * 1000.0;
        if (std::abs(value) >= factor && std::abs(thousandths - std::round(thousandths)) < 1e-6) {
            return std::format("{} {}{}", number(std::round(thousandths) / 1000.0), prefix, unit);
        }
    }
    return std::format("{:.0f} {}", value, unit);
}

inline std::string hz(double value) { return scaled(value, "Hz"); }

/*| contract: low to high in scaled units, the unit written once where both share it:
        "60 to 260 MHz", "9 kHz to 31 MHz", "0 to 28.8 MHz".
*/
inline std::string range(double low, double high, std::string_view unit) {
    const std::string top = scaled(high, unit);
    if (low == 0.0) {
        return std::format("0 to {}", top);
    }
    const std::string bottom = scaled(low, unit);
    const auto        split  = [](const std::string& s) { return std::pair{std::string_view(s).substr(0, s.find(' ')), std::string_view(s).substr(s.find(' ') + 1)}; };
    const auto [bottomNumber, bottomUnit] = split(bottom);
    if (bottomUnit == split(top).second) {
        return std::format("{} to {}", bottomNumber, top);
    }
    return std::format("{} to {}", bottom, top);
}

inline std::string hzRanges(std::span<const std::pair<double, double>> ranges) {
    std::string out;
    for (const auto& [low, high] : ranges) {
        out += std::format("{}{}", out.empty() ? "" : ", ", range(low, high, "Hz"));
    }
    return out;
}

// A value outside a set the device takes: "500000 Hz not supported (768 kHz, 912 kHz)".
inline std::string hzNotSupported(double valueHz, std::span<const double> takenHz) {
    std::string listed;
    for (const double v : takenHz) {
        listed += std::format("{}{}", listed.empty() ? "" : ", ", hz(v));
    }
    return std::format("{:.0f} Hz not supported ({})", valueHz, listed);
}

inline std::string outOfRange(std::string_view value, std::string_view limits) { return std::format("{} out of range ({})", value, limits); }

// A frequency outside the ranges a device tunes: "40000000 Hz out of range (9 kHz to 31 MHz)".
inline std::string hzOutOfRange(double valueHz, std::span<const std::pair<double, double>> ranges) {
    if (!std::isfinite(valueHz)) {
        return std::string(kNotFinite);
    }
    return outOfRange(std::format("{:.0f} Hz", valueHz), hzRanges(ranges));
}

/*| contract: a center outside the coverage, the commanded frequency beside the request
        where the reference correction moves it: "7250000000 Hz (7250001000 Hz corrected) out
        of range (0 to 7.25 GHz)".
*/
inline std::string correctedHzOutOfRange(double requestHz, double commandedHz, std::span<const std::pair<double, double>> ranges) {
    if (!std::isfinite(requestHz) || commandedHz == requestHz) {
        return hzOutOfRange(requestHz, ranges);
    }
    return outOfRange(std::format("{:.0f} Hz ({:.0f} Hz corrected)", requestHz, commandedHz), hzRanges(ranges));
}

inline std::string hzOutOfRange(double valueHz, double lowHz, double highHz) {
    const std::array<std::pair<double, double>, 1> one{{{lowHz, highHz}}};
    return hzOutOfRange(valueHz, one);
}

// A number with its unit, where it has one.
inline std::string withUnit(double value, std::string_view unit) { return unit.empty() ? number(value) : std::format("{} {}", number(value), unit); }

// A number outside low to high in unit, or not finite: "60 dB out of range (0 to 48 dB)".
inline std::string outOfRange(double value, double low, double high, std::string_view unit) {
    if (!std::isfinite(value)) {
        return std::string(kNotFinite);
    }
    return outOfRange(withUnit(value, unit), std::format("{} to {}", number(low), withUnit(high, unit)));
}

// One element of a gain map outside its range: "IFGR 60 dB out of range (20 to 59 dB)".
inline std::string elementOutOfRange(std::string_view element, std::optional<double> value, double low, double high, std::string_view unit) {
    if (!value || !std::isfinite(*value)) {
        return std::format("{} {}", element, kNotFinite);
    }
    return outOfRange(std::format("{} {}", element, withUnit(*value, unit)), std::format("{} to {}", number(low), withUnit(high, unit)));
}

// A width that takes 0, for the device's own pick, or low to high in unit.
inline std::string zeroOrOutOfRange(double value, double low, double high, std::string_view unit) {
    if (!std::isfinite(value)) {
        return std::string(kNotFinite);
    }
    return outOfRange(std::format("{} {}", number(value), unit), std::format("0 or {} to {} {}", number(low), number(high), unit));
}

// A frequency correction outside plus or minus limit ppm, or not finite.
inline std::string ppmOutOfRange(double ppm, double limit) { return outOfRange(ppm, -limit, limit, "ppm"); }

// A rate or width that is not a positive finite number.
inline std::string notPositive(double value, std::string_view unit) {
    if (!std::isfinite(value)) {
        return std::string(kNotFinite);
    }
    return outOfRange(std::format("{} {}", number(value), unit), std::format("above 0 {}", unit));
}

/*| contract: a list of the wrong length: "expected 0 or 1 entries, got 2". expected names
        the counts the key takes.
*/
inline std::string entries(std::string_view expected, std::size_t got) { return std::format("expected {} {}, got {}", expected, expected == "1" ? "entry" : "entries", got); }

inline std::string entries(std::size_t expected, std::size_t got) { return entries(std::to_string(expected), got); }

/*| contract: the refusals of a list of device channels: a channel listed twice, a channel
        the device lacks, and a count that disagrees with the second port: "invalid channel 1
        (listed twice)", "invalid channel 2 (0 to 1)", "expected 2 entries, got 1 (out2
        connected)".
*/
inline std::string channelTwice(std::size_t channel) { return std::format("invalid channel {} (listed twice)", channel); }

inline std::string channelAbsent(std::size_t channel, std::size_t deviceChannels) {
    return deviceChannels <= 1UZ ? std::format("invalid channel {} (0)", channel) : std::format("invalid channel {} (0 to {})", channel, deviceChannels - 1UZ);
}

inline std::string channelsForPort(std::string_view port, bool connected, std::size_t got) {
    return std::format("{} ({} {})", entries(connected ? "2" : "1", got), port, connected ? "connected" : "not connected");
}

// A name outside a set: "invalid gain element VGA (RF, LNA)".
inline std::string invalid(std::string_view what, std::string_view name, std::string_view allowed) { return std::format("invalid {} {} ({})", what, name, allowed); }

// Names joined with commas, for the allowed set of a refusal: "RX, Ant A, Hi-Z".
inline std::string join(std::span<const std::string> names) {
    std::string out;
    for (const std::string& name : names) {
        out += std::format("{}{}", out.empty() ? "" : ", ", name);
    }
    return out;
}

inline std::string invalidGainElement(std::string_view name, std::string_view allowed) { return invalid("gain element", name, allowed); }

// One key that disagrees with another set beside it: "invalid (differs from gain_elements)".
inline std::string differsFrom(std::string_view other) { return std::format("invalid (differs from {})", other); }

// A value or a switch the device lacks: "not supported (model X)".
inline std::string notSupported(std::string_view limit = {}) { return limit.empty() ? std::string("not supported") : std::format("not supported ({})", limit); }

// A switch the device has and the block does not drive: "not supported (RSPduo, not driven by the block)".
inline std::string notDriven(std::string_view model) { return notSupported(std::format("{}, not driven by the block", model)); }

// The settled key while another job holds the radio: "busy (transmitting)".
inline std::string busy(std::string_view holder) { return std::format("busy ({})", holder); }

/*| contract: the device a selector names is absent: "device not found (serial NOSUCHUNIT, 1
        attached)", the count where the library states it.
*/
inline std::string deviceNotFound(std::string_view selector, std::optional<std::size_t> attached = std::nullopt) {
    if (selector.empty()) {
        return attached ? std::format("device not found ({} attached)", *attached) : std::string("device not found");
    }
    if (!attached) {
        return std::format("device not found ({})", selector);
    }
    return std::format("device not found ({}, {} attached)", selector, *attached);
}

// A tag a sink cannot act on: "gr:tx_time at sample 10 not supported".
inline std::string tagNotSupported(std::string_view key, std::size_t sample) { return std::format("{} at sample {} not supported", key, sample); }

// A tag whose value has the wrong type: "invalid gr:tx_eob at sample 10 (bool)".
inline std::string tagInvalid(std::string_view key, std::size_t sample, std::string_view expected) { return std::format("invalid {} at sample {} ({})", key, sample, expected); }

// A library call that answered an error: "dev_set_freq failed: -1".
inline std::string callFailed(std::string_view call) { return std::format("{} failed", call); }

inline std::string callFailed(std::string_view call, long long code) { return std::format("{} failed: {}", call, code); }

inline std::string callFailed(std::string_view call, std::string_view detail) { return std::format("{} failed: {}", call, detail); }

} // namespace capture::text
