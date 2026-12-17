/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <capture/common/RadioLabels.hpp>
#include <capture/common/RadioText.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace capture::description {

/*| role: the static radio description a block serves as its status value radio: a YAML text
        that states every setting the block has, the widest value each takes and the sensors,
        and holds no present value.
    contract: a block builds a Document from the tables its check and its settings hook read,
        and render() writes it. The settings of the text are the same for every block of a
        family that drives the same model, whatever its settings hold; its sensors are those
        the unit read can state. A block writes it again only when it reads which model it
        drives. A domain is the widest the model takes, and the block refuses what the
        present state does not allow, with the rule as the reason. Each item carries the
        display and short labels the shared table gives its key. Comments at the end, # lines,
        are for a reader and a host ignores them.
    frame: a setting under common is one value. A setting under a channel travels as a list
        with one entry per running channel, in the order of the running channels. A list of
        another count is refused, and an empty list changes nothing. A sensor, a value the
        block reports, stands under sensors at the level it applies to: inside common for the
        whole block, inside each channel's group for a value of each channel, which the block
        reports as a list in the same order. A sensor states its type, a number its unit and
        resolution, and a choice its words; a reading holds one fact, a number as a number.
    contract: a reading the unit did not state is marked in the value. A number not read is
        NaN, from the entry of the start to the first poll and on a unit that lacks the
        sensor; a whole number a unit may lack is therefore a number of resolution 1. A
        two-state sensor a unit may lack, or that reads nothing before its first poll, is a
        choice of its two words and kUnread, starting at kUnread. A text not read is empty.
        The details of each such sensor say so, in kNotStatedNumber or kNotStatedWord. Those
        of a list, one entry per running channel, say when the list is empty, in
        kNotStatedList, and those of a list of numbers in kNotStatedEntry, which ends in
        that sentence.
    contract: a start publishes each reading the device states during a stream at its not-stated
        value at its entry, right behind its write of the stream state starting and before the
        open, and a stop puts each back to that value through the same function: a starting
        block reports NaN for each number, as a block never started does, and a stopped one no
        reading of a unit it has released. A stop writes the stream state stopped or failed
        first, as a start writes starting first. A host that reads the word and the readings
        in one get() and reads streaming holds, for each such reading, a value of the run that
        streams or the not-stated value: never a value of a run before. A reading that waits
        for its first poll reads not stated under streaming until that poll. A host that reads
        key by key reads the word again behind the readings. Between its write of the
        word and its write of the readings the block reads the new word beside the readings it
        held. In a block that holds a _startMutex a stop on another thread than a start waits
        for the start's last steps, and the last word is the stop's. A list of one entry per running channel is empty
        from the entry of a start until the open has read the unit and from a stop on. The
        stream state, the description, the unit's facts an open read and the counts the block
        keeps for the run that ended hold their values across the stop, and so do the block's
        own gauges queued_samples, unconfirmed_bound and ring_idle and the sample_rate and
        frequency a source with no tuner states.
    contract: a Status member that holds a number the device states during a stream, a
        sensor, a filter or a frequency in force or a figure of the transport, defaults to
        kNotRead: a block never started reads it as not stated, the value a stop publishes. A
        count the block keeps for its own run, the dropped samples, the underruns it saw or
        the samples unsent at a stop, defaults to 0, and the sample_rate and frequency of a
        source with no tuner to the values it states ahead of a start. A list is empty before
        the first start, and kNotStatedList says so.
    trap: the default rests on core, which reports each member that differs from its last
        copy and takes two NaN as equal. Under a comparison where NaN differs from itself a
        NaN member goes out at every copy, over the value the block published under its key.
*/

// The status key of the description.
inline constexpr std::string_view kStatusKey = "radio";

// The direction of a block that takes samples in from a device, and of one that puts them out.
inline constexpr std::string_view kIn  = "in";
inline constexpr std::string_view kOut = "out";

// A value a test names: a number, or a name such as an enum's.
using Value = std::variant<double, std::string, bool>;

inline std::string valueText(const Value& v) {
    if (const bool* flag = std::get_if<bool>(&v)) {
        return *flag ? "true" : "false";
    }
    return std::holds_alternative<double>(v) ? radio::number(std::get<double>(v)) : radio::scalar(std::get<std::string>(v));
}

/*| contract: one test of a case or of a disabled entry, on a setting or a sensor of the document:
        the value equals one of values (op empty), or op is above, below, from or upto and
        values holds the one bound.
*/
struct Test {
    std::string        key{};
    std::vector<Value> values{};
    std::string        op{};
};

// The `if` map of a case, as flow YAML.
inline std::string testsText(const std::vector<Test>& tests) {
    std::string out = "{";
    for (std::size_t i = 0; i < tests.size(); ++i) {
        const Test& t = tests[i];
        out += (i == 0UZ ? "" : ", ") + t.key + ": ";
        if (!t.op.empty()) {
            out += "{" + t.op + ": " + (t.values.empty() ? std::string("null") : valueText(t.values.front())) + "}";
        } else if (t.values.size() == 1UZ) {
            out += valueText(t.values.front());
        } else {
            out += "{in: [";
            for (std::size_t j = 0; j < t.values.size(); ++j) {
                out += (j == 0UZ ? "" : ", ") + valueText(t.values[j]);
            }
            out += "]}";
        }
    }
    return out + "}";
}

/*| role: what a setting takes.
    contract: ranges, choices or absent is written, and a range is written as one entry of
        ranges. A flag or a text writes no domain, a text with entries its entries alone.
        The kinds below are this writer's own. holds() answers whether the domain takes a number or a name by the rule of its
        kind: lo <= v <= hi with v on the step from lo, inside one of the ranges, equal to one
        of the choices, 0 or 1 for a flag, any name for a text, nothing for absent. A text with
        entries takes a map whose keys are the entries, each value held to its own domain. An
        entry writes its own snap and description beside its domain where it holds them.
    verified-by: the case of each family that serves the static description whose name ends
        in a-value-inside-its-widest-domain-is-taken-or-refused
*/
struct Domain {
    enum class Kind { range, ranges, choices, flag, text, absent };
    Kind                                   kind = Kind::text;
    std::optional<double>                  lo{};
    std::optional<double>                  hi{};
    std::optional<double>                  step{};
    std::vector<std::pair<double, double>> ranges{};
    std::vector<double>                    values{}; // choices of numbers
    std::vector<std::string>               names{};  // choices of names
    bool                                   multiple = false;
    std::vector<std::string>               entryKeys{}; // a text's entries, each with its own domain
    std::vector<Domain>                    entryDomains{};
    std::string                            reason{};  // absent
    std::string                            snap{}; // an entry's own, where it differs from the setting's
    std::string                            description{}; // an entry's own: what that stage does, written after its snap

    static Domain rangeOf(std::optional<double> lo, std::optional<double> hi, std::optional<double> step = std::nullopt) { return {.kind = Kind::range, .lo = lo, .hi = hi, .step = step}; }
    static Domain rangesOf(std::vector<std::pair<double, double>> ranges) { return {.kind = Kind::ranges, .ranges = std::move(ranges)}; }
    static Domain choicesOf(std::vector<double> values) { return {.kind = Kind::choices, .values = std::move(values)}; }
    static Domain namesOf(std::vector<std::string> names) { return {.kind = Kind::choices, .names = std::move(names)}; }
    static Domain flag() { return {.kind = Kind::flag}; }
    static Domain text() { return {.kind = Kind::text}; }
    static Domain entriesOf(std::vector<std::string> keys, std::vector<Domain> domains) { return {.kind = Kind::text, .entryKeys = std::move(keys), .entryDomains = std::move(domains)}; }
    static Domain absent(std::string reason) { return {.kind = Kind::absent, .reason = std::move(reason)}; }

    [[nodiscard]] bool holds(double v) const {
        switch (kind) {
        case Kind::range: {
            if ((lo && v < *lo) || (hi && v > *hi) || !std::isfinite(v)) {
                return false;
            }
            if (!step || *step <= 0.0) {
                return true;
            }
            const double n = (v - lo.value_or(0.0)) / *step;
            return std::abs(n - std::round(n)) < 1e-9;
        }
        case Kind::ranges: return std::ranges::any_of(ranges, [v](const auto& r) { return v >= r.first && v <= r.second; });
        case Kind::choices: return std::ranges::find(values, v) != values.end();
        case Kind::flag: return v == 0.0 || v == 1.0;
        default: return false;
        }
    }

    [[nodiscard]] bool holds(std::string_view name) const {
        if (kind == Kind::text) {
            return entryKeys.empty();
        }
        return kind == Kind::choices && std::ranges::find(names, name) != names.end();
    }
};

/*| contract: one case of a setting: the tests it holds under, all of them at once, and the
        domain it gives. A case with no test holds always and stands last. A test names a
        setting or a sensor, never a state of the block.
*/
struct Case {
    std::vector<Test> tests{};
    Domain            takes{};
};

// A state in which a setting is held without effect, and why.
struct Disabled {
    std::vector<Test> tests{};
    std::string       description{};
};

/*| role: one setting of the document.
    contract: takes is the domain where cases is empty; otherwise the first case whose tests
        hold gives it. shared says another block of the device, or another channel, holds the
        same value. change is stopped_only, running_only or next_start, and empty for a
        change taken at any time. attenuation says a higher value gives less signal.
        defaultValue is YAML text, the texts are quoted.
*/
struct Setting {
    std::string              key{};
    std::string              description{};
    std::string              details{};
    std::string              unit{};
    bool                     attenuation = false;
    Domain                   takes{};
    std::vector<Case>        cases{};
    bool                     shared = false;
    std::string              change{};
    std::string              snap{};
    std::vector<std::string> affects{};
    std::vector<Disabled>    disabled{};
    std::string              caution{};
    std::string              defaultValue{};

    // Every domain the setting can take: its own, or each of its cases'.
    [[nodiscard]] std::vector<const Domain*> domains() const {
        std::vector<const Domain*> out;
        if (cases.empty()) {
            out.push_back(&takes);
        }
        for (const Case& c : cases) {
            out.push_back(&c.takes);
        }
        return out;
    }
};

/*| contract: what a sensor's value is. number is a real quantity in the sensor's unit, integer
        a whole count, text a name or a record the device gives, flag true or false, and choice
        one word of the sensor's choices.
*/
enum class SensorType { number, integer, text, flag, choice };

inline std::string_view typeName(SensorType t) {
    switch (t) {
    case SensorType::number: return "number";
    case SensorType::integer: return "integer";
    case SensorType::text: return "text";
    case SensorType::flag: return "flag";
    case SensorType::choice: return "choice";
    }
    return {};
}

/*| contract: one sensor, a value the block reports: what it is and never how to show it. type
        is stated for every sensor, choices for a choice alone, and unit and resolution for a
        number. resolution is the smallest difference in the unit that the reading can state
        and a user can act on: the sensor's own step where the device states one, and 1 where
        it does not. A reading holds the value the device states, never one rounded to it.
        A state number or a word of flags a device defines is a number with no unit, and the
        checker of the format names each such key.
*/
struct Sensor {
    std::string               key{};
    std::string               description{};
    std::string               details{};
    std::string               unit{};
    std::optional<SensorType> type{};
    std::vector<std::string>  choices{};
    std::optional<double>     resolution{};
};

// What a reading the unit did not state holds, a number and a word, and the sentence a sensor's details give for each.
inline constexpr double           kNotRead         = std::numeric_limits<double>::quiet_NaN(); // a number the unit did not state
inline constexpr std::string_view kUnread          = "unread";
inline constexpr std::string_view kNotStatedNumber = "NaN means the unit did not state the reading. A block never started reads NaN.";
inline constexpr std::string_view kNotStatedWord   = "The word unread means the unit did not state the reading.";
inline constexpr std::string_view kNotStatedList   = "The list is empty until a start has read the unit and from a stop on.";
inline constexpr std::string_view kNotStatedEntry  = "NaN in an entry means the unit did not state the reading of that channel. The list is empty until a start has read the unit and from a stop on.";

// The words of a lock a unit may not state, and of a part a unit may not state it carries.
inline constexpr std::string_view kUnlocked = "unlocked"; // a lock that does not hold
inline std::vector<std::string> lockWords() { return {"locked", std::string(kUnlocked), std::string(kUnread)}; }
inline std::vector<std::string> presenceWords() { return {"present", "absent", std::string(kUnread)}; }

// details with the sentence a sensor that may read unread or NaN states after it.
inline std::string notStated(std::string_view details, std::string_view sentence) { return details.empty() ? std::string(sentence) : std::format("{} {}", details, sentence); }

// True for two equal readings and for two NaN, two numbers not read.
inline bool sameReading(double a, double b) { return a == b || (std::isnan(a) && std::isnan(b)); }

// One channel: its name, the settings each channel holds for itself and the sensors of that channel.
struct Channel {
    std::string          name{};
    std::vector<Setting> settings{};
    std::vector<Sensor>  sensors{};
};

struct Document {
    std::string                                      title{};
    std::string                                      direction{}; // kIn or kOut
    std::vector<std::string>                         comments{}; // for a reader, written as # lines at the end; a host ignores them
    std::vector<Setting>                             whole{};   // written under common: one value for the whole block
    std::vector<Channel>                             channel{};
    std::vector<Sensor>                              sensors{}; // written under common: the whole block's
};

/*| contract: the ranges given, sorted and with every two that overlap or touch joined into
        one: the band a list of bands reaches.
*/
inline std::vector<std::pair<double, double>> joined(std::vector<std::pair<double, double>> ranges) {
    std::ranges::sort(ranges);
    std::vector<std::pair<double, double>> out;
    for (const auto& r : ranges) {
        if (!out.empty() && r.first <= out.back().second) {
            out.back().second = std::max(out.back().second, r.second);
        } else {
            out.push_back(r);
        }
    }
    return out;
}

// A list of numbers, or of keys, in flow style.
inline std::string numbers(const std::vector<double>& values) {
    std::string out = "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
        out += (i == 0UZ ? "" : ", ") + radio::number(values[i]);
    }
    return out + "]";
}

inline std::string keys(const std::vector<std::string>& names) {
    std::string out = "[";
    for (std::size_t i = 0; i < names.size(); ++i) {
        out += (i == 0UZ ? "" : ", ") + names[i];
    }
    return out + "]";
}

/*| contract: the fields of a domain, each as `name: value` with its value in flow style, in
        the form's order.
*/
inline std::vector<std::pair<std::string, std::string>> domainFields(const Domain& d) {
    using K = Domain::Kind;
    const auto bound = [](const std::optional<double>& b) { return b ? radio::number(*b) : std::string("null"); };
    switch (d.kind) {
    case K::range: {
        std::vector<std::pair<std::string, std::string>> out{{"ranges", "[[" + bound(d.lo) + ", " + bound(d.hi) + "]]"}};
        if (d.step) {
            out.emplace_back("step", radio::number(*d.step));
        }
        return out;
    }
    case K::ranges: {
        std::string out = "[";
        for (std::size_t i = 0; i < d.ranges.size(); ++i) {
            out += (i == 0UZ ? "[" : ", [") + radio::number(d.ranges[i].first) + ", " + radio::number(d.ranges[i].second) + "]";
        }
        return {{"ranges", out + "]"}};
    }
    case K::choices: {
        std::string out = "[";
        if (!d.names.empty()) {
            for (std::size_t i = 0; i < d.names.size(); ++i) {
                out += (i == 0UZ ? "" : ", ") + radio::scalar(d.names[i]);
            }
            out += "]";
        } else {
            out = numbers(d.values);
        }
        std::vector<std::pair<std::string, std::string>> fields{{"choices", out}};
        if (d.multiple) {
            fields.emplace_back("multiple", "true");
        }
        return fields;
    }
    case K::flag: return {};
    case K::text: {
        std::vector<std::pair<std::string, std::string>> out;
        if (!d.entryKeys.empty()) {
            std::string entries = "{";
            for (std::size_t i = 0; i < d.entryKeys.size() && i < d.entryDomains.size(); ++i) {
                std::string inner = "{";
                for (const auto& [name, value] : domainFields(d.entryDomains[i])) {
                    inner += (inner.size() == 1UZ ? "" : ", ") + name + ": " + value;
                }
                inner += d.entryDomains[i].snap.empty() ? "" : ", snap: " + d.entryDomains[i].snap;
                inner += d.entryDomains[i].description.empty() ? "" : ", description: " + radio::scalar(d.entryDomains[i].description);
                entries += (i == 0UZ ? "" : ", ") + d.entryKeys[i] + ": " + inner + "}";
            }
            out.emplace_back("entries", entries + "}");
        }
        return out;
    }
    case K::absent: return {{"absent", radio::scalar(d.reason)}};
    }
    return {};
}

/*| contract: the document as YAML text: direction, title, common, channel, each
        group's settings and then its sensors, and the comments last as # lines. Each item
        opens with its display and short labels from the shared table, then a setting's
        domain or cases, or a sensor's type, choices, unit and resolution, and its texts last. The description of a key the table describes is
        the table's, and the item's own otherwise.
    verified-by: the case of each family that serves the static description whose name ends
        in describes-the-model-it-drives
*/
inline std::string render(const Document& doc) {
    std::string y;
    const auto  line = [&y](std::string_view indent, std::string_view key, const std::string& value) {
        if (!value.empty()) {
            y.append(indent).append(key).append(": ").append(value).append("\n");
        }
    };
    const auto text = [](const std::string& t) { return t.empty() ? std::string{} : radio::scalar(t); };
    line("", "direction", doc.direction);
    line("", "title", text(doc.title));
    const auto labels = [&](const std::string& indent, const auto& table, const std::string& key) {
        if (const auto it = std::ranges::find(table, std::string_view(key), &radio::Label::key); it != table.end()) {
            line(indent, "display", radio::scalar(std::string(it->display)));
            line(indent, "short", radio::scalar(std::string(it->shortLabel)));
        }
    };
    // The table's description of a key several families share, else the item's own.
    const auto describedAs = [&](const auto& table, const std::string& key, const std::string& own) {
        const auto it = std::ranges::find(table, std::string_view(key), &radio::Label::key);
        return text(it != table.end() && !it->description.empty() ? std::string(it->description) : own);
    };
    const auto settings = [&](std::string_view indent, const std::vector<Setting>& list) {
        const std::string in(indent);
        for (const Setting& s : list) {
            y += in + s.key + ":\n";
            labels(in + "  ", radio::kSettingLabels, s.key);
            if (s.cases.empty()) {
                for (const auto& [name, value] : domainFields(s.takes)) {
                    line(in + "  ", name, value);
                }
            } else {
                y += in + "  cases:\n";
                for (const Case& c : s.cases) {
                    std::string lead = in + "    - ";
                    if (!c.tests.empty()) {
                        y += lead + "if: " + testsText(c.tests) + "\n";
                        lead = in + "      ";
                    }
                    for (const auto& [name, value] : domainFields(c.takes)) {
                        y += lead + name + ": " + value + "\n";
                        lead = in + "      ";
                    }
                }
            }
            line(in + "  ", "shared", s.shared ? "true" : "");
            line(in + "  ", "change", s.change);
            line(in + "  ", "unit", s.unit);
            line(in + "  ", "attenuation", s.attenuation ? "true" : "");
            line(in + "  ", "snap", s.snap);
            line(in + "  ", "affects", s.affects.empty() ? std::string{} : keys(s.affects));
            if (!s.disabled.empty()) {
                y += in + "  disabled:\n";
                for (const Disabled& i : s.disabled) {
                    y += in + "    - {if: " + testsText(i.tests) + ", description: " + radio::scalar(i.description) + "}\n";
                }
            }
            line(in + "  ", "caution", text(s.caution));
            line(in + "  ", "default", s.defaultValue);
            line(in + "  ", "description", describedAs(radio::kSettingLabels, s.key, s.description));
            line(in + "  ", "details", text(s.details));
        }
    };
    const auto sensors = [&](std::string_view indent, const std::vector<Sensor>& list) {
        if (list.empty()) {
            return;
        }
        const std::string in(indent);
        y += in + "sensors:\n";
        for (const Sensor& r : list) {
            y += in + "  " + r.key + ":\n";
            labels(in + "    ", radio::kSensorLabels, r.key);
            line(in + "    ", "type", r.type ? std::string(typeName(*r.type)) : std::string{});
            if (!r.choices.empty()) {
                std::string list = "[";
                for (std::size_t i = 0; i < r.choices.size(); ++i) {
                    list += (i == 0UZ ? "" : ", ") + radio::scalar(r.choices[i]);
                }
                line(in + "    ", "choices", list + "]");
            }
            line(in + "    ", "unit", r.unit);
            line(in + "    ", "resolution", r.resolution ? radio::number(*r.resolution) : std::string{});
            line(in + "    ", "description", describedAs(radio::kSensorLabels, r.key, r.description));
            line(in + "    ", "details", text(r.details));
        }
    };
    y += "common:\n";
    settings("  ", doc.whole);
    sensors("  ", doc.sensors);
    if (!doc.channel.empty()) {
        y += "channel:\n";
        for (const Channel& c : doc.channel) {
            y += "  " + radio::scalar(c.name) + ":\n";
            settings("    ", c.settings);
            sensors("    ", c.sensors);
        }
    }
    for (const std::string& c : doc.comments) {
        y += "# " + c + "\n";
    }
    return y;
}

// The longest interval between two time tags, in seconds: eleven days.
inline constexpr double kTimeTagCeilingS = 1.0e6;

/*| contract: the three time-tag settings of a source that serves the static form, with the
        defaults given. time_tag_interval takes 0 to kTimeTagCeilingS seconds, and the block's
        check refuses a value outside.
*/
inline std::vector<Setting> timeTagSettings(bool emitDefault, double intervalDefault, std::string_view nameDefault) {
    return {
        {.key     = "emit_time_tags",
         .details = "Each tag carries `time_tag_name` as gr:trigger_name and, as gr:trigger_time, the host clock's time in nanoseconds of the first sample of its block.",
         .takes   = Domain::flag(), .defaultValue = emitDefault ? "true" : "false"},
        {.key = "time_tag_interval", .details = "A value of 0 tags every block of samples.", .unit = "s", .takes = Domain::rangeOf(0.0, kTimeTagCeilingS), .defaultValue = radio::number(intervalDefault)},
        {.key = "time_tag_name", .takes = Domain::text(), .defaultValue = radio::scalar(nameDefault)},
    };
}

// Whether a block's Status reports each of the shared sensors, by its member of that name.
template <typename TStatus>
concept ReportsStreamState = requires(const TStatus& s) { s.stream_state; };
template <typename TStatus>
concept ReportsDroppedSamples = requires(const TStatus& s) { s.dropped_samples; };
template <typename TStatus>
concept ReportsDroppedMarkers = requires(const TStatus& s) { s.dropped_markers; };
template <typename TStatus>
concept ReportsDeviceModel = requires(const TStatus& s) { s.device_model; };

template <typename TStatus>
concept ReportsCurrentSampleRate = requires(const TStatus& s) { s.current_sample_rate; };
template <typename TStatus>
concept ReportsCurrentFrequency = requires(const TStatus& s) { s.current_frequency; };

/*| contract: the readings of the value the device holds for a setting, which every block that
        reports one states the same way: current_sample_rate for the whole block, and
        current_frequency as a list with one entry per listed channel, inside each channel's
        group. Each reads not stated before a start and from a stop on.
*/
inline Sensor currentSampleRateSensor() {
    return {.key = "current_sample_rate", .description = {}, .details = std::format("The setting keeps the rate set. {}", kNotStatedNumber), .unit = "Hz", .type = SensorType::number, .resolution = 1.0};
}
inline Sensor currentFrequencySensor() {
    return {.key = "current_frequency", .description = {}, .details = std::format("The setting keeps the frequency set. {}", kNotStatedList), .unit = "Hz", .type = SensorType::number, .resolution = 1.0};
}

// The channel group's current_frequency where TStatus reports it, for a block whose channels tune apart.
template <typename TStatus>
std::vector<Sensor> currentChannelSensors() {
    std::vector<Sensor> out;
    if constexpr (ReportsCurrentFrequency<TStatus>) {
        out.push_back(currentFrequencySensor());
    }
    return out;
}

// The text of stream_state, which every block that reports it shares, and its words.
inline constexpr std::string_view kStreamStateDetails = "A failed stream gave up on the device and stays failed until the next start.";

inline std::vector<std::string> streamStateWords() { return {"starting", "streaming", "stopped", "failed"}; }

/*| contract: the shared sensors a receive source reports for the whole block, under names with
        no direction prefix: stream_state, dropped_samples, dropped_markers, device_model and
        current_sample_rate, each where TStatus has a member of that name, so the description states only what the
        block reports. The texts of the family say what the loss count includes and what the
        model's name holds, where a reader would get them wrong. The table describes the five.
    verified-by: radio.a-block-states-only-the-sensors-it-reports
*/
template <typename TStatus>
std::vector<Sensor> streamSensors(std::string droppedDetails, std::string modelDetails) {
    std::vector<Sensor> out;
    if constexpr (ReportsStreamState<TStatus>) {
        out.push_back({.key = "stream_state", .description = {}, .details = std::string(kStreamStateDetails), .type = SensorType::choice, .choices = streamStateWords()});
    }
    if constexpr (ReportsDroppedSamples<TStatus>) {
        out.push_back({.key = "dropped_samples", .description = {}, .details = std::move(droppedDetails), .unit = "samples", .type = SensorType::integer});
    }
    if constexpr (ReportsDroppedMarkers<TStatus>) {
        out.push_back({.key = "dropped_markers", .description = {}, .details = "A gap that lost its marker reads as a continuous stream.", .unit = "markers", .type = SensorType::integer});
    }
    if constexpr (ReportsDeviceModel<TStatus>) {
        out.push_back({.key = "device_model", .description = {}, .details = std::move(modelDetails), .type = SensorType::text});
    }
    if constexpr (ReportsCurrentSampleRate<TStatus>) {
        out.push_back(currentSampleRateSensor());
    }
    return out;
}

/*| contract: the shared sensors a transmit sink reports for the whole block, under the same
        names as a source's: stream_state, device_model and current_sample_rate, each where TStatus has a
        member of that name. A sink states its own counts beside them.
    verified-by: radio.a-sink-reports-its-stream-and-its-model,
        radio.a-block-states-only-the-sensors-it-reports
*/
template <typename TStatus>
std::vector<Sensor> txStreamSensors(std::string modelDetails) {
    std::vector<Sensor> out;
    if constexpr (ReportsStreamState<TStatus>) {
        out.push_back({.key = "stream_state", .description = {}, .details = std::string(kStreamStateDetails), .type = SensorType::choice, .choices = streamStateWords()});
    }
    if constexpr (ReportsDeviceModel<TStatus>) {
        out.push_back({.key = "device_model", .description = {}, .details = std::move(modelDetails), .type = SensorType::text});
    }
    if constexpr (ReportsCurrentSampleRate<TStatus>) {
        out.push_back(currentSampleRateSensor());
    }
    return out;
}

} // namespace capture::description
