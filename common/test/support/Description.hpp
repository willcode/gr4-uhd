/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <capture/common/Description.hpp>
#include <capture/common/Properties.hpp>

#include <gnuradio-4.0/meta/reflection.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace capture::test {

/*| contract: the static description a block serves, as get() answers the status value radio,
        or an empty text where the block answers none.
*/
template <typename TBlock>
std::string descriptionOf(const TBlock& blk) {
    const auto held = blk.template get<std::string>(description::kStatusKey);
    return held.has_value() ? *held : std::string{};
}

/*| contract: write a description to name under the directory CAPTURE_RADIO_OUT names, for the
        checker the tree runs after the case and for a reader of the documents. Nothing is
        written where the variable is unset.
*/
inline void keepDescription(std::string_view name, const std::string& text) {
    if (const char* dir = std::getenv("CAPTURE_RADIO_OUT"); dir != nullptr) {
        std::ofstream(std::string(dir) + "/" + std::string(name)) << text;
    }
}

// The names of a reflected struct's members, in their order.
template <typename T>
std::vector<std::string> fieldNames() {
    return []<std::size_t... I>(std::index_sequence<I...>) { return std::vector<std::string>{std::string(std::string_view(gr::refl::data_member_name<T, I>))...}; }(std::make_index_sequence<gr::refl::data_member_count<T>>{});
}

/*| contract: the sensor types a Status member of type T can carry: flag for a bool, integer for
        a whole number, number for a real one, text or choice for a string, and those of the
        element for a list, which holds one entry per channel. A map, whose entries the device
        names at run time, is a text.
*/
template <typename T>
std::vector<description::SensorType> sensorTypesOf() {
    using U  = std::remove_cvref_t<T>;
    using ST = description::SensorType;
    if constexpr (std::same_as<U, bool>) {
        return {ST::flag};
    } else if constexpr (std::integral<U>) {
        return {ST::integer};
    } else if constexpr (std::floating_point<U>) {
        return {ST::number};
    } else if constexpr (std::same_as<U, std::string>) {
        return {ST::text, ST::choice};
    } else if constexpr (requires { typename U::value_type; } && std::same_as<U, std::vector<typename U::value_type>>) {
        return sensorTypesOf<typename U::value_type>();
    } else {
        return {ST::text};
    }
}

// Each member of a reflected struct by name, with the sensor types its C++ type can carry.
template <typename T>
std::vector<std::pair<std::string, std::vector<description::SensorType>>> memberSensorTypes() {
    return []<std::size_t... I>(std::index_sequence<I...>) {
        return std::vector<std::pair<std::string, std::vector<description::SensorType>>>{{std::string(std::string_view(gr::refl::data_member_name<T, I>)), sensorTypesOf<gr::refl::data_member_type<T, I>>()}...};
    }(std::make_index_sequence<gr::refl::data_member_count<T>>{});
}

/*| frame: the numbers that state no unit, by key: a state number and a word of flags a
        device defines, which count nothing and measure nothing. common/radio/check.py holds
        the same keys for the documents a case writes.
*/
inline constexpr std::array<std::string_view, 2> kBareNumbers{"gps_servo_state", "gps_servo_health"};

/*| contract: expectTyped<TStatus>(r) holds that a sensor states a type its Status member's C++
        type carries, choices where it is a choice and only there, and a unit and a resolution
        above zero where it is a number, and a resolution nowhere else. A number of
        kBareNumbers states no unit, and its resolution.
*/
template <typename TStatus>
void expectTyped(const description::Sensor& r, std::string_view who) {
    using namespace boost::ut;
    using ST = description::SensorType;
    expect(r.type.has_value()) << who << r.key << "states its type";
    if (!r.type) {
        return;
    }
    const auto members = memberSensorTypes<TStatus>();
    const auto member  = std::ranges::find(members, r.key, &std::pair<std::string, std::vector<ST>>::first);
    if (member != members.end()) {
        expect(std::ranges::find(member->second, *r.type) != member->second.end()) << who << r.key << "is stated as a" << description::typeName(*r.type) << "and its member holds no such value";
    }
    expect((*r.type == ST::choice) == !r.choices.empty()) << who << r.key << "lists choices where it is a choice and only there";
    if (*r.type == ST::number) {
        const bool bare = std::ranges::find(kBareNumbers, std::string_view(r.key)) != kBareNumbers.end();
        expect(r.unit.empty() == bare && r.resolution.has_value() && *r.resolution > 0.0) << who << r.key << (bare ? "states no unit and a resolution above zero" : "states its unit and a resolution above zero");
    } else {
        expect(!r.resolution.has_value()) << who << r.key << "states a resolution only as a number";
    }
}

/*| contract: expectDeclares<TSettings, TStatus>(doc) holds that the document states each
        member of the block's Settings once, under common or under every channel, and no other
        setting, that every channel states the same keys as the first, each key of either
        missing from neither, that its sensors, under common and under each channel, are the
        members of Status but radio and but the keys of lacks, each once, each typed as
        expectTyped holds, and that the shared table labels every key. lacks names the
        sensors the unit the document describes cannot state, which it leaves out.
        An item whose key the table describes gives no description of its own, and every other
        item gives one.
*/
template <typename TSettings, typename TStatus>
void expectDeclares(const description::Document& doc, std::string_view who, const std::vector<std::string_view>& lacks = {}) {
    using namespace boost::ut;
    const auto describedOnce = [who](const auto& table, const std::string& key, const std::string& own) {
        const auto        it     = std::ranges::find(table, std::string_view(key), &radio::Label::key);
        const bool        shared = it != table.end() && !it->description.empty();
        expect(shared != !own.empty()) << who << key << (shared ? "takes the table's description and gives none of its own" : "gives its own description, which the table lacks");
    };
    const auto describedItems = [&](const std::vector<description::Setting>& settings, const std::vector<description::Sensor>& sensors) {
        for (const description::Setting& s : settings) {
            describedOnce(radio::kSettingLabels, s.key, s.description);
        }
        for (const description::Sensor& r : sensors) {
            describedOnce(radio::kSensorLabels, r.key, r.description);
        }
    };
    describedItems(doc.whole, doc.sensors);
    for (const description::Channel& c : doc.channel) {
        describedItems(c.settings, c.sensors);
    }
    for (const description::Sensor& r : doc.sensors) {
        expectTyped<TStatus>(r, who);
    }
    for (const description::Channel& c : doc.channel) {
        for (const description::Sensor& r : c.sensors) {
            expectTyped<TStatus>(r, who);
        }
    }
    std::vector<std::string> stated;
    for (const description::Setting& s : doc.whole) {
        stated.push_back(s.key);
    }
    const auto keysOf = []<typename T>(const std::vector<T>& list) {
        std::vector<std::string> out;
        for (const T& item : list) {
            out.push_back(item.key);
        }
        std::ranges::sort(out);
        return out;
    };
    for (const description::Channel& c : doc.channel) {
        expect(keysOf(c.settings) == keysOf(doc.channel.front().settings)) << who << "channel" << c.name << "states the settings of channel" << doc.channel.front().name << "and no other";
        expect(keysOf(c.sensors) == keysOf(doc.channel.front().sensors)) << who << "channel" << c.name << "states the sensors of channel" << doc.channel.front().name << "and no other";
    }
    if (!doc.channel.empty()) {
        for (const description::Setting& s : doc.channel.front().settings) {
            stated.push_back(s.key);
        }
    }
    for (const std::string& key : stated) {
        expect(std::ranges::find(radio::kSettingLabels, key, &radio::Label::key) != radio::kSettingLabels.end()) << who << key << "has the shared table's labels";
    }
    std::vector<std::string> members = fieldNames<TSettings>();
    std::ranges::sort(members);
    std::ranges::sort(stated);
    expect(stated == members) << who << "states every setting it has and no other";
    std::vector<std::string> sensors;
    for (const description::Sensor& r : doc.sensors) {
        sensors.push_back(r.key);
    }
    if (!doc.channel.empty()) {
        for (const description::Sensor& r : doc.channel.front().sensors) {
            sensors.push_back(r.key);
        }
    }
    for (const std::string& key : sensors) {
        expect(std::ranges::find(radio::kSensorLabels, key, &radio::Label::key) != radio::kSensorLabels.end()) << who << key << "has the shared table's labels";
    }
    std::vector<std::string> status = fieldNames<TStatus>();
    std::erase(status, std::string(description::kStatusKey));
    for (const std::string_view key : lacks) {
        expect(std::erase(status, std::string(key)) == 1UZ) << who << key << "is a status value the unit lacks";
    }
    std::ranges::sort(status);
    std::ranges::sort(sensors);
    expect(sensors == status) << who << "states every status value but the description and those its unit lacks, each once";
}

/*| contract: the values a domain is tried with. inside holds each end of a range or of each of
        the ranges, the middle of each, and every choice, name or flag value. outside holds the
        values next to the domain that a reader could send: past each end, off the step of a
        range, in each gap between two ranges, between two choices, and a name no choice
        lists. A value off a step or in a gap lies a quarter of the way along, so the nearest
        value is never a tie.
*/
struct Tries {
    std::vector<description::Value> inside;
    std::vector<description::Value> outside;
};

inline Tries triesOf(const description::Domain& d) {
    using K = description::Domain::Kind;
    Tries t;
    switch (d.kind) {
    case K::range:
        for (const auto& b : {d.lo, d.hi}) {
            if (b) {
                t.inside.emplace_back(*b);
            }
        }
        if (d.lo && d.hi) {
            t.inside.emplace_back(d.step ? *d.lo + std::floor((*d.hi - *d.lo) / *d.step / 2.0) * *d.step : (*d.lo + *d.hi) / 2.0);
        }
        if (!d.lo && !d.hi) {
            t.inside.emplace_back(0.0);
        }
        if (d.lo) {
            t.outside.emplace_back(*d.lo - 1.0);
        }
        if (d.hi) {
            t.outside.emplace_back(*d.hi + 1.0);
        }
        if (d.lo && d.step && *d.step > 0.0) {
            t.outside.emplace_back(*d.lo + *d.step / 4.0);
        }
        break;
    case K::ranges:
        for (std::size_t i = 0; i < d.ranges.size(); ++i) {
            const auto [lo, hi] = d.ranges[i];
            t.inside.insert(t.inside.end(), {lo, hi, (lo + hi) / 2.0});
            if (i > 0UZ) {
                t.outside.emplace_back(d.ranges[i - 1UZ].second + (lo - d.ranges[i - 1UZ].second) / 4.0);
            }
        }
        if (!d.ranges.empty()) {
            t.outside.emplace_back(d.ranges.front().first - 1.0);
            t.outside.emplace_back(d.ranges.back().second + 1.0);
        }
        break;
    case K::choices:
        for (const std::string& n : d.names) {
            t.inside.emplace_back(n);
        }
        if (!d.names.empty()) {
            t.outside.emplace_back(std::string("no_such_choice"));
        }
        for (std::size_t i = 0; i < d.values.size(); ++i) {
            t.inside.emplace_back(d.values[i]);
            if (i > 0UZ) {
                t.outside.emplace_back(d.values[i - 1UZ] + (d.values[i] - d.values[i - 1UZ]) / 4.0);
            }
        }
        if (!d.values.empty()) {
            t.outside.emplace_back(d.values.front() - 1.0);
            t.outside.emplace_back(d.values.back() + 1.0);
        }
        break;
    case K::flag: t.inside = {true, false}; break;
    default: break;
    }
    std::erase_if(t.outside, [&d](const description::Value& v) { return std::holds_alternative<double>(v) && d.holds(std::get<double>(v)); });
    return t;
}

/*| contract: the value a numeric domain replaces v with where snap says nearest or below:
        the nearest value it takes, the lower of two at the same distance, or the next value
        below, the lowest where none is below. Nothing for a domain of no numbers.
*/
inline std::optional<double> replacementIn(const description::Domain& d, double v, std::string_view snap) {
    using K = description::Domain::Kind;
    std::vector<double> points;
    if (d.kind == K::choices) {
        points = d.values;
    } else if (d.kind == K::ranges) {
        for (const auto& [lo, hi] : d.ranges) {
            if (v >= lo && v <= hi) {
                return v;
            }
            points.insert(points.end(), {lo, hi});
        }
    } else if (d.kind == K::range) {
        const double c = std::clamp(v, d.lo.value_or(-std::numeric_limits<double>::infinity()), d.hi.value_or(std::numeric_limits<double>::infinity()));
        if (!d.step || !d.lo) {
            return c;
        }
        const double n = std::floor((c - *d.lo) / *d.step);
        points          = {*d.lo + n * *d.step, *d.lo + (n + 1.0) * *d.step};
        std::erase_if(points, [&d](double p) { return d.hi && p > *d.hi; });
    }
    if (points.empty()) {
        return std::nullopt;
    }
    std::ranges::sort(points);
    if (snap == "below") {
        const auto above = std::ranges::upper_bound(points, v);
        return above == points.begin() ? points.front() : *std::prev(above);
    }
    return *std::ranges::min_element(points, [v](double a, double b) { return std::abs(a - v) < std::abs(b - v); });
}

inline gr::pmt::Value pmtOf(const description::Value& v) {
    if (const bool* flag = std::get_if<bool>(&v)) {
        return *flag;
    }
    if (const double* n = std::get_if<double>(&v)) {
        return *n;
    }
    return std::get<std::string>(v);
}

/*| contract: the inside values a case has tried, by setting, domain, the values sent beside
        and the value, and whether any state of the block took one. expectEachTaken() holds
        that every value tried was taken at least once.
    why: an inside value refused in every state the case builds is a domain the block does
        not take, whatever reason the refusal gives.
*/
struct InsideTally {
    std::vector<std::pair<std::string, bool>> tried;

    void note(const std::string& what, bool taken) {
        const auto it = std::ranges::find(tried, what, &std::pair<std::string, bool>::first);
        if (it == tried.end()) {
            tried.emplace_back(what, taken);
        } else {
            it->second = it->second || taken;
        }
    }

    void expectEachTaken(std::string_view who) const {
        using namespace boost::ut;
        for (const auto& [what, taken] : tried) {
            expect(taken) << who << what << "is inside its domain and refused in every state the case built";
        }
    }
};

/*| contract: the group of each entry a channel setting holds on blk, in the order of the
        running channels: the group of each channel its channels setting selects, a channel
        being the group at that place in the document, or every group in order on a block that
        has no channels setting. A selected channel the document names no group for holds a
        null.
*/
template <typename TBlock>
std::vector<const description::Channel*> runningGroups(const TBlock& blk, const description::Document& doc) {
    std::vector<const description::Channel*> out;
    if (const auto selected = blk.template get<std::vector<gr::Size_t>>("channels"); selected) {
        for (const gr::Size_t i : *selected) {
            out.push_back(i < doc.channel.size() ? &doc.channel[i] : nullptr);
        }
        return out;
    }
    for (const description::Channel& c : doc.channel) {
        out.push_back(&c);
    }
    return out;
}

/*| contract: the number a default holds, as the description writes it: the value, or the first
        entry of a list. Nothing for a default that holds no number.
*/
inline std::optional<double> defaultNumber(std::string_view text) {
    while (!text.empty() && (text.front() == '[' || text.front() == ' ')) {
        text.remove_prefix(1);
    }
    const std::string head(text.substr(0, text.find_first_of(",]")));
    char*             end = nullptr;
    const double      v   = std::strtod(head.c_str(), &end);
    return end != head.c_str() && end == head.c_str() + head.size() ? std::optional<double>(v) : std::nullopt;
}

/*| contract: expectWidestIsChecked(blk, doc, tally) holds, for every setting under common and
        under each channel, for each domain it takes or each of its cases gives, and for each
        entry of a text domain with entries:
        - each value inside the domain, sent with the values the case tests, is taken by the
          block's check, or refused with a reason the refusal states against the key, which is
          printed for the reader; tally notes whether it was taken;
        - each value next to the domain and inside none of the setting's domains is refused,
          or taken where the setting or the entry states snap, and on a block that does not
          stream a set() of it leaves the block holding the value replacementIn() gives, after
          which the value held before is set again.
        A channel setting is sent as a list with one entry per running channel: the tried value
        in the entry of the group whose domain is tried, and in each other entry the default
        that group states, or the tried name or flag in every entry of a list of names or
        flags. An entry of a channel map, such as an element gain, holds that list of
        numbers under its key. A value of a
        domain that takes several, such as channels, is sent as the one entry of a list of
        channel indices, and a fraction or a negative number of it as the one entry of a list
        of numbers, which a host can send and the block refuses. A setting under common whose
        default is a list, such as one frequency for every channel, takes the tried number as
        the one entry of a list of numbers. The domains of
        every running group are tried, and a group no running channel holds is not tried in that
        state. A setting the description marks stopped_only is left out on a running block.
    verified-by: the case of each family that serves the static description whose name ends
        in a-value-inside-its-widest-domain-is-taken-or-refused
*/
template <typename TBlock>
void expectWidestIsChecked(TBlock& blk, const description::Document& doc, std::string_view who, InsideTally& tally) {
    using namespace boost::ut;
    const std::vector<const description::Channel*> running    = runningGroups(blk, doc);
    const auto                                     trySetting = [&](const description::Setting& s, const std::string& group) {
        if (s.change == "stopped_only" && blk.deviceUp()) {
            return;
        }
        const bool perChannel = !group.empty();
        // The place of the tried group among the running channels, and each other group's default.
        std::size_t                        place = running.size();
        std::vector<std::optional<double>> others;
        if (perChannel) {
            for (std::size_t i = 0; i < running.size(); ++i) {
                const description::Channel* g = running[i];
                std::optional<double>       fallback;
                if (g != nullptr) {
                    if (g->name == group && place == running.size()) {
                        place = i;
                    }
                    if (const auto own = std::ranges::find(g->settings, s.key, &description::Setting::key); own != g->settings.end()) {
                        fallback = defaultNumber(own->defaultValue);
                    }
                }
                others.push_back(fallback);
            }
            if (place == running.size()) {
                return; // no running channel holds this group
            }
        }
        // A value as the block takes it: under its entry, one per running channel, or as the one
        // entry of a list where the domain takes several.
        const auto valueOf = [&](const description::Value& v, const std::string& entry, bool multiple) -> gr::pmt::Value {
            const auto numbers = [&] {
                // A group that states no default takes the tried value too.
                std::vector<double> list;
                for (const std::optional<double>& d : others) {
                    list.push_back(d.value_or(std::get<double>(v)));
                }
                list[place] = std::get<double>(v);
                return list;
            };
            if (!entry.empty()) {
                if (perChannel && std::holds_alternative<double>(v)) {
                    return gr::property_map{{std::pmr::string(entry), numbers()}};
                }
                return gr::property_map{{std::pmr::string(entry), pmtOf(v)}};
            }
            if (multiple && std::holds_alternative<double>(v)) {
                const double n = std::get<double>(v);
                if (n < 0.0 || n != std::floor(n)) {
                    return std::vector<double>{n}; // no index: the list a host sends, refused
                }
                return std::vector<gr::Size_t>{static_cast<gr::Size_t>(n)};
            }
            if (!perChannel && s.defaultValue.starts_with('[') && std::holds_alternative<double>(v)) {
                return std::vector<double>{std::get<double>(v)};
            }
            if (perChannel && std::holds_alternative<std::string>(v)) {
                return std::vector<std::string>(running.size(), std::get<std::string>(v));
            }
            if (perChannel && std::holds_alternative<bool>(v)) {
                return std::vector<bool>(running.size(), std::get<bool>(v));
            }
            if (perChannel && std::holds_alternative<double>(v)) {
                return numbers();
            }
            return pmtOf(v);
        };
        // One domain, how a value reaches it, and the values sent beside it.
        struct Target {
            std::string                                            name;
            const description::Domain*                             domain;
            std::string                                            entry;
            std::vector<std::pair<std::string, description::Value>> beside;
            std::string                                            snap;
        };
        std::vector<Target> targets;
        for (std::size_t c = 0; c < std::max<std::size_t>(1UZ, s.cases.size()); ++c) {
            const description::Domain& d = s.cases.empty() ? s.takes : s.cases[c].takes;
            std::vector<std::pair<std::string, description::Value>> beside;
            if (!s.cases.empty()) {
                for (const description::Test& t : s.cases[c].tests) {
                    if (t.op.empty() && !t.values.empty()) {
                        beside.emplace_back(t.key, t.values.front());
                    }
                }
            }
            const std::string name = perChannel ? "channel " + group + " " + s.key : s.key;
            if (d.kind == description::Domain::Kind::text) {
                for (std::size_t i = 0; i < d.entryKeys.size() && i < d.entryDomains.size(); ++i) {
                    targets.push_back({.name = name + "." + d.entryKeys[i], .domain = &d.entryDomains[i], .entry = d.entryKeys[i], .beside = beside,
                        .snap = d.entryDomains[i].snap.empty() ? s.snap : d.entryDomains[i].snap});
                }
            } else {
                targets.push_back({.name = name, .domain = &d, .entry = {}, .beside = beside, .snap = s.snap});
            }
        }
        const auto insideAny = [&](const Target& at, double v) {
            return std::ranges::any_of(targets, [&](const Target& t) { return t.entry == at.entry && t.domain->holds(v); });
        };
        for (const Target& t : targets) {
            const auto send = [&](const description::Value& v) {
                gr::property_map map;
                for (const auto& [key, value] : t.beside) {
                    map.insert_or_assign(std::pmr::string(key), pmtOf(value));
                }
                map.insert_or_assign(std::pmr::string(s.key), valueOf(v, t.entry, t.domain->multiple));
                return map;
            };
            std::string besideText;
            for (const auto& [key, value] : t.beside) {
                besideText += " with " + key + " " + description::valueText(value);
            }
            const Tries tries = triesOf(*t.domain);
            for (const description::Value& v : tries.inside) {
                const auto checked = blk.check(send(v));
                tally.note(t.name + " " + description::valueText(v) + besideText, checked.has_value());
                if (!checked.has_value()) {
                    const bool stated = std::ranges::any_of(checked.error(), [&](const auto& r) { return !r.reason.empty() && (r.key == s.key || std::ranges::any_of(t.beside, [&r](const auto& b) { return b.first == r.key; })); });
                    expect(stated) << who << t.name << description::valueText(v) << "is refused inside its domain with a reason against the key";
                    for (const auto& r : checked.error()) {
                        std::printf("%.*s: %s %s refused inside the widest domain: %s: %s\n", static_cast<int>(who.size()), who.data(), t.name.c_str(), description::valueText(v).c_str(), r.key.c_str(), r.reason.c_str());
                    }
                }
            }
            for (const description::Value& v : tries.outside) {
                if (std::holds_alternative<double>(v) && insideAny(t, std::get<double>(v))) {
                    continue; // inside the domain of another case
                }
                const bool replaced = !t.snap.empty() && std::holds_alternative<double>(v);
                const auto checked  = blk.check(send(v));
                expect(checked.has_value() == replaced) << who << t.name << description::valueText(v) << (replaced ? "is taken outside its domain, and the hook replaces it" : "is refused outside every domain of the setting");
                if (!replaced || blk.deviceUp() || !t.beside.empty()) {
                    continue;
                }
                const auto before = blk.get(s.key);
                const auto took   = blk.set(gr::property_map{{std::pmr::string(s.key), valueOf(v, t.entry, t.domain->multiple)}});
                std::optional<double> held;
                if (!t.entry.empty()) {
                    if (const auto map = blk.template get<gr::property_map>(s.key); map) {
                        if (const auto it = map->find(std::pmr::string(t.entry)); it != map->end()) {
                            held = capture::detail::numberIn(it->second);
                            if (const auto list = it->second.template get_if<gr::Tensor<double>>(); perChannel && list != nullptr && place < list->size()) {
                                held = (*list)[place];
                            }
                        }
                    }
                } else if (perChannel) {
                    if (const auto list = blk.template get<std::vector<double>>(s.key); list && place < list->size()) {
                        held = (*list)[place];
                    }
                } else if (const auto n = blk.template get<double>(s.key); n) {
                    held = *n;
                } else if (const auto one = blk.template get<std::vector<double>>(s.key); one && !one->empty()) {
                    held = one->front(); // a list under common, which every channel takes
                }
                const auto want = replacementIn(*t.domain, std::get<double>(v), t.snap);
                expect(took.has_value() && held.has_value() && held == want) << who << t.name << std::get<double>(v) << "is held as" << held.value_or(std::nan("")) << "where snap" << t.snap << "gives" << want.value_or(std::nan(""));
                if (before) {
                    std::ignore = blk.set(gr::property_map{{std::pmr::string(s.key), before->value}});
                }
            }
        }
    };
    for (const description::Setting& s : doc.whole) {
        trySetting(s, {});
    }
    for (const description::Channel& c : doc.channel) {
        for (const description::Setting& s : c.settings) {
            trySetting(s, c.name);
        }
    }
}

} // namespace capture::test
