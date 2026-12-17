/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/Message.hpp>

#include <capture/common/ControlDesc.hpp>
#include <capture/common/Discovery.hpp>
#include <capture/common/Texts.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <expected>
#include <format>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

/*| role: the two message properties every device block answers, and the property maps a
        control descriptor and a device listing travel in.
    frame: the keys of every map here are stated once, in knowledge/common.md, and
        the conversions below are their one spelling.
    contract: controls answers Get with the surface the block states for the device it holds,
        and Subscribe with the same surface; a subscriber then receives it again, as a
        notification, each time it differs from the one last sent. devices answers Get with
        the family's listing.
    contract: a host writes a device through the block's settings, set() or a settings
        message, and reads a device's readings and counters through get() of its Status
        members. The surface states each setting's domain on the unit in force, which no
        setting's description carries.
    contract: a block registers the two when it is built, so a block that has not started
        answers them too. controls then answers the surface the discovery probe states for the
        selector, the rate, the frequency, the gain mode and the wire format the block's
        settings hold.
    contract: each block states controlSurface(), the surface of the device it holds at the
        rate and the frequency in force, computed from a Snapshot without the block's control
        mutex. Its controlProperty() forwards to answerControlProperty.
    trap: every answer runs on the scheduler worker that runs the block, and holds the
        block's stream while it is made.
*/
namespace capture {

namespace property {
inline constexpr const char* kControls = "controls";
inline constexpr const char* kDevices  = "devices";
} // namespace property

namespace detail {

// A number a caller put in a map, whatever arithmetic type it arrived as.
inline std::optional<double> numberIn(const gr::pmt::Value& v) {
    if (const auto* d = v.get_if<double>()) {
        return *d;
    }
    if (const auto* f = v.get_if<float>()) {
        return static_cast<double>(*f);
    }
    if (const auto* b = v.get_if<bool>()) {
        return *b ? 1.0 : 0.0;
    }
    if (const auto* i = v.get_if<std::int64_t>()) {
        return static_cast<double>(*i);
    }
    if (const auto* i = v.get_if<std::int32_t>()) {
        return static_cast<double>(*i);
    }
    if (const auto* i = v.get_if<std::uint64_t>()) {
        return static_cast<double>(*i);
    }
    if (const auto* i = v.get_if<std::uint32_t>()) {
        return static_cast<double>(*i);
    }
    return std::nullopt;
}

inline const gr::pmt::Value* field(const gr::property_map& map, std::string_view key) {
    const auto it = map.find(key);
    return it == map.end() ? nullptr : &it->second;
}

// The number a map holds under key, and nothing where it holds none or no number there.
inline std::optional<double> numberAt(const gr::property_map& map, std::string_view key) {
    const auto* v = field(map, key);
    return v == nullptr ? std::nullopt : numberIn(*v);
}

/*| contract: the gain an entry of a one-channel block's gain_elements holds: a number, or
        the one entry of a list of one. An empty list, a longer list and any other value hold
        none, and the element then keeps the gain it has.
*/
inline std::optional<double> elementNumberIn(const gr::pmt::Value& v) {
    if (const auto* list = v.get_if<gr::Tensor<double>>(); list != nullptr) {
        return list->size() == 1UZ ? std::optional<double>(*list->begin()) : std::nullopt;
    }
    if (const auto* list = v.get_if<gr::Tensor<float>>(); list != nullptr) {
        return list->size() == 1UZ ? std::optional<double>(static_cast<double>(*list->begin())) : std::nullopt;
    }
    return numberIn(v);
}

/*| contract: the gains an entry of gain_elements holds, one per listed channel in the order
        the channels setting lists them: a number as a list of one, a list of numbers as it
        stands, and nothing for any other value.
*/
inline std::optional<std::vector<double>> elementListIn(const gr::pmt::Value& v) {
    if (const auto* list = v.get_if<gr::Tensor<double>>(); list != nullptr) {
        return std::vector<double>(list->begin(), list->end());
    }
    if (const auto* list = v.get_if<gr::Tensor<float>>(); list != nullptr) {
        return std::vector<double>(list->begin(), list->end());
    }
    if (const std::optional<double> dB = numberIn(v)) {
        return std::vector<double>{*dB};
    }
    return std::nullopt;
}

/*| contract: why the check refuses an entry of gain_elements on a block that streams
        channels channels, or nothing: it holds an empty list, which changes nothing, or one
        finite number per channel, a number counting as a list of one. A list of another
        length reads "RX expected 0 or 2 entries, got 1".
    verified-by: the case of each multichannel family whose name ends in
        the-element-gains-stand-in-the-channel-group
*/
inline std::optional<std::string> elementListRefusal(std::string_view element, const gr::pmt::Value& v, std::size_t channels) {
    const std::optional<std::vector<double>> list = elementListIn(v);
    if (!list) {
        return std::format("{} {}", element, text::kNotFinite);
    }
    if (!list->empty() && list->size() != channels) {
        return std::format("{} {}", element, text::entries(std::format("0 or {}", channels), list->size()));
    }
    if (std::ranges::any_of(*list, [](double dB) { return !std::isfinite(dB); })) {
        return std::format("{} {}", element, text::kNotFinite);
    }
    return std::nullopt;
}

/*| contract: why the check refuses an entry of a one-channel block's gain_elements, or
        nothing: it holds a finite number, a list of one finite number, or an empty list.
        A longer list reads "LNA expected 0 or 1 entries, got 2".
    verified-by: the case whose name ends in the-element-gains-stand-in-the-channel that
        sends a list of two through a one-channel block's check
*/
inline std::optional<std::string> elementEntryRefusal(std::string_view element, const gr::pmt::Value& v) { return elementListRefusal(element, v, 1UZ); }

// The gain a one-channel block's gain_elements holds under key, as elementNumberIn reads it.
inline std::optional<double> elementAt(const gr::property_map& map, std::string_view key) {
    const auto* v = field(map, key);
    return v == nullptr ? std::nullopt : elementNumberIn(*v);
}

/*| contract: a one-channel block's gain_elements with every entry a number: a list of one as
        its entry, and an empty list as the entry before the batch, or left out where before
        holds none. The hook writes the map back in this form, which get() then answers.
*/
inline gr::property_map elementNumbersOf(const gr::property_map& asked, const gr::property_map& before) {
    gr::property_map out;
    for (const auto& [element, value] : asked) {
        if (const std::optional<double> dB = elementNumberIn(value)) {
            out.insert_or_assign(element, *dB);
        } else if (const auto it = before.find(element); it != before.end()) {
            out.insert_or_assign(element, it->second);
        }
    }
    return out;
}

inline std::string textField(const gr::property_map& map, std::string_view key) {
    const auto* v = field(map, key);
    return v == nullptr ? std::string{} : v->value_or(std::string{});
}

inline double numberField(const gr::property_map& map, std::string_view key, double fallback = 0.0) {
    const auto* v = field(map, key);
    return v == nullptr ? fallback : numberIn(*v).value_or(fallback);
}

inline bool flagField(const gr::property_map& map, std::string_view key, bool fallback) {
    const auto* v = field(map, key);
    return v == nullptr ? fallback : numberIn(*v).value_or(fallback ? 1.0 : 0.0) != 0.0;
}

// The maps a list value holds, in order; empty where the key holds no list.
inline std::vector<gr::property_map> mapsIn(const gr::property_map& map, std::string_view key) {
    std::vector<gr::property_map> out;
    const auto*                   v = field(map, key);
    if (v == nullptr) {
        return out;
    }
    if (const auto* list = v->get_if<gr::Tensor<gr::pmt::Value>>()) {
        for (const auto& element : *list) {
            if (const auto* m = element.get_if<gr::property_map>()) {
                out.push_back(*m);
            }
        }
    }
    return out;
}

inline gr::pmt::Value listOf(std::vector<gr::property_map> maps) {
    gr::Tensor<gr::pmt::Value> list;
    list.reserve(maps.size());
    for (auto& m : maps) {
        list.emplace_back(gr::pmt::Value(std::move(m)));
    }
    return gr::pmt::Value(std::move(list));
}

inline gr::Message errorReply(gr::Message request, std::string reason) {
    request.data = std::unexpected(gr::Error(reason));
    return request;
}

} // namespace detail

/*| contract: one descriptor as a property map, every field under its fixed key: id, label and
        unit as strings; kind as an integer; min, max, step, default and inoperative_above_hz
        as numbers; options as a list of strings and list_values as a list of numbers, both
        present and empty where the descriptor has none; is_gain, rate_derived, session_only
        and any_in_range as booleans; applies_at as the string "runtime" or "start"; ranges as
        a list of [min, max] pairs of numbers, present and empty where the descriptor has one
        span; depends_on as a string, the id of the toggle the control acts under, present and
        empty where it acts on its own; setting and element as strings, the setting a host
        writes and the key of its map for a gain element, present and empty where the family
        states none; choices as a list of strings, the enumerator name of each option, present
        and empty where the control is no enumeration; reading as a string, the Status value
        that states what the device holds, present and empty where the setting states it.
*/
inline gr::property_map controlToMap(const ControlDesc& c) {
    gr::property_map m;
    m["id"]                   = c.id;
    m["label"]                = c.label;
    m["unit"]                 = c.unit;
    m["kind"]                 = static_cast<std::int32_t>(c.kind);
    m["min"]                  = c.min;
    m["max"]                  = c.max;
    m["step"]                 = c.step;
    m["default"]              = c.defValue;
    m["options"]              = c.options;
    m["list_values"]          = c.listValues;
    m["is_gain"]              = c.isGain;
    m["inoperative_above_hz"] = c.inoperativeAboveHz;
    m["rate_derived"]         = c.rateDerived;
    m["session_only"]         = c.sessionOnly;
    m["applies_at"]           = std::string(c.appliesAt == AppliesAt::Start ? "start" : "runtime");
    m["any_in_range"]         = c.anyInRange;
    m["depends_on"]           = c.dependsOn;
    m["setting"]              = c.setting;
    m["element"]              = c.element;
    m["choices"]              = c.choices;
    m["reading"]              = c.reading;
    gr::Tensor<gr::pmt::Value> spans;
    spans.reserve(c.ranges.size());
    for (const auto& [lo, hi] : c.ranges) {
        spans.emplace_back(gr::pmt::Value(std::vector<double>{lo, hi}));
    }
    m["ranges"] = gr::pmt::Value(std::move(spans));
    return m;
}

/*| contract: the descriptor a map from controlToMap carries. A key the map lacks leaves the
        field at the descriptor's own default, and a number may arrive as any arithmetic type.
        applies_at reads start for the word "start" alone, and runtime for any other word or
        for no key.
    why: runtime is every descriptor's default. A map without the key states that default, as
        it does for every other key.
*/
inline ControlDesc controlFromMap(const gr::property_map& m) {
    ControlDesc c;
    c.id                 = detail::textField(m, "id");
    c.label              = detail::textField(m, "label");
    c.unit               = detail::textField(m, "unit");
    c.kind               = static_cast<int>(detail::numberField(m, "kind"));
    c.min                = detail::numberField(m, "min");
    c.max                = detail::numberField(m, "max");
    c.step               = detail::numberField(m, "step");
    c.defValue           = detail::numberField(m, "default");
    c.inoperativeAboveHz = detail::numberField(m, "inoperative_above_hz");
    c.isGain             = detail::flagField(m, "is_gain", c.isGain);
    c.rateDerived        = detail::flagField(m, "rate_derived", c.rateDerived);
    c.sessionOnly        = detail::flagField(m, "session_only", c.sessionOnly);
    c.appliesAt          = detail::textField(m, "applies_at") == "start" ? AppliesAt::Start : AppliesAt::Runtime;
    c.anyInRange         = detail::flagField(m, "any_in_range", c.anyInRange);
    c.dependsOn          = detail::textField(m, "depends_on");
    c.setting            = detail::textField(m, "setting");
    c.element            = detail::textField(m, "element");
    c.reading            = detail::textField(m, "reading");
    const auto wordsIn   = [&m](std::string_view key, std::vector<std::string>& words) {
        if (const auto* v = detail::field(m, key)) {
            if (const auto* list = v->get_if<gr::Tensor<gr::pmt::Value>>()) {
                for (const auto& word : *list) {
                    words.push_back(word.value_or(std::string{}));
                }
            }
        }
    };
    wordsIn("options", c.options);
    wordsIn("choices", c.choices);
    if (const auto* v = detail::field(m, "list_values")) {
        if (const auto* list = v->get_if<gr::Tensor<double>>()) {
            c.listValues.assign(list->begin(), list->end());
        }
    }
    if (const auto* v = detail::field(m, "ranges")) {
        if (const auto* list = v->get_if<gr::Tensor<gr::pmt::Value>>()) {
            for (const auto& span : *list) {
                if (const auto* ends = span.get_if<gr::Tensor<double>>(); ends != nullptr && ends->size() == 2UZ) {
                    c.ranges.emplace_back((*ends)[0UZ], (*ends)[1UZ]);
                }
            }
        }
    }
    return c;
}

// The body of a controls reply: the surface as a list of descriptor maps under "controls".
inline gr::property_map controlsReply(std::span<const ControlDesc> surface) {
    std::vector<gr::property_map> maps;
    maps.reserve(surface.size());
    for (const auto& c : surface) {
        maps.push_back(controlToMap(c));
    }
    return {{"controls", detail::listOf(std::move(maps))}};
}

inline std::vector<ControlDesc> controlsFromReply(const gr::property_map& body) {
    std::vector<ControlDesc> out;
    for (const auto& m : detail::mapsIn(body, "controls")) {
        out.push_back(controlFromMap(m));
    }
    return out;
}

/*| contract: the body of a devices reply: each unit of a listing as a map of label and
        selector, the selector being what device_parameter takes, in a list under "devices",
        and under "opens" whether the family's listing opens a unit to name it.
*/
inline gr::property_map devicesReply(std::span<const std::pair<std::string, std::string>> listing, bool opens) {
    std::vector<gr::property_map> maps;
    maps.reserve(listing.size());
    for (const auto& [label, selector] : listing) {
        maps.push_back({{"label", label}, {"selector", selector}});
    }
    return {{"devices", detail::listOf(std::move(maps))}, {"opens", opens}};
}

// The (label, selector) pairs of a devices reply, in the order the family listed them.
inline std::vector<std::pair<std::string, std::string>> devicesFromReply(const gr::property_map& body) {
    std::vector<std::pair<std::string, std::string>> out;
    for (const auto& m : detail::mapsIn(body, "devices")) {
        out.emplace_back(detail::textField(m, "label"), detail::textField(m, "selector"));
    }
    return out;
}

/*| role: what one block keeps for its properties: who subscribed to controls, and the surface
        last sent to them.
    invariant: a member of every device block, declared before the teardown guard and built
        from the block's own pointer, which registers the two properties on the block.
    why: its own mutex, because the settings hook sends a changed surface on the thread that
        applies the block's settings while the scheduler's worker adds and removes subscribers.
*/
struct ControlProperties {
    ControlProperties() = default;

    template <typename TBlock>
    explicit ControlProperties(TBlock* blk) {
        using Callback = gr::BlockBase::PropertyCallback;
        for (const char* name : {property::kControls, property::kDevices}) {
            blk->propertyCallbacks.try_emplace(name, static_cast<Callback>(&TBlock::controlProperty));
        }
    }

    std::mutex               mutex;
    std::set<std::string>    controlsClients;
    std::vector<ControlDesc> lastSurface;
};

/*| role: the values a block's control surface is computed from, as the thread that last changed
        them left them.
    contract: publish() replaces the values held, and read() answers a copy. A block publishes
        after every write of one of those values, under the lock that write holds, and its
        controlSurface() computes the surface from read().
    invariant: the mutex is held for the copy alone and never across a device call, so a read
        waits at most as long as a copy takes.
    why: a settings hook reads the surface on the thread that drains the device, and the
        block's control mutex is held across device calls as long as a tune.
*/
template <typename T>
class Snapshot {
public:
    Snapshot() = default;
    explicit Snapshot(T values) : _values(std::move(values)) {}

    void publish(T values) {
        std::lock_guard lock(_mutex);
        _values = std::move(values);
    }

    [[nodiscard]] T read() const {
        std::lock_guard lock(_mutex);
        return _values;
    }

private:
    mutable std::mutex _mutex;
    T                  _values{};
};

/*| contract: send the block's surface to every controls subscriber where it differs from the
        one last sent, and do nothing where nobody subscribed. Safe from any thread of the
        block that holds none of the block's own locks.
    invariant: the surface is read, compared with the one last sent, recorded and sent under
        the one subscriber mutex, in that order. Two threads sending at once therefore send in
        the order they read, and the last surface sent is the last one read.
    frame: each block calls this after its settings hook and at the end of its start, which
        covers every path that moves a surface: the rate, the frequency, the device a start
        opened, and a setting whose write moves another control's domain.
*/
template <typename TBlock>
void publishControlSurface(TBlock& blk) {
    auto&           state = blk._controlProperties;
    std::lock_guard lock(state.mutex);
    if (state.controlsClients.empty()) {
        return;
    }
    std::vector<ControlDesc> surface = blk.controlSurface();
    if (surface == state.lastSurface) {
        return;
    }
    state.lastSurface           = std::move(surface);
    const gr::property_map body = controlsReply(state.lastSurface);
    for (const auto& client : state.controlsClients) {
        blk.emitMessage(property::kControls, body, client);
    }
}

/*| contract: on leaving its scope, send the block's surface to the controls subscribers where
        it moved. A settings hook declares one as its first statement.
    why: a scope guard runs on every return from the hook, the early ones included, and it runs
        after the body has published every value the body moved.
*/
template <typename TBlock>
struct ControlSurfaceCheck {
    TBlock& blk;
    ~ControlSurfaceCheck() { publishControlSurface(blk); }
};

/*| contract: on leaving its scope, a frequency the batch set to no entry and the hook left
        empty is assigned the frequency of old, the tune in force, as an empty overall gain
        list is assigned the gain in force. The unit keeps its tune: the hook ran with the empty list
        and wrote none. At the setup call old holds the declared defaults rather than a tune,
        and the frequency stays empty. A hook that throws assigns nothing. A settings hook
        declares one after it knows whether this is the setup call.
    why: an assigned setting keeps its changed flag for the rest of the hook, so the
        frequency assigned at the start would read as a tune the batch asked for.
*/
template <typename TSettings>
struct EmptyFrequencyKeepsTune {
    TSettings&       s;
    const TSettings& old;
    const bool       asked;
    const int        exceptionsAtEntry = std::uncaught_exceptions();

    EmptyFrequencyKeepsTune(TSettings& settings, const TSettings& before, bool atSetUp)
        : s(settings), old(before), asked(!atSetUp && settings.frequency.changed() && settings.frequency->empty()) {}
    EmptyFrequencyKeepsTune(const EmptyFrequencyKeepsTune&)            = delete;
    EmptyFrequencyKeepsTune& operator=(const EmptyFrequencyKeepsTune&) = delete;
    ~EmptyFrequencyKeepsTune() {
        if (asked && s.frequency->empty() && std::uncaught_exceptions() == exceptionsAtEntry) {
            s.frequency = old.frequency.value;
        }
    }
};

/*| contract: the stream state of a block, one of the words of stream_state, from its lifecycle
        state, whether its device is up, and whether its stream gave up on the device where
        the family keeps that flag. An error state or a stream that gave up reads failed. A
        running block reads streaming with its device up and starting before that. A paused
        block reads paused, and every other state reads stopped.
    why: the lifecycle state alone says running from the moment the framework calls start(),
        before the device is open, and goes on saying it after a stream gave up.
*/
template <typename TBlock>
std::string_view streamStateOf(const TBlock& blk) {
    using gr::lifecycle::State;
    const State state = blk.state();
    bool        dead  = false;
    if constexpr (requires { blk.streamDead(); }) {
        dead = blk.streamDead();
    }
    if (state == State::ERROR || dead) {
        return stream_state::kFailed;
    }
    if (state == State::RUNNING) {
        if constexpr (requires { blk.deviceUp(); }) {
            return blk.deviceUp() ? stream_state::kStreaming : stream_state::kStarting;
        } else {
            return stream_state::kStreaming;
        }
    }
    if (state == State::REQUESTED_PAUSE || state == State::PAUSED) {
        return stream_state::kPaused;
    }
    return stream_state::kStopped;
}

namespace detail {

// Whether the block has not started: built, and initialized where a graph holds it.
template <typename TBlock>
bool unstarted(const TBlock& blk) {
    const gr::lifecycle::State state = blk.state();
    return state == gr::lifecycle::State::IDLE || state == gr::lifecycle::State::INITIALISED;
}

/*| contract: the context the block's next start would open its unit with: the selector, the
        rate, the first frequency, the automatic gain mode, the first channel's where a list
        holds one per channel, and the wire format, each as get()
        answers it, which on a block that does not run includes a value set that waits for the
        next start. A block that declares no gain_mode or no wire_format leaves that field at
        its default.
    why: get() rather than the block's Settings member, since this runs on the thread that
        serves the block's messages while the apply may be writing the member.
*/
template <typename TBlock>
TruthContext stagedContext(TBlock& blk) {
    const auto held = [&](const std::string& key) -> std::optional<gr::pmt::Value> {
        if (auto v = blk.get(key); v.has_value()) {
            return std::move(v->value);
        }
        return std::nullopt;
    };
    TruthContext ctx;
    if (const std::optional<gr::pmt::Value> v = held("device_parameter")) {
        ctx.deviceParams = v->value_or(std::string{});
    }
    if (const std::optional<gr::pmt::Value> v = held("sample_rate")) {
        ctx.sampleRate = numberIn(*v).value_or(0.0);
    }
    if (const std::optional<gr::pmt::Value> v = held("frequency")) {
        if (const auto* list = v->get_if<gr::Tensor<double>>(); list != nullptr && !list->empty()) {
            ctx.centerFreq = (*list)[0UZ];
        } else {
            ctx.centerFreq = numberIn(*v).value_or(0.0);
        }
    }
    if (const std::optional<gr::pmt::Value> v = held("gain_mode")) {
        if (const auto* list = v->get_if<gr::Tensor<bool>>(); list != nullptr) {
            ctx.gainMode = !list->empty() && (*list)[0UZ]; // a mode per channel: the first channel's
        } else {
            ctx.gainMode = numberIn(*v).value_or(0.0) != 0.0;
        }
    }
    if (const std::optional<gr::pmt::Value> v = held("wire_format")) {
        ctx.wireFormat = v->value_or(std::string{});
    }
    return ctx;
}

// The surface the block states: the probe's answer while it has not started, and its own
// otherwise.
template <typename TBlock>
std::expected<std::vector<ControlDesc>, std::string> surfaceOf(TBlock& blk) {
    if (unstarted(blk)) {
        return probeControls<TBlock>(TBlock::kDevice, TransmitBlock<TBlock>, stagedContext(blk));
    }
    return blk.controlSurface();
}

template <typename TBlock>
std::optional<gr::Message> answerControls(TBlock& blk, gr::Message message) {
    using enum gr::message::Command;
    if (message.cmd == Unsubscribe) {
        std::lock_guard lock(blk._controlProperties.mutex);
        blk._controlProperties.controlsClients.erase(message.clientRequestID);
        return std::nullopt;
    }
    if (message.cmd != Get && message.cmd != Subscribe) {
        return errorReply(std::move(message), "controls: invalid command (Get, Subscribe, Unsubscribe)");
    }
    /*| contract: a block that has not started holds no unit, so it answers what the discovery
            probe answers for the unit its settings name, and an error where the probe could
            not open that unit.
        trap: a family whose surface exists only on an open device opens the unit for the
            length of the probe, on the thread that serves the block's messages.
    */
    auto stated = surfaceOf(blk);
    if (!stated.has_value()) {
        return errorReply(std::move(message), std::format("controls: {}", stated.error()));
    }
    std::vector<ControlDesc> surface = std::move(*stated);
    if (message.cmd == Subscribe) {
        std::lock_guard lock(blk._controlProperties.mutex);
        blk._controlProperties.controlsClients.insert(message.clientRequestID);
        blk._controlProperties.lastSurface = surface;
    }
    message.data = controlsReply(surface);
    return message;
}

/*| contract: the family's listing, started block or not. A family whose listing opens a unit
        to name it states kListingOpens, and lists nothing unless the request carries
        {allow_open: true}; the reply says so under "opens" either way. A listing that throws
        answers an error naming the cause.
    trap: a listing enumerates a bus or a network on the thread that serves the block's
        messages, and a network listing can wait on every interface the vendor library reaches.
*/
template <typename TBlock>
gr::Message answerDevices(gr::Message message) {
    if (message.cmd != gr::message::Command::Get) {
        return errorReply(std::move(message), "devices: invalid command (Get)");
    }
    const bool                                       allowOpen = message.data.has_value() && flagField(*message.data, "allow_open", false);
    std::vector<std::pair<std::string, std::string>> listing;
    if (!TBlock::kListingOpens || allowOpen) {
        try {
            listing = TBlock::enumerateDevices();
        } catch (const std::exception& e) {
            return errorReply(std::move(message), std::format("devices: {} listing failed: {}", TBlock::kDevice, e.what()));
        }
    }
    message.data = devicesReply(listing, TBlock::kListingOpens);
    return message;
}

} // namespace detail

/*| contract: the answer to one message for either property, the reply the framework sends
        back to the caller, or nothing where the command takes no reply. A block's own property
        callback forwards here.
*/
template <typename TBlock>
std::optional<gr::Message> answerControlProperty(TBlock& blk, std::string_view name, gr::Message message) {
    if (name == property::kControls) {
        return detail::answerControls(blk, std::move(message));
    }
    return detail::answerDevices<TBlock>(std::move(message));
}

/*| contract: send the surface of the device the block has just opened to the controls
        subscribers it kept from an earlier run or from before its start. Each block calls this
        at the end of a start that opened its device. It also registers the two properties
        where the block has not, and a registration of a name already present changes nothing.
*/
template <typename TBlock>
void offerControlProperties(TBlock& blk) {
    using Callback = gr::BlockBase::PropertyCallback;
    for (const char* name : {property::kControls, property::kDevices}) {
        blk.propertyCallbacks.try_emplace(name, static_cast<Callback>(&TBlock::controlProperty));
    }
    publishControlSurface(blk);
}

} // namespace capture
