/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <capture/common/ControlDesc.hpp>
#include <capture/common/Properties.hpp>

#include <gnuradio-4.0/BlockModel.hpp>
#include <gnuradio-4.0/Message.hpp>
#include <gnuradio-4.0/Port.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <concepts>
#include <type_traits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace capture::test {

// The descriptor of one id in a surface, or nothing where the surface states none.
inline std::optional<ControlDesc> descriptorOf(const std::vector<ControlDesc>& surface, std::string_view id) {
    const auto it = std::ranges::find_if(surface, [id](const ControlDesc& c) { return c.id == id; });
    return it == surface.end() ? std::nullopt : std::optional<ControlDesc>(*it);
}

/*| contract: a surface states SAMPLE_RATE with the ladder given, anyInRange over the span given
        and bounded by the ladder's ends where no span is given, and FREQUENCY over the coverage
        given: the outer ends as min and max, and the spans themselves where there are several.
        Both are in hertz and neither is a gain.
*/
inline void expectRateAndFrequency(const std::vector<ControlDesc>& surface, const std::vector<double>& ladder, std::optional<std::pair<double, double>> span, const std::vector<std::pair<double, double>>& coverage,
                                   std::string_view who) {
    using namespace boost::ut;
    const auto rate = descriptorOf(surface, kSampleRateControl);
    expect(fatal(rate.has_value())) << who << " states SAMPLE_RATE";
    expect(rate->kind == 4 && rate->unit == "Hz" && !rate->isGain) << who << ": a list of rates in hertz";
    const bool sameLadder = rate->listValues == ladder;
    expect(sameLadder) << who << ": the ladder is the family's own";
    expect(rate->anyInRange == span.has_value()) << who << ": anyInRange where the device takes every rate in a span";
    expect(rate->min == (span ? span->first : ladder.front()) && rate->max == (span ? span->second : ladder.back())) << who << ": bounded by the span, or by the ladder's ends";
    const auto band = descriptorOf(surface, kFrequencyControl);
    expect(fatal(band.has_value())) << who << " states FREQUENCY";
    expect(band->kind == 0 && band->unit == "Hz" && !band->isGain) << who << ": a range in hertz";
    auto sorted = coverage;
    std::ranges::sort(sorted);
    expect(band->min == sorted.front().first && band->max == std::ranges::max(sorted, {}, &std::pair<double, double>::second).second) << who << ": the outer ends of the coverage";
    const bool spans = band->ranges == (sorted.size() > 1UZ ? sorted : std::vector<std::pair<double, double>>{});
    expect(spans) << who << ": the spans where there are several, and none for one";
}

/*| contract: a block whose device is down states its stream state, in the word given, as a
        Status value a host reads through get() under stream_state.
*/
template <typename Block>
void expectStreamStateAlone(Block& blk, std::string_view word, std::string_view who) {
    using namespace boost::ut;
    const auto state = blk.get(kStreamStateSensor);
    expect(fatal(state.has_value())) << who << ": states its stream state";
    expect(state->value.value_or(std::string{}) == word) << who << ": reads " << word << "; it reads " << state->value.value_or(std::string{});
}

/*| contract: the family states GAIN_MODE where present is true: a toggle that is not a gain,
        whose default is the mode the context holds. A set() of gain_mode on an unstarted block,
        a list of one entry on a block that holds it per channel, holds the mode, get() answers it, and the surface the block answers next carries it. A
        family with present false states it in no surface.
*/
template <typename Block>
void expectGainMode(bool present, std::string_view who) {
    using namespace boost::ut;
    for (const bool on : {false, true}) {
        TruthContext ctx;
        ctx.gainMode       = on;
        const auto surface = probeControls<Block>(Block::kDevice, detail::TransmitBlock<Block>, ctx);
        expect(fatal(surface.has_value())) << who << " answers the probe";
        const auto mode = descriptorOf(*surface, kGainModeControl);
        expect(fatal(mode.has_value() == present)) << who << (present ? " states GAIN_MODE" : " states no GAIN_MODE");
        if (mode.has_value()) {
            expect(mode->kind == 2 && !mode->isGain && mode->defValue == (on ? 1.0 : 0.0)) << who << ": a toggle and not a gain, at the mode the context holds";
        }
    }
    if (!present) {
        return;
    }

    gr::BlockWrapper<Block> model;
    model.init(std::make_shared<gr::Sequence>());
    auto&      blk  = model.blockRef();
    // A block that holds the mode per channel takes a list of one entry, its one listed channel's.
    constexpr bool perChannel = [] {
        if constexpr (requires(typename Block::Settings& s) { s.gain_mode.value; }) {
            return std::same_as<std::remove_cvref_t<decltype(std::declval<typename Block::Settings&>().gain_mode.value)>, std::vector<bool>>;
        } else {
            return false;
        }
    }();
    const auto     took       = perChannel ? blk.set(gr::property_map{{"gain_mode", std::vector<bool>{true}}}) : blk.set(gr::property_map{{"gain_mode", true}});
    expect(fatal(took.has_value())) << who << ": the mode is set before any start";
    if constexpr (perChannel) {
        const auto held = blk.template get<std::vector<bool>>("gain_mode");
        expect(held.has_value() && *held == std::vector<bool>{true}) << who << ": and get() answers it";
    } else {
        const auto held = blk.get("gain_mode");
        expect(held.has_value() && held->value.value_or(false)) << who << ": and get() answers it";
    }
    gr::Message ask;
    ask.cmd             = gr::message::Command::Get;
    ask.endpoint        = property::kControls;
    const auto answered = answerControlProperty(blk, property::kControls, std::move(ask));
    const auto surface  = answered.has_value() && answered->data.has_value() ? controlsFromReply(*answered->data) : std::vector<ControlDesc>{};
    const auto mode     = descriptorOf(surface, kGainModeControl);
    expect(mode.has_value() && mode->defValue == 1.0) << who << ": and the next surface states the mode set";
}

} // namespace capture::test
