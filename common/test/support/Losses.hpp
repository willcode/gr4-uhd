/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <capture/common/ControlDesc.hpp>
#include <capture/common/Source.hpp>

#include <gnuradio-4.0/Tag.hpp>

#include <boost/ut.hpp>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace capture::test {

/*| contract: the gap keys of the tags a reader took: gr:rx_overflow, rx_overflow_cause and
        gr:n_dropped_samples, each as the last tag holding it gives it. tags counts the tags
        taken, and markers those that hold gr:rx_overflow.
*/
struct Marker {
    bool                      overflow = false;
    std::string               cause;
    std::optional<gr::Size_t> count;
    std::size_t               tags    = 0UZ;
    std::size_t               markers = 0UZ;
};

/*| contract: take every tag waiting at the input port and answer its gap keys.
    trap: a read while an earlier span is still open gets that span's tags again. The span
        here closes when this returns.
*/
template <typename Reader>
Marker takeMarkers(Reader& reader) {
    auto   tags = reader.tagReader().get();
    Marker marker;
    marker.tags = tags.size();
    for (const gr::Tag& tag : tags) {
        for (const auto& [key, value] : tag.map) {
            const std::string_view k(key.data(), key.size());
            if (k == gr::tag::RX_OVERFLOW.key()) {
                marker.overflow = value.template get_if<bool>() != nullptr && *value.template get_if<bool>();
                ++marker.markers;
            } else if (k == "rx_overflow_cause") {
                marker.cause = std::string(value.value_or(std::string_view{}));
            } else if (k == gr::tag::N_DROPPED_SAMPLES.key() && value.template get_if<gr::Size_t>() != nullptr) {
                marker.count = *value.template get_if<gr::Size_t>();
            }
        }
    }
    std::ignore = tags.consume(tags.size());
    return marker;
}

// The count a marker carries for a loss of samples.
inline std::optional<gr::Size_t> countOf(std::uint64_t samples) { return static_cast<gr::Size_t>(samples); }

// The batch that turns a block's time tags off. A block without emit_time_tags fails to compile here.
template <typename Block>
    requires requires(const Block& blk) { blk.settings.emit_time_tags; }
gr::property_map timeTagsOff(const Block& /*blk*/) {
    return gr::property_map{{"emit_time_tags", false}};
}

/*| contract: publish a short block through holdAndPublish, as a drain pass does, with the
        timing tag off, and answer the gap keys the reader took.
*/
template <typename Block, typename Reader>
Marker publishAndTake(Block& blk, Reader& reader) {
    std::ignore = blk.set(timeTagsOff(blk));
    const std::vector<std::complex<float>> block(4UZ);
    int                                    turns = 0;
    std::ignore                                  = holdAndPublish(blk, std::span<const std::complex<float>>(block), 0UL, [&turns] { return ++turns < 100; });
    return takeMarkers(reader);
}

/*| contract: a block states the two loss counts as Status values with the counts given,
        which a host reads through get() as dropped_samples and dropped_markers.
*/
template <typename Block>
void expectLossStatus(const Block& blk, std::uint64_t samples, std::uint64_t markers, std::string_view who) {
    using namespace boost::ut;
    const auto dropped = blk.template get<std::uint64_t>(kDroppedSamplesSensor);
    expect(fatal(dropped.has_value())) << who << ": states the dropped samples";
    expect(*dropped == samples) << who << ": the dropped samples read " << samples << "; they read " << *dropped;
    const auto lost = blk.template get<std::uint64_t>(kDroppedMarkersSensor);
    expect(fatal(lost.has_value())) << who << ": states the dropped markers";
    expect(*lost == markers) << who << ": the lost markers read " << markers << "; they read " << *lost;
}

} // namespace capture::test
