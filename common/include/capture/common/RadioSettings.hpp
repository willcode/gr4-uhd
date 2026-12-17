/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <capture/common/Properties.hpp>
#include <capture/common/RadioText.hpp>

#include <gnuradio-4.0/meta/reflection.hpp>

#include <concepts>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace capture::radio {

/*| role: what a block's description reads from its settings' own declarations, so a domain or
        a when is stated once, where the settings layer reads it too.
*/

/*| contract: the names an enumeration's values carry, in their order, as a choices domain
        states them and as the settings layer takes them for the enum.
    verified-by: the case of each family that describes itself whose name ends in
        describes-what-it-was-built-with
*/
template <typename E>
std::vector<std::string> enumNames() {
    std::vector<std::string> out;
    for (const E value : gr::meta::enumValues<E>()) {
        out.emplace_back(gr::meta::enumName(value).value_or(std::string_view{}));
    }
    return out;
}

/*| contract: the when of a setting from its annotation: only_while_stopped where it carries
        StoppedOnly, which core refuses on a running block, and nothing otherwise.
    verified-by: the case of each family that describes itself whose name ends in
        the-description-takes-what-the-check-takes
*/
template <typename TAnnotated>
std::string whenOf(const TAnnotated& /*setting*/) {
    if constexpr (requires { TAnnotated::stoppedOnly(); }) {
        return TAnnotated::stoppedOnly() ? "only_while_stopped" : "";
    } else {
        return "";
    }
}

/*| contract: the change of a setting in the static description from its annotation:
        stopped_only where it carries StoppedOnly, which core refuses on a running block, and
        nothing, a change taken at any time, otherwise.
    verified-by: the case of each family that serves the static description whose name ends
        in a-value-inside-its-widest-domain-is-taken-or-refused
*/
template <typename TAnnotated>
std::string changeOf(const TAnnotated& setting) {
    return whenOf(setting).empty() ? std::string{} : std::string("stopped_only");
}

/*| contract: a setting's default as the document writes it, from the value its declaration
        holds: a flag as true or false, a number, a text and an enum's name quoted, a list in
        flow style, and a map as {key: value} in the map's order, a list of numbers under a
        key in flow style too.
    why: the description states each default from the member the settings layer starts from,
        so a changed default moves both.
    verified-by: radio.a-default-is-written-from-its-value
*/
template <typename T>
std::string defaultOf(const T& value) {
    if constexpr (std::same_as<T, bool>) {
        return value ? "true" : "false";
    } else if constexpr (std::is_enum_v<T>) {
        return scalar(gr::meta::enumName(value).value_or(std::string_view{}));
    } else if constexpr (std::is_arithmetic_v<T>) {
        return number(static_cast<double>(value));
    } else if constexpr (std::convertible_to<const T&, std::string_view>) {
        return scalar(value);
    } else if constexpr (std::same_as<T, gr::property_map>) {
        std::string out = "{";
        for (const auto& [key, entry] : value) {
            const std::optional<double>              n    = capture::detail::numberIn(entry);
            const std::optional<std::vector<double>> list = n ? std::nullopt : capture::detail::elementListIn(entry);
            out += (out.size() == 1UZ ? "" : ", ") + std::string(key) + ": " + (n ? number(*n) : list ? defaultOf(*list) : scalar(entry.value_or(std::string{})));
        }
        return out + "}";
    } else {
        std::string out = "[";
        for (const auto& entry : value) {
            out += (out.size() == 1UZ ? "" : ", ") + defaultOf(entry);
        }
        return out + "]";
    }
}

} // namespace capture::radio
