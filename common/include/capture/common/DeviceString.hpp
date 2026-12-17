/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <algorithm>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

/*| role: a device string taken apart once: the driver, the other pairs with their values, and
        the text without the driver, which a device block takes as its device_parameter.
    frame: the SoapySDR spelling "key=value,key=value", as a listing writes it and a person
        types it. A host may wrap the whole string in single quotes with backslash escapes, as
        std::quoted writes it, which a label holding a space needs; a value may carry one such
        level of its own, which keeps a comma in a file path from splitting it.
    frame: a header of plain values with no dependency of its own.
*/
namespace capture {

struct DeviceString {
    std::string                                      driver; // the driver= value, else the first bare word
    std::vector<std::pair<std::string, std::string>> pairs;  // the other pairs in their order, each value with its quoting removed
    std::string                                      params; // the other pairs as written, joined by commas

    /*| contract: the value of the first pair whose key is key, and nothing where the text
            names no such key: "serial=" names the key with an empty value. For "driver" it is
            the driver, and nothing where that is empty, "driver=" included.
        verified-by: texts.a-host-takes-a-device-string-apart
    */
    [[nodiscard]] std::optional<std::string> find(std::string_view key) const {
        if (key == "driver") {
            return driver.empty() ? std::nullopt : std::optional<std::string>(driver);
        }
        for (const auto& [k, v] : pairs) {
            if (k == key) {
                return v;
            }
        }
        return std::nullopt;
    }

    /*| contract: what find() answers, an empty string where it answers nothing. */
    [[nodiscard]] std::string value(std::string_view key) const { return find(key).value_or(std::string{}); }

    /*| contract: the string in the SoapySDR spelling with each key once: "driver=<driver>,"
            where the text states a driver, then the other keys in their order, each with the
            value of its first pair as read, with no quoting added.
        frame: for a host handing the string to SoapySDR, whose KwargsFromString keeps the
            last pair of a key where this reading keeps the first: with each key once, a block
            and the SoapySDR module read one unit. KwargsFromString splits at every comma,
            quoted or not, and removes no quote or backslash: a value holding a comma reaches a
            module cut at the comma, and a quote added around it would reach the module as
            characters of the value.
        verified-by: texts.a-host-takes-a-device-string-apart
    */
    [[nodiscard]] std::string soapyText() const;
};

namespace detail {

inline std::string_view trimmedText(std::string_view s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) {
        s.remove_prefix(1);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t')) {
        s.remove_suffix(1);
    }
    return s;
}

/*| contract: the end of a quoted span that opens at text[open]: the index of the quote that
        closes it, or text.size() where none does. A backslash inside it escapes the character
        after it, so an escaped quote closes nothing. */
inline std::size_t quoteEnd(std::string_view text, std::size_t open) {
    for (std::size_t i = open + 1UZ; i < text.size(); ++i) {
        if (text[i] == '\\' && i + 1UZ < text.size()) {
            ++i;
        } else if (text[i] == '\'') {
            return i;
        }
    }
    return text.size();
}

// The characters of a quoted span without its quotes, each backslash escape replaced by the character it escapes.
inline std::string unescaped(std::string_view inner) {
    std::string out;
    for (std::size_t i = 0UZ; i < inner.size(); ++i) {
        if (inner[i] == '\\' && i + 1UZ < inner.size()) {
            ++i;
        }
        out += inner[i];
    }
    return out;
}

} // namespace detail

inline std::string DeviceString::soapyText() const {
    std::string out = driver.empty() ? std::string{} : "driver=" + driver;
    for (std::size_t i = 0UZ; i < pairs.size(); ++i) {
        const auto& [key, v] = pairs[i];
        const bool  first    = std::ranges::none_of(pairs.begin(), pairs.begin() + static_cast<std::ptrdiff_t>(i), [&key](const auto& earlier) { return earlier.first == key; });
        if (first) {
            out += (out.empty() ? "" : ",") + key + "=" + v;
        }
    }
    return out;
}

/*| contract: the device string text taken apart.
        - Space and tabs around the whole text, a key and a value are no part of them.
        - A text wrapped whole in single quotes is read without them, each backslash escape in
          it replaced by the character it escapes.
        - A pair ends at the first comma after it that no quoted value holds. A value is quoted
          where its first character is a single quote; the quoted span runs to the next quote
          that no backslash escapes, and a comma inside it separates nothing. A quote further
          into a value is a character of the value.
        - A value whose quoted span is the whole value is read without its quotes and with its
          escapes replaced; any other value reads as written.
        - The driver is the value of the first driver key, else the first segment that holds
          no equals sign. An empty segment and every other segment without an equals sign are
          no pair.
        - params holds every pair but the driver's, each as written with its space trimmed, in
          their order and joined by commas: a device block reading it through kwargsValue
          answers what value() answers.
    frame: the first of two pairs of one key is the one read, as every family reads its
        selector.
    trap: an unterminated quote holds the rest of the text in one value, read as written, and
        the pairs after it are lost.
    verified-by: texts.a-host-takes-a-device-string-apart
*/
inline DeviceString parseDeviceString(std::string_view text) {
    text = detail::trimmedText(text);
    std::string whole(text);
    if (whole.size() >= 2UZ && whole.front() == '\'' && whole.back() == '\'' && detail::quoteEnd(whole, 0UZ) == whole.size() - 1UZ) {
        whole = detail::unescaped(std::string_view(whole).substr(1UZ, whole.size() - 2UZ));
    }
    const std::string_view source(whole);

    DeviceString out;
    bool         driverRead = false;
    std::string  bare;
    for (std::size_t pos = 0UZ; pos <= source.size();) {
        // The end of this pair: a value that opens with a quote holds every comma up to its close.
        std::size_t end = pos;
        const std::size_t eq = source.find_first_of("=,", pos);
        if (eq != std::string_view::npos && source[eq] == '=') {
            std::size_t valueAt = eq + 1UZ;
            while (valueAt < source.size() && (source[valueAt] == ' ' || source[valueAt] == '\t')) {
                ++valueAt;
            }
            end = valueAt < source.size() && source[valueAt] == '\'' ? detail::quoteEnd(source, valueAt) : valueAt;
        }
        end = std::min(source.find(',', end), source.size());

        const std::string_view segment = detail::trimmedText(source.substr(pos, end - pos));
        if (const std::size_t at = segment.find('='); at != std::string_view::npos) {
            const std::string_view key     = detail::trimmedText(segment.substr(0UZ, at));
            const std::string_view written = detail::trimmedText(segment.substr(at + 1UZ));
            std::string            value(written);
            if (written.size() >= 2UZ && written.front() == '\'' && detail::quoteEnd(written, 0UZ) == written.size() - 1UZ) {
                value = detail::unescaped(written.substr(1UZ, written.size() - 2UZ));
            }
            if (key == "driver") {
                if (!driverRead) {
                    out.driver = std::move(value);
                    driverRead = true;
                }
            } else {
                out.pairs.emplace_back(std::string(key), std::move(value));
                out.params += out.params.empty() ? "" : ",";
                out.params += std::string(key) + "=" + std::string(written);
            }
        } else if (bare.empty()) {
            bare = std::string(segment);
        }
        pos = end + 1UZ;
    }
    if (!driverRead) {
        out.driver = std::move(bare);
    }
    return out;
}

} // namespace capture
