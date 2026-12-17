/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <array>
#include <charconv>
#include <cmath>
#include <string>
#include <string_view>
#include <system_error>

namespace capture::radio {

/*| role: how a radio description writes a number and a text, in either form a block serves.
*/

/*| contract: a number as the document writes it: no exponent, a whole number with no point up
        to 2^53 and with ".0" above, every other value in the shortest fixed digits that give
        it back exactly. A value that is not finite has no YAML number and reads .nan or .inf.
    verified-by: radio.a-number-reads-back-as-written
*/
inline std::string number(double v) {
    if (std::isnan(v)) {
        return ".nan";
    }
    if (std::isinf(v)) {
        return v > 0.0 ? ".inf" : "-.inf";
    }
    std::array<char, 400> buf{};
    const auto [end, ec] = std::to_chars(buf.data(), buf.data() + buf.size(), v, std::chars_format::fixed);
    std::string out(buf.data(), ec == std::errc{} ? end : buf.data());
    if (v == std::trunc(v) && std::abs(v) > 9007199254740992.0 && out.find('.') == std::string::npos) {
        out += ".0";
    }
    return out == "-0" ? "0" : out;
}

/*| contract: a text as a double-quoted YAML scalar, with the backslash, the quote and the
        control characters escaped.
    verified-by: radio.a-text-is-quoted
*/
inline std::string scalar(std::string_view text) {
    std::string out = "\"";
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            out += '\\';
            out += c;
        } else if (c == '\n') {
            out += "\\n";
        } else if (static_cast<unsigned char>(c) < 0x20U) {
            out += ' ';
        } else {
            out += c;
        }
    }
    return out + "\"";
}

} // namespace capture::radio
