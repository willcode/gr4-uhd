/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <gnuradio-4.0/Block.hpp>

#include <memory>
#include <utility>

namespace capture::test {

/*| contract: a block built with the settings given, as a graph builds one: the map goes to
        the block's base, and the members keep their own initializers.
*/
template <typename TBlock>
std::unique_ptr<TBlock> builtWith(gr::property_map init) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    return std::unique_ptr<TBlock>(new TBlock(std::move(init)));
#pragma GCC diagnostic pop
}

} // namespace capture::test
