/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <complex>
#include <cstdint>

namespace capture::test {

/*| role: run a case's body on both sample types of capture::SourceSample, the float form first.
    contract: body is a generic lambda whose one template parameter is the sample type.
*/
template <typename Body>
void inBothForms(Body&& body) {
    body.template operator()<std::complex<float>>();
    body.template operator()<std::complex<std::int16_t>>();
}

} // namespace capture::test
