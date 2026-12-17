/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <exception>
#include <utility>

namespace capture::radio {

/*| contract: runs its action when its scope ends by a return, and not while an exception
        leaves it. A settings hook declares it before the guards that rewrite the settings as
        it returns, so the action reads the settings as the hook leaves them.
*/
template <typename TAction>
struct OnReturn {
    TAction   action;
    const int exceptionsAtEntry = std::uncaught_exceptions();

    explicit OnReturn(TAction a) : action(std::move(a)) {}
    OnReturn(const OnReturn&)            = delete;
    OnReturn& operator=(const OnReturn&) = delete;
    ~OnReturn() {
        if (std::uncaught_exceptions() == exceptionsAtEntry) {
            action();
        }
    }
};

} // namespace capture::radio
