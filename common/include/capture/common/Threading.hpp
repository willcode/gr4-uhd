/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <algorithm>
#include <cstring>
#include <format>
#include <string>
#include <string_view>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

/*| role: how a thread names itself, how hard it pushes and where it runs, each asked by the
        thread itself.
    contract: nothing here acts on the process or on another thread. Which processors a
        program runs on is the program's decision, made before it starts any thread, and a
        thread this library creates inherits it. A thread doing background work calls
        runInBackground on entry.
*/

namespace capture::threading {

// The scheduling class a thread asks for.
enum class Scheduler {
    // Ordinary time-sharing, weighted by the nice value.
    Normal,
    /*| role: the idle class, which weighs about 3 against a normal thread's 1024.
        trap: a cliff rather than a slope: inside a fixed set of processors a thread here is
            either unaffected or completely starved, with little in between. Right for work that
            must never compete — an observer that should stop observing under load — and wrong
            for work that should merely go last.
    */
    Idle,
};

/*| role: the longest thread name Linux stores.
    frame: /proc/<pid>/task/<tid>/comm is a sixteen-byte field including the terminator, so
        fifteen characters is the whole budget and every name in this library is built to fit
        it.
    why: spend the budget on what separates one thread from another — a worker index, which
        graph it serves, which device it drives — because a common prefix that crowds the
        distinguishing part out is worse than no prefix.
*/
inline constexpr int kMaxThreadNameLength = 15;

namespace detail {

/*| contract: give the calling thread this name, shortened to what the kernel accepts rather
        than refused.
    trap: pthread_setname_np answers ERANGE for a name past kMaxThreadNameLength and leaves the
        thread carrying the executable's name, so a name one character too long does not read as
        a slightly clipped name in top -H — it reads as another anonymous copy of the process,
        and every such thread looks identical to every other. Keeping a prefix is always better
        than that.
    why: callers still fit the limit on purpose: clipping falls off the right, which is where an
        index or a device tag usually lives.
*/
inline void applyName(std::string_view name) {
#if defined(__linux__)
    char buf[kMaxThreadNameLength + 1];
    const std::size_t n = std::min(name.size(), static_cast<std::size_t>(kMaxThreadNameLength));
    std::memcpy(buf, name.data(), n);
    buf[n] = '\0';
    // Unchecked: a refused name costs attribution and never a result.
    (void)pthread_setname_np(pthread_self(), buf);
#else
    (void)name;
#endif
}

} // namespace detail

/*| role: name the calling thread and change nothing else about it, for a thread that keeps
        what it inherited.
    trap: lowerOwnPriority(name, 0) asks for nice zero, which promotes a thread that inherited
        nineteen.
*/
inline void nameOwnThread(std::string_view name) { detail::applyName(name); }

/*| contract: base with index appended, clipped so that the index survives.
    why: for the threads of a pool, where the interesting part of the name is which worker this
        is. Clipping falls off the right, so appending an index to a base already at the limit
        would throw the index away and leave every worker in the pool reading the same — the one
        thing an indexed name exists to prevent. The base gives way instead.
*/
inline std::string indexedName(std::string_view base, int index) {
    std::string suffix = std::to_string(index);
    if (suffix.size() >= static_cast<std::size_t>(kMaxThreadNameLength)) {
        return suffix.substr(0, kMaxThreadNameLength);
    }
    const std::size_t room = static_cast<std::size_t>(kMaxThreadNameLength) - suffix.size();
    std::string       out(base.substr(0, std::min(base.size(), room)));
    out += suffix;
    return out;
}

/*| role: the one place a thread says it is background work: name, how hard it pushes, and what
        it pushes against.
    frame: niceValue is the nice(2) value, 19 being as far back as it goes; policy chooses
        between the ordinary weighted class and the idle one, which is a different kind of thing
        rather than a degree of the same one.
    why: the name makes the cost attributable: a process running this library has dozens
        of threads carrying the executable's name, and "which of these is it" is the first
        question any measurement has to answer.
    trap: nothing here is checked, because a failure costs attribution or a share of processor
        time and never a result.
*/
inline void lowerOwnPriority(std::string_view name, int niceValue = 19,
                             Scheduler policy = Scheduler::Normal) {
#if defined(__linux__)
    detail::applyName(name);

    if (policy == Scheduler::Idle) {
        sched_param param{};
        param.sched_priority = 0; // the idle class has one priority
        if (pthread_setschedparam(pthread_self(), SCHED_IDLE, &param) == 0) {
            return;
        }
        // The weighted class is the fallback. The nice value below says the same thing
        // less absolutely.
    }
    /*| trap: PRIO_PROCESS against a thread id demotes that one thread: Linux carries a nice
            value per thread, and handing this the process id instead would slow down exactly
            the work this is staying out of the way of.
    */
    (void)setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)), niceValue);
#else
    (void)name;
    (void)niceValue;
    (void)policy;
#endif
}

/*| role: what a background thread does on entry: name itself and go to the back of the queue.
    frame: the processors stay those the thread inherited. A program that keeps its sample path
        on some processors widens a background thread itself.
*/
inline void runInBackground(std::string_view name, int niceValue = 19,
                            Scheduler policy = Scheduler::Normal) {
    lowerOwnPriority(name, niceValue, policy);
}

/*| role: what a caller asked of one thread's placement and what the system granted.
    contract: an asked field that was not applied carries its reason in refused, one clause per
        refusal. A thread asked nothing keeps the scheduling and the processors it started with.
*/
struct Placement {
    bool        priorityAsked   = false;
    bool        priorityApplied = false;
    bool        cpuAsked        = false;
    bool        cpuApplied      = false;
    std::string refused;

    bool asked() const { return priorityAsked || cpuAsked; }

    // One line stating the placement asked and the outcome, empty where nothing was asked.
    std::string describe(double priority, double cpu) const {
        std::string out;
        if (priorityAsked) {
            out += std::format("real-time priority {:g} {}", priority, priorityApplied ? "applied" : "not applied");
        }
        if (cpuAsked) {
            out += std::format("{}processor {:g} {}", out.empty() ? "" : ", ", cpu, cpuApplied ? "applied" : "not applied");
        }
        if (!refused.empty()) {
            out += ": " + refused;
        }
        return out;
    }
};

/*| contract: place the calling thread as a caller asked. A priority above zero and at most one
        asks for the real-time round-robin class at that fraction of the class's priority range,
        min + priority x (max - min), rounded down. A cpu of zero or above pins the thread to
        that one processor. A priority of zero or below, a cpu below zero, and either one not a
        number ask for nothing. A request the system refuses, or one outside those ranges,
        leaves that part of the thread as it was and is named in the answer.
    trap: the real-time class needs a privilege an ordinary user lacks, CAP_SYS_NICE or an
        RLIMIT_RTPRIO limit above zero, and the system refuses it without one. A processor
        outside the set the process was given is refused as well.
    verified-by: threading.an-unasked-placement-leaves-the-thread
    verified-by: threading.an-asked-placement-is-applied-or-named
*/
inline Placement placeOwnThread(double priority, double cpu) {
    Placement out;
    out.priorityAsked = priority > 0.0;
    out.cpuAsked      = cpu >= 0.0;
    const auto refuse = [&out](const std::string& why) { out.refused += (out.refused.empty() ? "" : "; ") + why; };
#if defined(__linux__)
    if (out.priorityAsked) {
        if (priority > 1.0) {
            refuse("a priority takes 0 to 1");
        } else {
            const int   lo = sched_get_priority_min(SCHED_RR);
            const int   hi = sched_get_priority_max(SCHED_RR);
            sched_param param{};
            param.sched_priority = lo + static_cast<int>(priority * static_cast<double>(hi - lo));
            if (const int rc = pthread_setschedparam(pthread_self(), SCHED_RR, &param); rc == 0) {
                out.priorityApplied = true;
            } else {
                refuse(std::string("the real-time class: ") + std::strerror(rc));
            }
        }
    }
    if (out.cpuAsked) {
        if (cpu >= static_cast<double>(CPU_SETSIZE) || cpu != static_cast<double>(static_cast<long long>(cpu))) {
            refuse("a processor takes a whole number below " + std::to_string(CPU_SETSIZE));
        } else {
            cpu_set_t set;
            CPU_ZERO(&set);
            CPU_SET(static_cast<int>(cpu), &set);
            if (const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set); rc == 0) {
                out.cpuApplied = true;
            } else {
                refuse("processor " + std::to_string(static_cast<long long>(cpu)) + ": " + std::strerror(rc));
            }
        }
    }
#else
    if (out.asked()) {
        refuse("thread placement is not available on this system");
    }
#endif
    return out;
}

} // namespace capture::threading
