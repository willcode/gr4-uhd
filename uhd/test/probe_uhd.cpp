/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
/*| role: a bench probe of one USRP: it prints what the device does where no hardware case
        asserts it, and asserts nothing.
    contract: one mode per process, named on the command line: rates, block-rate, owners,
        tx-tail, filter or clocks. CAPTURE_HW_UHD_ARGS selects the unit, serial=30D3AB9
        otherwise. Each mode opens the device itself and releases it before it returns.
    trap: tx-tail transmits at 0 dB gain into TX/RX, and filter receives on TX/RX. Both
        need a load on that port. No mode writes a bias tee or antenna-port power.
    frame: built only under CAPTURE_HW_UHD and registered with no ctest case.
*/
#include <capture/uhd/Sink.hpp>
#include <capture/uhd/Source.hpp>

#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <memory>
#include <numbers>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

std::string args() {
    const char* v = std::getenv("CAPTURE_HW_UHD_ARGS");
    return v != nullptr && *v != '\0' ? std::string(v) : std::string("serial=30D3AB9");
}

double secondsSince(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

/*| contract: each rate asked under the automatic clock, with the rate and the clock UHD read back. */
int rates() {
    auto usrp = uhd::usrp::multi_usrp::make(uhd::device_addr_t(args()));
    const auto range = usrp->get_rx_rates(0);
    std::printf("rates: get_rx_rates at the open: %.3f to %.3f Hz, clock %.0f Hz\n", range.start(), range.stop(), usrp->get_master_clock_rate(0));
    for (const double r : {20e3, 50e3, 60e3, 61e3, 62e3, 63e3, 64e3, 100e3, 250e3}) {
        usrp->set_rx_rate(r, 0);
        const double got  = usrp->get_rx_rate(0);
        const double mclk = usrp->get_master_clock_rate(0);
        std::printf("rates: asked %9.0f Hz: get_rx_rate %12.3f Hz (%+.3f Hz), clock %.0f Hz, decimation %.3f\n", r, got, got - r, mclk, mclk / got);
    }
    return 0;
}

/*| contract: the rate span the block offers, and what a start of the block at each low rate answers. */
int blockRate() {
    capture::uhd::DeviceTruth truth;
    if (!capture::uhd::Source<std::complex<float>>::probeTruth(args(), 2.0e6, truth)) {
        std::printf("block-rate: the probe failed\n");
        return 1;
    }
    std::vector<capture::ControlDesc> out;
    capture::uhd::appendLadderAndCoverage(out, truth, 0.0, "", 2.0e6, 100.0e6);
    if (!out.empty()) {
        std::printf("block-rate: the block offers %s from %.3f to %.3f Hz (clock span %.0f to %.0f Hz, deepest decimation %d)\n", out.front().id.c_str(), out.front().min, out.front().max, truth.mclkMinHz,
                    truth.mclkMaxHz, capture::uhd::kMaxDecimation);
    }
    for (const double r : {20e3, 50e3, 100e3}) {
        const auto       block = std::make_unique<capture::uhd::Source<std::complex<float>>>();
        gr::property_map settings{{"device_parameter", args()}, {"sample_rate", r}, {"frequency", std::vector<double>{100.0e6}}, {"input", std::vector<std::string>{"RX2"}}};
        std::ignore        = block->set(settings);
        std::ignore        = block->changeStateTo(gr::lifecycle::State::INITIALISED);
        const auto started = block->changeStateTo(gr::lifecycle::State::RUNNING);
        if (started.has_value()) {
            std::printf("block-rate: a start at %.0f Hz succeeded\n", r);
            block->requestStop();
        } else {
            std::printf("block-rate: a start at %.0f Hz failed: %s\n", r, started.error().message.c_str());
        }
        capture::uhd::awaitReleases();
    }
    return 0;
}

/*| contract: the owner count of UHD's device object, alone and with a second handle in this process. */
int owners() {
    auto a = uhd::usrp::multi_usrp::make(uhd::device_addr_t(args()));
    std::printf("owners: model %s; one handle: use_count %ld, heldElsewhere %d\n", a->get_mboard_name(0).c_str(), a->get_device().use_count(), int(capture::uhd::heldElsewhere(*a)));
    {
        auto b = uhd::usrp::multi_usrp::make(uhd::device_addr_t(args()));
        std::printf("owners: two handles: first use_count %ld heldElsewhere %d; second use_count %ld heldElsewhere %d; same device object %d\n", a->get_device().use_count(),
                    int(capture::uhd::heldElsewhere(*a)), b->get_device().use_count(), int(capture::uhd::heldElsewhere(*b)), int(a->get_device() == b->get_device()));
    }
    std::printf("owners: after the second handle is released: use_count %ld, heldElsewhere %d\n", a->get_device().use_count(), int(capture::uhd::heldElsewhere(*a)));
    return 0;
}

/*| contract: the time from the end-of-burst send to the burst acknowledgment, at 0 dB into TX/RX. */
int txTail() {
    auto usrp = uhd::usrp::multi_usrp::make(uhd::device_addr_t(args()));
    usrp->set_tx_antenna("TX/RX", 0);
    usrp->set_tx_gain(0.0, 0);
    usrp->set_tx_freq(uhd::tune_request_t(915.0e6), 0);
    std::printf("tx-tail: antenna %s, gain %.1f dB, frequency %.0f Hz\n", usrp->get_tx_antenna(0).c_str(), usrp->get_tx_gain(0), usrp->get_tx_freq(0));
    for (const double rate : {250e3, 1e6, 4e6}) {
        usrp->set_tx_rate(rate, 0);
        const double             got = usrp->get_tx_rate(0);
        uhd::stream_args_t       sa("fc32", "sc16");
        auto                     tx  = usrp->get_tx_stream(sa);
        const std::size_t        spp = tx->get_max_num_samps();
        std::vector<std::complex<float>> buf(spp);
        for (int trial = 0; trial < 3; ++trial) {
            const std::size_t total = static_cast<std::size_t>(2.0 * got);
            std::size_t       sent  = 0;
            uhd::tx_metadata_t md;
            md.start_of_burst = true;
            const auto t0     = Clock::now();
            while (sent < total) {
                const std::size_t n = std::min(spp, total - sent);
                for (std::size_t i = 0; i < n; ++i) {
                    const double ph = 2.0 * std::numbers::pi * 0.05 * static_cast<double>(sent + i);
                    buf[i]          = std::complex<float>(0.1f * static_cast<float>(std::cos(ph)), 0.1f * static_cast<float>(std::sin(ph)));
                }
                md.end_of_burst = sent + n == total;
                sent += tx->send(buf.data(), n, md, 1.0);
                md.start_of_burst = false;
            }
            const double sendS = secondsSince(t0);
            const auto   tEob  = Clock::now();
            uhd::async_metadata_t am;
            double ackS = -1.0;
            int    underflows = 0, others = 0;
            while (secondsSince(tEob) < 5.0) {
                if (!tx->recv_async_msg(am, 0.05)) {
                    continue;
                }
                if (am.event_code == uhd::async_metadata_t::EVENT_CODE_BURST_ACK) {
                    ackS = secondsSince(tEob);
                    break;
                }
                if (am.event_code == uhd::async_metadata_t::EVENT_CODE_UNDERFLOW || am.event_code == uhd::async_metadata_t::EVENT_CODE_UNDERFLOW_IN_PACKET) {
                    ++underflows;
                } else {
                    ++others;
                }
            }
            const double heldSamples = ackS > 0.0 ? ackS * got : 0.0;
            std::printf("tx-tail: rate %.0f S/s, trial %d: %zu samples sent in %.3f s; acknowledgment %.4f s after the end-of-burst send, %.0f samples or %.0f bytes in sc16 at the rate; %d underflow "
                        "events, %d others; the sink's bound at this rate with 1 MiB: %lld ms\n",
                        got, trial, sent, sendS, ackS, heldSamples, heldSamples * 4.0, underflows, others,
                        static_cast<long long>(capture::uhd::Sink::burstAckBoundMs(got, "sc16").count()));
        }
    }
    return 0;
}

void fft(std::vector<std::complex<double>>& a) {
    const std::size_t n = a.size();
    for (std::size_t i = 1, j = 0; i < n; ++i) {
        std::size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            std::swap(a[i], a[j]);
        }
    }
    for (std::size_t len = 2; len <= n; len <<= 1) {
        const double              ang = -2.0 * std::numbers::pi / static_cast<double>(len);
        const std::complex<double> wl(std::cos(ang), std::sin(ang));
        for (std::size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (std::size_t k = 0; k < len / 2; ++k) {
                const auto u = a[i + k];
                const auto v = a[i + k + len / 2] * w;
                a[i + k]           = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

/*| frame: the averaged power spectrum of 0.5 s of the stream, in 1024 bins, the center at index 512. */
std::vector<double> psd(uhd::usrp::multi_usrp& usrp, double rate) {
    constexpr std::size_t kN = 1024;
    uhd::stream_args_t    sa("fc32", "sc16");
    auto                  rx = usrp.get_rx_stream(sa);
    uhd::stream_cmd_t     cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    cmd.stream_now = true;
    rx->issue_stream_cmd(cmd);
    std::vector<std::complex<float>> buf(rx->get_max_num_samps());
    std::vector<std::complex<float>> all;
    const std::size_t                skip = static_cast<std::size_t>(0.2 * rate), want = static_cast<std::size_t>(0.5 * rate);
    std::size_t                      seen = 0;
    int                              overflows = 0;
    while (all.size() < want) {
        uhd::rx_metadata_t md;
        const std::size_t  n = rx->recv(buf.data(), buf.size(), md, 1.0);
        if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
            ++overflows;
        }
        for (std::size_t i = 0; i < n; ++i, ++seen) {
            if (seen >= skip && all.size() < want) {
                all.push_back(buf[i]);
            }
        }
    }
    rx->issue_stream_cmd(uhd::stream_cmd_t(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS));
    if (overflows != 0) {
        std::printf("filter: %d overflows in the record\n", overflows);
    }
    std::vector<double> p(kN, 0.0);
    std::size_t         frames = 0;
    for (std::size_t off = 0; off + kN <= all.size(); off += kN, ++frames) {
        std::vector<std::complex<double>> f(kN);
        for (std::size_t i = 0; i < kN; ++i) {
            const double w = 0.5 - 0.5 * std::cos(2.0 * std::numbers::pi * static_cast<double>(i) / static_cast<double>(kN));
            f[i]           = std::complex<double>(all[off + i].real(), all[off + i].imag()) * w;
        }
        fft(f);
        for (std::size_t k = 0; k < kN; ++k) {
            p[(k + kN / 2) % kN] += std::norm(f[k]);
        }
    }
    for (double& v : p) {
        v /= static_cast<double>(frames);
    }
    return p;
}

/*| frame: the mean power of bins [a, b) in dB, the bins within two of the center left out. */
double bandDb(const std::vector<double>& p, std::size_t a, std::size_t b) {
    double      s = 0.0;
    std::size_t n = 0;
    for (std::size_t k = a; k < b; ++k) {
        if (k + 2 >= 512 && k <= 514) {
            continue;
        }
        s += p[k];
        ++n;
    }
    return 10.0 * std::log10(s / static_cast<double>(n) + 1e-30);
}

/*| contract: the noise floor of the half band away from the frontend under an LO offset, with
        the filter at the rate and with the filter widened by twice the offset, against no offset.
*/
int filter() {
    auto usrp = uhd::usrp::multi_usrp::make(uhd::device_addr_t(args()));
    usrp->set_rx_antenna("TX/RX", 0);
    usrp->set_rx_gain(70.0, 0);
    const auto bwRange = usrp->get_rx_bandwidth_range(0);
    std::printf("filter: receive on %s at %.1f dB, filter range %.0f to %.0f Hz\n", usrp->get_rx_antenna(0).c_str(), usrp->get_rx_gain(0), bwRange.start(), bwRange.stop());
    struct Point {
        double freq, rate, off;
    };
    for (const Point pt : {Point{915e6, 2e6, 1e6}, Point{100e6, 2e6, 1e6}, Point{2.4e9, 2e6, 1e6}, Point{5.8e9, 2e6, 1e6}, Point{915e6, 8e6, 2e6}, Point{100e6, 8e6, 2e6}, Point{2.4e9, 8e6, 2e6},
                           Point{5.8e9, 8e6, 2e6}}) {
        usrp->set_rx_rate(pt.rate, 0);
        const double rate = usrp->get_rx_rate(0);
        struct Arm {
            const char* name;
            double      off, bw;
        };
        std::vector<double> ref;
        for (const Arm arm : {Arm{"no offset, filter at the rate", 0.0, rate}, Arm{"offset, filter at the rate", pt.off, rate},
                              Arm{"offset, filter widened", pt.off, capture::uhd::offsetBandwidthFor(rate, pt.off, bwRange.start(), bwRange.stop())}}) {
            usrp->set_rx_bandwidth(arm.bw, 0);
            const auto tuned = usrp->set_rx_freq(uhd::tune_request_t(pt.freq, arm.off), 0);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            const auto p = psd(*usrp, rate);
            // a positive offset puts the frontend above the center: the far half is the lower one
            const double farAll  = bandDb(p, 0, 512);
            const double farOut  = bandDb(p, 0, 256);
            const double nearAll = bandDb(p, 512, 1024);
            if (ref.empty()) {
                ref = {farAll, farOut, nearAll};
            }
            std::printf("filter: %.0f Hz at %.0f S/s, %s (offset %.0f Hz, filter asked %.0f Hz, holds %.0f Hz, frontend %.0f Hz): far half %+.2f dB, its outer half %+.2f dB, near half %+.2f dB "
                        "against no offset\n",
                        pt.freq, rate, arm.name, arm.off, arm.bw, usrp->get_rx_bandwidth(0), tuned.actual_rf_freq,
                        farAll - ref[0], farOut - ref[1], nearAll - ref[2]);
        }
    }
    return 0;
}

/*| contract: each converter clock pick as master_clock_rate, streamed 1 s at the clock over 4. */
int clocks() {
    for (const double mclk : {5e6, 10e6, 20e6, 40e6}) {
        try {
            auto usrp = uhd::usrp::multi_usrp::make(uhd::device_addr_t(args() + std::format(",master_clock_rate={:.0f}", mclk)));
            usrp->set_rx_rate(mclk / 4.0, 0);
            const double       rate = usrp->get_rx_rate(0);
            uhd::stream_args_t sa("fc32", "sc16");
            auto               rx = usrp->get_rx_stream(sa);
            uhd::stream_cmd_t  cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
            cmd.stream_now = true;
            rx->issue_stream_cmd(cmd);
            std::vector<std::complex<float>> buf(rx->get_max_num_samps());
            std::size_t                      got = 0;
            int                              overflows = 0, errors = 0;
            const auto                       t0 = Clock::now();
            while (secondsSince(t0) < 1.0) {
                uhd::rx_metadata_t md;
                got += rx->recv(buf.data(), buf.size(), md, 1.0);
                if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
                    ++overflows;
                } else if (md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE) {
                    ++errors;
                }
            }
            const double took = secondsSince(t0);
            rx->issue_stream_cmd(uhd::stream_cmd_t(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS));
            std::printf("clocks: master_clock_rate %.0f Hz: get_master_clock_rate %.0f Hz, rate asked %.0f, get_rx_rate %.3f; %zu samples in %.3f s (%.1f S/s), %d overflows, %d other errors\n", mclk,
                        usrp->get_master_clock_rate(0), mclk / 4.0, rate, got, took, static_cast<double>(got) / took, overflows, errors);
        } catch (const std::exception& e) {
            std::printf("clocks: master_clock_rate %.0f Hz: the open or stream failed: %s\n", mclk, e.what());
        }
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "";
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    try {
        if (mode == "rates") {
            return rates();
        }
        if (mode == "block-rate") {
            return blockRate();
        }
        if (mode == "owners") {
            return owners();
        }
        if (mode == "tx-tail") {
            return txTail();
        }
        if (mode == "filter") {
            return filter();
        }
        if (mode == "clocks") {
            return clocks();
        }
    } catch (const std::exception& e) {
        std::printf("probe %s failed: %s\n", mode.c_str(), e.what());
        return 1;
    }
    std::printf("usage: probe_uhd <rates|block-rate|owners|tx-tail|filter|clocks>\n");
    return 2;
}
