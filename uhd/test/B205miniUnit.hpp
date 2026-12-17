/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <uhd/device.hpp>
#include <uhd/types/dict.hpp>
#include <uhd/types/ranges.hpp>
#include <uhd/usrp/subdev_spec.hpp>

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace capture::uhd::test {

/*| role: a stand-in for the reads the shared truth reader makes of a B205mini, in either
        direction, with the ranges UHD 4 reports for one: the frontend's own 50 MHz to 6 GHz,
        a coverage that the digital converter widens by half the rate at each end, 49 MHz to
        6001 MHz at 2 MS/s, a filter of 200 kHz to 56 MHz and the one gain element PGA. No
        device is opened.
*/
struct B205miniUnit {
    double rateHz = 2.0e6; // the rate the coverage is read at

    static ::uhd::dict<std::string, std::string> info() {
        ::uhd::dict<std::string, std::string> d;
        d["mboard_id"] = "B205mini";
        return d;
    }
    ::uhd::dict<std::string, std::string> get_usrp_rx_info(std::size_t) const { return info(); }
    ::uhd::dict<std::string, std::string> get_usrp_tx_info(std::size_t) const { return info(); }
    ::uhd::usrp::subdev_spec_t            get_rx_subdev_spec(std::size_t) const { return ::uhd::usrp::subdev_spec_t("A:A"); }
    ::uhd::usrp::subdev_spec_t            get_tx_subdev_spec(std::size_t) const { return ::uhd::usrp::subdev_spec_t("A:A"); }
    std::string                           get_mboard_name(std::size_t) const { return "B205mini"; }
    ::uhd::device::sptr                   get_device() const { throw std::runtime_error("no property tree"); }
    std::vector<std::string>              get_rx_gain_names(std::size_t) const { return {"PGA"}; }
    std::vector<std::string>              get_tx_gain_names(std::size_t) const { return {"PGA"}; }
    ::uhd::gain_range_t                   get_rx_gain_range(const std::string&, std::size_t) const { return ::uhd::gain_range_t(0.0, 76.0, 1.0); }
    ::uhd::gain_range_t                   get_tx_gain_range(const std::string&, std::size_t) const { return ::uhd::gain_range_t(0.0, 89.75, 0.25); }
    double                                get_rx_gain(const std::string&, std::size_t) const { return 0.0; }
    double                                get_tx_gain(const std::string&, std::size_t) const { return 0.0; }
    ::uhd::gain_range_t                   get_rx_gain_range(std::size_t) const { return ::uhd::gain_range_t(0.0, 76.0, 1.0); }
    ::uhd::gain_range_t                   get_tx_gain_range(std::size_t) const { return ::uhd::gain_range_t(0.0, 89.75, 0.25); }
    std::vector<std::string>              get_rx_antennas(std::size_t) const { return {"TX/RX", "RX2"}; }
    std::vector<std::string>              get_tx_antennas(std::size_t) const { return {"TX/RX"}; }
    std::string                           get_rx_antenna(std::size_t) const { return "RX2"; }
    std::string                           get_tx_antenna(std::size_t) const { return "TX/RX"; }
    ::uhd::freq_range_t                   get_rx_freq_range(std::size_t) const { return ::uhd::freq_range_t(50.0e6 - rateHz / 2.0, 6000.0e6 + rateHz / 2.0, 0.0); }
    ::uhd::freq_range_t                   get_tx_freq_range(std::size_t) const { return ::uhd::freq_range_t(50.0e6 - rateHz / 2.0, 6000.0e6 + rateHz / 2.0, 0.0); }
    ::uhd::freq_range_t                   get_fe_rx_freq_range(std::size_t) const { return ::uhd::freq_range_t(50.0e6, 6000.0e6, 0.0); }
    ::uhd::freq_range_t                   get_fe_tx_freq_range(std::size_t) const { return ::uhd::freq_range_t(50.0e6, 6000.0e6, 0.0); }
    ::uhd::meta_range_t                   get_rx_bandwidth_range(std::size_t) const { return ::uhd::meta_range_t(200.0e3, 56.0e6, 0.0); }
    ::uhd::meta_range_t                   get_tx_bandwidth_range(std::size_t) const { return ::uhd::meta_range_t(200.0e3, 56.0e6, 0.0); }
    double                                get_rx_bandwidth(std::size_t) const { return 2.0e6; }
    double                                get_tx_bandwidth(std::size_t) const { return 2.0e6; }
    ::uhd::meta_range_t                   get_master_clock_rate_range(std::size_t) const { return ::uhd::meta_range_t(220.0e3, 61.44e6, 0.0); }
    double                                get_master_clock_rate(std::size_t) const { return 16.0e6; }
    ::uhd::meta_range_t                   get_rx_rates(std::size_t) const { return ::uhd::meta_range_t(62.5e3, 61.44e6, 0.0); }
    ::uhd::meta_range_t                   get_tx_rates(std::size_t) const { return ::uhd::meta_range_t(62.5e3, 61.44e6, 0.0); }
    std::vector<std::string>              get_clock_sources(std::size_t) const { return {"internal", "external"}; }
    std::string                           get_clock_source(std::size_t) const { return "internal"; }
    std::vector<std::string>              get_time_sources(std::size_t) const { return {"none", "internal", "external"}; }
    std::string                           get_time_source(std::size_t) const { return "none"; }
    std::vector<std::string>              get_mboard_sensor_names(std::size_t) const { return {"ref_locked"}; }
    std::vector<std::string>              get_rx_sensor_names(std::size_t) const { return {"temp", "rssi", "lo_locked"}; }
    std::vector<std::string>              get_tx_sensor_names(std::size_t) const { return {"temp", "lo_locked"}; }
};

} // namespace capture::uhd::test
