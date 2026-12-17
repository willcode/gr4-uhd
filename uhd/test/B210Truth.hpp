/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <capture/uhd/Device.hpp>

#include <string_view>
#include <vector>

// The ten readings of a GPSDO, by key: its five sensors, the four taken from the servo record and gpsdo.
inline const std::vector<std::string_view> kGpsdoKeys{"gpsdo", "gps_locked", "gps_time", "gps_servo", "gps_servo_state", "gps_servo_health", "gps_phase_offset", "gps_servo_tracking", "gps_gpgga", "gps_gprmc"};

// The five sensors a motherboard lists for a GPSDO the open found, as UHD's GPS control names them.
inline const std::vector<std::string> kGpsdoSensors{"gps_gpgga", "gps_gprmc", "gps_time", "gps_locked", "gps_servo"};

// The ten readings of a GPSDO and the keys given beside them: what a unit without a GPSDO, and without each of those, leaves out.
inline std::vector<std::string_view> gpsdoKeysAnd(std::vector<std::string_view> more) {
    more.insert(more.end(), kGpsdoKeys.begin(), kGpsdoKeys.end());
    return more;
}

/*| contract: the record an open of a B210 reads for either direction, as UHD 4 states it: one
        gain element PGA, the two connectors, the transceiver's filter, its converter clock
        and the sensors a B210 without a GPSDO lists: ref_locked on the motherboard, and temp,
        rssi and lo_locked on the receive frontend, which the transmit side reads rssi of
        nowhere.
*/
inline capture::uhd::DeviceTruth b210Truth() {
    capture::uhd::DeviceTruth t;
    t.model      = "B210";
    t.gains      = {{"PGA", 0.0, 76.0, 1.0, 0.0}};
    t.gainMinDb  = 0.0;
    t.gainMaxDb  = 76.0;
    t.gainStepDb = 1.0;
    t.antennas   = {"TX/RX", "RX2"};
    t.bwMinHz    = 200.0e3;
    t.bwMaxHz    = 56.0e6;
    t.mclkMinHz  = 220.0e3;
    t.mclkMaxHz  = 61.44e6;
    t.rates      = {{62.5e3, 61.44e6}};
    t.hasAgc     = true;
    t.mboardSensors   = {"ref_locked"};
    t.frontendSensors = {"temp", "rssi", "lo_locked"};
    return t;
}
