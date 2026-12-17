/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

// Written by common/radio/labels.py from common/radio/labels.yaml. Edit the table and run the script.

#include <array>
#include <string_view>

namespace capture::radio {

/*| role: the display and the short label of a setting or a sensor key, the same on every block,
        and the description of a key several families share.
    contract: kSettingLabels and kSensorLabels hold one entry per key of the table, in its order.
        description is empty where the table gives none, and a block then writes its own.
*/
struct Label {
    std::string_view key;
    std::string_view display;
    std::string_view shortLabel;
    std::string_view description;
};

inline constexpr std::array<Label, 55> kSettingLabels{{
    {"device_parameter", "Device selector", "DEV SEL", "Chooses the unit the block opens."},
    {"subdev", "Subdevice", "SUBDEV", ""},
    {"channels", "Channels", "CHANS", ""},
    {"wire_format", "Wire format", "WIRE FMT", ""},
    {"buffer_size", "Buffer size", "BUF SIZE", ""},
    {"sample_rate", "Sample rate", "RATE", "Decides how many complex samples a second the stream carries."},
    {"master_clock_rate", "Master clock", "MCLK RATE", ""},
    {"clock_source", "Clock source", "CLK SRC", ""},
    {"time_source", "Time source", "TIME SRC", ""},
    {"clkout", "Clock output", "CLK OUT", ""},
    {"hw_sync", "Hardware sync", "HW SYNC", ""},
    {"device_time", "Device time", "SET TIME", ""},
    {"frequency", "Frequency", "FREQ", "Tunes the radio to the center of its band."},
    {"frequency_correction", "Frequency correction", "FREQ CORR", "Corrects the frequency error of the radio's reference."},
    {"lo_offset", "LO offset", "LO OFFS", ""},
    {"explicit_tune", "Explicit tuning", "EXPL TUNE", ""},
    {"if_frequency", "IF frequency", "IF FREQ", ""},
    {"lo_frequency", "LO frequency", "LO FREQ", ""},
    {"rf_path", "Mixer path", "MIX PATH", ""},
    {"direct_sampling", "Direct sampling", "DIRECT", ""},
    {"bandwidth", "Bandwidth", "FILT BW", ""},
    {"input", "Input", "INPUT", ""},
    {"output", "Output", "OUTPUT", ""},
    {"gains", "Gain", "GAIN", "Raises or lowers the signal level in the radio."},
    {"gain_mode", "Auto gain", "AGC", "Lets the radio set its own gain."},
    {"agc_mode", "AGC mode", "AGC MODE", ""},
    {"agc_setpoint", "AGC setpoint", "AGC SETPT", ""},
    {"agc_threshold", "AGC threshold", "AGC THR", ""},
    {"digital_agc", "Digital AGC", "DIG AGC", ""},
    {"gain_elements", "Gain elements", "GAIN ELEM", "Holds the gain of each stage of the radio by its name."},
    {"bias_tee", "Bias tee", "BIAS T", "Powers an active antenna or amplifier through the antenna connector."},
    {"rf_notch", "Broadcast notch", "BC NOTCH", ""},
    {"dab_notch", "DAB notch", "DAB NOTCH", ""},
    {"library_dsp", "DSP", "DSP", ""},
    {"dc_iq_correction", "DC/IQ correction", "DC/IQ", ""},
    {"dc_offset_correction", "DC correction", "DC CORR", ""},
    {"iq_balance_correction", "IQ balance", "IQ BAL", ""},
    {"quadrature_tracking", "Quadrature tracking", "QUAD TRK", ""},
    {"rf_dc_tracking", "RF DC tracking", "RF DC TRK", ""},
    {"bb_dc_tracking", "BB DC tracking", "BB DC TRK", ""},
    {"overrun_limit", "Overrun limit", "OVR LIMIT", ""},
    {"underrun_limit_bytes", "Underrun limit", "UND LIMIT", ""},
    {"queue_duration", "Queue duration", "QUEUE DUR", ""},
    {"queue_max_bytes", "Queue limit", "QUEUE MAX", ""},
    {"recv_frame_size", "Frame size", "FRAME SZ", ""},
    {"send_frame_size", "Frame size", "FRAME SZ", ""},
    {"num_recv_frames", "Frame count", "FRAMES", ""},
    {"num_send_frames", "Frame count", "FRAMES", ""},
    {"recv_buff_size", "Socket buffer", "SOCK BUF", ""},
    {"send_buff_size", "Socket buffer", "SOCK BUF", ""},
    {"thread_priority", "Thread priority", "THR PRIO", ""},
    {"cpu", "Thread CPU", "THR CPU", ""},
    {"emit_time_tags", "Time tags", "TIME TAGS", "Marks the stream with the wall-clock time at intervals."},
    {"time_tag_interval", "Tag interval", "TAG INTVL", "Spaces two time tags at least this far apart."},
    {"time_tag_name", "Tag name", "TAG NAME", "Gives the text a downstream block matches to find these tags."},
}};

inline constexpr std::array<Label, 65> kSensorLabels{{
    {"stream_state", "Stream state", "STATE", "Tells whether samples flow."},
    {"device_model", "Device model", "MODEL", "Names the device the last start opened."},
    {"current_sample_rate", "Rate held", "RATE HELD", "Tells the rate the device runs at."},
    {"current_frequency", "Frequency held", "FREQ HELD", "Tells the frequency the device is tuned to."},
    {"current_lo_offset", "LO offset held", "LO HELD", "Tells the LO offset the tuner holds."},
    {"serial", "Serial number", "SERIAL", ""},
    {"firmware_version", "Firmware version", "FW VER", ""},
    {"fpga_version", "FPGA version", "FPGA VER", ""},
    {"board_revision", "Board revision", "BOARD REV", ""},
    {"usb_api_version", "USB API version", "USB API", ""},
    {"frontend", "Frontend", "FRONTEND", ""},
    {"tuner", "Tuner", "TUNER", ""},
    {"link_speed", "Link speed", "LINK", ""},
    {"sample_rate", "Sample rate", "RATE", "Tells how many complex samples a second the stream carries."},
    {"frequency", "Frequency", "FREQ", "Tells the frequency at the center of the stream."},
    {"ref_locked", "Reference lock", "REF LOCK", ""},
    {"lo_locked", "LO lock", "LO LOCK", ""},
    {"mimo_locked", "MIMO lock", "MIMO LOCK", ""},
    {"clkin", "Clock input", "CLK IN", ""},
    {"time_last_pps", "Last PPS", "LAST PPS", ""},
    {"actual_frequency", "Tuned frequency", "TUNED", ""},
    {"current_bandwidth", "Filter width", "FILT WID", ""},
    {"gain_current", "Actual gain", "ACT GAIN", ""},
    {"rssi", "Signal strength", "RSSI", ""},
    {"overflows", "Overflows", "OVERFLOWS", ""},
    {"adc_overloads", "ADC overloads", "ADC OVER", ""},
    {"dropped_samples", "Dropped samples", "DROPPED", "Counts the samples lost since the start."},
    {"dropped_markers", "Dropped markers", "DROP MARK", "Counts the gaps whose marker found the output full."},
    {"dropped_service", "Service drops", "SVC DROPS", ""},
    {"gap_blocks", "Missing blocks", "GAPS", ""},
    {"repeated_blocks", "Repeated blocks", "REPEATS", ""},
    {"transfer_errors", "USB errors", "USB ERR", ""},
    {"ring_idle", "Ring idle", "RING IDLE", ""},
    {"edge_waits", "Edge waits", "EDGE WAITS", ""},
    {"edge_wait_time", "Edge wait time", "WAIT TIME", ""},
    {"edge_wait_longest", "Longest edge wait", "MAX WAIT", ""},
    {"overflows_after_wait", "Overflows after wait", "OVF WAIT", ""},
    {"transport_depth", "Transport queue", "QUEUE", ""},
    {"socket_buffer", "Socket buffer", "SOCK BUF", ""},
    {"sequence_errors", "Sequence errors", "SEQ ERR", ""},
    {"underrun_events", "Underruns", "UNDERRUNS", ""},
    {"late_packets", "Late packets", "LATE", ""},
    {"burst_acks", "Burst acks", "BURST ACK", ""},
    {"queued_samples", "Queued samples", "QUEUED", ""},
    {"unsent_at_stop", "Unsent samples", "UNSENT", ""},
    {"mode", "Loop mode", "LOOP MODE", "Names what the firmware's sample loop is doing."},
    {"shortfalls", "Shortfalls", "SHORTFALLS", "Counts the times the firmware's sample loop fell behind the stream."},
    {"loop_error", "Loop error", "LOOP ERR", "Names the fault that stopped the firmware's sample loop."},
    {"longest_shortfall", "Longest shortfall", "MAX SHORT", "Gives the longest stretch the firmware's sample loop fell behind."},
    {"underrun_samples", "Underrun samples", "UND SAMP", ""},
    {"discarded_at_hold", "Pause discards", "PAUSE DISC", ""},
    {"discarded_at_rate_change", "Rate-change discards", "DISCARDS", ""},
    {"unconfirmed_bound", "Unconfirmed bound", "UNCONF", ""},
    {"gpsdo", "GPSDO", "GPSDO", ""},
    {"gps_locked", "GPS lock", "GPS LOCK", ""},
    {"gps_time", "GPS time", "GPS TIME", ""},
    {"gps_servo", "Servo record", "GPS SERVO", ""},
    {"gps_servo_state", "Servo state", "SERVO ST", ""},
    {"gps_servo_health", "Servo health", "SERVO HLTH", ""},
    {"gps_phase_offset", "Phase offset", "GPS PHASE", ""},
    {"gps_servo_tracking", "Tracking time", "GPS TRACK", ""},
    {"gps_gpgga", "GPGGA sentence", "GPGGA", ""},
    {"gps_gprmc", "GPRMC sentence", "GPRMC", ""},
    {"temp", "Board temperature", "TEMP", ""},
    {"board_sensors", "Board sensors", "BOARD SNS", ""},
}};

} // namespace capture::radio
