# Copyright 2026 Jeff Long
# SPDX-License-Identifier: MIT

# The USRP: capture::uhd::Source and capture::uhd::Sink over libuhd.

# UHD 4 is the API the USRP source and sink are written against: multi_usrp's 4.x
# streamer interface, its property-tree paths and the metadata error codes. The
# detection therefore names a minimum. Without one, an older libuhd is reported found
# here and fails in a compile: in the header parse where the top runs one, or inside a
# consumer's own tree.
# UHD_VERSION is MAJOR * 1000000 + API * 10000 + ABI * 100 + PATCH.
set(CAPTURE_UHD_MINIMUM 4000000)
find_library(CAPTURE_UHD_LIB NAMES uhd libuhd.so.4)
find_path(CAPTURE_UHD_INCLUDE uhd/usrp/multi_usrp.hpp)
set(CAPTURE_UHD_FOUND FALSE)
set(CAPTURE_UHD_VERSION "")
if(CAPTURE_UHD_LIB AND CAPTURE_UHD_INCLUDE AND EXISTS "${CAPTURE_UHD_INCLUDE}/uhd/version.hpp")
  file(STRINGS "${CAPTURE_UHD_INCLUDE}/uhd/version.hpp" CAPTURE_UHD_VERSION_LINE
       REGEX "^#define[ \t]+UHD_VERSION[ \t]")
  string(REGEX MATCH "[0-9]+$" CAPTURE_UHD_VERSION "${CAPTURE_UHD_VERSION_LINE}")
  if(CAPTURE_UHD_VERSION AND NOT CAPTURE_UHD_VERSION LESS CAPTURE_UHD_MINIMUM)
    set(CAPTURE_UHD_FOUND TRUE)
  endif()
endif()
if(CAPTURE_UHD_FOUND)
  message(STATUS "capture: libuhd FOUND (${CAPTURE_UHD_LIB}, UHD_VERSION ${CAPTURE_UHD_VERSION})")
elseif(CAPTURE_UHD_LIB AND CAPTURE_UHD_INCLUDE)
  message(STATUS "capture: libuhd NOT USED (UHD_VERSION '${CAPTURE_UHD_VERSION}' is below ${CAPTURE_UHD_MINIMUM})")
else()
  message(STATUS "capture: libuhd NOT FOUND (no library or headers)")
endif()

capture_device(uhd INCLUDE ${CAPTURE_UHD_INCLUDE} LIBRARY ${CAPTURE_UHD_LIB} VERDICT ${CAPTURE_UHD_FOUND})

if(NOT CAPTURE_TESTS OR NOT CAPTURE_GR4)
  return()
endif()

# A USRP states its control surface instead of carrying a table, so its decisions are a
# binary of their own, linking libuhd.
if(CAPTURE_UHD_FOUND)
  capture_test(
    qa_controls_uhd
    DIR test
    CASES controls.uhd-frequency-out-of-range-refused controls.uhd-agc-hands-the-gain-back
          controls.uhd-counts-what-the-device-shed controls.uhd-forwards-the-frequency-the-tuner-holds
          controls.uhd-rate-ladder-from-the-device
          controls.uhd-reference-lock-wait-is-bounded controls.uhd-tag-time-comes-from-the-device
          controls.uhd-offers-only-the-controls-the-device-has controls.uhd-master-clock-ladder
          controls.uhd-a-clock-span-takes-any-clock-in-it
          controls.uhd-device-time-from-the-pps
          controls.uhd-describes-the-unit controls.uhd-a-subdevice-spec-is-written-before-the-surface
          controls.uhd-parses-the-gps-servo-record
          controls.uhd-holds-the-tick-grid-across-a-clock-set
          controls.uhd-reference-selection-comes-from-the-device-list
          controls.uhd-states-when-each-control-applies
          controls.uhd-reports-a-rate-the-host-cannot-carry controls.uhd-a-pinned-clock-is-a-fixed-clock
          controls.uhd-the-overall-gain-writes-through-its-setting controls.uhd-a-bounded-gain-is-written-back
          controls.uhd-an-element-gain-is-written-through-its-setting controls.uhd-states-its-readings-as-status
          controls.uhd-a-start-clears-the-readings-of-the-stream-before
          controls.uhd-a-stop-reads-not-stated controls.uhd-a-start-that-fails-at-its-open-reads-not-stated controls.uhd-a-block-never-started-reads-not-stated
          controls.uhd-a-stop-waits-for-a-start-behind-its-open
          controls.uhd-a-start-that-throws-behind-a-dead-stream-reads-stopped
          controls.uhd-a-frontend-without-rssi-states-and-reads-none
          controls.uhd-a-b2xx-states-the-sensors-of-its-model
          controls.uhd-an-unknown-model-keeps-the-familys-sensors
          controls.uhd-a-unit-states-the-sensors-it-lists
          controls.uhd-the-socket-buffer-is-nan-where-none-is-known
          controls.uhd-the-check-refuses-what-the-unit-does-not-take
          controls.uhd-the-stated-coverage-is-the-coverage-in-force
          controls.uhd-the-probe-reads-the-surface-the-block-runs-on
          controls.uhd-bounds-the-lo-offset
          controls.uhd-a-gap-marker-names-its-cause
          controls.uhd-a-sensor-sweep-merges-into-the-held-set
          controls.uhd-a-retune-tag-lands-on-the-first-sample-it-reached
          controls.uhd-an-overflow-during-a-retune-is-named-for-it controls.uhd-a-shed-no-counter-explains-is-marked
          controls.uhd-a-gap-marker-counts-what-the-stamps-measure
          controls.uhd-stamps-off-the-sample-grid-count-only-lost-samples
          controls.uhd-a-receive-asks-for-whole-frames
          controls.uhd-a-reader-of-the-whole-edge-gets-it controls.uhd-a-reader-that-keeps-up-gets-whole-frames
          controls.uhd-a-refused-clock-range-keeps-the-clock controls.uhd-the-transport-keys-follow-the-direction
          controls.uhd-reads-a-disciplined-second controls.uhd-device-listing-names-one-unit-each
          controls.uhd-the-source-rate-answers-for-two-radios controls.uhd-a-refused-filter-write-states-no-width
          controls.uhd-an-mpm-device-is-cut-at-its-own-rate controls.uhd-the-link-ceiling-is-the-rate-uhd-states
          controls.uhd-several-clock-rates-are-a-variable-clock
          controls.uhd-a-refused-read-costs-its-own-field
          controls.uhd-a-settings-pass-never-waits-on-a-tune
          controls.uhd-states-its-rate-and-frequency-from-the-truth
          controls.uhd-a-channel-list-is-checked-before-the-open controls.uhd-two-channels-share-the-ladder
          controls.uhd-a-two-channel-start-is-timed controls.uhd-each-channel-takes-its-own-antenna
          controls.uhd-the-truth-is-read-on-the-channel-named controls.uhd-two-channels-reach-both-ports
          controls.uhd-the-streamer-hands-over-the-samples-of-the-form
          controls.uhd-an-sc8-wire-reads-at-the-level-of-sc16
          controls.uhd-a-radio-stating-clocks-above-the-converter-picks
          controls.uhd-a-product-table-offers-the-clocks-of-a-fixed-clock-radio
          controls.uhd-a-start-names-each-value-the-device-does-not-run
          controls.uhd-the-owner-count-is-read-on-a-b2xx-alone
          controls.uhd-a-rate-pair-past-the-automatic-clock-is-refused
          controls.uhd-a-two-channel-rate-write-is-checked-before-each-channel
          controls.uhd-a-rate-that-moves-the-shared-clock-is-refused
          controls.uhd-the-receive-depth-is-stated-in-time controls.uhd-a-drain-ends-by-duration-at-any-rate
          controls.uhd-a-start-zeroes-the-edge-waits controls.uhd-the-b2xx-rule-sizes-the-transport-in-time
          controls.uhd-the-b2xx-rule-goes-where-every-unit-found-is-a-b2xx
          controls.uhd-the-b2xx-rule-sizes-the-send-transport controls.uhd-the-send-depth-is-stated-in-time
          controls.uhd-states-its-filter-and-its-gain-mode
          controls.uhd-an-unstarted-source-states-the-ladder-of-its-staged-format
          controls.uhd-states-the-antennas-the-unit-names controls.uhd-the-antenna-writes-through-its-setting
          controls.uhd-the-lo-offset-control-writes-through-its-setting
          controls.uhd-a-start-fails-on-a-refused-tune controls.uhd-a-refused-retune-keeps-the-held-request
          controls.uhd-a-correction-retunes-a-running-source-on-its-tune
          controls.uhd-describes-the-model-it-drives
          controls.uhd-a-b205mini-states-and-takes-the-range-uhd-reports
          controls.uhd-a-b2xx-holds-one-filter-and-correction-for-the-direction
          controls.uhd-a-held-value-is-tested-only-where-a-call-changes-it
          controls.uhd-a-b2xx-holds-one-lo-for-the-direction
          controls.uhd-an-unread-source-states-no-figure-of-the-unit
          controls.uhd-a-subdev-batch-is-not-held-to-the-old-channel-count
          controls.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
          controls.uhd-the-lo-offset-default-is-the-offset-in-force controls.uhd-an-offset-past-the-frontend-is-refused
          controls.uhd-the-filter-widens-by-the-lo-offset
          controls.uhd-a-per-channel-list-holds-one-entry-per-channel
          controls.uhd-both-gain-settings-are-read-after-a-gain-write
          controls.uhd-an-element-write-leaves-the-overall-gain-to-be-written
          controls.uhd-a-gain-write-refused-part-way-is-written-back
          controls.uhd-a-stop-keeps-the-unit-read-until-the-device-changes
          controls.uhd-a-refused-retune-states-the-offset-in-force
          controls.uhd-a-reading-carries-the-device-figure-and-its-reason-past-the-tolerance
          controls.uhd-a-refused-gain-mode-leaves-the-surface-mode
          controls.uhd-out2-states-the-second-channels-frequency
    LIBS ${CAPTURE_GR4} ${CAPTURE_UHD_LIB}
    INCLUDES ${CAPTURE_UHD_INCLUDE})

  capture_test(
    qa_sink_uhd
    DIR test
    CASES sink.uhd-antenna-and-bandwidth
          sink.uhd-a-send-takes-the-span-up-to-the-cap
          sink.uhd-the-stop-bound-reads-the-stated-buffer
          sink.uhd-the-queue-follows-its-settings
          sink.uhd-listing-pairs-are-the-sources
          sink.uhd-refuses-a-rate-that-is-not-a-positive-number
          sink.uhd-bounds-the-transmit-gain-at-the-device
          sink.uhd-tunes-with-the-lo-offset
          sink.uhd-states-the-frequency-the-caller-asked-for
          sink.uhd-a-correction-retunes-a-running-sink-on-its-tune
          sink.uhd-describes-the-model-it-drives
          sink.uhd-a-value-inside-its-widest-domain-is-taken-or-refused
          sink.uhd-every-control-it-describes-it-writes
          sink.uhd-the-queue-follows-the-rate
          sink.uhd-a-held-stop-ends-at-once
          sink.uhd-a-failed-start-ends-the-run sink.uhd-a-release-runs-behind-the-stop
          sink.uhd-the-release-ends-before-the-library-at-exit
          sink.uhd-snaps-the-rate-as-the-source-does
          sink.uhd-a-refused-rate-write-reads-the-rate-back
          sink.uhd-waits-for-the-reference
          sink.uhd-reads-the-transmit-sensors
          sink.uhd-a-stop-reads-not-stated sink.uhd-a-start-that-fails-at-its-open-reads-not-stated sink.uhd-a-block-never-started-reads-not-stated
          sink.uhd-a-b2xx-states-the-sensors-of-its-model
          sink.uhd-a-unit-states-the-sensors-it-lists
          sink.uhd-the-check-refuses-what-the-unit-does-not-take
          sink.uhd-names-a-gpsdo-the-open-did-not-find
          sink.uhd-a-sensor-the-unit-lacks-reads-unread
          sink.uhd-marks-a-lock-only-where-it-applies
          sink.uhd-a-rate-read-back-that-fails-states-no-rate
          sink.uhd-a-control-writes-through-its-setting
          sink.uhd-a-stop-ends-the-reference-wait
          sink.uhd-an-address-that-pins-the-clock-fixes-the-ladder
          sink.uhd-counts-transmit-events-by-bit
          sink.uhd-a-stop-waits-for-the-burst-acknowledgment
          sink.uhd-a-stop-waits-for-its-own-acknowledgment
          sink.uhd-a-start-configures-the-rate-first
          sink.uhd-states-the-rate-in-force
          sink.uhd-a-per-channel-list-holds-one-entry-per-channel sink.uhd-a-b2xx-holds-one-lo-and-one-filter-for-the-direction
          sink.uhd-a-b205mini-states-and-takes-the-range-uhd-reports
          sink.uhd-a-held-value-is-tested-only-where-a-call-changes-it
          sink.uhd-an-unread-sink-states-no-figure-of-the-unit sink.uhd-a-subdev-batch-is-not-held-to-the-old-channel-count
          sink.uhd-a-stop-keeps-the-unit-read-until-the-device-changes
          sink.uhd-both-blocks-declare-their-labels
          sink.uhd-a-timed-burst-starts-at-its-time
          sink.uhd-feeds-one-or-two-channels
          sink.uhd-two-channels-send-together
          sink.uhd-a-mistyped-burst-tag-is-reported-once
          sink.uhd-a-stream-end-tag-ends-the-burst-at-the-last-sample
          sink.uhd-a-stream-end-tag-after-the-last-send-ends-the-burst-alone
    LIBS ${CAPTURE_GR4} ${CAPTURE_UHD_LIB}
    INCLUDES ${CAPTURE_UHD_INCLUDE})

  # The discovery library's source built over this directory's fragment alone. No case asks
  # a device: each probe names an address UHD's parser refuses before any device is asked.
  include(${CAPTURE_ROOT}/common/cmake/radio.cmake)
  # The descriptions a source and a sink serve before a read and for each stand-in model,
  # written by the cases and read by the checker of the format.
  capture_radio_check(uhd-source controls.uhd-describes-the-model-it-drives uhd-source-unread.yaml uhd-source-n210-wbx.yaml uhd-source-b210.yaml)
  capture_radio_check(uhd-sink sink.uhd-describes-the-model-it-drives uhd-sink-unread.yaml uhd-sink-n210-wbx.yaml uhd-sink-b210.yaml)
  capture_radio_check(uhd-source-b205mini controls.uhd-a-b205mini-states-and-takes-the-range-uhd-reports uhd-source-b205mini.yaml)
  capture_radio_check(uhd-sink-b205mini sink.uhd-a-b205mini-states-and-takes-the-range-uhd-reports uhd-sink-b205mini.yaml)

  capture_test(
    qa_discovery_uhd
    DIR test
    CASES discovery.uhd-the-library-carries-the-usrp-family
          discovery.uhd-a-probe-names-an-address-it-cannot-open
    LIBS ${CAPTURE_GR4} ${CAPTURE_UHD_LIB}
    INCLUDES ${CAPTURE_UHD_INCLUDE})
  capture_discovery_sources(qa_discovery_uhd uhd)
else()
  message(STATUS "capture: the USRP cases are SKIPPED (libuhd is absent or below the minimum version)")
endif()

# The USRP cases that need the radio itself. They open a device, so they are off by
# default, carry the label hardware rather than the offline cases' label, and are never
# part of the hardware-free suite. One invocation runs one case, which opens the device and
# releases it; CAPTURE_HW_UHD_ARGS in the environment selects a unit other than the default.
option(CAPTURE_HW_UHD "Build the USRP cases that open a radio" OFF)
if(CAPTURE_HW_UHD AND CAPTURE_UHD_FOUND)
  set(CAPTURE_HW_UHD_CASES
      uhd.open-stream-close uhd.the-16-bit-form-streams-at-the-level-of-the-float-form uhd.rate-ladder uhd.tuning-and-range uhd.frequency-correction-sign
      uhd.gain uhd.hardware-information uhd.agc uhd.antenna uhd.receive-side uhd.analog-bandwidth uhd.sensors
      uhd.sensor-sweep-beside-a-stream
      uhd.overflow-under-a-stalled-consumer uhd.teardown-and-restart
      uhd.correction-defaults uhd.device-string-keys uhd.clock-and-time-source
      uhd.lo-offset uhd.lo-offset-setting-moves-the-receive-frontend
      uhd.tx-lo-offset-setting-moves-the-transmit-frontend uhd.lo-offset-control-survives-a-retune-and-a-restart
      uhd.lo-offset-past-the-frontend-fails-the-start
      uhd.device-time uhd.device-time-from-gps
      uhd.tag-time-after-a-stall
      uhd.rate-change-midstream uhd.stop-latency
      uhd.wire-format uhd.transport-sizing uhd.a-b2xx-opens-with-the-transport-of-the-rule uhd.a-b2xx-sink-opens-with-the-transport-of-the-rule uhd.master-clock uhd.tx-burst uhd.tx-loopback
      uhd.tx-tagged-bursts uhd.transmit-side uhd.two-channels-align
      uhd.two-channels-follow-their-antennas uhd.one-channel-on-side-b
      uhd.tx-two-channels uhd.tx-channel-one-alone uhd.device-settings-across-two-blocks
      uhd.a-rate-pair-past-the-automatic-clock-fails-the-start
      uhd.a-rate-that-moves-the-shared-clock-fails-the-start)
  capture_test(
    hw_uhd
    DIR test
    CASES ${CAPTURE_HW_UHD_CASES}
    LIBS ${CAPTURE_GR4} ${CAPTURE_UHD_LIB}
    INCLUDES ${CAPTURE_UHD_INCLUDE})
  # A bench probe of the same unit. It prints what the device does and registers no case.
  capture_test(
    probe_uhd
    DIR test
    LIBS ${CAPTURE_GR4} ${CAPTURE_UHD_LIB}
    INCLUDES ${CAPTURE_UHD_INCLUDE})
  # Each of these runs a radio for seconds at a time, and the rate ladder restarts the
  # graph once per rate, so the ceiling is far above the arithmetic cases'.
  # A case whose precondition the bench does not meet exits 77, a skip and never a pass.
  set_tests_properties(${CAPTURE_HW_UHD_CASES} PROPERTIES TIMEOUT 180 LABELS hardware SKIP_RETURN_CODE 77)
  # The GPS case first waits up to 900 s for the GPSDO's warm-up, which restarts at every boot.
  set_tests_properties(uhd.device-time-from-gps PROPERTIES TIMEOUT 1080)
  # The two-block case opens the radio twice for each of eight rows.
  set_tests_properties(uhd.device-settings-across-two-blocks PROPERTIES TIMEOUT 300)
  message(STATUS "capture: the USRP hardware cases are ENABLED (label hardware)")
endif()
