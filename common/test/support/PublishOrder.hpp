/* -*- c++ -*- */
/*
 * Copyright 2026 Jeff Long
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <gnuradio-4.0/Block.hpp>
#include <gnuradio-4.0/SettingNotification.hpp>
#include <gnuradio-4.0/Settings.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace capture::test {

/*| role: the scheduler a bare block reports to, held by a case for the length of one call.
    contract: while it lives it takes the block's notifications at the info level and keeps
        the key of each value the block published, oldest first. A block publishes under its
        own lock and notifies inside the call: the keys are in the order a host on another
        thread could read the values. aheadOfEach() answers whether the first publish of one
        key comes ahead of the first publish of each other key named, with every key
        published. keys() is the order as text, for a failure's message. atFirst() names one
        call to run on the publishing thread, inside the first publish of a key from then on;
        with a condition, inside the first such publish at which the condition holds. A block
        announces every publish, one that repeats the value held too.
    trap: a block with no scheduler notifies from warning up, and a publish notifies at info.
        A publish reaches this object because it answers the info level.
    trap: a notification carries the key and no value. push() runs inside the publish call,
        under the block's lock; a case reads the values once the call has returned.
    trap: the call atFirst() names runs under the block's lock too. A get() or a publish on
        another thread waits until it returns, so it tells what another thread did meanwhile
        by a member or a stand-in's count, never by a value read.
    trap: a case declares the object without const. push() writes the keys through the
        pointer the constructor handed to the block, and a write to an object declared const
        is undefined.
*/
class PublishOrder final : public gr::settings::detail::SchedulerLink {
public:
    template <typename Block>
    explicit PublishOrder(Block& blk) : _settings(gr::settings::detail::settingsOf(blk)) {
        _settings.attachScheduler(this);
    }
    ~PublishOrder() override { _settings.detachScheduler(this); }
    PublishOrder(const PublishOrder&)            = delete;
    PublishOrder& operator=(const PublishOrder&) = delete;

    void wake() override {}
    void push(gr::settings::Notification notification) override {
        if (notification.what != gr::settings::NotificationKind::changed) {
            return;
        }
        std::function<void()> held;
        {
            std::lock_guard lock(_mutex);
            if (_then && notification.key == _thenKey && (!_when || _when())) {
                held = std::exchange(_then, nullptr);
            }
            _keys.push_back(std::move(notification.key));
        }
        if (held) {
            held();
        }
    }
    void atFirst(std::string key, std::function<void()> then, std::function<bool()> when = {}) {
        std::lock_guard lock(_mutex);
        _thenKey = std::move(key);
        _then    = std::move(then);
        _when    = std::move(when);
    }
    [[nodiscard]] std::optional<gr::settings::NotificationLevel> level() const override { return gr::settings::NotificationLevel::info; }
    [[nodiscard]] std::chrono::milliseconds                      defaultTimeout() const override { return std::chrono::milliseconds(1000); }

    [[nodiscard]] bool aheadOfEach(std::string_view first, std::initializer_list<std::string_view> later) const {
        std::lock_guard lock(_mutex);
        const auto      at = std::ranges::find(_keys, first);
        return at != _keys.end() && std::ranges::all_of(later, [this, at](std::string_view key) {
            const auto other = std::ranges::find(_keys, key);
            return other != _keys.end() && at < other;
        });
    }

    [[nodiscard]] std::string keys() const {
        std::lock_guard lock(_mutex);
        std::string     text;
        for (const std::string& key : _keys) {
            text += text.empty() ? "" : " ";
            text += key;
        }
        return text;
    }

private:
    gr::SettingsBase&        _settings;
    mutable std::mutex       _mutex;
    std::vector<std::string> _keys;
    std::string              _thenKey;
    std::function<void()>    _then;
    std::function<bool()>    _when;
};

} // namespace capture::test
