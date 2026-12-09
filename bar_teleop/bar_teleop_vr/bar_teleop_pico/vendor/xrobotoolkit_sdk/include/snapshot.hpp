// Adapted from XR Robotics XRoboToolkit py_bindings.cpp, Copyright (c) 2025.
// MIT License; see ../LICENSE. Atomic source snapshots added by DeepCybo, 2026.
#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <nlohmann/json.hpp>

namespace lite_xr {
using json = nlohmann::json;

inline int64_t steadyNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct TrackedPose {
    std::array<double, 7> pose{};
    int64_t source_timestamp_ns = 0;
    int64_t received_ns = 0;
    bool valid = false;
    bool controls_valid = false;
    bool primary = false;
    bool secondary = false;
    double trigger = 0;
    double grip = 0;
};

struct Snapshot {
    uint64_t sequence = 0;
    uint64_t epoch = 0;
    int64_t source_timestamp_ns = 0;
    TrackedPose left, right, head;
};

inline bool parsePose(const json& object, std::array<double, 7>& pose) {
    if (!object.is_object() || !object.contains("pose")) return false;
    // Swan sends an identity pose even when tracking is unavailable.
    if (object.contains("hasPose") && object.at("hasPose") != true) return false;
    try {
        const auto& raw = object.at("pose");
        if (raw.is_array()) {
            if (raw.size() != 7) return false;
            for (size_t i = 0; i < 7; ++i) pose[i] = raw.at(i).get<double>();
        } else if (raw.is_string()) {
            std::stringstream stream(raw.get<std::string>());
            std::string token;
            size_t count = 0;
            while (std::getline(stream, token, ',')) {
                if (count >= 7) return false;
                size_t consumed = 0;
                double value = std::stod(token, &consumed);
                if (token.find_first_not_of(" \t\r\n", consumed) != std::string::npos) return false;
                pose[count++] = value;
            }
            if (count != 7) return false;
        } else {
            return false;
        }
        for (double value : pose) if (!std::isfinite(value)) return false;
        double norm = 0;
        for (size_t i = 3; i < 7; ++i) norm = std::hypot(norm, pose[i]);
        if (!std::isfinite(norm) || norm < 1e-8) return false;
        for (size_t i = 3; i < 7; ++i) pose[i] /= norm;
        // The pinned upstream schema documents pose/buttons, not tracking bits.
        // Honor explicit quality flags when present, without guessing bit masks.
        for (const char* key : {"isActive", "isTracked", "valid", "poseValid",
                                "positionValid", "orientationValid"}) {
            if (!object.contains(key)) continue;
            const auto& flag = object.at(key);
            if (flag.is_boolean() ? !flag.get<bool>() :
                (flag.is_number() ? flag.get<double>() <= 0 : true)) return false;
        }
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

inline bool button(const json& object, const char* key) {
    if (!object.contains(key)) return false;
    const auto& value = object.at(key);
    if (value.is_boolean()) return value.get<bool>();
    return value.is_number() && value.get<double>() >= 0.5;
}

inline double analog(const json& object, const char* key) {
    if (!object.contains(key) || !object.at(key).is_number()) return 0;
    const double value = object.at(key).get<double>();
    if (!std::isfinite(value)) return 0;
    return std::max(0.0, std::min(1.0, value));
}

class SnapshotStore {
    mutable std::mutex mutex_;
    Snapshot state_;
    std::optional<bool> enterprise_controllers_;

    void nextEpoch() {
        const uint64_t sequence = state_.sequence;
        const uint64_t epoch = state_.epoch + 1;
        state_ = Snapshot{};
        state_.sequence = sequence;
        state_.epoch = epoch;
        enterprise_controllers_.reset();
    }

    void observeControllerFormat(const json& controllers) {
        // Changing the client's data source can switch between packet and sensor clocks.
        // Start a new reference before comparing timestamps from those clocks.
        for (const char* key : {"left", "right"}) {
            const auto side = controllers.find(key);
            if (side == controllers.end() || !side->contains("pose")) continue;
            const bool enterprise = side->contains("hasPose");
            if (enterprise_controllers_ && *enterprise_controllers_ != enterprise) nextEpoch();
            enterprise_controllers_ = enterprise;
            return;
        }
    }

    static int64_t poseTimestamp(const json& object, int64_t packet_source) {
        const auto stamp = object.find("timeStampNs");
        if (stamp != object.end() && stamp->is_number_integer()) return stamp->get<int64_t>();
        if (!object.contains("hasPose")) return packet_source;
        // Swan's enterprise client writes the sensor's int64 nanoseconds as a JSON double.
        // A missing/invalid sensor time must not let a new head packet refresh a cached hand.
        if (stamp == object.end() || !stamp->is_number_float()) return 0;
        const double ns = stamp->get<double>();
        if (!(ns > 0 && ns < 0x1p63) || std::trunc(ns) != ns) return 0;
        return static_cast<int64_t>(ns);
    }

    void updateSide(TrackedPose& side, const json& object,
                    int64_t packet_source, int64_t now_ns) {
        const int64_t source = poseTimestamp(object, packet_source);
        std::array<double, 7> pose{};
        const bool valid = source > 0 && parsePose(object, pose);
        bool controls_valid = valid;
        if (valid && object.contains("hasPose")) {
            // Enterprise pose-only packets synthesize neutral controls and omit these flags.
            for (const char* key : {"inputDeviceValid", "primaryButtonValid", "secondaryButtonValid",
                                    "triggerValid", "gripValid"}) {
                if (!object.contains(key) || object.at(key) != true) controls_valid = false;
            }
        }
        if (!controls_valid) {
            // Preserve even a short loss between two polls; recovery must use a new reference.
            if (side.controls_valid && object.contains("hasPose")) ++state_.epoch;
            side.controls_valid = false;
            side.primary = side.secondary = false;
            side.trigger = side.grip = 0;
        }
        if (!valid) {
            side.valid = false;
            return;
        }
        if (source <= side.source_timestamp_ns) return;
        side.pose = pose;
        side.source_timestamp_ns = source;
        side.received_ns = now_ns;
        side.valid = true;
        side.controls_valid = controls_valid;
        if (!controls_valid) return;
        side.primary = button(object, "primaryButton");
        side.secondary = button(object, "secondaryButton");
        side.trigger = analog(object, "trigger");
        side.grip = analog(object, "grip");
    }

public:
    bool ingest(const json& value, int64_t now_ns = steadyNs()) {
        if (!value.is_object() || !value.contains("timeStampNs") ||
            !value.at("timeStampNs").is_number_integer()) return false;
        const int64_t source = value.at("timeStampNs").get<int64_t>();
        if (source <= 0) return false;
        std::lock_guard<std::mutex> lock(mutex_);
        if (source == state_.source_timestamp_ns) return false;
        if (source < state_.source_timestamp_ns) {
            // Small reversals are late/reordered packets, not a new session.
            // A > 1 s source clock reset establishes an explicit new epoch.
            if (state_.source_timestamp_ns - source <= 1'000'000'000) return false;
            nextEpoch();
        }
        if (value.contains("Controller") && value.at("Controller").is_object()) {
            const auto& controllers = value.at("Controller");
            observeControllerFormat(controllers);
            if (controllers.contains("left")) updateSide(state_.left, controllers.at("left"), source, now_ns);
            if (controllers.contains("right")) updateSide(state_.right, controllers.at("right"), source, now_ns);
        }
        if (value.contains("Head")) updateSide(state_.head, value.at("Head"), source, now_ns);
        state_.source_timestamp_ns = source;
        ++state_.sequence;
        return true;
    }

    Snapshot snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return state_;
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        nextEpoch();
        ++state_.sequence;
    }
};
}  // namespace lite_xr
