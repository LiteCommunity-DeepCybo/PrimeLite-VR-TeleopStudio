// XR Robotics native SDK interface adapted from Lite-teleop pico4ultra-v3.
// Copyright (c) 2025 XR Robotics; MIT License, see LICENSE.
// DeepCybo, 2026: minimal atomic snapshot API and per-side receipt/validity.
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "PXREARobotSDK.h"
#include "snapshot.hpp"

namespace py = pybind11;
static lite_xr::SnapshotStore store;

static void callback(void*, PXREAClientCallbackType type, int, void* user_data) {
    if (type == PXREAServerDisconnect || type == PXREADeviceMissing) {
        store.disconnect();
        return;
    }
    if (type != PXREADeviceStateJson || user_data == nullptr) return;
    const auto* packet = static_cast<const PXREADevStateJson*>(user_data);
    try {
        const std::string raw(packet->stateJson, strnlen(packet->stateJson, sizeof(packet->stateJson)));
        const auto envelope = lite_xr::json::parse(raw);
        if (!envelope.contains("value")) return;
        const auto& raw_value = envelope.at("value");
        const auto value = raw_value.is_string() ? lite_xr::json::parse(raw_value.get<std::string>()) : raw_value;
        store.ingest(value);
    } catch (const std::exception&) {
        // Malformed packets never refresh any tracking timestamp.
    }
}

static py::dict poseDict(const lite_xr::TrackedPose& pose, int64_t now) {
    py::dict result;
    result["pose"] = pose.pose;
    result["valid"] = pose.valid;
    result["controls_valid"] = pose.controls_valid;
    result["source_timestamp_ns"] = pose.source_timestamp_ns;
    result["age_s"] = pose.received_ns > 0 ? (now - pose.received_ns) / 1e9 : 1e30;
    result["primary"] = pose.primary;
    result["secondary"] = pose.secondary;
    result["trigger"] = pose.trigger;
    result["grip"] = pose.grip;
    return result;
}

PYBIND11_MODULE(xrobotoolkit_sdk, module) {
    module.doc() = "Lite ROS XRoboToolkit atomic controller snapshots";
    module.attr("SNAPSHOT_API_VERSION") = 2;
    module.def("init", [] {
        store.disconnect();
        if (PXREAInit(nullptr, callback, PXREAFullMask) != 0) throw std::runtime_error("PXREAInit failed");
    });
    module.def("close", [] {
        PXREADeinit();
        store.disconnect();
    });
    module.def("get_snapshot", [] {
        const auto state = store.snapshot();
        const auto now = lite_xr::steadyNs();
        py::dict result;
        result["sequence"] = state.sequence;
        result["epoch"] = state.epoch;
        result["source_timestamp_ns"] = state.source_timestamp_ns;
        result["left"] = poseDict(state.left, now);
        result["right"] = poseDict(state.right, now);
        result["head"] = poseDict(state.head, now);
        return result;
    });
}
