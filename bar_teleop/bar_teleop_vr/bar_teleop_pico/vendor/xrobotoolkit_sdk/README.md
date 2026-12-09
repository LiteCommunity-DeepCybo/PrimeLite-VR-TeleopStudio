# XRoboToolkit Lite ROS snapshot extension

This minimal extension replaces the upstream polling-only pybind for the ROS
PICO adapter. It preserves the native SDK callback transport but publishes one
atomic `get_snapshot()` containing left/right/head pose, source timestamp,
native receipt age, validity and buttons. A missing controller object cannot
refresh that side. Explicit false tracking flags and malformed poses invalidate
it. Duplicate source timestamps cannot refresh cached data. Device/service
disconnect invalidates both sides immediately.
Snapshots carry a session `epoch`, incremented on disconnect or source-clock
regressions over one second; smaller global regressions are discarded as reordered
packets. The ROS reader emits an invalid transition on epoch changes even when
the disconnect and first new source event were coalesced between polls.

Follow the [unified operator guide](../../../README.md#prepare) for the Python
environment, then [PICO installation](../../../README.md#pico) for PC-Service
and this extension. That flow uses the same interpreter for SDK installation,
ROS builds, and node execution. It also supplies pybind11 before the required
`--no-build-isolation` installation step. This page documents the SDK internals.

Set `XROBOTOOLKIT_SDK_LIB_DIR` to the actual native library directory.
The extension embeds that library directory as its runtime search path.
No native binaries are shipped. Source originates from the pinned v3 tree in
NOTICE; licenses and nlohmann header notices are retained.

`left/right.source_timestamp_ns` uses a side's `timeStampNs` when supplied,
otherwise the current native source packet's `timeStampNs` only when that
packet actually contains that controller. The pinned schema does not expose
documented per-controller tracking quality; pose finite/nonzero checks and any
optional explicit validity flags available in the actual packet are honored.
A device that keeps sending a plausible cached pose with advancing timestamps
and no quality flag cannot be distinguished from a stationary controller.

The default client for Space Pro Enterprise is the bundled 1.1.1 APK. For
experiments with the upstream Swan enterprise sender, rebuild this extension (snapshot API 2)
using the PICO installation steps above. Its controller records contain
`hasPose` and a sensor timestamp serialized as a JSON number. The extension
rejects placeholder poses and keeps the receipt time of each unique sensor
sample. The reader can publish a tracked hand transform even if that
controller lacks valid button or analog input. See the
[wire format](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/93c6072912788277e1341c32a4020467e5a93830/Assets/Scripts/Network/TcpHandler.cs#L564-L597).
