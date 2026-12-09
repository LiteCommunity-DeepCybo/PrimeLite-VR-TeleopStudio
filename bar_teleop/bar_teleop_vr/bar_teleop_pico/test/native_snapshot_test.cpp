#include <cassert>
#include <thread>
#include "snapshot.hpp"

using lite_xr::json;

static json controller(int64_t timestamp = 0) {
    json side = {{"pose", "0.2,0.3,-0.5,0,0,0,1"},
                 {"primaryButton", true}, {"trigger", 0.7}};
    if (timestamp) side["timeStampNs"] = timestamp;
    return side;
}

static void testSwanControllerSamples() {
    lite_xr::SnapshotStore store;
    auto left = controller();
    left["hasPose"] = true;
    for (const char* key : {"inputDeviceValid", "primaryButtonValid", "secondaryButtonValid",
                            "triggerValid", "gripValid"}) left[key] = true;
    left["timeStampNs"] = 1.2e12;
    left["grip"] = 0.4;
    auto right = left;
    auto packet = [&](int64_t time) {
        return json{{"timeStampNs", time}, {"Controller", {{"left", left}, {"right", right}}},
                    {"Head", controller()}};
    };
    assert(store.ingest(packet(100), 1000));
    assert(store.snapshot().left.valid && store.snapshot().left.primary);
    assert(store.snapshot().left.source_timestamp_ns == 1'200'000'000'000LL);
    right["timeStampNs"] = 1.3e12;
    assert(store.ingest(packet(200), 2000));
    auto frozen = store.snapshot();
    assert(frozen.left.received_ns == 1000 && frozen.right.received_ns == 2000);
    assert(frozen.head.received_ns == 2000);

    // Release the controls immediately, even if the client supplies a normal unit quaternion.
    left["hasPose"] = false;
    left["pose"] = "0,0,0,0,0,0,1";
    left["timeStampNs"] = 1.4e12;
    assert(store.ingest(packet(300), 3000));
    auto lost = store.snapshot().left;
    assert(!lost.valid && !lost.primary && lost.trigger == 0 && lost.grip == 0);
    assert(lost.received_ns == 1000 && store.snapshot().right.valid);

    left["hasPose"] = true;
    int64_t time = 301;
    for (const auto& invalid_stamp : {json(0.0), json(0.5), json(0x1p63), json("123")}) {
        left["timeStampNs"] = invalid_stamp;
        assert(store.ingest(packet(time++), 3010));
        assert(!store.snapshot().left.valid && store.snapshot().left.received_ns == 1000);
    }
    left.erase("timeStampNs");
    assert(store.ingest(packet(time++), 3020));
    assert(!store.snapshot().left.valid);
    left["timeStampNs"] = 1.5e12;
    left["hasPose"] = 1;
    assert(store.ingest(packet(time++), 3030));
    assert(!store.snapshot().left.valid);
    left["hasPose"] = true;
    assert(store.ingest(packet(time++), 3040));
    assert(store.snapshot().left.valid && store.snapshot().left.received_ns == 3040);

    // A control read may fail while enterprise pose data continues. Retain tracking,
    // revoke control even on a cached pose, and preserve the loss across faster callbacks.
    for (const char* key : {"inputDeviceValid", "primaryButtonValid", "secondaryButtonValid",
                            "triggerValid", "gripValid"}) {
        const auto before = store.snapshot();
        left[key] = false;
        assert(store.ingest(packet(time++), 3041));
        const auto disabled = store.snapshot();
        assert(disabled.left.valid && !disabled.left.controls_valid && !disabled.left.primary);
        assert(disabled.left.trigger == 0 && disabled.left.grip == 0 && disabled.right.controls_valid);
        assert(disabled.epoch > before.epoch && disabled.left.received_ns == before.left.received_ns);
        left[key] = true;
        assert(store.ingest(packet(time++), 3042));
        assert(!store.snapshot().left.controls_valid);  // old pose cannot rearm
        left["timeStampNs"] = left["timeStampNs"].get<double>() + 1e6;
        assert(store.ingest(packet(time++), 3043));
        assert(store.snapshot().left.controls_valid && store.snapshot().left.primary);
    }
    left.erase("inputDeviceValid");
    left["timeStampNs"] = 1.6e12;
    assert(store.ingest(packet(time++), 3044));
    assert(store.snapshot().left.valid && !store.snapshot().left.controls_valid);

    // Switching the headset data source need not disconnect its TCP session.
    const auto enterprise_epoch = store.snapshot().epoch;
    left = right = controller();
    assert(store.ingest(packet(time++), 3050));
    assert(store.snapshot().epoch == enterprise_epoch + 1 && store.snapshot().right.valid);
    assert(store.snapshot().left.source_timestamp_ns == time - 1);
    left["hasPose"] = right["hasPose"] = true;
    left["timeStampNs"] = right["timeStampNs"] = 10.0;
    assert(store.ingest(packet(time++), 3060));
    assert(store.snapshot().epoch == enterprise_epoch + 2 && store.snapshot().left.valid);
    assert(store.snapshot().left.source_timestamp_ns == 10);
}

int main() {
    testSwanControllerSamples();
    lite_xr::SnapshotStore store;
    json packet = {{"timeStampNs", 1}, {"Controller", {
        {"left", controller()}, {"right", controller()}}}};
    assert(store.ingest(packet, 100));
    auto first = store.snapshot();
    assert(first.left.valid && first.right.valid);
    assert(first.left.received_ns == 100 && first.left.primary);
    // Advancing head-only data cannot refresh either controller.
    assert(store.ingest({{"timeStampNs", 2}, {"Head", controller()}}, 200));
    assert(store.snapshot().left.received_ns == 100);
    assert(store.snapshot().head.received_ns == 200);
    // Duplicate source packet cannot create a new acquisition.
    assert(!store.ingest({{"timeStampNs", 2}, {"Controller", {{"left", controller()}}}}, 300));
    assert(store.snapshot().left.received_ns == 100);
    // Independent stale side source stamps also cannot refresh receipt time.
    assert(store.ingest({{"timeStampNs", 3}, {"Controller", {{"left", controller(1)}}}}, 400));
    assert(store.snapshot().left.received_ns == 100);
    // A regressing per-controller timestamp is also stale, even while global
    // time and the other side advance normally.
    store.ingest({{"timeStampNs", 4}, {"Controller", {
        {"left", controller(1)}, {"right", controller(4)}}}}, 450);
    auto regressed_side = controller(1);
    regressed_side["pose"] = "1,2,3,0,0,0,1";
    store.ingest({{"timeStampNs", 5}, {"Controller", {
        {"left", regressed_side}, {"right", controller(5)}}}}, 460);
    assert(store.snapshot().left.received_ns == 100);
    assert(store.snapshot().left.pose[0] == 0.2);
    assert(store.snapshot().right.received_ns == 460);
    auto invalid = controller();
    invalid["isTracked"] = false;
    store.ingest({{"timeStampNs", 6}, {"Controller", {{"left", invalid}}}}, 500);
    assert(!store.snapshot().left.valid && !store.snapshot().left.primary);
    assert(store.snapshot().left.trigger == 0);
    // Invalid quaternion/string parsing must not turn into an identity pose.
    for (const auto& pose : {"0,0,0,0,0,0,0", "0,0,0,0,0,0,1oops", "0,0,nan,0,0,0,1"}) {
        std::array<double, 7> values{};
        assert(!lite_xr::parsePose(json{{"pose", pose}}, values));
    }
    store.disconnect();
    assert(!store.snapshot().left.valid && !store.snapshot().right.valid);
    auto epoch = store.snapshot().epoch;
    store.ingest({{"timeStampNs", 5'000'000'000LL}}, 600);
    assert(!store.ingest({{"timeStampNs", 4'999'999'999LL}}, 700));
    assert(store.snapshot().epoch == epoch);
    store.ingest({{"timeStampNs", 1}}, 800);
    assert(store.snapshot().epoch == epoch + 1);
    // Every full snapshot is atomic even when callbacks race with getters.
    std::thread writer([&store] {
        for (int64_t sequence = 10; sequence < 10000; ++sequence) {
            store.ingest({{"timeStampNs", sequence}, {"Controller", {
                {"left", controller()}, {"right", controller()}}}}, sequence);
        }
    });
    for (int count = 0; count < 10000; ++count) {
        const auto state = store.snapshot();
        assert(state.left.source_timestamp_ns == state.right.source_timestamp_ns);
    }
    writer.join();
}
