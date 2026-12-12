// Private on-board ABI. Each seqpacket contains exactly one record. Both peers run on the same Linux host.
#pragma once
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace arm_bridge {
constexpr size_t state_size = 86, effort_size = 38, contact_size = 52;
constexpr size_t load_state_size = 78;
constexpr uint8_t host_load_phase = 0x80, host_load_action = 13, host_load_state = 0x2e;
constexpr uint64_t host_load_ttl_us = 35000;
constexpr uint8_t phase(uint8_t wire_phase) { return wire_phase & ~host_load_phase; }
inline uint64_t now_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
template <class T> T load(const uint8_t *p) {
    T v;
    std::memcpy(&v, p, sizeof v);
    return v;
}
template <class T> void store(uint8_t *p, T v) { std::memcpy(p, &v, sizeof v); }
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "BoardLink is little endian");
// Abstract sockets have no stale filesystem entry after a crash. The listener also checks SO_PEERCRED.
inline sockaddr_un endpoint(unsigned port, socklen_t &len) {
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    const auto name = "arm.bridge.effort." + std::to_string(getuid()) + "." + std::to_string(port);
    std::memcpy(addr.sun_path + 1, name.data(), name.size());
    len = offsetof(sockaddr_un, sun_path) + 1 + name.size();
    return addr;
}
struct State {
    uint64_t received_us;
    std::array<uint8_t, state_size> body;
};
constexpr size_t state_record_size = sizeof(uint64_t) + state_size; // exclude native tail padding
static_assert(offsetof(State, body) == sizeof(uint64_t));
constexpr size_t load_state_record_size = state_record_size + load_state_size;
} // namespace arm_bridge
