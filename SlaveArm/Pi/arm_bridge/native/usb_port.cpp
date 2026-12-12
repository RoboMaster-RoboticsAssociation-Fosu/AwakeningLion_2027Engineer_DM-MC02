// Single physical USB writer. Cold CoRig transactions and web remote share the line with
// a grant-bound local effort peer. Display sockets never acquire or renew a motion grant.
#include "arm_bridge_ipc.hpp"
#include "board_link_protocol.h"
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <deque>
#include <fcntl.h>
#include <mutex>
#include <optional>
#include <poll.h>
#include <pybind11/pybind11.h>
#include <sys/ioctl.h>
#include <system_error>
#include <termios.h>
#include <thread>

namespace py = pybind11;
using namespace arm_bridge;
namespace {
void check(int result, const char *operation) {
    if (result < 0)
        throw std::system_error(errno, std::generic_category(), operation);
}
struct Fd {
    int n = -1;
    Fd() = default;
    Fd(const Fd &) = delete;
    ~Fd() { reset(); }
    void reset(int next = -1) {
        if (n >= 0)
            ::close(n);
        n = next;
    }
};
struct Out {
    std::array<uint8_t, BOARD_LINK_FRAME_MAX> bytes{};
    size_t length = 0, offset = 0;
    uint16_t seq = 0;
    bool effort = false;
};
struct Echo {
    uint16_t seq = 0;
    uint64_t at = 0;
};
class Port {
    Fd tty, cold, client, listener, peer;
    std::thread worker;
    std::atomic<bool> closing{false};
    std::atomic<uint32_t> next_id{0};
    // Supplemental receipts have their own namespace. Compact trajectory
    // points must retain consecutive IDs within a segment.
    uint32_t next_load_id = 0;
    const uint32_t session;
    uint16_t sequence = 0;
    std::array<Echo, 256> echo{};
    BoardLinkParser_t parser{};
    State state{};
    std::array<uint8_t, load_state_size> host_load{};
    bool load_mode() const { return state.body[12] & host_load_phase; }
    bool load_state_matches() const {
        return load_mode() && std::memcmp(host_load.data(), state.body.data(), 12) == 0;
    }
    uint32_t epoch = 0, claimed = 0, last_stamp = 0, last_request = 0;
    bool have_stamp = false, joined = false, position_peer = false, valid = false, pending_state = false;
    std::array<uint8_t, contact_size> effort{};
    size_t effort_len = 0;
    Out out;
    bool last_was_effort = false;
    std::array<uint8_t, BOARD_LINK_FRAME_MAX> slow{};
    size_t slow_len = 0;
    // Only the slow adapter reads acknowledgements; the ring is never searched by the USB thread.
    struct Origin {
        uint32_t id = 0, epoch = 0, source = 0, client = 0;
        uint64_t read_us = 0, write_us = 0;
    };
    std::array<Origin, 256> origins{};
    struct SourceTime { uint32_t epoch, stamp; uint64_t at; };
    std::array<SourceTime, 256> arrivals{};
    std::mutex mu;
    uint64_t last_board_us = 0;
    State grant{};
    uint32_t retired_cold_id = 0;
    bool stop_pending = false;
    void disconnect(bool stop_owner = true) {
        if (joined && stop_owner)
            stop_pending = true;
        if (joined)
            retired_cold_id = next_id.load();
        peer.reset();
        joined = position_peer = pending_state = false;
        if (stop_owner) slow_len = 0;
        effort_len = 0;
        if (out.effort && !out.offset)
            out = {};
    }
    void accept_peer() {
        Fd c;
        c.n = accept4(listener.n, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (c.n < 0)
            return;
        ucred cred{};
        socklen_t len = sizeof cred;
        if (peer.n >= 0 || getsockopt(c.n, SOL_SOCKET, SO_PEERCRED, &cred, &len) < 0 ||
            cred.uid != getuid())
            return;
        peer.n = c.n;
        c.n = -1;
    }
    void input_peer() {
        std::array<uint8_t, contact_size> body{};
        auto n = recv(peer.n, body.data(), body.size(), MSG_TRUNC | MSG_DONTWAIT);
        if (n < 0 && (errno == EAGAIN || errno == EINTR))
            return;
        if (n <= 0) {
            disconnect();
            return;
        }
        if (!joined) {
            // Only the opening-only PID adapter can reclaim a live selection. The
            // old peer has already been removed; ordinary effort still claims once.
            const bool position = n == 12 && load_mode() && load<uint32_t>(&body[8]) == 2;
            const auto current = phase(state.body[12]);
            const bool admissible = position
                ? fresh(load<uint32_t>(state.body.data()))
                : n == 8 && claimed != epoch && current == 1;
            if (!admissible || load<uint32_t>(body.data()) != session ||
                load<uint32_t>(&body[4]) != epoch || !epoch) {
                disconnect();
                return;
            }
            slow_len = 0;
            if (!out.offset)
                out = {};
            claimed = epoch;
            joined = true;
            position_peer = position;
            pending_state = !load_mode() || load_state_matches();
            last_request = 0;
            have_stamp = false;
            return;
        }
        const bool command = load_mode() ? (n == effort_size && body[8] == host_load_action) :
            ((n == effort_size || n == contact_size) && body[8] == 12);
        if (!command || body[9] || !valid ||
            load<uint32_t>(body.data()) != session || load<uint32_t>(&body[10]) != epoch ||
            !load<uint32_t>(&body[18]))
            return;
        if (position_peer && (load<uint32_t>(&body[18]) != 2 ||
            std::any_of(body.begin() + 22, body.begin() + 36, [](uint8_t v) { return v != 0; })))
            return;
        const auto jaw = load<uint16_t>(&body[36]);
        if (jaw > 10000 && jaw != 65535)
            return;
        const auto src = load<uint32_t>(&body[14]), req = load<uint32_t>(&body[4]);
        if (!req || (last_request && int32_t(req - last_request) <= 0) ||
            (have_stamp && int32_t(src - last_stamp) <= 0) || !fresh(src))
            return;
        effort = body;
        effort_len = size_t(n);
        last_stamp = src;
        last_request = req;
        have_stamp = true;
    }
    bool fresh(uint32_t src) const {
        const auto current_phase = phase(state.body[12]);
        return epoch && valid && (current_phase == 1 || current_phase == 2) &&
               uint64_t(uint32_t(load<uint32_t>(state.body.data()) - src)) * 1000 +
                       (now_us() - state.received_us) <= (load_mode() ? host_load_ttl_us : 150000U);
    }
    void from_board(const BoardLinkFrame_t &f) {
        auto now = now_us();
        const Echo sent = echo[f.sequence % echo.size()];
        const auto bound = sent.seq == f.sequence ? sent.at : 0;
        {
            std::lock_guard<std::mutex> lock(mu);
            last_board_us = now;
        }
        if (f.type == 0x29 && f.length == 88 && load<uint32_t>(f.payload + 4) == session &&
            (f.payload[20] != 1 && f.payload[20] != 2) && state.received_us &&
            int32_t(load<uint32_t>(f.payload) - load<uint32_t>(state.body.data())) >= 0) {
            valid = false;
            disconnect(false);
            epoch = 0;
            std::lock_guard<std::mutex> lock(mu);
            grant = {};
        }
        if (f.type == 0x2d && f.length == state_size && load<uint32_t>(f.payload + 4) == session && bound &&
            now - bound <= 200000) {
            const uint32_t next = load<uint32_t>(f.payload + 8);
            if (epoch == next && state.received_us &&
                int32_t(load<uint32_t>(f.payload) - load<uint32_t>(state.body.data())) <= 0)
                return;
            if (joined && (epoch != next || (phase(f.payload[12]) != 1 && phase(f.payload[12]) != 2))) {
                // EOF fences a terminal selection even when the consumer socket is full.
                disconnect(false);
            }
            epoch = next;
            const auto stamp = load<uint32_t>(f.payload);
            arrivals[stamp % arrivals.size()] = {epoch, stamp, now};
            state.received_us = now;
            std::memcpy(state.body.data(), f.payload, state_size);
            {
                std::lock_guard<std::mutex> lock(mu);
                grant = state;
            }
            valid = f.payload[13] == 255;
            if (!valid) {
                effort_len = 0;
                if (out.effort && !out.offset)
                    out = {};
            }
            pending_state = joined && !load_mode();
            // Cold diagnostics need mode transitions immediately and only a snapshot between them.
            if (observed_epoch == epoch && observed_phase == state.body[12] && now - observed_us < 20000)
                return;
            observed_epoch = epoch;
            observed_phase = state.body[12];
            observed_us = now;
        }
        if (f.type == host_load_state && f.length == load_state_size && load_mode() && bound &&
            std::memcmp(f.payload, state.body.data(), 12) == 0) {
            std::memcpy(host_load.data(), f.payload, host_load.size());
            // The physical receipt uses our global USB ID. The local producer
            // gets its own request ID back for anti-windup; cold observers keep the wire ID.
            const auto id = load<uint32_t>(f.payload + 12);
            const auto& origin = origins[id % origins.size()];
            const auto request = id && origin.id == id && origin.epoch == epoch ? origin.client : 0U;
            store(host_load.data() + 12, request);
            pending_state = joined;
        }
        // One complete CRC-checked record for the cold adapter, including original USB write time.
        // EAGAIN signals a visible history gap; backpressure never blocks the torque owner.
        std::array<uint8_t, 12 + BOARD_LINK_PAYLOAD_MAX> msg{};
        msg[0] = f.type;
        store(msg.data() + 1, f.sequence);
        store(msg.data() + 3, bound);
        msg[11] = cold_gap;
        std::memcpy(msg.data() + 12, f.payload, f.length);
        const size_t size = 12 + f.length;
        if (backlog.empty() && send(cold.n, msg.data(), size, MSG_NOSIGNAL | MSG_DONTWAIT) > 0) {
            cold_gap = false;
            return;
        }
        const bool event = f.type == 0x22 || f.type == 0x2c || f.type == 0x28 ||
                           (f.type == 0x29 && f.length == 88 && f.payload[20] == 3) ||
                           (f.type == 0x2d && f.length == state_size && f.payload[12] == 3);
        if (backlog.size() >= backlog_limit) {
            cold_gap = true;
            if (!event)
                return;
            auto drop =
                std::find_if(backlog.begin(), backlog.end(), [](const auto &r) { return !r.event; });
            if (drop == backlog.end())
                return; // Retain the earliest known causes.
            auto next = backlog.erase(drop);
            if (next != backlog.end())
                next->bytes[11] = 1;
        }
        msg[11] = cold_gap;
        backlog.push_back({msg, size, event});
        cold_gap = false;
    }
    // Recoverable cold backlog for complete CRC-checked records. A full recorder can
    // lose an interval, marked on its next record; fault and terminal records take priority.
    struct Record {
        std::array<uint8_t, 12 + BOARD_LINK_PAYLOAD_MAX> bytes{};
        size_t size;
        bool event;
    };
    std::deque<Record> backlog;
    bool cold_gap = false;
    static constexpr size_t backlog_limit = 1024;
    void flush_cold() {
        for (int i = 0; i < 16 && !backlog.empty(); ++i) {
            auto &r = backlog.front();
            auto n = send(cold.n, r.bytes.data(), r.size, MSG_DONTWAIT | MSG_NOSIGNAL);
            if (n < 0 && (errno == EAGAIN || errno == EINTR))
                break;
            check(n, "cold adapter send");
            backlog.pop_front();
        }
    }
    uint64_t observed_us = 0;
    uint32_t observed_epoch = 0;
    uint8_t observed_phase = 0xff;
    void read_usb() {
        uint8_t data[4096];
        auto n = read(tty.n, data, sizeof data);
        if (n < 0 && (errno == EAGAIN || errno == EINTR))
            return;
        check(n, "USB read");
        BoardLinkFrame_t frame;
        for (ssize_t i = 0; i < n; ++i)
            if (BoardLinkProtocol_PushByte(&parser, data[i], &frame))
                from_board(frame);
    }
    bool allowed_cold(const uint8_t *packet) const {
        // The same idle STOP keeps the USB session alive while ROS starts at the measured pose.
        if (packet[3] == 0x30) return true;
        if (load_mode()) {
            // The local ROS controller uses the original ordered reference protocol.
            if (packet[3] == 0x26 || packet[3] == 0x27) return true;
            return packet[3] == 0x20 && (packet[16] == 1 || packet[16] == 9 ||
                (packet[16] == 0 && packet[17] == 0x80));
        }
        return !have_stamp && packet[3] == 0x20 && packet[16] == 1;
    }
    void take_cold() {
        auto n = recv(cold.n, slow.data(), slow.size(), MSG_DONTWAIT | MSG_TRUNC);
        if (n < 0 && (errno == EAGAIN || errno == EINTR))
            return;
        if (n <= 0)
            throw std::runtime_error("adapter closed");
        if (n < 10 || size_t(n) > slow.size() || n != 10 + load<uint16_t>(slow.data() + 4))
            return;
        // Cold clients never submit impedance torque. Web RC remains independently scheduled.
        if (slow[3] == 0x20 && n >= 20 && (slow[16] == 12 || slow[16] == 11 || slow[16] == host_load_action))
            return;
        if (retired_cold_id && slow[3] != 0x30 && slow[3] != 0x20 &&
            (n < 18 || int32_t(load<uint32_t>(&slow[12]) - retired_cold_id) <= 0))
            return;
        if (retired_cold_id && slow[3] == 0x20 && n >= 20 && slow[16] != 1 &&
            int32_t(load<uint32_t>(&slow[12]) - retired_cold_id) <= 0)
            return;
        if (joined && !allowed_cold(slow.data()))
            return;
        slow_len = n;
    }
    void make_frame(uint8_t type, const uint8_t *body, size_t len, bool hot) {
        out.seq = ++sequence;
        out.length = BoardLinkProtocol_Encode(type, out.seq, body, len, out.bytes.data(), out.bytes.size());
        out.offset = 0;
        out.effort = hot;
    }
    void write_usb() {
        if (!out.length && stop_pending) {
            std::array<uint8_t,42> stop{};
            store(stop.data(),session);
            store(stop.data()+4,allocate());
            stop[8]=1;
            make_frame(0x20,stop.data(),stop.size(),false);
            stop_pending=false;
        }
        if (!out.length) {
            const bool cold_due = slow_len && (slow[3] == 0x30 || load_mode()) && last_was_effort;
            if (!cold_due && effort_len && joined && fresh(load<uint32_t>(effort.data() + 14))) {
                const auto req = load<uint32_t>(effort.data() + 4);
                uint32_t id;
                if (load_mode()) {
                    if (!++next_load_id) ++next_load_id;
                    id = next_load_id;
                } else {
                    id = allocate();
                }
                store(effort.data() + 4, id);
                {
                    std::lock_guard<std::mutex> lock(mu);
                    const auto stamp = load<uint32_t>(effort.data() + 14);
                    const auto arrival = arrivals[stamp % arrivals.size()];
                    const auto read_us = arrival.epoch == epoch && arrival.stamp == stamp ? arrival.at : 0;
                    origins[id % origins.size()] = {id, epoch, stamp, req, read_us, 0};
                }
                make_frame(0x20, effort.data(), effort_len, true);
            } else if (slow_len) {
                if (!joined || allowed_cold(slow.data()))
                    make_frame(slow[3], slow.data() + 8, slow_len - 10, false);
                slow_len = 0;
            }
            if (!cold_due)
                effort_len = 0;
        }
        if (!out.length)
            return;
        if (out.effort && !out.offset && (!joined || !fresh(load<uint32_t>(out.bytes.data() + 22)))) {
            out = {};
            return;
        }
        auto n = write(tty.n, out.bytes.data() + out.offset, out.length - out.offset);
        if (n < 0 && (errno == EAGAIN || errno == EINTR))
            return;
        check(n, "USB write");
        out.offset += n;
        if (out.offset == out.length) {
            const auto written = now_us();
            echo[out.seq % echo.size()] = {out.seq, written};
            if (out.effort) {
                const auto id = load<uint32_t>(out.bytes.data() + 12);
                std::lock_guard<std::mutex> lock(mu);
                origins[id % origins.size()].write_us = written;
            }
            last_was_effort = out.effort;
            out = {};
        }
    }
    void loop() {
        try {
            while (!closing.load()) {
                pollfd fds[] = {
                    {tty.n, short(POLLIN | ((out.length || slow_len || effort_len) ? POLLOUT : 0)), 0},
                    {cold.n, short((slow_len ? 0 : POLLIN) | (backlog.empty() ? 0 : POLLOUT)), 0},
                    {listener.n, POLLIN, 0},
                    {peer.n, short(POLLIN | (pending_state ? POLLOUT : 0)), 0}};
                int n = poll(fds, 4, -1);
                if (n < 0 && errno == EINTR)
                    continue;
                check(n, "bridge poll");
                if ((fds[0].revents | fds[1].revents) & (POLLERR | POLLHUP | POLLNVAL))
                    break;
                if (fds[0].revents & POLLIN)
                    read_usb();
                if (fds[2].revents & POLLIN)
                    accept_peer();
                if (peer.n >= 0 && fds[3].revents & (POLLERR | POLLHUP | POLLNVAL))
                    disconnect();
                if (peer.n >= 0 && fds[3].revents & POLLIN)
                    input_peer();
                if (fds[1].revents & POLLIN)
                    take_cold();
                if (joined && pending_state) {
                    iovec segments[] = {{&state, state_record_size}, {host_load.data(), host_load.size()}};
                    msghdr message{};
                    message.msg_iov = segments;
                    message.msg_iovlen = load_mode() ? 2 : 1;
                    auto sent = sendmsg(peer.n, &message, MSG_NOSIGNAL | MSG_DONTWAIT);
                    if (sent > 0)
                        pending_state = false;
                    else if (errno != EAGAIN && errno != EINTR)
                        disconnect();
                }
                write_usb();
                if (fds[1].revents & POLLOUT)
                    flush_cold();
            }
        } catch (const std::exception &e) {
            fprintf(stderr, "arm_bridge: %s\n", e.what());
        }
        disconnect();
        // On service shutdown finish any partial frame first; H7 owns the fallback lease.
        if(closing.load()){
            try{
                if(!out.offset)out={};
                slow_len=0;stop_pending=true;
                write_usb();
                if(stop_pending && !out.length)write_usb();
            }catch(const std::system_error&){/* The USB device may already be unplugged. */}
        }
        shutdown(cold.n, SHUT_RDWR);
    }

  public:
    Port(std::string path, unsigned port, uint32_t s) : session(s) {
        tty.n = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        check(tty.n, "open USB");
        check(ioctl(tty.n, TIOCEXCL), "exclusive USB");
        termios t{};
        check(tcgetattr(tty.n, &t), "USB termios");
        cfmakeraw(&t);
        t.c_cflag |= CREAD | CLOCAL;
        cfsetspeed(&t, B115200);
        check(tcsetattr(tty.n, TCSANOW, &t), "USB configure");
        check(tcflush(tty.n, TCIOFLUSH), "USB flush");
        int pair[2];
        check(socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, pair),
              "adapter socket");
        client.n = pair[0];
        cold.n = pair[1];
        listener.n = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        check(listener.n, "effort socket");
        socklen_t len;
        auto addr = endpoint(port, len);
        check(bind(listener.n, reinterpret_cast<sockaddr *>(&addr), len), "bind effort");
        check(listen(listener.n, 4), "listen effort");
        worker = std::thread(&Port::loop, this);
    }
    ~Port() { close_port(); }
    void close_port() {
        closing = true;
        shutdown(client.n, SHUT_RDWR);
        if (worker.joinable())
            worker.join();
        if (tty.n >= 0) {
            ioctl(tty.n, TIOCNXCL);
            tty.reset();
        }
        listener.reset();
    }
    int fileno() const { return client.n; }
    py::tuple selection() {
        std::lock_guard<std::mutex> lock(mu);
        return py::make_tuple(last_board_us, grant.received_us, load<uint32_t>(grant.body.data() + 8),
                              grant.body[12], grant.body[13]);
    }
    uint32_t allocate() {
        auto id = ++next_id;
        return id ? id : ++next_id;
    }
    py::object origin(uint32_t id) {
        std::lock_guard<std::mutex> lock(mu);
        auto a = origins[id % origins.size()];
        if (!id || a.id != id)
            return py::none();
        return py::make_tuple(a.epoch, a.source, a.client, a.read_us, a.write_us);
    }
};
} // namespace
PYBIND11_MODULE(arm_usb_port, m) {
    py::class_<Port>(m, "Port")
        .def(py::init<std::string, unsigned, uint32_t>())
        .def("selection", &Port::selection)
        .def("fileno", &Port::fileno)
        .def("allocate", &Port::allocate)
        .def("origin", &Port::origin)
        .def("close", &Port::close_port, py::call_guard<py::gil_scoped_release>());
}
