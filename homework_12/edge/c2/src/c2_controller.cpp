#include "c2_controller.hpp"
#include "fc_link.hpp"     // MAVSDK обгортка, API описано у fc_link.hpp
#include "udp_socket.hpp"  // UDP прийом, API описано у udp_socket.hpp

#include <nlohmann/json.hpp>  // Розбiр JSON з точками маршруту вiд auto_stub

#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

static constexpr uint16_t STUB_PORT = 14560;

static const char* state_name(C2State s) {
    switch (s) {
        case C2State::DISARMED:
            return "DISARMED";
        case C2State::ARMED_HOLD:
            return "ARMED_HOLD";
        case C2State::ARMED_GUIDED:
            return "ARMED_GUIDED";
        case C2State::ARMED_MANUAL:
            return "ARMED_MANUAL";
    }
    return "DISARMED";
}

struct C2Controller::Impl {
    C2State state = C2State::DISARMED;

    // TODO: додати FcLink, UdpSocket, лог-файл та прапорцi стану.
    // FcLink потребує fc_port у конструкторi Impl.
    // UdpSocket має слухати STUB_PORT.
    FcLink fc;
    UdpSocket stub;
    std::ofstream log_file;
    bool healthy = false;
    bool hold_sent = false;

    explicit Impl(uint16_t fc_port)
        : fc(fc_port)
        , stub(STUB_PORT)
    {}

    void log(const std::string& msg) {
        std::cout << msg << std::endl;
        if (log_file.is_open()) {
            log_file << msg << std::endl;
            log_file.flush();
        }
    }

    void transition(C2State next) {
        // TODO: якщо next != state, записати "PREV -> NEW" у stdout i лог,
        // потiм оновити state. Якщо стан не змiнився, нiчого не писати.
        if (next == state)
            return;

        std::ostringstream line;
        line << "[C2] state: " << state_name(state) << " -> " << state_name(next);
        log(line.str());

        state = next;
        hold_sent = false;
    }
};

C2Controller::C2Controller(uint16_t fc_port)
    : impl_(std::make_unique<Impl>(fc_port))
{
    // TODO: передати fc_port в Impl та вiдкрити /var/log/c2/c2.log.
    impl_->log_file.open("/var/log/c2/c2.log");
}

C2Controller::~C2Controller() = default;

void C2Controller::tick() {
    // TODO: healthcheck, оновлення C2State, читання точки маршруту,
    // передавання або блокування команди згiдно з поточним станом.
    if (impl_->fc.is_connected() && !impl_->healthy) {
        std::ofstream("/tmp/c2_healthy").close();
        impl_->healthy = true;
    }

    C2State next = C2State::DISARMED;
    if (impl_->fc.is_armed()) {
        FcLink::FlightMode mode = impl_->fc.flight_mode();
        if (mode == FcLink::FlightMode::Guided) {
            next = C2State::ARMED_GUIDED;
        } else if (mode == FcLink::FlightMode::Hold) {
            next = C2State::ARMED_HOLD;
        } else if (mode == FcLink::FlightMode::Manual) {
            next = C2State::ARMED_MANUAL;
        } else {
            next = impl_->state;
        }
    }

    impl_->transition(next);

    if (impl_->state == C2State::ARMED_HOLD && !impl_->hold_sent) {
        impl_->fc.hold();
        impl_->hold_sent = true;
    }

    char buf[1024];
    ssize_t n = impl_->stub.recv(buf, sizeof(buf) - 1);
    if (n <= 0)
        return;

    buf[n] = '\0';

    nlohmann::json j;
    try {
        j = nlohmann::json::parse(buf);
    } catch (const nlohmann::json::exception&) {
        return;
    }

    if (!j.contains("north_m") || !j.contains("east_m"))
        return;

    float north = j["north_m"].get<float>();
    float east = j["east_m"].get<float>();

    if (impl_->state == C2State::ARMED_GUIDED) {
        impl_->fc.go_to_ned(north, east);
        std::ostringstream line;
        line << "[C2] fwd: north=" << north << " east=" << east;
        impl_->log(line.str());
    } else {
        std::ostringstream line;
        line << "[C2] blocked: waypoint in " << state_name(impl_->state);
        impl_->log(line.str());
    }
}

C2State C2Controller::current_state() const {
    return impl_->state;
}
