#include "../can/CanPayload.h"
#include "CanMessages.h"

#include <omnetpp.h>
#include <zmq.h>

#include <climits>
#include <memory>
#include <sstream>
#include <string>

using namespace omnetpp;

namespace canlab {

// STEP target_ns, followed by ECU/decimal-ID/hex-payload lines. Incoming frames
// are released now; the reply contains deliveries harvested through target_ns.
class CosimBridge : public cSimpleModule {
private:
    void* context = nullptr;
    void* socket = nullptr;
    cMessage* barrier = nullptr;
    std::ostringstream deliveries;
    unsigned long sequence = 0;

    void reply(const std::string& response);
    void receiveStep();
    void submitFrame(const std::string& line);
    void recordDelivery(CanEvent* event);

protected:
    void initialize() override;
    void handleMessage(cMessage* message) override;
    void finish() override;
};

Define_Module(CosimBridge);

void CosimBridge::reply(const std::string& response) {
    if (zmq_send(socket, response.data(), response.size(), 0) < 0)
        throw cRuntimeError("ZMQ send failed");
}

void CosimBridge::submitFrame(const std::string& line) {
    std::istringstream input(line);
    std::string ecu, hex;
    long id;

    if (!(input >> ecu >> id >> hex) || id < 0 || id > 0x7ff)
        throw cRuntimeError("Invalid frame");

    if (ecu != "Powertrain_ECU" && ecu != "Chassis_ECU" && ecu != "ADAS_ECU" && ecu != "Body_ECU")
        throw cRuntimeError("Invalid ECU");

    CanFrame frame;
    try {
        frame = parseHexFrame(id, hex);
    } catch (const std::invalid_argument& error) {
        throw cRuntimeError("Invalid frame: %s", error.what());
    }

    auto* event = frameEvent("cosimTx", "tx_request", frame);
    event->setEcu(ecu.c_str());
    const auto uid = ecu + ':' + std::to_string(sequence++);
    event->setFrameUid(uid.c_str());

    send(event, "tx");
}

void CosimBridge::receiveStep() {
    char buffer[65536];
    const int length = zmq_recv(socket, buffer, sizeof(buffer), 0);
    if (length < 0 || length >= static_cast<int>(sizeof(buffer)))
        throw cRuntimeError("ZMQ receive failed or request too large");

    std::istringstream input(std::string(buffer, length));
    std::string line;
    std::getline(input, line);

    if (line == "STOP") {
        reply("BYE");
        endSimulation();
        return;
    }

    std::istringstream header(line);
    std::string command;
    long long target;

    if (!(header >> command >> target) || command != "STEP" ||
        SimTime(target, SIMTIME_NS) <= simTime())
        throw cRuntimeError("Invalid step header");

    while (std::getline(input, line))
        if (!line.empty())
            submitFrame(line);

    scheduleAt(SimTime(target, SIMTIME_NS), barrier);
}

void CosimBridge::recordDelivery(CanEvent* message) {
    std::unique_ptr<CanEvent> event(message);
    if (std::string(event->getEventType()) != "rx_delivery")
        throw cRuntimeError("Expected delivery");

    deliveries << event->getCanId() << ' ' << payloadHex(eventFrame(*event)) << '\n';
}

void CosimBridge::initialize() {
    context = zmq_ctx_new();
    socket = zmq_socket(context, ZMQ_REP);

    const int linger = 0;
    zmq_setsockopt(socket, ZMQ_LINGER, &linger, sizeof(linger));
    if (zmq_bind(socket, par("endpoint").stringValue()))
        throw cRuntimeError("Cannot bind ZMQ endpoint");

    barrier = new cMessage("step");
    barrier->setSchedulingPriority(SHRT_MAX);
    scheduleAt(SIMTIME_ZERO, barrier);
}

void CosimBridge::handleMessage(cMessage* message) {
    if (message != barrier) {
        recordDelivery(check_and_cast<CanEvent*>(message));
        return;
    }

    if (simTime() != SIMTIME_ZERO) {
        reply("OK\n" + deliveries.str());
        deliveries.str("");
        deliveries.clear();
    }

    receiveStep();
}

void CosimBridge::finish() {
    cancelAndDelete(barrier);
    barrier = nullptr;

    if (socket)
        zmq_close(socket);
    if (context)
        zmq_ctx_term(context);
}

} // namespace canlab
