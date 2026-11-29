#include "../can/CosimProtocol.h"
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
    bool precise = false;

    void reply(const std::string& response);
    void receiveStep();
    void submitFrame(const ScheduledFrame& frame);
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

void CosimBridge::submitFrame(const ScheduledFrame& scheduled) {
    auto* event = frameEvent("cosimTx", "tx_request", scheduled.frame);
    event->setEcu(scheduled.ecu.c_str());
    const auto uid =
        scheduled.uid.empty() ? scheduled.ecu + ':' + std::to_string(sequence++) : scheduled.uid;
    event->setFrameUid(uid.c_str());
    sendDelayed(event, SimTime(scheduled.releaseNs, SIMTIME_NS) - simTime(), "tx");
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

    StepRequest request;
    try {
        request = parseStep(std::string(buffer, length), simTime().inUnit(SIMTIME_NS));
    } catch (const std::invalid_argument& error) {
        throw cRuntimeError("Invalid step: %s", error.what());
    }
    precise = request.precise;
    for (const auto& frame : request.frames)
        submitFrame(frame);
    scheduleAt(SimTime(request.targetNs, SIMTIME_NS), barrier);
}

void CosimBridge::recordDelivery(CanEvent* message) {
    std::unique_ptr<CanEvent> event(message);
    if (std::string(event->getEventType()) != "rx_delivery")
        throw cRuntimeError("Expected delivery");

    const auto hex = payloadHex(eventFrame(*event));
    if (precise) {
        auto token = [](const char* value) { return value[0] ? value : "-"; };
        deliveries << "RX " << event->getAcceptedTimeNs() << ' ' << event->getReleaseTimeNs() << ' '
                   << event->getCanId() << ' ' << (hex.empty() ? "-" : hex) << ' '
                   << token(event->getSourceEcu()) << ' ' << token(event->getEcu()) << ' '
                   << token(event->getFrameUid()) << ' ' << event->getAttempt() << '\n';
    } else {
        deliveries << event->getCanId() << ' ' << hex << '\n';
    }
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
        const auto header =
            precise ? "OK2 " + std::to_string(simTime().inUnit(SIMTIME_NS)) + '\n' : "OK\n";
        reply(header + deliveries.str());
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
