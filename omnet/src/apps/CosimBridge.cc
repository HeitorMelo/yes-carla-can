#include "../can/CosimProtocol.h"
#include "CanMessages.h"
#include "ExternalCanNode.h"

#include <omnetpp.h>
#include <zmq.h>

#include <climits>
#include <memory>
#include <sstream>
#include <string>

using namespace omnetpp;

namespace canlab {

// Authoritative lockstep barrier. STEP/STEP2 retain the frame/delivery path;
// opt-in STEP3 adds timed node inputs and bounded observation results.
class CosimBridge : public cSimpleModule {
private:
    void* context = nullptr;
    void* socket = nullptr;
    cMessage* barrier = nullptr;
    std::ostringstream deliveries;
    unsigned long sequence = 0;
    bool precise = false;
    bool externalMode = false;
    ExternalCanNode* externalNode = nullptr;

    void reply(const std::string& response);
    void receiveStep();
    void submitFrame(const ScheduledFrame& frame);
    void submitNodeCommand(const NodeCommand& command);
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

void CosimBridge::submitNodeCommand(const NodeCommand& command) {
    auto* event = frameEvent("externalCommand", "tx_request", command.frame);
    if (command.action == "DRIVE")
        event->setEventType("digital_drive");
    else if (command.action == "LOCAL_SAMPLE")
        event->setEventType("sample_override");
    else if (command.action == "RESET")
        event->setEventType("controller_reset");
    event->setCommandUid(command.uid.c_str());
    event->setEcu(command.target.c_str());
    event->setDominant(command.dominant);
    event->setDurationBits(command.durationBits);
    event->setSchedulingPriority(-2); // Input admission precedes same-time sampling.
    sendDelayed(event, SimTime(command.timeNs, SIMTIME_NS) - simTime(), "externalCommand");
}

void CosimBridge::receiveStep() {
    // Malformed STEP3 batches can be corrected while the simulator stays paused.
    for (;;) {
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
            std::istringstream header(line);
            std::string verb;
            header >> verb;
            if (verb == "STEP3") {
                reply("ERR3 " + std::to_string(simTime().inUnit(SIMTIME_NS)) +
                      " invalid_request\n");
                continue;
            }
            throw cRuntimeError("Invalid step: %s", error.what());
        }
        if (request.external && !externalNode) {
            reply("ERR3 " + std::to_string(simTime().inUnit(SIMTIME_NS)) +
                  " external_node_disabled\n");
            continue;
        }
        precise = request.precise;
        externalMode = request.external;
        for (const auto& frame : request.frames)
            submitFrame(frame);
        for (const auto& command : request.commands)
            submitNodeCommand(command);
        scheduleAt(SimTime(request.targetNs, SIMTIME_NS), barrier);
        return;
    }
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
    auto* module = getParentModule()->getSubmodule("external");
    externalNode = dynamic_cast<ExternalCanNode*>(module);
    if (module && !externalNode)
        throw cRuntimeError("externalNodeType must use an ExternalCanNode C++ subclass");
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
        const auto header = precise ? std::string(externalMode ? "OK3 " : "OK2 ") +
                                          std::to_string(simTime().inUnit(SIMTIME_NS)) + '\n'
                                    : "OK\n";
        const auto nodeRecords = externalNode ? externalNode->drain() : std::string();
        reply(header + deliveries.str() + (externalMode ? nodeRecords : std::string()));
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
