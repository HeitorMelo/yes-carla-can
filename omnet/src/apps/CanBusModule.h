#ifndef CANLAB_CANBUSMODULE_H
#define CANLAB_CANBUSMODULE_H

#include "../can/CanBus.h"
#include "../can/CanNode.h"
#include "../can/DigitalInput.h"
#include <deque>
#include <fstream>
#include <omnetpp.h>
#include <unordered_map>
#include <vector>

namespace canlab {

class CanEvent;

// OMNeT++ coordinator for a shared digital bus and its simulated ECUs.
// CanBus resolves a wire sample; each ECU's CanController and CanReceiver
// retain that ECU's protocol state. This module schedules and connects them.
class CanBusModule : public omnetpp::cSimpleModule {
private:
    // A frame keeps its identity across transmission attempts.
    struct PendingFrame {
        CanFrame frame;
        std::string ecu;
        std::string uid;
        std::string sourceEcu;
        unsigned attempt = 0;
        std::int64_t releaseTimeNs = -1;
    };

    struct ReceiverError {
        std::string ecu;
        DecodeStatus status = DecodeStatus::NeedMore;
        size_t bit = 0;
    };

    using NodeSamples = std::unordered_map<std::string, NodeObservation>;

    // Protocol state is reusable; only adapter metadata and absolute timing
    // depend on OMNeT++ here.
    struct Node {
        CanNode can;
        PendingFrame recoveryFrame;
        PendingFrame receiveContext;
        omnetpp::simtime_t eligibleAt = SIMTIME_ZERO;
        bool resetRequested = false;
    };

    enum SelfKind { StartBus = 1, BeginBit = 2, ResolveBit = 3 };

    // Participation is independent of the applications connected to rxOut.
    std::unordered_map<std::string, Node> nodes;
    std::vector<std::string> nodeNames;
    std::vector<std::string> receiverNames;

    // Pending frames and nodes currently participating in a bus attempt.
    std::deque<PendingFrame> queue;
    std::vector<PendingFrame> contenders;
    PendingFrame active{};
    std::vector<bool> sampledBusBits;

    // Shared-bus timing and the current attempt's state.
    omnetpp::simtime_t bitStartTime;
    omnetpp::simtime_t idleSince = SIMTIME_ZERO;
    bool clockPaused = true;
    bool hasPendingControllerResets = false;
    bool monitorWireSamples = false;
    DigitalInput digital;
    void acceptDigital(CanEvent* input);
    void pauseClock();
    void observeSample(bool dominant, const NodeSamples& samples);
    bool attackDominant = false;
    bool attackNextBit = false;
    bool busy = false;
    bool failed = false;
    size_t attemptBitIndex = 0;
    size_t maxQueueDepth = 0;
    omnetpp::simtime_t bitDuration;
    omnetpp::cMessage* event = nullptr;
    std::ofstream trace;

    // Node state and reception (CanBusNodes.cc).
    CanController& controller(const std::string& ecu);
    NodeSamples sampleNodes(bool dominant);
    PendingFrame currentSource() const;
    void updateReceiveContexts();
    std::vector<ReceiverError> receiverErrors(const NodeSamples& samples) const;
    void commitReceivers(const NodeSamples& samples);
    bool hasRecovery() const;
    void commitRecoveries(const NodeSamples& samples);
    void commitTransmissions(const NodeSamples& samples);
    bool busReserved() const;
    void sendDelivery(int gateIndex, const PendingFrame& accepted);

    // Error signaling, recovery and retry (CanBusErrors.cc).
    void commitErrors(const NodeSamples& samples, const std::vector<ReceiverError>& errors);
    void commitArbitration(const NodeSamples& samples);
    void blockBusOff(const std::string& ecu, int index, const char* field, unsigned beforeTec,
                     unsigned beforeRec);
    void beginNodeError(const std::string& ecu, ErrorKind kind, bool transmitter,
                        const char* reason, int index, const char* field,
                        TransmitErrorContext context = {});

    // Queue admission and attempt selection (CanBusQueue.cc).
    void requeueHead(const PendingFrame& frame);
    void acceptRequest(CanEvent* request);
    void beginAttempt();

    // Configuration (CanBusConfig.cc) and runtime dispatch (CanBusModule.cc).
    void beginBit();
    void scheduleSample();
    void resolveBit();
    void finishAttempt();
    void scheduleBusStart(omnetpp::simtime_t when);
    void handleSampleOverride(CanEvent* fault);
    void handleExternalInput(CanEvent* input);

    // Per-controller configuration and explicit reset admission (CanBusPolicies.cc).
    void configurePolicies();
    void handleControllerRequest(CanEvent* request);
    void applyControllerResets();

    // Read-only outputs (CanBusTrace.cc).
    void writeTrace(const char* eventName, const char* reason, int bit = -1, const char* field = "",
                    unsigned tecBefore = 0, unsigned recBefore = 0,
                    const PendingFrame* frame = nullptr);
    void sendWireObservation(const char* type, bool dominant = false,
                             omnetpp::simtime_t duration = SIMTIME_ZERO);

protected:
    void initialize() override;
    void handleMessage(omnetpp::cMessage* message) override;
    void finish() override;
};

} // namespace canlab

#endif
