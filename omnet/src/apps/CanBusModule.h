#ifndef CANLAB_CANBUSMODULE_H
#define CANLAB_CANBUSMODULE_H

#include "../can/CanBus.h"
#include "../can/CanController.h"
#include "../can/CanErrorRecovery.h"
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
        unsigned attempt = 0;
    };
    struct Contender {
        PendingFrame pending;
        WireFrame wire;
    };
    struct ReceiverError {
        std::string ecu;
        DecodeStatus status = DecodeStatus::NeedMore;
        size_t bit = 0;
    };
    struct NodeSample {
        std::string ecu;
        ReceiveSampleResult received;
    };
    // State belongs to one ECU, even though OMNeT++ schedules one bus module.
    struct Node {
        CanController controller;
        CanReceiver receiver;
        CanErrorRecovery recovery;
        PendingFrame recoveryFrame;
        omnetpp::simtime_t eligibleAt = SIMTIME_ZERO;
        bool errorDetected = false;
        bool errorAsTransmitter = false;
        bool deferredAck = false;
        bool hasSampleOverride = false;
        bool sampleOverride = false;

        bool canAcknowledge() const {
            return controller.mayAcknowledge() && !errorDetected &&
                   !recovery.active() && receiver.ackEligible();
        }
        ReceiveSampleResult sample(bool dominant, std::int64_t timeNs) {
            return receiver.sample(dominant, timeNs);
        }
        bool observedBit(bool dominant) const {
            return hasSampleOverride ? sampleOverride : dominant;
        }
    };
    enum SelfKind { StartBus = 1, BeginBit = 2, ResolveBit = 3, ErrorBit = 4, FinishError = 5,
                    IdleRecovery = 6 };

    // Participation is independent of the applications connected to rxOut.
    std::unordered_map<std::string, Node> nodes;
    std::vector<std::string> nodeNames;
    std::vector<std::string> receiverNames;

    // Pending frames and nodes currently participating in a bus attempt.
    std::deque<PendingFrame> queue;
    std::vector<Contender> contenders;
    PendingFrame active{};
    WireFrame wire{};
    std::vector<bool> sampledBusBits;

    // Shared-bus timing and the current attempt's state.
    size_t bitIndex = 0;
    omnetpp::simtime_t bitStartTime;
    bool attackDominant = false;
    bool attackNextBit = false;
    bool busy = false;
    bool failed = false;
    bool deliveredFrame = false;
    size_t errorWireIndex = 0;
    size_t maxQueueDepth = 0;
    omnetpp::simtime_t bitDuration;
    omnetpp::cMessage* event = nullptr;
    std::ofstream trace;

    // Node state and reception (CanBusNodes.cc).
    CanController& controller(const std::string& ecu);
    bool isTransmitter(const std::string& ecu) const;
    bool acknowledgementPresent() const;
    std::vector<NodeSample> sampleReceivers(bool dominant);
    void commitReceivers(const std::vector<NodeSample>& samples);
    bool hasRecovery() const;
    void sampleRecoveries(bool dominant);
    bool handlePassiveReceiverErrors(const std::vector<ReceiverError>& errors);
    void deliverFrame();
    void failAttempt(const char* reason, const std::vector<size_t>& errorTransmitters = {},
                     const char* errorField = "ErrorFlag",
                     const std::vector<ReceiverError>& receiverErrors = {});
    void sampleErrorBit();
    void beginNodeError(const std::string& ecu, ErrorKind kind, bool transmitter,
                        const char* reason, int index, const char* field);
    void sendDelivery(int gateIndex, const CanFrame& receivedFrame);

    // Queue admission and attempt selection (CanBusQueue.cc).
    void validateSameIdContenders() const;
    void requeueHead(const PendingFrame& frame);
    void acceptRequest(CanEvent* request);
    void beginAttempt();

    // Shared bit resolution and event dispatch (CanBusModule.cc).
    void beginBit();
    void resolveBit();
    void finishFrame();

    // Read-only outputs (CanBusTrace.cc).
    void writeTrace(const char* eventName, const char* reason, int bit = -1, const char* field = "",
                    unsigned tecBefore = 0, unsigned recBefore = 0, const PendingFrame* frame = nullptr);
    void sendWireObservation(const char* type, bool dominant = false);

  protected:
    void initialize() override;
    void handleMessage(omnetpp::cMessage* message) override;
    void finish() override;
};

} // namespace canlab

#endif
