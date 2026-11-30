#pragma once

#include "CanController.h"
#include "CanErrorRecovery.h"
#include "ControllerPolicy.h"

namespace canlab {

// Protocol activity is independent of fault confinement (active/passive/off).
// Completed intermission returns to Idle; a later dominant sample starts SOF.
// Detached represents a faulted interface, with bus-off participation blocked.
enum class NodeActivity { Idle, Receiving, Transmitting, Recovering, Detached };

inline const char* nodeActivityName(NodeActivity activity) {
    switch (activity) {
    case NodeActivity::Idle:
        return "idle";
    case NodeActivity::Receiving:
        return "receiving";
    case NodeActivity::Transmitting:
        return "transmitting";
    case NodeActivity::Recovering:
        return "recovering";
    case NodeActivity::Detached:
        return "detached";
    }
    return "unknown";
}

struct NodeObservation {
    ReceiveSampleResult received;
    TxObservation transmitted = TxObservation::Match;
    RecoveryObservation recovery;
    bool recovering = false;
    std::int64_t timeNs = 0;
    bool observedDominant = false;
    bool intendedDominant = false;
    NodeActivity activity = NodeActivity::Idle;
    bool transmitComplete = false;
    std::size_t transmitBitIndex = 0;
    Field transmitField = Field::SOF;
};

struct NodeRecoveryObservation {
    bool complete = false;
    bool ackCounterChanged = false;
    bool receiveCounterChanged = false;
    RecoveryEvent event = RecoveryEvent::None;
    bool flagStarted = false;
    bool busOff = false;
    unsigned tecBefore = 0;
    unsigned recBefore = 0;
    unsigned suspendBits = 0;
};

// One digital CAN controller, without OMNeT++, queues, application metadata or
// simulation-time scheduling. Collect every drive before sampling any node.
// Sampling advances local protocol progress; counter and activity updates are
// committed after every participant has sampled.
class CanNode {
public:
    CanNode() = default;
    explicit CanNode(unsigned tec, unsigned rec = 0) : controller_(tec, rec) {}

    CanController& controller() { return controller_; }
    const CanController& controller() const { return controller_; }
    const ControllerPolicy& policy() const { return policy_; }
    void setPolicy(ControllerPolicy policy) { policy_ = policy; }
    // Caller admits manual reinitialization only on a quiescent bus.
    bool resetBusOff();

    NodeActivity activity() const { return activity_; }
    bool transmitting() const { return activity_ == NodeActivity::Transmitting; }
    bool recovering() const { return activity_ == NodeActivity::Recovering; }
    bool hasError() const { return recovering() || activity_ == NodeActivity::Detached; }
    bool drivesDominant(bool ackEnabled = true) const;
    bool reservesBus() const;
    bool transmitSucceeded() const { return transmitSucceeded_; }
    bool drivesErrorFlag() const { return recovering() && recovery_.drivesDominant(); }

    bool canAcknowledge() const;
    bool canOverrideSample() const;

    // Queued transmitters begin on an admitted SOF. Idle receivers also
    // recognize SOF directly from their own sampled bus value.
    void beginFrame();
    void startTransmit(const CanFrame& frame);
    void loseArbitration();
    void endFrame();

    bool hasTransmitBit() const {
        return transmitting() && transmitCursor_ < transmitWire_.bits.size();
    }
    const Bit& transmitBit() const;
    std::size_t transmitCursor() const { return transmitCursor_; }
    std::size_t transmitLength() const { return transmitWire_.bits.size(); }

    // Sample once, then commit outcomes after every participant has sampled.
    NodeObservation sample(bool dominant, std::int64_t timeNs, bool ackEnabled = true);
    void overrideNextSample(bool dominant);

    void commitTransmit(const NodeObservation& sample);
    void commitReceive(const NodeObservation& sample);
    bool beginError(ErrorKind kind, bool transmitter, TransmitErrorContext context = {});
    void beginOverload();
    NodeRecoveryObservation commitRecovery(const NodeObservation& sample);

private:
    ControllerPolicy policy_;
    CanController controller_;
    CanReceiver receiver_;
    CanErrorRecovery recovery_;

    WireFrame transmitWire_;
    std::size_t transmitCursor_ = 0;

    NodeActivity activity_ = NodeActivity::Idle;
    bool transmitSucceeded_ = false;
    bool recoveryReservesBus_ = false;
    bool failedAsTransmitter_ = false;
    bool deferredAck_ = false;

    bool hasSampleOverride_ = false;
    bool sampleOverride_ = false;
};

} // namespace canlab
