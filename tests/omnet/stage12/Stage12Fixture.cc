// Built beside the production apps by tools/check_can_stages12.py.
#include "CanEvent_m.h"
#include "../can/CanBus.h"
#include "../can/CanController.h"
#include "../can/CanErrorRecovery.h"
#include "../can/CanNode.h"
#include "../can/PassiveWireDecoder.h"
#include "../can/WireObserver.h"
#include <omnetpp.h>
#include <string>

using namespace omnetpp;
using namespace canlab;

namespace {
void require(bool value, const char* message) {
    if (!value)
        throw cRuntimeError("Stage 1-2 core check: %s", message);
}

void checkHeaderObservers(const std::vector<bool>& samples) {
    PassiveWireDecoder decoder;
    WireObserver header;
    bool sawData = false;
    for (bool sample : samples) {
        const auto observed = decoder.sample(sample);
        require(observed.valid, "passive decoder accepts reference frame");
        if (!observed.stuffed && std::string(observed.field) == "Data" && observed.logicalIndex == 19) {
            require(header.nextDataBitIs(0x123, 19), "header observer accepts either r0 value");
            sawData = true;
        }
        header.sample(sample);
    }
    require(sawData && decoder.hasIdentifier() && decoder.identifier() == 0x123,
            "passive reference identifier and data boundary");
}

void checkReceiveVector(const char* bits, DecodeStatus expected) {
    std::vector<bool> samples;
    for (char bit : std::string(bits))
        samples.push_back(bit == '1'); // trace convention: 1 is dominant
    const auto decoded = CanCodec::decodeBusBits(samples);
    require(decoded.status == expected, "batch decoder reference vector");
    if (expected == DecodeStatus::Valid)
        checkHeaderObservers(samples);

    CanReceiver receiver;
    unsigned accepted = 0, errors = 0;
    for (size_t i = 0; i < samples.size(); ++i) {
        const auto result = receiver.sample(samples[i], i * 2000);
        if (result.event == ReceiveEvent::FrameComplete) {
            ++accepted;
            require(result.frame.id == 0x123 && result.frame.dlc == 1 && result.frame.data[0] == 0x55,
                    "reference payload decoded correctly");
        }
        if (result.event == ReceiveEvent::ErrorDetected) {
            ++errors;
            require(result.status == expected, "incremental decoder reference error");
        }
    }
    if (expected == DecodeStatus::Valid)
        require(accepted == 1 && errors == 0 && receiver.ackEligible(), "reference frame accepted once");
    else
        require(accepted == 0 && errors == 1 && !receiver.ackEligible(), "invalid reference frame rejects ACK");
}

void checkReservedBitAndAck() {
    // Fixed vectors: ID 0x123, DLC 1, payload 0x55. Independently computed
    // polynomial division gives CRC 0x2363 for r0=0 and 0x1504 for r0=1.
    checkReceiveVector("11101101110011111010101010101011100100111000100000000000", DecodeStatus::Valid);
    checkReceiveVector("11101101110011011101010101011010101111100110100000000000", DecodeStatus::Valid);
    // Recessive r0 with the old dominant-r0 CRC must fail CRC, not form.
    checkReceiveVector("1110110111001101110101010101011100100111000100000000000", DecodeStatus::CRCError);

    CanController controller;
    const Bit ack{false, Field::ACK, 0, false};
    require(controller.observeTransmitBit(ack, false) == TxObservation::AckError,
            "recessive local ACK sample is an ACK error");
    require(controller.observeTransmitBit(ack, true) == TxObservation::Match,
            "dominant local ACK sample acknowledges transmission");

    CanFrame frame{};
    frame.id = 0x123;
    frame.dlc = 1;
    frame.data[0] = 0x55;
    const auto wire = CanCodec::serialize(frame);
    require(!wire.unstuffed_crc_input[14] && wire.crc == 0x2363,
            "normal serializer retains dominant r0 and reference CRC");
    require(wire.bits[17].stuffed && !wire.bits[17].dominant,
            "fixture targets a real recessive stuff bit");
    std::vector<bool> noAck;
    for (const auto& bit : wire.bits)
        noAck.push_back(bit.dominant); // the transmitter releases the ACK slot
    require(CanCodec::decodeBusBits(noAck).status == DecodeStatus::AckError,
            "offline decoder requires dominant ACK by default");
    require(CanCodec::decodeBusBits(noAck, true, true, AckCheck::Skip).status == DecodeStatus::Valid,
            "format-only guard must leave the local ACK decision to the transmitter");
}

void checkNodeOwnership() {
    CanFrame frame{};
    frame.id = 0x123;
    frame.dlc = 1;
    frame.data[0] = 0x55;
    CanNode first, second;
    for (auto* node : {&first, &second}) {
        node->beginFrame();
        node->startTransmit(frame);
    }

    first.sample(first.transmitBit().dominant, 0);
    require(first.transmitCursor() == 1 && second.transmitCursor() == 0,
            "sampling one node does not advance another transmitter");
    second.sample(second.transmitBit().dominant, 0);
    second.loseArbitration();
    require(second.activity() == NodeActivity::Receiving && second.controller().tec() == 0,
            "arbitration loss switches to reception without counter penalty");

    first.overrideNextSample(!first.transmitBit().dominant);
    require(first.sample(first.transmitBit().dominant, 2000).transmitted == TxObservation::BitError,
            "transmitter interprets its own one-shot sample override");
    require(first.canOverrideSample(), "local override consumed by exactly one sample");
    first.beginError(ErrorKind::Bit, true);
    require(first.recovering() && first.drivesErrorFlag() && first.controller().tec() == 8 &&
            second.transmitCursor() == 1 && second.controller().tec() == 0,
            "one node's error changes only its activity and counters");
    for (unsigned bit = 0; bit < 17; ++bit) {
        const auto sampled = first.sample(bit < 6, bit * 2000);
        const auto recovered = first.commitRecovery(sampled);
        require(recovered.complete == (bit == 16), "node owns its recovery progress");
    }
    require(first.activity() == NodeActivity::Detached && !first.canAcknowledge(),
            "recovered node waits for the next frame");
    const auto cursor = first.transmitCursor();
    first.sample(true, 4000);
    require(first.transmitCursor() == cursor, "detached node does not resume its failed stream");
    first.beginFrame();
    require(first.activity() == NodeActivity::Receiving, "new frame admits a recovered node");
    first.endFrame();
    require(first.activity() == NodeActivity::Idle, "completed frame returns an unaffected node to idle");

    // The arbitration loser must retain its already sampled SOF and decode
    // the winning frame without restarting its receive parser.
    const auto wire = CanCodec::serialize(frame);
    unsigned accepted = 0;
    for (std::size_t bit = 1; bit < wire.bits.size(); ++bit) {
        const bool dominant = wire.bits[bit].dominant || wire.bits[bit].field == Field::ACK;
        const auto sample = second.sample(dominant, bit * 2000).received;
        require(sample.event != ReceiveEvent::ErrorDetected, "arbitration loser preserves receive progress");
        accepted += sample.event == ReceiveEvent::FrameComplete;
    }
    require(accepted == 1 && second.transmitCursor() == 1, "receiver does not advance its old TX cursor");

    CanNode busOff(256);
    busOff.beginFrame();
    require(busOff.activity() == NodeActivity::Idle && !busOff.canAcknowledge() &&
            !busOff.canOverrideSample() && !busOff.drivesErrorFlag(), "bus-off node remains isolated");
}

void checkSharedNodeCycle() {
    CanFrame frame{};
    frame.id = 0x123;
    frame.dlc = 1;
    frame.data[0] = 0x55;
    CanNode transmitter(1), receiver;
    transmitter.beginFrame();
    receiver.beginFrame();
    transmitter.startTransmit(frame);
    unsigned transmitCompletions = 0, receiveCompletions = 0;

    while (transmitter.hasTransmitBit()) {
        const bool ackSlot = transmitter.transmitBit().field == Field::ACK;
        require(receiver.drivesDominant() == ackSlot, "receiver drives only its own ACK slot");
        require(!receiver.drivesDominant(false), "disabled ACK leaves receiver recessive");
        require(transmitter.reservesBus(), "transmitter holds bus through its intermission");

        const bool dominant = transmitter.drivesDominant() || receiver.drivesDominant();
        const auto time = static_cast<std::int64_t>(transmitter.transmitCursor() * 2000);
        const auto sent = transmitter.sample(dominant, time);
        const auto received = receiver.sample(dominant, time);
        require(sent.transmitted == TxObservation::Match, "shared drives produce valid local TX samples");
        if (sent.transmitComplete) {
            require(!transmitter.transmitSucceeded() && transmitter.controller().tec() == 1,
                    "sampling completion does not commit success or counters");
            ++transmitCompletions;
        }
        receiveCompletions += received.received.event == ReceiveEvent::FrameComplete;
        transmitter.commitTransmit(sent);
    }
    require(transmitCompletions == 1 && receiveCompletions == 1 &&
            transmitter.transmitSucceeded() && transmitter.controller().tec() == 0,
            "each node reports one local completion");
    require(!transmitter.reservesBus() && !receiver.reservesBus(),
            "completed participants release the bus");

    CanNode passiveReceiver(0, 128), activeReceiver;
    for (auto* node : {&passiveReceiver, &activeReceiver}) {
        node->beginFrame();
        node->beginError(ErrorKind::Stuff, false);
    }
    require(!passiveReceiver.drivesDominant() && !passiveReceiver.reservesBus(),
            "passive receiver recovery permits unaffected traffic");
    require(activeReceiver.drivesDominant() && activeReceiver.reservesBus(),
            "active recovery drives and reserves the bus");
    for (unsigned bit = 0; bit < 17; ++bit) {
        const auto sample = activeReceiver.sample(bit < 6, bit * 2000);
        require(activeReceiver.recovering() && activeReceiver.reservesBus(),
                "recovery activity remains until outcomes are committed");
        activeReceiver.commitRecovery(sample);
    }
    require(!activeReceiver.reservesBus(), "committed recovery releases the reservation");
}

void checkRecoveryRules() {
    CanErrorRecovery active;
    active.start(true);
    for (int i = 0; i < 6; ++i) {
        require(active.drivesDominant(), "active flag must drive six dominant bits");
        require(!active.sample(true).complete, "flag cannot complete recovery");
    }
    require(!active.drivesDominant(), "release bus after flag");
    require(active.sample(true).dominantAfterFlag, "first dominant after flag must be reported");
    require(!active.sample(true).dominantAfterFlag, "report first-after-flag context once");
    for (int i = 0; i < 10; ++i)
        require(!active.sample(false).complete, "delimiter and intermission need eleven bits");
    require(active.sample(false).complete && !active.active(), "recovery on eleventh recessive bit");

    CanErrorRecovery passive;
    passive.start(false);
    for (int i = 0; i < 3; ++i)
        passive.sample(false);
    for (int i = 0; i < 6; ++i) {
        require(!passive.drivesDominant(), "passive flag never drives dominant");
        require(passive.sample(true).dominantDuringPassiveFlag, "observe passive flag overwrite");
    }
    for (int i = 0; i < 10; ++i)
        require(!passive.sample(false).complete, "passive delimiter/intermission");
    require(passive.sample(false).complete, "passive recovery must complete");

    for (int invalidCase = 0; invalidCase < 3; ++invalidCase) {
        CanErrorRecovery invalid;
        invalid.start(true);
        bool rejected = false;
        try {
            for (int i = 0; i < 6; ++i) invalid.sample(true);
            if (invalidCase == 0) {
                invalid.sample(false);
                invalid.sample(true); // dominant inside delimiter
            } else if (invalidCase == 1) {
                for (int i = 0; i < 8; ++i) invalid.sample(false);
                invalid.sample(true); // dominant during intermission
            } else {
                for (int i = 0; i < 8; ++i) invalid.sample(true); // extended overlap
            }
        } catch (const std::runtime_error&) {
            rejected = true;
        }
        require(rejected, "undeclared recovery sequences must fail explicitly");
    }
    CanController tx(128, 0);
    tx.transmitError(ErrorKind::Ack);
    require(tx.tec() == 128, "isolated passive ACK exception");
    tx.transmitError(ErrorKind::Ack, TransmitErrorContext{true, false});
    require(tx.tec() == 136, "dominant passive flag context cancels ACK exception");
    CanController busOff(256, 0);
    require(!busOff.mayTransmit() && !busOff.mayAcknowledge() && !busOff.emitsActiveErrorFlag(),
            "bus-off participation guards");
    require(CanBus::resolve({Drive{1, false}, Drive{2, true}}).dominant &&
            CanBus::resolve({Drive{2, true}, Drive{1, false}}).dominant, "drive order independence");

    // Corrupt a CRC bit without introducing an earlier stuffing error. CRC
    // mismatch must suppress ACK and report at the ACK delimiter, not earlier.
    CanFrame frame{};
    frame.id = 0x123;
    frame.dlc = 1;
    frame.data[0] = 0x55;
    const auto wire = CanCodec::serialize(frame);
    bool crcCase = false;
    for (size_t flip = wire.crc_start; flip < wire.crc_end && !crcCase; ++flip) {
        CanReceiver rx;
        bool acknowledged = false;
        for (size_t i = 0; i < wire.bits.size(); ++i) {
            const auto received = rx.sample(wire.bits[i].dominant != (i == flip), i * 2000);
            if (wire.bits[i].field == Field::ACK)
                acknowledged = rx.ackEligible();
            if (received.event != ReceiveEvent::ErrorDetected)
                continue;
            if (received.status == DecodeStatus::CRCError) {
                require(!acknowledged && wire.bits[i].field == Field::ACK_Delimiter,
                        "CRC error timing and ACK suppression");
                crcCase = true;
            }
            break;
        }
    }
    require(crcCase, "CRC mismatch case exercised");
}
} // namespace

class Stage12Fixture : public cSimpleModule {
    cMessage* timer = nullptr;
protected:
    void initialize() override {
        checkReservedBitAndAck();
        checkNodeOwnership();
        checkSharedNodeCycle();
        checkRecoveryRules();
        if (par("enabled").boolValue()) {
            timer = new cMessage("localSampleFault");
            scheduleAt(SimTime(par("faultAt").doubleValue()), timer);
        }
    }
    void handleMessage(cMessage* message) override {
        auto* fault = new CanEvent("localSampleFault");
        fault->setEventType("sample_override");
        fault->setEcu(par("ecu").stringValue());
        fault->setDominant(par("dominant").boolValue());
        send(fault, "sample");
        delete message;
        timer = nullptr;
    }
    void finish() override {
        if (timer) cancelAndDelete(timer);
    }
};
Define_Module(Stage12Fixture);
