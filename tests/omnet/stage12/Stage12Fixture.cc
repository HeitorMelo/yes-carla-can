// Built beside the production apps by tools/check_can_stages12.py.
#include "../can/CanBus.h"
#include "../can/CanController.h"
#include "../can/CanErrorRecovery.h"
#include "../can/CanNode.h"
#include "../can/CosimProtocol.h"
#include "../can/DigitalInput.h"
#include "../can/PassiveWireDecoder.h"
#include "../can/WireObserver.h"
#include "CanEvent_m.h"
#include <algorithm>
#include <omnetpp.h>
#include <sstream>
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
        if (!observed.stuffed && std::string(observed.field) == "Data" &&
            observed.logicalIndex == 19) {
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
            require(result.frame.id == 0x123 && result.frame.dlc == 1 &&
                        result.frame.data[0] == 0x55,
                    "reference payload decoded correctly");
        }
        if (result.event == ReceiveEvent::ErrorDetected) {
            ++errors;
            require(result.status == expected, "incremental decoder reference error");
        }
    }
    if (expected == DecodeStatus::Valid)
        require(accepted == 1 && errors == 0 && receiver.ackEligible(),
                "reference frame accepted once");
    else
        require(accepted == 0 && errors == 1 && !receiver.ackEligible(),
                "invalid reference frame rejects ACK");
}

void checkReservedBitAndAck() {
    // Fixed vectors: ID 0x123, DLC 1, payload 0x55. Independently computed
    // polynomial division gives CRC 0x2363 for r0=0 and 0x1504 for r0=1.
    checkReceiveVector("11101101110011111010101010101011100100111000100000000000",
                       DecodeStatus::Valid);
    checkReceiveVector("11101101110011011101010101011010101111100110100000000000",
                       DecodeStatus::Valid);
    // Recessive r0 with the old dominant-r0 CRC must fail CRC, not form.
    checkReceiveVector("1110110111001101110101010101011100100111000100000000000",
                       DecodeStatus::CRCError);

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
    require(CanCodec::decodeBusBits(noAck, true, true, AckCheck::Skip).status ==
                DecodeStatus::Valid,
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

    CanNode pending;
    pending.overrideNextSample(false);
    pending.beginFrame();
    pending.startTransmit(frame);
    require(pending.sample(true, 0).transmitted == TxObservation::BitError,
            "an admitted next-sample override survives SOF initialization");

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
    require(first.activity() == NodeActivity::Idle && !first.canAcknowledge(),
            "completed intermission makes the node ready for the next SOF");
    const auto cursor = first.transmitCursor();
    first.sample(true, 4000);
    require(first.transmitCursor() == cursor, "detached node does not resume its failed stream");
    first.beginFrame();
    require(first.activity() == NodeActivity::Receiving, "new frame admits a recovered node");
    first.endFrame();
    require(first.activity() == NodeActivity::Idle,
            "completed frame returns an unaffected node to idle");

    // The arbitration loser must retain its already sampled SOF and decode
    // the winning frame without restarting its receive parser.
    const auto wire = CanCodec::serialize(frame);
    unsigned accepted = 0;
    for (std::size_t bit = 1; bit < wire.bits.size(); ++bit) {
        const bool dominant = wire.bits[bit].dominant || wire.bits[bit].field == Field::ACK;
        const auto sample = second.sample(dominant, bit * 2000).received;
        require(sample.event != ReceiveEvent::ErrorDetected,
                "arbitration loser preserves receive progress");
        accepted += sample.event == ReceiveEvent::FrameComplete;
    }
    require(accepted == 1 && second.transmitCursor() == 1,
            "receiver does not advance its old TX cursor");

    CanNode busOff(256);
    busOff.beginFrame();
    require(busOff.activity() == NodeActivity::Idle && !busOff.canAcknowledge() &&
                !busOff.canOverrideSample() && !busOff.drivesErrorFlag(),
            "bus-off node remains isolated");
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
        require(sent.transmitted == TxObservation::Match,
                "shared drives produce valid local TX samples");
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

void checkRecoveryTransitions() {
    CanNode receiver;
    receiver.beginFrame();
    receiver.beginError(ErrorKind::Stuff, false);
    const auto flagError = receiver.sample(false, 0);
    require(flagError.recovery.event == RecoveryEvent::FlagBitError &&
                receiver.controller().rec() == 1,
            "flag mismatch is observed before committing counters");
    const auto restarted = receiver.commitRecovery(flagError);
    require(restarted.flagStarted && receiver.drivesDominant() && receiver.controller().rec() == 9,
            "receiver flag bit error adds eight and restarts signaling");
    for (int i = 0; i < 6; ++i)
        receiver.commitRecovery(receiver.sample(true, 0));
    receiver.commitRecovery(receiver.sample(false, 0));
    receiver.commitRecovery(receiver.sample(true, 0));
    require(receiver.controller().rec() == 10 && receiver.drivesDominant(),
            "receiver delimiter error adds one and restarts its flag");

    CanNode transmitter(240);
    transmitter.beginFrame();
    CanFrame frame{};
    transmitter.startTransmit(frame);
    transmitter.beginError(ErrorKind::Bit, true);
    for (int i = 0; i < 6; ++i)
        transmitter.commitRecovery(transmitter.sample(true, 0));
    for (int i = 0; i < 7; ++i)
        transmitter.commitRecovery(transmitter.sample(true, 0));
    const auto off = transmitter.commitRecovery(transmitter.sample(true, 0));
    require(off.busOff && transmitter.controller().tec() == 256 && !transmitter.drivesDominant() &&
                !transmitter.reservesBus(),
            "extended dominant context can bus off a recovering transmitter");

    CanNode passive(128);
    passive.beginFrame();
    passive.startTransmit(frame);
    passive.beginError(ErrorKind::Ack, true);
    passive.commitRecovery(passive.sample(true, 0));
    passive.commitRecovery(passive.sample(true, 0));
    require(passive.controller().tec() == 136, "passive ACK context charges only once");

    CanNode overload(0, 128);
    overload.beginFrame();
    overload.beginError(ErrorKind::Stuff, false);
    for (int i = 0; i < 6; ++i)
        overload.commitRecovery(overload.sample(false, 0));
    for (int i = 0; i < 7; ++i)
        overload.commitRecovery(overload.sample(false, 0));
    overload.commitRecovery(overload.sample(true, 0));
    require(overload.drivesDominant() && overload.reservesBus() &&
                overload.controller().rec() == 129,
            "overload starts without counting another error, even on a passive node");

    CanNode rejoin;
    rejoin.beginFrame();
    rejoin.beginError(ErrorKind::Stuff, false);
    for (int i = 0; i < 6; ++i)
        rejoin.commitRecovery(rejoin.sample(true, 0));
    for (int i = 0; i < 10; ++i)
        rejoin.commitRecovery(rejoin.sample(false, 0));
    const auto sof = rejoin.sample(true, 50000);
    require(sof.recovery.event == RecoveryEvent::StartOfFrame,
            "recovery interprets the third intermission sample as SOF");
    rejoin.commitRecovery(sof);
    require(rejoin.activity() == NodeActivity::Receiving && rejoin.reservesBus(),
            "committing SOF rejoins reception without resetting the observed bit");
    frame.id = 0x123;
    frame.dlc = 1;
    frame.data[0] = 0x55;
    const auto wire = CanCodec::serialize(frame);
    unsigned accepted = 0;
    for (std::size_t i = 1; i < wire.bits.size(); ++i) {
        const bool dominant = wire.bits[i].dominant || wire.bits[i].field == Field::ACK;
        const auto sampled = rejoin.sample(dominant, 50000 + i * 2000);
        accepted += sampled.received.event == ReceiveEvent::FrameComplete;
        rejoin.commitReceive(sampled);
    }
    require(accepted == 1 && rejoin.controller().rec() == 0,
            "SOF rejoin retains alignment and applies receive success once");
}

void checkIndependentCompletion() {
    CanFrame frame{};
    frame.id = 0x123;
    frame.dlc = 1;
    frame.data[0] = 0x55;
    const auto wire = CanCodec::serialize(frame);
    CanNode transmitter, receiver;
    transmitter.beginFrame();
    transmitter.startTransmit(frame);
    receiver.beginFrame();
    unsigned accepted = 0, retried = 0;
    for (std::size_t i = 0; i < wire.bits.size(); ++i) {
        const auto& bit = wire.bits[i];
        const bool lastEof = bit.field == Field::EOF_Field && bit.logical_bit_index == 6;
        const bool dominant = bit.dominant || bit.field == Field::ACK || lastEof;
        const auto received = receiver.sample(dominant, i * 2000);
        accepted += received.received.event == ReceiveEvent::FrameComplete;
        if (received.received.event == ReceiveEvent::FrameComplete)
            require(bit.field == Field::EOF_Field && bit.logical_bit_index == 5,
                    "receiver accepts at the sixth EOF sample");
        if (transmitter.transmitting()) {
            const auto sent = transmitter.sample(dominant, i * 2000);
            require(!sent.transmitComplete, "last EOF mismatch prevents transmit success");
            if (sent.transmitted == TxObservation::BitError) {
                require(lastEof && accepted == 1,
                        "late TX error follows irrevocable RX acceptance");
                transmitter.beginError(ErrorKind::Bit, true);
                ++retried;
            }
        }
    }
    require(accepted == 1 && retried == 1 && transmitter.controller().tec() == 8 &&
                receiver.controller().rec() == 0,
            "independent outcomes have independent counters");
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
    require(active.sample(false).complete && !active.active(),
            "recovery on eleventh recessive bit");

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

    CanErrorRecovery delimiter;
    delimiter.start(true);
    for (int i = 0; i < 6; ++i)
        delimiter.sample(true);
    delimiter.sample(false);
    require(delimiter.sample(true).event == RecoveryEvent::DelimiterError,
            "dominant inside delimiter is a local form error");

    CanErrorRecovery lastDelimiter;
    lastDelimiter.start(true);
    for (int i = 0; i < 6; ++i)
        lastDelimiter.sample(true);
    for (int i = 0; i < 7; ++i)
        lastDelimiter.sample(false);
    require(lastDelimiter.sample(true).event == RecoveryEvent::Overload,
            "last delimiter bit triggers overload instead of another error");

    CanErrorRecovery extended;
    extended.start(true);
    for (int i = 0; i < 6; ++i)
        extended.sample(true);
    for (int i = 0; i < 24; ++i)
        require((extended.sample(true).event == RecoveryEvent::DominantRun) == (i % 8 == 7),
                "extended dominance reports each additional eight bits");

    for (unsigned dominantAt = 0; dominantAt < 3; ++dominantAt) {
        CanErrorRecovery intermission;
        intermission.start(true);
        for (int i = 0; i < 6; ++i)
            intermission.sample(true);
        for (int i = 0; i < 8; ++i)
            intermission.sample(false);
        for (unsigned i = 0; i < dominantAt; ++i)
            intermission.sample(false);
        require(intermission.sample(true).event ==
                    (dominantAt < 2 ? RecoveryEvent::Overload : RecoveryEvent::StartOfFrame),
                "intermission distinguishes overload and new SOF");
    }
    CanController arbitration(120);
    const Bit stuffed{false, Field::Arbitration, 0, true};
    require(arbitration.observeTransmitBit(stuffed, true) == TxObservation::StuffError,
            "overwritten recessive arbitration stuff bit is not ordinary "
            "arbitration loss");
    arbitration.transmitError(ErrorKind::Stuff, TransmitErrorContext{false, true});
    require(arbitration.tec() == 120, "arbitration stuff exception preserves TEC");

    CanController tx(128, 0);
    tx.transmitError(ErrorKind::Ack);
    require(tx.tec() == 128, "isolated passive ACK exception");
    tx.transmitError(ErrorKind::Ack, TransmitErrorContext{true, false});
    require(tx.tec() == 136, "dominant passive flag context cancels ACK exception");
    CanController busOff(256, 0);
    require(!busOff.mayTransmit() && !busOff.mayAcknowledge() && !busOff.emitsActiveErrorFlag(),
            "bus-off participation guards");
    require(CanBus::resolve({Drive{1, false}, Drive{2, true}}).dominant &&
                CanBus::resolve({Drive{2, true}, Drive{1, false}}).dominant,
            "drive order independence");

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
void checkDigitalAndProtocol() {
    DigitalInput input;
    input.add("released", false, 0, 2000, 3, 2, 8);
    input.add("driven", true, 0, 2000, 1, 2, 8);
    require(input.dominant(), "a recessive driver cannot cancel a dominant source");
    input.expire(2000);
    require(input.active() && !input.dominant(), "sources expire independently on boundaries");
    input.expire(6000);
    require(!input.active(), "all intervals have a finite end");
    bool rejected = false;
    try {
        input.add("oversized", true, 0, 2000, 9, 2, 8);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "digital intervals are bounded");

    const auto step = parseStep("STEP2 200000\nFRAME 123 Powertrain_ECU 291 55 frame:123", 0);
    require(step.precise && step.frames[0].releaseNs == 123 && step.frames[0].frame.data[0] == 0x55,
            "precise requests retain release time and content");
    const auto controlled = parseStep("STEP3 200000\nNODE 123 node:1 SEND 291 55\n"
                                      "NODE 124 node:2 DRIVE 0 3\n"
                                      "NODE 125 node:3 LOCAL_SAMPLE Body_ECU 1\n"
                                      "NODE 126 node:4 RESET",
                                      0);
    require(controlled.external && controlled.commands.size() == 4 &&
                controlled.commands[0].frame.data[0] == 0x55 &&
                controlled.commands[1].durationBits == 3 &&
                controlled.commands[2].target == "Body_ECU",
            "external commands retain bounded typed inputs and exact times");
    for (const auto* invalid :
         {"STEP2 0", "STEP2 2\nFRAME 3 Powertrain_ECU 291 55 uid",
          "STEP2 2\nFRAME -1 Powertrain_ECU 291 55 uid", "STEP2 2\nNODE 0 x RESET",
          "STEP3 2\nNODE 0 x RESET\nNODE 1 x RESET", "STEP3 2\nNODE 0 x DRIVE 1 65537",
          "STEP3 2\nNODE 0 x DRIVE 2 1", "STEP3 2\nNODE 0 x RESET extra"}) {
        rejected = false;
        try {
            parseStep(invalid, 0);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "invalid scheduled windows fail before submission");
    }
}
void checkControllerPolicies() {
    CanNode disabled(256);
    require(!disabled.resetBusOff(), "default bus-off policy forbids reset");

    CanNode manual(256, 42);
    manual.setPolicy(ControllerPolicy{false, false, BusOffReset::Manual});
    require(manual.resetBusOff() && manual.controller().tec() == 0 &&
                manual.controller().rec() == 0 && manual.activity() == NodeActivity::Idle,
            "manual reinitialization clears controller and protocol state");
    require(!manual.policy().automaticRetry && !manual.policy().acknowledge &&
                manual.policy().busOffReset == BusOffReset::Manual && !manual.resetBusOff(),
            "reset preserves policy and cannot reset a healthy controller");

    CanFrame frame;
    frame.id = 0x123;
    frame.dlc = 1;
    frame.data[0] = 0x55;
    bool ackSlot = false;
    for (const auto& bit : CanCodec::serialize(frame).bits) {
        if (bit.field == Field::ACK) {
            ackSlot = true;
            require(!manual.canAcknowledge() && !manual.drivesDominant(),
                    "per-node ACK suppression releases the ACK slot");
        }
        const auto sample = manual.sample(bit.dominant, 0);
        manual.commitReceive(sample);
    }
    require(ackSlot && manual.controller().rec() == 0,
            "ACK suppression does not disable reception");
}
} // namespace

class Stage12Fixture : public cSimpleModule {
    std::vector<CanEvent*> pending;

    void scheduleInput(std::int64_t at, const std::string& ecu, bool dominant, int bits = 0,
                       const char* type = nullptr) {
        auto* input = new CanEvent("fixtureInput");
        input->setEventType(type ? type : bits ? "digital_drive" : "sample_override");
        input->setEcu(ecu.c_str());
        input->setDominant(dominant);
        input->setDurationBits(bits);
        pending.push_back(input);
        scheduleAt(SimTime(at, SIMTIME_NS), input);
    }

    void scheduleSpecs(const std::string& specs, bool digital) {
        std::istringstream rows(specs);
        std::string row;
        while (std::getline(rows, row, ';')) {
            std::replace(row.begin(), row.end(), ',', ' ');
            std::istringstream fields(row);
            std::int64_t at;
            std::string ecu, extra;
            unsigned dominant;
            int bits = 0;
            if (!(fields >> at >> ecu >> dominant) || dominant > 1 ||
                (digital && (!(fields >> bits) || bits <= 0)) || (fields >> extra))
                throw cRuntimeError("invalid fixture input specification");
            scheduleInput(at, ecu, dominant != 0, bits);
        }
    }

protected:
    void initialize() override {
        checkReservedBitAndAck();
        checkNodeOwnership();
        checkSharedNodeCycle();
        checkRecoveryRules();
        checkRecoveryTransitions();
        checkIndependentCompletion();
        checkDigitalAndProtocol();
        checkControllerPolicies();
        std::istringstream resets(par("resetSpecs").stdstringValue());
        std::string row;
        while (std::getline(resets, row, ';')) {
            std::replace(row.begin(), row.end(), ',', ' ');
            std::istringstream fields(row);
            std::int64_t at;
            std::string ecu, extra;
            if (!(fields >> at >> ecu) || at < 0 || fields >> extra)
                throw cRuntimeError("invalid reset fixture specification");
            scheduleInput(at, ecu, false, 0, "controller_reset");
        }
        if (par("enabled").boolValue()) {
            const auto specs = par("sampleSpecs").stdstringValue();
            if (specs.empty())
                scheduleInput(SimTime(par("faultAt").doubleValue()).inUnit(SIMTIME_NS),
                              par("ecu").stdstringValue(), par("dominant").boolValue());
            else
                scheduleSpecs(specs, false);
        }
        scheduleSpecs(par("digitalSpecs").stdstringValue(), true);
        const auto bits = par("digitalBits").stdstringValue();
        for (std::size_t i = 0; i < bits.size(); ++i) {
            if (bits[i] != '0' && bits[i] != '1')
                throw cRuntimeError("digitalBits requires literal zero/one samples");
            scheduleInput(par("digitalStartNs").intValue() + i * 2000, "waveform", bits[i] == '1',
                          1);
        }
    }

    void handleMessage(cMessage* message) override {
        auto* input = check_and_cast<CanEvent*>(message);
        pending.erase(std::find(pending.begin(), pending.end(), input));
        if (std::string(input->getEventType()) == "controller_reset")
            send(input, "controller");
        else
            send(input, input->getDurationBits() ? "digital" : "sample");
    }

    void finish() override {
        for (auto* input : pending)
            cancelAndDelete(input);
        pending.clear();
    }
};
Define_Module(Stage12Fixture);
