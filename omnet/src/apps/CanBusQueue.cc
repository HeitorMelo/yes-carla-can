#include "CanBusModule.h"
#include "CanEvent_m.h"

#include <algorithm>
#include <set>
#include <climits>
#include <string>

using namespace omnetpp;

namespace canlab {

void CanBusModule::validateSameIdContenders() const {
    for (size_t i = 0; i < contenders.size(); ++i) {
        for (size_t j = i + 1; j < contenders.size(); ++j) {
            const auto& first = contenders[i].pending;
            const auto& second = contenders[j].pending;
            if (first.frame.id != second.frame.id)
                continue;

            bool identical = first.frame.dlc == second.frame.dlc;
            for (size_t byte = 0; identical && byte < first.frame.dlc; ++byte)
                identical = first.frame.data[byte] == second.frame.data[byte];
            if (identical)
                continue;

            throw cRuntimeError("unsupported simultaneous same-ID data conflict on "
                                "0x%03x from %s and %s; no sender was preselected",
                                first.frame.id, first.ecu.c_str(), second.ecu.c_str());
        }
    }
}

void CanBusModule::requeueHead(const PendingFrame& frame) {
    const auto nextForEcu = std::find_if(queue.begin(), queue.end(),
                                         [&](const PendingFrame& queued) { return queued.ecu == frame.ecu; });
    queue.insert(nextForEcu, frame);
}

void CanBusModule::acceptRequest(CanEvent* request) {
    if (std::string(request->getEventType()) != "tx_request")
        throw cRuntimeError("bus txIn accepts only tx_request messages");
    PendingFrame pending;
    pending.ecu = request->getEcu();
    pending.uid = request->getFrameUid();
    if (!nodes.count(pending.ecu) || request->getCanId() < 0 || request->getCanId() > 0x7ff ||
        request->getDlc() < 0 || request->getDlc() > 8) {
        delete request;
        throw cRuntimeError("CAN request has unknown ECU or invalid standard ID/DLC");
    }
    pending.frame.id = static_cast<uint16_t>(request->getCanId());
    pending.frame.dlc = static_cast<uint8_t>(request->getDlc());
    for (int i = 0; i < 8; ++i)
        pending.frame.data[i] = request->getData(i);
    try {
        pending.frame.validate();
    } catch (const std::exception& error) {
        delete request;
        throw cRuntimeError("invalid CAN request: %s", error.what());
    }
    auto& txController = controller(pending.ecu);
    if (!txController.mayTransmit()) {
        writeTrace("tx_blocked_bus_off", "controller_bus_off", -1, "", txController.tec(), txController.rec(),
                   &pending);
        delete request;
        return;
    }
    const auto activeCount = std::count_if(contenders.begin(), contenders.end(),
        [&](const Contender& contender) { return !nodes.at(contender.pending.ecu).errorDetected; });
    if (queue.size() + activeCount >= maxQueueDepth) {
        writeTrace("tx_queue_reject", "queue_full_drop_newest", -1, "", txController.tec(),
                   txController.rec(), &pending);
        delete request;
        return;
    }
    queue.push_back(pending);
    writeTrace("tx_queue_admit", "accepted", -1, "", txController.tec(), txController.rec(), &pending);
    delete request;
    const auto collectAt = simTime() + SimTime(1, SIMTIME_NS);
    if (!busy && event->isScheduled() && event->getKind() == StartBus &&
        event->getArrivalTime() > collectAt)
        cancelEvent(event); // New eligible traffic need not wait for another ECU's suspension.
    if (!busy && !event->isScheduled()) {
        event->setKind(StartBus);
        // A one-nanosecond collection window makes simultaneous releases
        // deterministic before arbitration priority is selected.
        event->setSchedulingPriority(SHRT_MAX - 1);
        scheduleAt(collectAt, event);
    }
}

void CanBusModule::beginAttempt() {
    event->setSchedulingPriority(0);
    if (busy)
        return;
    if (queue.empty()) {
        if (hasRecovery()) {
            event->setKind(IdleRecovery);
            scheduleAt(simTime() + SimTime(1, SIMTIME_NS), event);
        }
        return;
    }
    // Each controller contributes only its oldest queued application frame.
    // All such heads are independent bus drivers until bitwise arbitration
    // removes recessive contenders.
    std::set<std::string> included;
    simtime_t earliestEligible = SIMTIME_ZERO;
    for (auto it = queue.begin(); it != queue.end();) {
        if (!included.insert(it->ecu).second) {
            ++it;
            continue;
        }
        const auto& node = nodes.at(it->ecu);
        if (node.recovery.active()) {
            ++it;
            continue;
        }
        const auto eligibility = node.eligibleAt;
        if (eligibility > simTime()) {
            if (earliestEligible == SIMTIME_ZERO || eligibility < earliestEligible)
                earliestEligible = eligibility;
            ++it;
            continue;
        }
        auto pending = *it;
        it = queue.erase(it);
        auto& txController = controller(pending.ecu);
        if (!txController.mayTransmit()) {
            writeTrace("tx_blocked_bus_off", "controller_bus_off", -1, "", txController.tec(),
                       txController.rec(), &pending);
            continue;
        }
        ++pending.attempt;
        Contender contender;
        contender.pending = pending;
        try {
            contender.wire = CanCodec::serialize(pending.frame);
        } catch (const std::exception& error) {
            throw cRuntimeError("frame serialization failed: %s", error.what());
        }
        contenders.push_back(std::move(contender));
    }
    if (contenders.empty()) {
        if (!queue.empty()) {
            if (hasRecovery()) {
                event->setKind(IdleRecovery);
                scheduleAt(simTime() + SimTime(1, SIMTIME_NS), event);
            } else {
                event->setKind(StartBus);
                event->setSchedulingPriority(SHRT_MAX - 1);
                scheduleAt(earliestEligible > simTime() ? earliestEligible : simTime() + SimTime(1, SIMTIME_NS),
                           event);
            }
        }
        return;
    }

    // Identical IDs transmit in lockstep only when their complete frames match.
    // Reject conflicting frames instead of choosing a sender by queue order.
    validateSameIdContenders();

    active = contenders.front().pending;
    wire = contenders.front().wire;
    sampledBusBits.clear();
    bitIndex = 0;
    busy = true;
    failed = false;
    deliveredFrame = false;
    attackDominant = false;
    // Only a new SOF admits recovered receivers. A node recovering during an
    // earlier frame stays detached from that frame, even after recovery ends.
    for (const auto& ecu : nodeNames) {
        auto& node = nodes.at(ecu);
        if (!node.recovery.active()) {
            node.receiver.reset();
            node.errorDetected = false;
            node.errorAsTransmitter = false;
        }
    }
    for (const auto& contender : contenders) {
        const auto& txController = controller(contender.pending.ecu);
        writeTrace("tx_attempt", "wire_start", -1, "", txController.tec(), txController.rec(),
                   &contender.pending);
    }
    beginBit();
}

} // namespace canlab
