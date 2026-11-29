#include "CanBusModule.h"
#include "CanMessages.h"

#include <algorithm>
#include <memory>
#include <set>
#include <string>

using namespace omnetpp;

namespace canlab {

void CanBusModule::validateSameIdContenders() const {
    for (size_t i = 0; i < contenders.size(); ++i) {
        for (size_t j = i + 1; j < contenders.size(); ++j) {
            const auto& first = contenders[i];
            const auto& second = contenders[j];

            if (first.frame.id != second.frame.id)
                continue;

            const bool identical =
                first.frame.dlc == second.frame.dlc &&
                std::equal(first.frame.data.begin(), first.frame.data.begin() + first.frame.dlc,
                           second.frame.data.begin());

            if (identical)
                continue;

            throw cRuntimeError("unsupported simultaneous same-ID data conflict on "
                                "0x%03x from %s and %s; no sender was preselected",
                                first.frame.id, first.ecu.c_str(), second.ecu.c_str());
        }
    }
}

void CanBusModule::requeueHead(const PendingFrame& frame) {
    const auto nextForEcu =
        std::find_if(queue.begin(), queue.end(),
                     [&](const PendingFrame& queued) { return queued.ecu == frame.ecu; });

    queue.insert(nextForEcu, frame);
}

void CanBusModule::acceptRequest(CanEvent* message) {
    std::unique_ptr<CanEvent> request(message);
    if (std::string(request->getEventType()) != "tx_request")
        throw cRuntimeError("bus txIn accepts only tx_request messages");

    PendingFrame pending;
    pending.ecu = request->getEcu();
    pending.uid = request->getFrameUid();

    if (!nodes.count(pending.ecu) || request->getCanId() < 0 || request->getCanId() > 0x7ff ||
        request->getDlc() < 0 || request->getDlc() > 8) {
        throw cRuntimeError("CAN request has unknown ECU or invalid standard ID/DLC");
    }

    pending.frame = eventFrame(*request);
    auto& txController = controller(pending.ecu);
    if (!txController.mayTransmit()) {
        writeTrace("tx_blocked_bus_off", "controller_bus_off", -1, "", txController.tec(),
                   txController.rec(), &pending);
        return;
    }

    const auto activeCount =
        std::count_if(contenders.begin(), contenders.end(), [&](const PendingFrame& contender) {
            return !nodes.at(contender.ecu).can.hasError();
        });

    if (queue.size() + activeCount >= maxQueueDepth) {
        writeTrace("tx_queue_reject", "queue_full_drop_newest", -1, "", txController.tec(),
                   txController.rec(), &pending);
        return;
    }

    queue.push_back(pending);
    writeTrace("tx_queue_admit", "accepted", -1, "", txController.tec(), txController.rec(),
               &pending);

    const auto collectAt = simTime() + SimTime(1, SIMTIME_NS);
    if (!busy && event->isScheduled() && event->getKind() == StartBus &&
        event->getArrivalTime() > collectAt)
        cancelEvent(event); // New eligible traffic need not wait for another ECU's suspension.

    if (!busy && !event->isScheduled()) {
        // A one-nanosecond collection window makes simultaneous releases
        // deterministic before arbitration priority is selected.
        scheduleBusStart(collectAt);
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
        if (node.can.recovering()) {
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
        contenders.push_back(std::move(pending));
    }

    if (contenders.empty()) {
        if (!queue.empty()) {
            if (hasRecovery()) {
                event->setKind(IdleRecovery);
                scheduleAt(simTime() + SimTime(1, SIMTIME_NS), event);
            } else {
                scheduleBusStart(earliestEligible > simTime() ? earliestEligible
                                                              : simTime() + SimTime(1, SIMTIME_NS));
            }
        }
        return;
    }

    // Identical IDs transmit in lockstep only when their complete frames match.
    // Reject conflicting frames instead of choosing a sender by queue order.
    validateSameIdContenders();

    active = contenders.front();
    sampledBusBits.clear();

    busy = true;
    failed = false;
    deliveredFrame = false;
    attackDominant = false;

    // Only a new SOF admits recovered receivers. A node recovering during an
    // earlier frame stays detached from that frame, even after recovery ends.
    for (const auto& ecu : nodeNames)
        nodes.at(ecu).can.beginFrame();

    recoveryBitLimit = 0;
    for (const auto& pending : contenders) {
        auto& node = nodes.at(pending.ecu).can;
        try {
            node.startTransmit(pending.frame);
        } catch (const std::exception& error) {
            throw cRuntimeError("frame serialization failed: %s", error.what());
        }

        recoveryBitLimit = std::max(recoveryBitLimit, node.transmitLength() + 64);
        const auto& ctl = node.controller();
        writeTrace("tx_attempt", "wire_start", -1, "", ctl.tec(), ctl.rec(), &pending);
    }

    beginBit();
}

} // namespace canlab
