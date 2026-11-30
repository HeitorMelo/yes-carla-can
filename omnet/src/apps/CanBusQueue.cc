#include "../can/InputRejected.h"
#include "CanBusModule.h"
#include "CanMessages.h"

#include <algorithm>
#include <memory>
#include <set>
#include <string>

using namespace omnetpp;

namespace canlab {

void CanBusModule::requeueHead(const PendingFrame& frame) {
    const auto nextForEcu =
        std::find_if(queue.begin(), queue.end(),
                     [&](const PendingFrame& queued) { return queued.ecu == frame.ecu; });

    queue.insert(nextForEcu, frame);
}

void CanBusModule::acceptRequest(CanEvent* message) {
    std::unique_ptr<CanEvent> request(message);
    if (std::string(request->getEventType()) != "tx_request")
        throw InputRejected("invalid_frame_request", "bus txIn accepts only tx_request messages");

    PendingFrame pending;
    pending.ecu = request->getEcu();
    pending.uid = request->getFrameUid();
    pending.sourceEcu = pending.ecu;

    if (!nodes.count(pending.ecu) || !simulationToken(pending.uid) || request->getCanId() < 0 ||
        request->getCanId() > 0x7ff || request->getDlc() < 0 || request->getDlc() > 8) {
        throw InputRejected("invalid_frame",
                            "CAN request has unknown ECU or invalid standard ID/DLC");
    }

    pending.frame = eventFrame(*request);
    pending.releaseTimeNs = simTime().inUnit(SIMTIME_NS);
    auto& txController = controller(pending.ecu);
    if (!txController.mayTransmit()) {
        writeTrace("tx_blocked_bus_off", "controller_bus_off", -1, "", txController.tec(),
                   txController.rec(), &pending);
        return;
    }

    const auto activeCount =
        std::count_if(contenders.begin(), contenders.end(), [&](const PendingFrame& contender) {
            return nodes.at(contender.ecu).can.transmitting();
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
    applyControllerResets();
    if (busReserved()) {
        scheduleSample();
        return;
    }

    if (queue.empty()) {
        if (hasRecovery() || digital.active()) {
            scheduleSample();
        } else {
            pauseClock();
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
            if (hasRecovery() || digital.active()) {
                scheduleSample();
            } else {
                pauseClock();
                scheduleBusStart(earliestEligible > simTime() ? earliestEligible
                                                              : simTime() + SimTime(1, SIMTIME_NS));
            }
        }
        return;
    }

    active = contenders.front();
    sampledBusBits.clear();

    busy = true;
    failed = false;
    attemptBitIndex = 0;
    attackDominant = false;

    // Only a new SOF admits recovered receivers. A node recovering during an
    // earlier frame stays detached from that frame, even after recovery ends.
    for (const auto& ecu : nodeNames)
        nodes.at(ecu).can.beginFrame();

    for (const auto& pending : contenders) {
        auto& node = nodes.at(pending.ecu).can;
        try {
            node.startTransmit(pending.frame);
        } catch (const std::exception& error) {
            throw cRuntimeError("frame serialization failed: %s", error.what());
        }

        const auto& ctl = node.controller();
        writeTrace("tx_attempt", "wire_start", -1, "", ctl.tec(), ctl.rec(), &pending);
    }

    scheduleSample();
}

} // namespace canlab
