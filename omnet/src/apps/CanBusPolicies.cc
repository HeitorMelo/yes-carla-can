#include "../can/InputRejected.h"
#include "CanBusModule.h"
#include "CanEvent_m.h"

#include <algorithm>
#include <memory>
#include <set>
#include <sstream>

using namespace omnetpp;

namespace canlab {

void CanBusModule::configurePolicies() {
    std::set<std::string> configured;
    for (auto entry : cStringTokenizer(par("controllerPolicies").stringValue(), ";").asVector()) {
        std::replace(entry.begin(), entry.end(), ',', ' ');
        std::istringstream fields(entry);
        std::string ecu, retry, ack, reset, extra;
        if (!(fields >> ecu >> retry >> ack >> reset) || fields >> extra || !nodes.count(ecu) ||
            !configured.insert(ecu).second || (retry != "retry" && retry != "one_shot") ||
            (ack != "ack" && ack != "no_ack") || (reset != "disabled" && reset != "manual"))
            throw cRuntimeError("controllerPolicies requires unique ECU,retry|one_shot,"
                                "ack|no_ack,disabled|manual entries");

        nodes.at(ecu).can.setPolicy(
            ControllerPolicy{retry == "retry", ack == "ack",
                             reset == "manual" ? BusOffReset::Manual : BusOffReset::Disabled});
    }
}

void CanBusModule::handleControllerRequest(CanEvent* input) {
    std::unique_ptr<CanEvent> request(input);
    const std::string ecu = request->getEcu();
    if (std::string(request->getEventType()) != "controller_reset" || !nodes.count(ecu))
        throw InputRejected("invalid_controller_request",
                            "controllerIn requires controller_reset for a known ECU");

    auto& node = nodes.at(ecu);
    const auto& ctl = node.can.controller();
    PendingFrame record;
    record.ecu = ecu;
    const char* reason = nullptr;
    if (node.can.policy().busOffReset != BusOffReset::Manual)
        reason = "reset_disabled";
    else if (ctl.state() != ControllerState::BusOff)
        reason = "not_bus_off";
    else if (node.resetRequested)
        reason = "reset_already_pending";
    if (reason) {
        writeTrace("controller_reset_rejected", reason, -1, "", ctl.tec(), ctl.rec(), &record);
        return;
    }

    node.resetRequested = true;
    hasPendingControllerResets = true;
    writeTrace("controller_reset_requested", "wait_for_quiescent_bus", -1, "", ctl.tec(), ctl.rec(),
               &record);
    applyControllerResets();
}

void CanBusModule::applyControllerResets() {
    if (!hasPendingControllerResets || busy || busReserved() || hasRecovery() || digital.active())
        return;

    for (const auto& ecu : nodeNames) {
        auto& node = nodes.at(ecu);
        if (!node.resetRequested)
            continue;

        const auto tec = node.can.controller().tec();
        const auto rec = node.can.controller().rec();
        if (!node.can.resetBusOff())
            throw cRuntimeError("pending controller reset lost its bus-off eligibility");

        node.resetRequested = false;
        node.eligibleAt = simTime();
        node.receiveContext = {};
        node.recoveryFrame = {};
        PendingFrame record;
        record.ecu = ecu;
        writeTrace("controller_reset", "manual_reinitialization", -1, "", tec, rec, &record);
    }
    hasPendingControllerResets = false;
}

} // namespace canlab
