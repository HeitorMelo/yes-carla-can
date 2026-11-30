#include "CanBusModule.h"

#include <algorithm>
#include <limits>
#include <set>
#include <sstream>

using namespace omnetpp;

namespace canlab {

void CanBusModule::initialize() {
    monitorWireSamples = par("monitorWireSamples").boolValue();
    if (gateSize("externalIn") != gateSize("externalOut"))
        throw cRuntimeError("external input/result gate counts must match");

    // Bus timing and queue capacity.
    bitDuration = SimTime(par("bitDuration"));
    if (bitDuration < SimTime(2, SIMTIME_NS) ||
        bitDuration != SimTime(bitDuration.inUnit(SIMTIME_NS), SIMTIME_NS))
        throw cRuntimeError(
            "bitDuration must be an integral number of nanoseconds, at least 2 (configured %s)",
            par("bitDuration").str().c_str());

    const auto configuredQueueDepth = par("maxQueueDepth").intValue();
    if (configuredQueueDepth <= 0)
        throw cRuntimeError("maxQueueDepth must be positive");
    maxQueueDepth = static_cast<size_t>(configuredQueueDepth);
    for (const auto* limit : {"maxDigitalSources", "maxDigitalBits"}) {
        const auto value = par(limit).intValue();
        if (value <= 0 || value > std::numeric_limits<unsigned>::max())
            throw cRuntimeError("digital input limits must be positive unsigned integers");
    }

    // Controller registry and initial confinement state.
    nodeNames = cStringTokenizer(par("ecuNames").stringValue(), ",").asVector();
    for (const auto& name : nodeNames)
        if (!simulationToken(name) || !nodes.emplace(name, Node{}).second)
            throw cRuntimeError("duplicate ECU name: %s", name.c_str());

    if (nodeNames.empty())
        throw cRuntimeError("ecuNames must contain at least one controller");

    std::set<std::string> initialized;
    for (auto entry : cStringTokenizer(par("initialCounters").stringValue(), ";").asVector()) {
        std::replace(entry.begin(), entry.end(), ',', ' ');

        std::istringstream input(entry);
        std::string ecu, extra;
        int tec, rec;

        if (!(input >> ecu >> tec >> rec) || input >> extra || !nodes.count(ecu) ||
            !initialized.insert(ecu).second || tec < 0 || tec > 256 || rec < 0 || rec > 255)
            throw cRuntimeError(
                "initialCounters requires unique ECU,TEC(0..256),REC(0..255) entries");

        nodes.at(ecu).can = CanNode(tec, rec);
    }

    configurePolicies();

    // Application delivery gates. All configured controllers still sample the bus.
    receiverNames = cStringTokenizer(par("receiverNames").stringValue(), ",").asVector();
    if (receiverNames.size() != static_cast<size_t>(gateSize("rxOut")))
        throw cRuntimeError("receiverNames count must match rxOut gate count");

    for (const auto& name : receiverNames)
        if (!nodes.count(name))
            throw cRuntimeError("unknown receiver ECU: %s", name.c_str());

    // Optional trace output and the first coordinator event.
    if (par("traceFile").stringValue()[0] != '\0') {
        trace.open(par("traceFile").stringValue(), std::ios::out | std::ios::trunc);
        if (!trace)
            throw cRuntimeError("cannot open trace output %s", par("traceFile").stringValue());
    }

    event = new cMessage("canBusEvent");
    event->setKind(StartBus);
}

} // namespace canlab
