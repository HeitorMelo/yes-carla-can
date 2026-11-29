#include "SyntheticEcuApp.h"
#include "../can/CanPayload.h"
#include "CanMessages.h"

#include <algorithm>
#include <climits>
#include <sstream>
#include <stdexcept>

using namespace omnetpp;

namespace canlab {

Define_Module(SyntheticEcuApp);

namespace {

std::vector<std::string> split(const std::string& text, char delimiter) {
    std::vector<std::string> fields;
    std::stringstream stream(text);
    std::string field;

    while (std::getline(stream, field, delimiter))
        fields.push_back(field);

    return fields;
}

} // namespace

void SyntheticEcuApp::parseFrameSpecs(const char* raw) {
    for (const auto& entry : split(raw, ';')) {
        if (entry.empty())
            continue;

        const auto fields = split(entry, ',');
        if (fields.size() != 5)
            throw cRuntimeError("%s frameSpecs entry must have five comma-separated fields",
                                ecuName.c_str());

        FrameSpec spec{};
        try {
            const auto id = std::stoul(fields[0], nullptr, 0);
            spec.periodNs = std::stoll(fields[1]);
            spec.phaseNs = std::stoll(fields[2]);
            const auto dlc = std::stoul(fields[3]);

            if (id > 0x7ff || dlc > 8 || spec.periodNs < 0 || spec.phaseNs < 0)
                throw cRuntimeError("%s has invalid standard CAN ID, DLC, or schedule",
                                    ecuName.c_str());

            if (fields[4].size() != 2 * dlc)
                throw cRuntimeError("%s CAN ID 0x%03lx payload length does not match DLC",
                                    ecuName.c_str(), id);

            spec.frame = parseHexFrame(id, fields[4]);
        } catch (const cRuntimeError&) {
            throw;
        } catch (const std::exception& error) {
            throw cRuntimeError("invalid frameSpecs for %s: %s", ecuName.c_str(), error.what());
        }

        frames.push_back(spec);
    }

    if (frames.empty())
        throw cRuntimeError("%s has no synthetic frame specifications", ecuName.c_str());
}

void SyntheticEcuApp::initialize() {
    ecuName = par("ecuName").stdstringValue();
    const auto priority = par("releasePriority").intValue();
    if (priority < SHRT_MIN || priority >= SHRT_MAX - 1)
        throw cRuntimeError("releasePriority must precede bus admission priority");

    const auto maxReleases = par("maxReleases").intValue();
    if (maxReleases == 0 || maxReleases < -1)
        throw cRuntimeError("%s maxReleases must be -1 or a positive number", ecuName.c_str());

    parseFrameSpecs(par("frameSpecs").stringValue());
    releaseTimers.reserve(frames.size());

    for (size_t index = 0; index < frames.size(); ++index) {
        auto* timer = new cMessage("applicationRelease");
        timer->setSchedulingPriority(par("releasePriority").intValue());
        releaseTimers.push_back(timer);
        scheduleAt(SimTime(frames[index].phaseNs, SIMTIME_NS), timer);
    }
}

void SyntheticEcuApp::releaseFrame(FrameSpec& spec) {
    auto* event = frameEvent("applicationRelease", "tx_request", spec.frame);
    event->setEcu(ecuName.c_str());

    std::ostringstream uid;
    uid << ecuName << ':' << std::hex << spec.frame.id << ':' << std::dec << spec.sequence++;
    event->setFrameUid(uid.str().c_str());

    send(event, "tx");
    emit(registerSignal("applicationRelease"), static_cast<long>(spec.frame.id));
}

void SyntheticEcuApp::handleMessage(cMessage* message) {
    if (!message->isSelfMessage()) {
        auto* event = check_and_cast<CanEvent*>(message);
        if (std::string(event->getEventType()) == "rx_delivery")
            emit(registerSignal("applicationReceive"), static_cast<long>(event->getCanId()));
        delete event;
        return;
    }

    const auto timer = std::find(releaseTimers.begin(), releaseTimers.end(), message);
    if (timer == releaseTimers.end())
        throw cRuntimeError("%s received an unexpected message", ecuName.c_str());

    const auto index = static_cast<size_t>(timer - releaseTimers.begin());
    auto& spec = frames[index];
    releaseFrame(spec);

    const auto maxReleases = par("maxReleases").intValue();
    if (spec.periodNs > 0 &&
        (maxReleases < 0 || spec.sequence < static_cast<unsigned>(maxReleases))) {
        // Advance the scheduled phase to avoid timer drift.
        spec.phaseNs += spec.periodNs;
        scheduleAt(SimTime(spec.phaseNs, SIMTIME_NS), message);
    } else {
        delete message;
        releaseTimers[index] = nullptr;
    }
}

void SyntheticEcuApp::finish() {
    for (auto* timer : releaseTimers) {
        if (timer)
            cancelAndDelete(timer);
    }

    releaseTimers.clear();
}

} // namespace canlab
