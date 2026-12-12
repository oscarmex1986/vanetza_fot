//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public License
// along with this program. If not, see http://www.gnu.org/licenses/.
//

#include "PeriodicService.h"
#include "artery/traci/VehicleController.h"
#include "artery/application/MultiChannelPolicy.h"

#include <omnetpp/cpacket.h>
#include <vanetza/btp/data_request.hpp>
#include <vanetza/dcc/profile.hpp>
#include <vanetza/geonet/interface.hpp>
#include <vanetza/dcc/transmission.hpp>
#include <vanetza/dcc/transmit_rate_control.hpp>
#include <vanetza/dcc/flow_control.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

using namespace omnetpp;
using namespace vanetza;

namespace artery
{

static int recFlagFlow = 0;

static const simsignal_t scSignalCamReceived =
    cComponent::registerSignal("CamReceived");

Define_Module(PeriodicService)

// --------------------------------------------------
// CSV files
// --------------------------------------------------

static const char* REC_FILE = "RecFlow.csv";
static const char* SENT_FILE = "SentFlowCh.csv";
static const char* TRIGGER_FILE = "MessageTriggerFlowCLR.csv";

// --------------------------------------------------
// Constructor
// --------------------------------------------------

PeriodicService::PeriodicService()
{
    if (recFlagFlow == 0) {

        FILE* file = fopen(REC_FILE, "w");

        if (file) {
            fprintf(file,
                "nodeName,timestamp,messageID,channel,size,e2e\n");
            fclose(file);
        }

        file = fopen(SENT_FILE, "w");

        if (file) {
            fprintf(file,
                "nodeName,ch180,ch172,ch176,Triggered,Discarded,avgPlace\n");
            fclose(file);
        }

        file = fopen(TRIGGER_FILE, "w");

        if (file) {
            fprintf(file,
                "nodeName,timestamp,messageID,"
                "180,172,176,Selected,tgo,"
                "Wq_180,Wq_172,Wq_176,"
                "Lq_180,Lq_172,Lq_176,"
                "ltx_180,lrq_180,"
                "ltx_172,lrq_172,"
                "ltx_176,lrq_176\n");

            fclose(file);
        }

        recFlagFlow = 1;
    }

    lastChannel = 0;
    roundRobin = 0;

    mFlowActive = false;
    mFlowChannel = -1;
}

// --------------------------------------------------
// Destructor
// --------------------------------------------------

PeriodicService::~PeriodicService()
{
    cancelAndDelete(m_startFlowMsg);
    cancelAndDelete(m_sendMsg);
    cancelAndDelete(m_endFlowMsg);
}

// --------------------------------------------------
// Initialization
// --------------------------------------------------

void PeriodicService::initialize()
{
    ItsG5Service::initialize();

    subscribe(scSignalCamReceived);

    m_startFlowMsg = new cMessage("Start Flow");
    m_sendMsg = new cMessage("Send Flow Packet");
    m_endFlowMsg = new cMessage("End Flow");

    // Flow parameters
    mWarmupTime = par("warmupTime");
    mMeanFlowInterval = par("meanFlowInterval");
    mFlowDuration = par("flowDuration");
    mMessageInterval = par("messageInterval");

    mFlowTrafficClass = par("flowTrafficClass");

    if (mFlowTrafficClass < 0 || mFlowTrafficClass > 3) {
        throw cRuntimeError(
            "flowTrafficClass must be between 0 and 3");
    }

    if (mWarmupTime < SIMTIME_ZERO ||
        mMeanFlowInterval <= SIMTIME_ZERO ||
        mFlowDuration <= SIMTIME_ZERO ||
        mMessageInterval <= SIMTIME_ZERO) {
        throw cRuntimeError(
            "Invalid flow timing parameters");
    }

    // Channel selection parameters
    mAliSelection = par("aliSelection");

    if (mAliSelection < 0 || mAliSelection > 9) {
        mAliSelection = 0;
    }

    mSeqFillTh = par("seqFillThreshold");
    mCasfTh = par("casfThreshold");

    queueTrigger = par("queueFactor");
    mdcPolicy = par("handlingPolicy");
    occPolicy = par("occPolicy");

    recTime = par("recTime");

    // Both channels use the same traffic class
    tcAlt = mFlowTrafficClass;

    // DCC queue configuration
    cModule* dccEntity =
        getModuleByPath("^.^.vanetza[0].dcc");

    if (!dccEntity) {
        throw cRuntimeError("DCC module not found");
    }

    dccQueueLength = dccEntity->par("queueLength");

    // Random initial position for round robin
    roundRobin = intuniform(0, 1);

    EV_INFO << "PeriodicService initialized\n";

    // First flow starts after warmup plus
    // an exponentially distributed waiting time.
    scheduleAt(
        std::max(simTime(), mWarmupTime),
        m_startFlowMsg
    );

    // The first event schedules the exponential delay.
    // Use a separate initial flag through the channel state.
    mFlowChannel = -1;
}

// --------------------------------------------------
// Self-message handling
// --------------------------------------------------

void PeriodicService::handleMessage(cMessage* msg)
{
    if (msg == m_startFlowMsg) {

        // Initial warmup event
        if (mFlowChannel == -1 &&
            !mFlowActive &&
            simTime() == std::max(SIMTIME_ZERO, mWarmupTime)) {

            // Mark initialization as completed
            mFlowChannel = 0;

            scheduleNextFlow();
            return;
        }

        startFlow();
    }

    else if (msg == m_sendMsg) {

        if (mFlowActive && simTime() < mFlowEndTime) {

            sendFlow(simTime(), mFlowChannel);

            SimTime nextTime =
                simTime() + mMessageInterval;

            if (nextTime < mFlowEndTime) {
                scheduleAt(nextTime, m_sendMsg);
            }
        }
    }

    else if (msg == m_endFlowMsg) {

        endFlow();
    }
}

// --------------------------------------------------
// Schedule next flow
// --------------------------------------------------

void PeriodicService::scheduleNextFlow()
{
    double mean = mMeanFlowInterval.dbl();

    double waitingTime = exponential(mean);

    // Avoid scheduling a zero-delay event
    waitingTime = std::max(waitingTime, 0.000001);

    scheduleAt(
        simTime() + SimTime(waitingTime),
        m_startFlowMsg
    );
}

// --------------------------------------------------
// Start flow
// --------------------------------------------------

void PeriodicService::startFlow()
{
    if (mFlowActive) {
        return;
    }

    mFlowStartTime = simTime();

    mFlowEndTime =
        mFlowStartTime + mFlowDuration;

    // Select channel only once
    mFlowChannel = selectFlowChannel();

    countDesired++;

    if (mFlowChannel == -1) {

        // Flow discarded
        genCh[3]++;

        EV_INFO << "Flow discarded at "
                << simTime() << "\n";

        scheduleNextFlow();
        return;
    }

    mFlowActive = true;

    EV_INFO << "Flow started at "
            << simTime()
            << " on channel "
            << mFlowChannel
            << "\n";

    // Send first packet immediately
    scheduleAt(simTime(), m_sendMsg);

    // Schedule end of flow
    scheduleAt(mFlowEndTime, m_endFlowMsg);
}

// --------------------------------------------------
// End flow
// --------------------------------------------------

void PeriodicService::endFlow()
{
    if (!mFlowActive) {
        return;
    }

    mFlowActive = false;

    EV_INFO << "Flow ended at "
            << simTime()
            << " on channel "
            << mFlowChannel
            << "\n";

    // Next waiting period begins after this flow
    scheduleNextFlow();
}

// --------------------------------------------------
// Channel selection
// --------------------------------------------------

int PeriodicService::selectFlowChannel()
{
    std::vector<int> candidateChannels;

    // Only channels 172 and 176
    const int channels[2] = {172, 176};

    double clrLimit = par("clrLimit");

    for (int channel : channels) {

        if (occPolicy == 1) {

            if (getCbr(channel) < clrLimit) {
                candidateChannels.push_back(channel);
            }

        } else {

            candidateChannels.push_back(channel);
        }
    }

    if (candidateChannels.empty()) {
        selch = -1;
        return -1;
    }

    int selectedChannel = -1;

    switch (mAliSelection) {

        case 0:
            selectedChannel =
                loadBalancing(candidateChannels);
            break;

        case 1:
            selectedChannel =
                seqFillCBR(candidateChannels);
            break;

        case 2:
            selectedChannel =
                calis(candidateChannels);
            break;

        case 3:
            selectedChannel =
                casf(candidateChannels);
            break;

        case 4:
            selectedChannel =
                minCBR(candidateChannels);
            break;

        case 5:
            selectedChannel =
                minTRC(candidateChannels);
            break;

        case 6:
            selectedChannel =
                casfCLR(candidateChannels);
            break;

        case 7:
            selectedChannel =
                minWq(candidateChannels);
            break;

        case 8:
            selectedChannel =
                qalis(candidateChannels);
            break;

        case 9:
            selectedChannel =
                decasf(candidateChannels);
            break;
    }

    if (selectedChannel != 172 &&
        selectedChannel != 176) {

        selch = -1;
        return -1;
    }

    // Maintain original statistics indexing
    selch = selectedChannel == 172 ? 1 : 2;

    return selectedChannel;
}

// --------------------------------------------------
// Load balancing
// --------------------------------------------------

int PeriodicService::loadBalancing(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    // Round robin between available channels
    // Works with either one or two candidates
    int n = candidateChannels.size();

    int index = roundRobin % n;

    int selected = candidateChannels[index];

    roundRobin++;

    lastChannel = selected;

    return selected;
}

// --------------------------------------------------
// Minimum CBR
// --------------------------------------------------

int PeriodicService::minCBR(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    double minimum =
        std::numeric_limits<double>::max();

    std::vector<int> best;

    for (int channel : candidateChannels) {

        double value = getCbr(channel);

        if (value < minimum) {

            minimum = value;
            best.clear();
            best.push_back(channel);

        } else if (value == minimum) {

            best.push_back(channel);
        }
    }

    return best[intuniform(0, best.size() - 1)];
}

// --------------------------------------------------
// Minimum TRC interval
// --------------------------------------------------

int PeriodicService::minTRC(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    double minimum =
        std::numeric_limits<double>::max();

    std::vector<int> best;

    for (int channel : candidateChannels) {

        double value =
            genInterval(channel, tcAlt).dbl();

        if (value < minimum) {

            minimum = value;
            best.clear();
            best.push_back(channel);

        } else if (value == minimum) {

            best.push_back(channel);
        }
    }

    return best[intuniform(0, best.size() - 1)];
}

// --------------------------------------------------
// CALIS
// --------------------------------------------------

int PeriodicService::calis(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    double minimum =
        std::numeric_limits<double>::max();

    double minimumCBR =
        std::numeric_limits<double>::max();

    std::vector<int> best;

    for (int channel : candidateChannels) {

        double interval =
            genInterval(channel, tcAlt).dbl();

        double delay =
            genGot(channel, tcAlt).dbl();

        double queue =
            getQueueOccupancy(channel, tcAlt);

        double estimatedDelay =
            (queue + 1.0) * interval + delay;

        double cbr = getCbr(channel);

        if (estimatedDelay < minimum ||
            (estimatedDelay == minimum &&
             cbr < minimumCBR)) {

            minimum = estimatedDelay;
            minimumCBR = cbr;

            best.clear();
            best.push_back(channel);

        } else if (estimatedDelay == minimum &&
                   cbr == minimumCBR) {

            best.push_back(channel);
        }
    }

    return best[intuniform(0, best.size() - 1)];
}

// --------------------------------------------------
// QALIS
// --------------------------------------------------

int PeriodicService::qalis(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    double minimum =
        std::numeric_limits<double>::max();

    double minimumCBR =
        std::numeric_limits<double>::max();

    std::vector<int> best;

    for (int channel : candidateChannels) {

        double interval =
            genInterval(channel, tcAlt).dbl();

        double delay =
            genGot(channel, tcAlt).dbl();

        double queue =
            getWeighedQueueOccupancy(channel, tcAlt);

        double estimatedDelay =
            (queue + 1.0) * interval + delay;

        double cbr = getCbr(channel);

        if (estimatedDelay < minimum ||
            (estimatedDelay == minimum &&
             cbr < minimumCBR)) {

            minimum = estimatedDelay;
            minimumCBR = cbr;

            best.clear();
            best.push_back(channel);

        } else if (estimatedDelay == minimum &&
                   cbr == minimumCBR) {

            best.push_back(channel);
        }
    }

    return best[intuniform(0, best.size() - 1)];
}

// --------------------------------------------------
// Minimum Wq
// --------------------------------------------------

int PeriodicService::minWq(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    double minimum =
        std::numeric_limits<double>::max();

    double minimumCBR =
        std::numeric_limits<double>::max();

    std::vector<int> best;

    for (int channel : candidateChannels) {

        int index = channel == 172 ? 1 : 2;

        double lastGeneration = lastGen[index][0];

        int waiting = getTCOccupancy(channel, tcAlt);

        double wq = getWq(channel, tcAlt);

        double lastTx = getLastTxT(channel, tcAlt);

        double timeSinceTx = simTime().dbl() - lastTx;

        double timeSinceGeneration =
            simTime().dbl() - lastGeneration;

        double interval =
            genInterval(channel, tcAlt).dbl();

        double availableRate =
            interval > 0.0 ? 1.0 / interval : 0.0;

        double estimatedDelay;

        if (timeSinceTx > timeSinceGeneration) {

            if (waiting == 0 && availableRate > 2.0) {

                estimatedDelay = interval;

                setAverage(channel, tcAlt, estimatedDelay);

            } else {

                estimatedDelay = waiting * wq;
            }

        } else {

            if (waiting > 0) {

                estimatedDelay = waiting * wq;

            } else {

                estimatedDelay = wq;

                if (availableRate > 2.0) {

                    estimatedDelay = interval;

                    setAverage(
                        channel,
                        tcAlt,
                        estimatedDelay
                    );
                }
            }
        }

        double cbr = getCbr(channel);

        if (estimatedDelay < minimum ||
            (estimatedDelay == minimum &&
             cbr < minimumCBR)) {

            minimum = estimatedDelay;
            minimumCBR = cbr;

            best.clear();
            best.push_back(channel);

        } else if (estimatedDelay == minimum &&
                   cbr == minimumCBR) {

            best.push_back(channel);
        }
    }

    return best[intuniform(0, best.size() - 1)];
}

// --------------------------------------------------
// Sequential filling
// --------------------------------------------------

int PeriodicService::seqFillCBR(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    int selected = candidateChannels[0];

    if (getCbr(selected) <= mSeqFillTh) {
        return selected;
    }

    for (size_t i = 1; i < candidateChannels.size(); i++) {

        int channel = candidateChannels[i];

        if (getCbr(channel) < mSeqFillTh) {
            return channel;
        }
    }

    if (mdcPolicy == 0) {

        return candidateChannels[
            intuniform(0, candidateChannels.size() - 1)
        ];

    } else if (mdcPolicy == 1) {

        return -1;

    } else {

        return minCBR(candidateChannels);
    }
}

// --------------------------------------------------
// CASF
// --------------------------------------------------

int PeriodicService::casf(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    auto estimatedDelay = [this] (int channel) {

        double interval =
            genInterval(channel, tcAlt).dbl();

        double delay =
            genGot(channel, tcAlt).dbl();

        double queue =
            getQueueOccupancy(channel, tcAlt);

        return (queue + 1.0) * interval + delay;
    };

    int selected = candidateChannels[0];

    if (estimatedDelay(selected) <= mCasfTh) {
        return selected;
    }

    for (size_t i = 1; i < candidateChannels.size(); i++) {

        int channel = candidateChannels[i];

        if (estimatedDelay(channel) < mCasfTh) {
            return channel;
        }
    }

    if (mdcPolicy == 0) {

        return candidateChannels[
            intuniform(0, candidateChannels.size() - 1)
        ];

    } else if (mdcPolicy == 1) {

        return -1;

    } else {

        return minCBR(candidateChannels);
    }
}

// --------------------------------------------------
// Dynamic CASF
// --------------------------------------------------

int PeriodicService::decasf(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    auto acceptable = [this] (int channel) {

        double interval =
            genInterval(channel, tcAlt).dbl();

        double delay =
            genGot(channel, tcAlt).dbl();

        double queue =
            getQueueOccupancy(channel, tcAlt);

        double estimated =
            (queue + 1.0) * interval + delay;

        double threshold =
            dccQueueLength * interval;

        return estimated <= threshold;
    };

    int selected = candidateChannels[0];

    if (acceptable(selected)) {
        return selected;
    }

    for (size_t i = 1; i < candidateChannels.size(); i++) {

        int channel = candidateChannels[i];

        if (acceptable(channel)) {
            return channel;
        }
    }

    if (mdcPolicy == 0) {

        return candidateChannels[
            intuniform(0, candidateChannels.size() - 1)
        ];

    } else if (mdcPolicy == 1) {

        return -1;

    } else {

        return minCBR(candidateChannels);
    }
}

// --------------------------------------------------
// CLR-based CASF
// --------------------------------------------------

int PeriodicService::casfCLR(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    int selected = candidateChannels[0];

    double queueThreshold =
        dccQueueLength * queueTrigger;

    if (getCbr(selected) <= mSeqFillTh &&
        getQueueOccupancy(selected, tcAlt) <= queueThreshold) {

        return selected;
    }

    for (size_t i = 1; i < candidateChannels.size(); i++) {

        int channel = candidateChannels[i];

        if (getCbr(channel) < mSeqFillTh &&
            getQueueOccupancy(channel, tcAlt) <= queueThreshold) {

            return channel;
        }
    }

    if (mdcPolicy == 0) {

        return candidateChannels[
            intuniform(0, candidateChannels.size() - 1)
        ];

    } else if (mdcPolicy == 1) {

        return -1;

    } else {

        return minCBR(candidateChannels);
    }
}

// --------------------------------------------------
// Send flow packet
// --------------------------------------------------

void PeriodicService::sendFlow(
    const SimTime& T_now,
    int selectedChannel)
{
    if (selectedChannel != 172 &&
        selectedChannel != 176) {
        return;
    }

    static const vanetza::ItsAid example_its_aid = 16480;

    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(selectedChannel);

    if (!network) {
        throw cRuntimeError(
            "Network interface not found for channel %d",
            selectedChannel);
    }

    btp::DataRequestB req;

    req.destination_port =
        host_cast(getPortNumber(selectedChannel));

    req.gn.transport_type =
        geonet::TransportType::SHB;

    req.gn.traffic_class.tc_id(
        static_cast<unsigned>(mFlowTrafficClass)
    );

    req.gn.communication_profile =
        geonet::CommunicationProfile::ITS_G5;

    req.gn.its_aid = example_its_aid;

    int packetSize = par("messageSize");

    cPacket* packet =
        new cPacket("Flow Service Packet");

    packet->setByteLength(packetSize);

    int index = selectedChannel == 172 ? 1 : 2;

    genCh[index]++;

    avgQueuePlace +=
        getQueueOccupancy(selectedChannel, mFlowTrafficClass)
        + 1.0;

    lastGen[index][0] = lastGen[index][1];
    lastGen[index][1] = T_now.dbl();

    // --------------------------------------------------
    // CSV logging
    // --------------------------------------------------

    if (simTime().dbl() >= recTime) {

        FILE* file = fopen(TRIGGER_FILE, "a");

        if (file) {

            fprintf(file,
                "%s,%f,%ld,"
                "%f,%f,%f,%d,%f,"
                "%f,%f,%f,"
                "%d,%d,%d,"
                "%f,%f,%f,%f,%f,%f\n",

                findHost()->getFullName(),
                T_now.dbl(),
                packet->getTreeId(),

                getCbr(180),
                getCbr(172),
                getCbr(176),

                selectedChannel,

                genGot(selectedChannel, mFlowTrafficClass).dbl(),

                getWq(180, mFlowTrafficClass),
                getWq(172, mFlowTrafficClass),
                getWq(176, mFlowTrafficClass),

                getQueueOccupancy(180, mFlowTrafficClass),
                getQueueOccupancy(172, mFlowTrafficClass),
                getQueueOccupancy(176, mFlowTrafficClass),

                getLastTxT(180, mFlowTrafficClass),
                lastGen[0][0],

                getLastTxT(172, mFlowTrafficClass),
                lastGen[1][0],

                getLastTxT(176, mFlowTrafficClass),
                lastGen[2][0]
            );

            fclose(file);
        }
    }

    // Transmit through selected interface
    request(req, packet, network.get());
}

// --------------------------------------------------
// Receive packet
// --------------------------------------------------

void PeriodicService::indicate(
    const btp::DataIndication& ind,
    cPacket* packet,
    const NetworkInterface& net)
{
    Enter_Method("indicate");

    if (packet->getByteLength() == 640 ||
        packet->getByteLength() == 320) {

        if (simTime().dbl() >= recTime) {

            FILE* file = fopen(REC_FILE, "a");

            if (file) {

                double latency =
                    simTime().dbl() -
                    packet->getCreationTime().dbl();

                fprintf(file,
                    "%s,%f,%ld,%d,%d,%f\n",

                    findHost()->getFullName(),
                    simTime().dbl(),
                    packet->getTreeId(),
                    static_cast<int>(net.channel),
                    packet->getByteLength(),
                    latency
                );

                fclose(file);
            }
        }
    }

    delete packet;
}

// --------------------------------------------------
// Trigger
// --------------------------------------------------

void PeriodicService::trigger()
{
    Enter_Method("trigger");

    // Flow generation is controlled exclusively
    // by self-messages.
}

// --------------------------------------------------
// Finish
// --------------------------------------------------

void PeriodicService::finish()
{
    FILE* file = fopen(SENT_FILE, "a");

    if (file) {

        int total =
            genCh[0] + genCh[1] + genCh[2];

        double averagePlace =
            total > 0 ? avgQueuePlace / total : 0.0;

        fprintf(file,
            "%s,%d,%d,%d,%d,%d,%f\n",

            findHost()->getFullName(),

            genCh[0],
            genCh[1],
            genCh[2],

            countDesired,
            genCh[3],

            averagePlace
        );

        fclose(file);
    }

    ItsG5Service::finish();
}

// --------------------------------------------------
// CAM signal
// --------------------------------------------------

void PeriodicService::receiveSignal(
    cComponent* source,
    simsignal_t signal,
    cObject*,
    cObject*)
{
    Enter_Method("receiveSignal");

    if (signal == scSignalCamReceived) {

        auto& vehicle =
            getFacilities().get_const<traci::VehicleController>();

        EV_INFO << "Vehicle "
                << vehicle.getVehicleId()
                << " received a CAM\n";
    }
}

// --------------------------------------------------
// DCC transmit interval
// --------------------------------------------------

SimTime PeriodicService::genInterval(int channel, int tc)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    auto* trc = network ?
        network->getDccEntity().getTransmitRateThrottle()
        : nullptr;

    if (!trc) {
        throw cRuntimeError(
            "No DCC TRC found for channel %d", channel);
    }

    vanetza::Clock::duration interval;

    switch (tc) {

        case 0: {
            vanetza::dcc::TransmissionLite tx(
                vanetza::dcc::Profile::DP0, 0);
            interval = trc->interval(tx);
            break;
        }

        case 1: {
            vanetza::dcc::TransmissionLite tx(
                vanetza::dcc::Profile::DP1, 0);
            interval = trc->interval(tx);
            break;
        }

        case 2: {
            vanetza::dcc::TransmissionLite tx(
                vanetza::dcc::Profile::DP2, 0);
            interval = trc->interval(tx);
            break;
        }

        default: {
            vanetza::dcc::TransmissionLite tx(
                vanetza::dcc::Profile::DP3, 0);
            interval = trc->interval(tx);
            break;
        }
    }

    return SimTime(
        std::chrono::duration_cast<
            std::chrono::milliseconds>(interval).count(),
        SIMTIME_MS
    );
}

// --------------------------------------------------
// DCC transmission delay
// --------------------------------------------------

SimTime PeriodicService::genGot(int channel, int tc)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    auto* trc = network ?
        network->getDccEntity().getTransmitRateThrottle()
        : nullptr;

    if (!trc) {
        throw cRuntimeError(
            "No DCC TRC found for channel %d", channel);
    }

    vanetza::Clock::duration interval;

    switch (tc) {

        case 0: {
            vanetza::dcc::TransmissionLite tx(
                vanetza::dcc::Profile::DP0, 0);
            interval = trc->delay(tx);
            break;
        }

        case 1: {
            vanetza::dcc::TransmissionLite tx(
                vanetza::dcc::Profile::DP1, 0);
            interval = trc->delay(tx);
            break;
        }

        case 2: {
            vanetza::dcc::TransmissionLite tx(
                vanetza::dcc::Profile::DP2, 0);
            interval = trc->delay(tx);
            break;
        }

        default: {
            vanetza::dcc::TransmissionLite tx(
                vanetza::dcc::Profile::DP3, 0);
            interval = trc->delay(tx);
            break;
        }
    }

    return SimTime(
        std::chrono::duration_cast<
            std::chrono::milliseconds>(interval).count(),
        SIMTIME_MS
    );
}

// --------------------------------------------------
// DCC flow control helper
// --------------------------------------------------

static vanetza::access::AccessCategory
getAccessCategory(int tc)
{
    switch (tc) {

        case 0:
            return vanetza::access::AccessCategory::VO;

        case 1:
            return vanetza::access::AccessCategory::VI;

        case 2:
            return vanetza::access::AccessCategory::BE;

        default:
            return vanetza::access::AccessCategory::BK;
    }
}

// --------------------------------------------------
// Queue occupancy
// --------------------------------------------------

int PeriodicService::getQueueOccupancy(int channel, int tc)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    if (!network) {
        return 0;
    }

    auto* req =
        network->getDccEntity().getRequestInterface();

    auto* fc =
        dynamic_cast<vanetza::dcc::FlowControl*>(req);

    if (!fc) {
        return 0;
    }

    int size = fc->get_size(
        vanetza::access::AccessCategory::VO);

    if (tc >= 1) {
        size += fc->get_size(
            vanetza::access::AccessCategory::VI);
    }

    if (tc >= 2) {
        size += fc->get_size(
            vanetza::access::AccessCategory::BE);
    }

    if (tc >= 3) {
        size += fc->get_size(
            vanetza::access::AccessCategory::BK);
    }

    return size;
}

// --------------------------------------------------
// Traffic class queue occupancy
// --------------------------------------------------

int PeriodicService::getTCOccupancy(int channel, int tc)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    if (!network) {
        return 0;
    }

    auto* req =
        network->getDccEntity().getRequestInterface();

    auto* fc =
        dynamic_cast<vanetza::dcc::FlowControl*>(req);

    if (!fc) {
        return 0;
    }

    return fc->get_size(getAccessCategory(tc));
}

// --------------------------------------------------
// Weighted queue occupancy
// --------------------------------------------------

int PeriodicService::getWeighedQueueOccupancy(
    int channel, int tc)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    if (!network) {
        return 0;
    }

    auto* req =
        network->getDccEntity().getRequestInterface();

    auto* fc =
        dynamic_cast<vanetza::dcc::FlowControl*>(req);

    if (!fc) {
        return 0;
    }

    int size = fc->get_size(
        vanetza::access::AccessCategory::VO);

    if (tc >= 1) {

        size *= 2;

        size += fc->get_size(
            vanetza::access::AccessCategory::VI);
    }

    if (tc >= 2) {

        size *= 2;

        size += fc->get_size(
            vanetza::access::AccessCategory::BE);
    }

    if (tc >= 3) {

        size *= 2;

        size += fc->get_size(
            vanetza::access::AccessCategory::BK);
    }

    return size;
}

// --------------------------------------------------
// Average queue waiting time
// --------------------------------------------------

double PeriodicService::getWq(int channel, int tc)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    if (!network) {
        return 0.0;
    }

    auto* req =
        network->getDccEntity().getRequestInterface();

    auto* fc =
        dynamic_cast<vanetza::dcc::FlowControl*>(req);

    if (!fc) {
        return 0.0;
    }

    return fc->get_average_tx_interval(
        getAccessCategory(tc)) / 1000.0;
}

// --------------------------------------------------
// Set average interval
// --------------------------------------------------

void PeriodicService::setAverage(
    int channel, int tc, double interval)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    if (!network) {
        return;
    }

    auto* req =
        network->getDccEntity().getRequestInterface();

    auto* fc =
        dynamic_cast<vanetza::dcc::FlowControl*>(req);

    if (fc) {
        fc->set_average_interval(
            getAccessCategory(tc),
            interval);
    }
}

// --------------------------------------------------
// Last transmission interval
// --------------------------------------------------

double PeriodicService::getLastInterval(int channel, int tc)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    if (!network) {
        return 0.0;
    }

    auto* req =
        network->getDccEntity().getRequestInterface();

    auto* fc =
        dynamic_cast<vanetza::dcc::FlowControl*>(req);

    if (!fc) {
        return 0.0;
    }

    return fc->get_last_tx_interval(
        getAccessCategory(tc)) / 1000.0;
}

// --------------------------------------------------
// Last transmission timestamp
// --------------------------------------------------

double PeriodicService::getLastTxT(int channel, int tc)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    if (!network) {
        return 0.0;
    }

    auto* req =
        network->getDccEntity().getRequestInterface();

    auto* fc =
        dynamic_cast<vanetza::dcc::FlowControl*>(req);

    if (!fc) {
        return 0.0;
    }

    double value =
        fc->get_last_tx_t(getAccessCategory(tc));

    return value < 0.0 ? 0.0 : value;
}

// --------------------------------------------------
// Channel busy ratio
// --------------------------------------------------

double PeriodicService::getCbr(int channel)
{
    auto& networks =
        getFacilities().get_const<NetworkInterfaceTable>();

    auto network = networks.select(channel);

    if (!network) {
        return -100.0;
    }

    const auto& dccEntity =
        network->getDccEntity();

    return dccEntity.getChannelLoad().value();
}

} // namespace artery
