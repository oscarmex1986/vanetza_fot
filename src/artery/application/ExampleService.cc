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

#include "ExampleService.h"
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

static int recFlagEs = 0;

static const simsignal_t scSignalCamReceived =
    cComponent::registerSignal("CamReceived");

Define_Module(ExampleService)

// --------------------------------------------------
// CSV files
// --------------------------------------------------

static const char* REC_FILE = "RecExa.csv";
static const char* SENT_FILE = "SentExaCh.csv";
static const char* TRIGGER_FILE = "MessageTriggerCLR.csv";

// --------------------------------------------------
// Constructor
// --------------------------------------------------

ExampleService::ExampleService()
{
    if (recFlagEs == 0) {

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

        recFlagEs = 1;
    }

    lastChannel = 0;
    roundRobin = 0;
}

// --------------------------------------------------
// Destructor
// --------------------------------------------------

ExampleService::~ExampleService()
{
    cancelAndDelete(m_self_msg);
}

// --------------------------------------------------
// Initialization
// --------------------------------------------------

void ExampleService::initialize()
{
    ItsG5Service::initialize();

    subscribe(scSignalCamReceived);

    m_self_msg = new cMessage("Example Service");

    // Message generation parameters
    genRate = par("genRate");
    packetSize = par("messageSize");

    // Initialize the first generation interval
    mGenExa = SimTime(
        std::min(1.0, std::max(genRate, 0.001))
    );

    mLastExaTimestamp = simTime();

    // Traffic classes
    tcPrim = par("tcPrimary");
    tcAlt = par("tcAlternate");

    if (tcPrim < 0 || tcPrim > 3 ||
        tcAlt < 0 || tcAlt > 3) {

        throw cRuntimeError(
            "Traffic classes must be between 0 and 3");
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

    // CAM service
    cModule* app = getParentModule();

    mCaService = dynamic_cast<CaService*>(
        app->getSubmodule("CaService")
    );

    if (!mCaService) {
        throw cRuntimeError("CaService module not found");
    }

    mRequestedCamRate =
        mCaService->getRequestedCamRate();

    mRequestedExaRate = 1.0;

    // DCC queue configuration
    cModule* dccEntity =
        getModuleByPath("^.^.vanetza[0].dcc");

    if (!dccEntity) {
        throw cRuntimeError("DCC module not found");
    }

    dccQueueLength = dccEntity->par("queueLength");

    // Random initial position for round robin
    roundRobin = intuniform(0, 2);

    EV_INFO << "ExampleService initialized\n";

    // Preserve original self-message
    scheduleAt(simTime() + 1.0, m_self_msg);
}

// --------------------------------------------------
// Self-message handling
// --------------------------------------------------

void ExampleService::handleMessage(cMessage* msg)
{
    if (msg == m_self_msg) {
        EV_INFO << "ExampleService self message\n";
    }
}

// --------------------------------------------------
// Trigger
// --------------------------------------------------

void ExampleService::trigger()
{
    Enter_Method("trigger");

    checkTriggeringConditions(simTime());
}

// --------------------------------------------------
// Message generation conditions
// --------------------------------------------------

void ExampleService::checkTriggeringConditions(
    const SimTime& T_now)
{
    const SimTime elapsed =
        T_now - mLastExaTimestamp;

    if (elapsed < mGenExa) {
        return;
    }

    // Requested generation rates
    mRequestedCamRate =
        mCaService->getRequestedCamRate();

    mRequestedExaRate =
        1.0 / mGenExa.dbl();

    // Available DCC transmission rate
    double availableRate =
        (1.0 / genInterval(180, tcPrim).dbl()) +
        (1.0 / genInterval(172, tcAlt).dbl()) +
        (1.0 / genInterval(176, tcAlt).dbl()) -
        mRequestedCamRate;

    bool decisionByRate =
        mRequestedExaRate < availableRate;

    int ratePolicy = par("ratePolicy");

    if (ratePolicy != 0 || decisionByRate) {

        // Select a channel independently
        // for every generated message
        int selectedChannel = selectChannel();

        sendExample(T_now, selectedChannel);

    } else {

        // Message generation suppressed by rate policy
        mLastExaTimestamp = T_now;

        // Sample the next generation interval
        genRate = par("genRate");

        mGenExa = SimTime(
            std::min(1.0, std::max(genRate, 0.001))
        );
    }
}

// --------------------------------------------------
// Channel selection
// --------------------------------------------------

int ExampleService::selectChannel()
{
    std::vector<int> candidateChannels;

    // Primary and alternate channels
    const int channels[3] = {180, 172, 176};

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

    // Maintain original statistics indexing
    if (selectedChannel == 180) {
        selch = 0;
    } else if (selectedChannel == 172) {
        selch = 1;
    } else if (selectedChannel == 176) {
        selch = 2;
    } else {
        selch = -1;
        selectedChannel = -1;
    }

    return selectedChannel;
}

// --------------------------------------------------
// Load balancing
// --------------------------------------------------

int ExampleService::loadBalancing(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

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

int ExampleService::minCBR(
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

int ExampleService::minTRC(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    double minimum =
        std::numeric_limits<double>::max();

    std::vector<int> best;

    for (int channel : candidateChannels) {

        int tc = channel == 180 ? tcPrim : tcAlt;

        double value =
            genInterval(channel, tc).dbl();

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

int ExampleService::calis(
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

        int tc = channel == 180 ? tcPrim : tcAlt;

        double interval =
            genInterval(channel, tc).dbl();

        double delay =
            genGot(channel, tc).dbl();

        double queue =
            getQueueOccupancy(channel, tc);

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

int ExampleService::qalis(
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

        int tc = channel == 180 ? tcPrim : tcAlt;

        double interval =
            genInterval(channel, tc).dbl();

        double delay =
            genGot(channel, tc).dbl();

        double queue =
            getWeighedQueueOccupancy(channel, tc);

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

int ExampleService::minWq(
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

        int tc = channel == 180 ? tcPrim : tcAlt;

        int index;

        if (channel == 180) {
            index = 0;
        } else if (channel == 172) {
            index = 1;
        } else {
            index = 2;
        }

        double lastGeneration = lastGen[index][0];

        int waiting =
            getTCOccupancy(channel, tc);

        double wq =
            getWq(channel, tc);

        double lastTx =
            getLastTxT(channel, tc);

        double timeSinceTx =
            simTime().dbl() - lastTx;

        double timeSinceGeneration =
            simTime().dbl() - lastGeneration;

        double interval =
            genInterval(channel, tc).dbl();

        double availableRate =
            interval > 0.0 ? 1.0 / interval : 0.0;

        double estimatedDelay;

        if (timeSinceTx > timeSinceGeneration) {

            if (waiting == 0 && availableRate > 2.0) {

                estimatedDelay = interval;

                setAverage(
                    channel,
                    tc,
                    estimatedDelay
                );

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
                        tc,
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

int ExampleService::seqFillCBR(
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

int ExampleService::casf(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    auto estimatedDelay = [this] (int channel ){

        int tc = channel == 180 ? tcPrim : tcAlt;

        double interval =
            genInterval(channel, tc).dbl();

        double delay =
            genGot(channel, tc).dbl();

        double queue =
            getQueueOccupancy(channel, tc);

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

int ExampleService::decasf(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    auto acceptable = [this](int channel) {

        int tc = channel == 180 ? tcPrim : tcAlt;

        double interval =
            genInterval(channel, tc).dbl();

        double delay =
            genGot(channel, tc).dbl();

        double queue =
            getQueueOccupancy(channel, tc);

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

int ExampleService::casfCLR(
    std::vector<int> candidateChannels)
{
    if (candidateChannels.empty()) {
        return -1;
    }

    int selected = candidateChannels[0];

    double queueThreshold =
        dccQueueLength * queueTrigger;

    int tc = selected == 180 ? tcPrim : tcAlt;

    if (getCbr(selected) <= mSeqFillTh &&
        getQueueOccupancy(selected, tc) <= queueThreshold) {

        return selected;
    }

    for (size_t i = 1; i < candidateChannels.size(); i++) {

        int channel = candidateChannels[i];

        tc = channel == 180 ? tcPrim : tcAlt;

        if (getCbr(channel) < mSeqFillTh &&
            getQueueOccupancy(channel, tc) <= queueThreshold) {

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
// Send ExampleService packet
// --------------------------------------------------

void ExampleService::sendExample(
    const SimTime& T_now,
    int selectedChannel)
{
    countDesired++;

    // Discarded message
    if (selectedChannel == -1) {

        genCh[3]++;

        mLastExaTimestamp = T_now;

        genRate = par("genRate");

        mGenExa = SimTime(
            std::min(1.0, std::max(genRate, 0.001))
        );

        return;
    }

    if (selectedChannel != 180 &&
        selectedChannel != 172 &&
        selectedChannel != 176) {

        throw cRuntimeError(
            "Invalid channel %d", selectedChannel);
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

    // Select traffic class
    seltc = selectedChannel == 180 ? tcPrim : tcAlt;

    btp::DataRequestB req;

    req.destination_port =
        host_cast(getPortNumber(selectedChannel));

    req.gn.transport_type =
        geonet::TransportType::SHB;

    req.gn.traffic_class.tc_id(
        static_cast<unsigned>(seltc)
    );

    req.gn.communication_profile =
        geonet::CommunicationProfile::ITS_G5;

    req.gn.its_aid = example_its_aid;

    cPacket* packet =
        new cPacket("Example Service Packet");

    packet->setByteLength(packetSize);

    // Statistics indexing
    int index;

    if (selectedChannel == 180) {
        index = 0;
    } else if (selectedChannel == 172) {
        index = 1;
    } else {
        index = 2;
    }

    genCh[index]++;

    avgQueuePlace +=
        getQueueOccupancy(selectedChannel, seltc) + 1.0;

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

                genGot(selectedChannel, seltc).dbl(),

                getWq(180, tcPrim),
                getWq(172, tcAlt),
                getWq(176, tcAlt),

                getQueueOccupancy(180, tcPrim),
                getQueueOccupancy(172, tcAlt),
                getQueueOccupancy(176, tcAlt),

                getLastTxT(180, tcPrim),
                lastGen[0][0],

                getLastTxT(172, tcAlt),
                lastGen[1][0],

                getLastTxT(176, tcAlt),
                lastGen[2][0]
            );

            fclose(file);
        }
    }

    // Send packet through selected interface
    request(req, packet, network.get());

    // Update generation timestamp
    mLastExaTimestamp = T_now;

    // Sample next exponential interval
    genRate = par("genRate");

    mGenExa = SimTime(
        std::min(1.0, std::max(genRate, 0.001))
    );
}

// --------------------------------------------------
// Receive packet
// --------------------------------------------------

void ExampleService::indicate(
    const btp::DataIndication& ind,
    cPacket* packet,
    const NetworkInterface& net)
{
    Enter_Method("indicate");

    if (packet->getByteLength() == packetSize) {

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
// Finish
// --------------------------------------------------

void ExampleService::finish()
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

void ExampleService::receiveSignal(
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

SimTime ExampleService::genInterval(int channel, int tc)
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

SimTime ExampleService::genGot(int channel, int tc)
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

int ExampleService::getQueueOccupancy(int channel, int tc)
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

int ExampleService::getTCOccupancy(int channel, int tc)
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

int ExampleService::getWeighedQueueOccupancy(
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

double ExampleService::getWq(int channel, int tc)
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

void ExampleService::setAverage(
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
            interval
        );
    }
}

// --------------------------------------------------
// Last transmission interval
// --------------------------------------------------

double ExampleService::getLastInterval(int channel, int tc)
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

double ExampleService::getLastTxT(int channel, int tc)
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

double ExampleService::getCbr(int channel)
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
