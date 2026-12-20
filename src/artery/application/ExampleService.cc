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
#include "artery/application/VehicleDataProvider.h"
#include <omnetpp/cpacket.h>
#include <vanetza/btp/data_request.hpp>
#include <vanetza/dcc/profile.hpp>
#include <vanetza/geonet/interface.hpp>
#include <vanetza/dcc/transmission.hpp>
#include <vanetza/dcc/transmit_rate_control.hpp>
#include <vanetza/dcc/flow_control.hpp>
#include <vanetza/units/angle.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

using namespace omnetpp;
using namespace vanetza;
namespace artery {
static bool csvInitialized = false;
static const simsignal_t scSignalCamReceived = cComponent::registerSignal("CamReceived");
static const char* REC_FILE = "RecExa.csv";
static const char* SENT_FILE = "SentExaCh.csv";
static const char* TRIGGER_FILE = "MessageTriggerCLR.csv";
static constexpr vanetza::ItsAid exampleServiceAid = 16480;
Define_Module(ExampleService)

static vanetza::access::AccessCategory accessCategory(int tc) {
    switch (tc) {
        case 0: return vanetza::access::AccessCategory::VO;
        case 1: return vanetza::access::AccessCategory::VI;
        case 2: return vanetza::access::AccessCategory::BE;
        default: return vanetza::access::AccessCategory::BK;
    }
}

ExampleService::ExampleService() {
    if (!csvInitialized) {
        FILE* f = fopen(REC_FILE, "w");
        if (f) { fprintf(f, "nodeName,timestamp,messageID,channel,size,e2e,rxLatitude,rxLongitude\n"); fclose(f); }
        f = fopen(SENT_FILE, "w");
        if (f) { fprintf(f, "nodeName,ch180,ch172,ch176,Triggered,Discarded,avgPlace\n"); fclose(f); }
        f = fopen(TRIGGER_FILE, "w");
        if (f) {
            fprintf(f, "nodeName,timestamp,messageID,180,172,176,Selected,tgo,"
                       "Wq_180,Wq_172,Wq_176,Lq_180,Lq_172,Lq_176,"
                       "ltx_180,lrq_180,ltx_172,lrq_172,ltx_176,lrq_176,txLatitude,txLongitude\n");
            fclose(f);
        }
        csvInitialized = true;
    }
}
ExampleService::~ExampleService() { cancelAndDelete(m_self_msg); }

void ExampleService::initialize() {
    ItsG5Service::initialize();
    subscribe(scSignalCamReceived);
    m_self_msg = new cMessage("Example Service");
    genRate = par("genRate");
    packetSize = par("messageSize");
    mGenExa = SimTime(std::min(1.0, std::max(genRate, 0.001)));
    mWarmupTime = par("warmupTime");
    if (mWarmupTime < SIMTIME_ZERO)
        throw cRuntimeError("warmupTime must not be negative");
    mLastExaTimestamp = simTime();
    tcPrim = par("tcPrimary");
    tcAlt = par("tcAlternate");
    if (tcPrim < 0 || tcPrim > 3 || tcAlt < 0 || tcAlt > 3)
        throw cRuntimeError("Traffic classes must be between 0 and 3");
    mAliSelection = par("aliSelection");
    if (mAliSelection < 0 || mAliSelection > 9) mAliSelection = 0;
    mSeqFillTh = par("seqFillThreshold");
    mCasfTh = par("casfThreshold");
    queueTrigger = par("queueFactor");
    mdcPolicy = par("handlingPolicy");
    occPolicy = par("occPolicy");
    recTime = par("recTime");
    auto* app = getParentModule();
    mCaService = dynamic_cast<CaService*>(app->getSubmodule("CaService"));
    if (!mCaService) throw cRuntimeError("CaService module not found");
    mRequestedCamRate = mCaService->getRequestedCamRate();
    mRequestedExaRate = 1.0;
    auto* dcc = getModuleByPath("^.^.vanetza[0].dcc");
    if (!dcc) throw cRuntimeError("DCC module not found");
    dccQueueLength = dcc->par("queueLength");
    roundRobin = intuniform(0, 2);
    scheduleAt(simTime() + 1.0, m_self_msg);
}
void ExampleService::handleMessage(cMessage* msg) {
    if (msg == m_self_msg) EV_INFO << "ExampleService self message\n";
}
void ExampleService::trigger() {
    Enter_Method("trigger");
    if (simTime() >= mWarmupTime) {
        checkTriggeringConditions(simTime());
    }
}
void ExampleService::checkTriggeringConditions(const SimTime& now) {
    if (now - mLastExaTimestamp < mGenExa) return;
    mRequestedCamRate = mCaService->getRequestedCamRate();
    mRequestedExaRate = 1.0 / mGenExa.dbl();
    double availableRate = 0.0;
    const auto allowedChannels = getFacilities().get_const<MultiChannelPolicy>().allChannels(exampleServiceAid);
    for (int channel : {180, 172, 176}) {
        if (std::find(allowedChannels.begin(), allowedChannels.end(), channel) != allowedChannels.end()) {
            const int tc = channel == 180 ? tcPrim : tcAlt;
            const double interval = genInterval(channel, tc).dbl();
            if (interval > 0.0) availableRate += 1.0 / interval;
        }
    }
    availableRate -= mRequestedCamRate;
    if (int(par("ratePolicy")) != 0 || mRequestedExaRate < availableRate) {
        sendExample(now, selectChannel());
    } else {
        mLastExaTimestamp = now;
        genRate = par("genRate");
        mGenExa = SimTime(std::min(1.0, std::max(genRate, 0.001)));
    }
}
int ExampleService::selectChannel() {
    std::vector<int> channels;
    const double limit = par("clrLimit");
    const auto allowedChannels = getFacilities().get_const<MultiChannelPolicy>().allChannels(exampleServiceAid);
    for (int channel : {180, 172, 176}) {
        const bool allowed = std::find(allowedChannels.begin(), allowedChannels.end(), channel) != allowedChannels.end();
        if (allowed && (occPolicy != 1 || getCbr(channel) < limit)) channels.push_back(channel);
    }
    int selected = -1;
    switch (mAliSelection) {
        case 0: selected = loadBalancing(channels); break;
        case 1: selected = seqFillCBR(channels); break;
        case 2: selected = calis(channels); break;
        case 3: selected = casf(channels); break;
        case 4: selected = minCBR(channels); break;
        case 5: selected = minTRC(channels); break;
        case 6: selected = casfCLR(channels); break;
        case 7: selected = minWq(channels); break;
        case 8: selected = qalis(channels); break;
        case 9: selected = decasf(channels); break;
    }
    selch = selected == 180 ? 0 : selected == 172 ? 1 : selected == 176 ? 2 : -1;
    return selch < 0 ? -1 : selected;
}
int ExampleService::loadBalancing(std::vector<int> channels) {
    if (channels.empty()) return -1;
    int selected = channels[roundRobin % channels.size()];
    ++roundRobin;
    lastChannel = selected;
    return selected;
}
// Pick the smallest score; break equal-score ties using CBR, then the OMNeT++ RNG.
static int chooseBest(ExampleService* self, const std::vector<int>& channels,
                      const std::vector<double>& scores, bool useCbr) {
    if (channels.empty()) return -1;
    double bestScore = std::numeric_limits<double>::max();
    double bestCbr = std::numeric_limits<double>::max();
    std::vector<int> ties;
    for (size_t i = 0; i < channels.size(); ++i) {
        double cbr = useCbr ? self->getCbr(channels[i]) : 0.0;
        if (scores[i] < bestScore || (scores[i] == bestScore && cbr < bestCbr)) {
            bestScore = scores[i]; bestCbr = cbr;
            ties.clear(); ties.push_back(channels[i]);
        } else if (scores[i] == bestScore && cbr == bestCbr) ties.push_back(channels[i]);
    }
    return ties[intuniform(self->getRNG(0),0, static_cast<int>(ties.size()) - 1)];
}
int ExampleService::minCBR(std::vector<int> channels) {
    std::vector<double> scores;
    for (int ch : channels) scores.push_back(getCbr(ch));
    return chooseBest(this,channels, scores, false);
}
int ExampleService::minTRC(std::vector<int> channels) {
    std::vector<double> scores;
    for (int ch : channels) scores.push_back(genInterval(ch, ch == 180 ? tcPrim : tcAlt).dbl());
    return chooseBest(this,channels, scores, false);
}
int ExampleService::calis(std::vector<int> channels) {
    std::vector<double> scores;
    for (int ch : channels) {
        int tc = ch == 180 ? tcPrim : tcAlt;
        scores.push_back((getQueueOccupancy(ch, tc) + 1.0) * genInterval(ch, tc).dbl() + genGot(ch, tc).dbl());
    }
    return chooseBest(this,channels, scores, true);
}
int ExampleService::qalis(std::vector<int> channels) {
    std::vector<double> scores;
    for (int ch : channels) {
        int tc = ch == 180 ? tcPrim : tcAlt;
        scores.push_back((getWeighedQueueOccupancy(ch, tc) + 1.0) * genInterval(ch, tc).dbl() + genGot(ch, tc).dbl());
    }
    return chooseBest(this,channels, scores, true);
}
int ExampleService::minWq(std::vector<int> channels) {
    std::vector<double> scores;
    for (int ch : channels) {
        int tc = ch == 180 ? tcPrim : tcAlt;
        int index = ch == 180 ? 0 : ch == 172 ? 1 : 2;
        int waiting = getTCOccupancy(ch, tc);
        double wq = getWq(ch, tc);
        double sinceTx = simTime().dbl() - getLastTxT(ch, tc);
        double sinceGen = simTime().dbl() - lastGen[index][0];
        double interval = genInterval(ch, tc).dbl();
        double rate = interval > 0 ? 1.0 / interval : 0.0;
        double score;
        if (sinceTx > sinceGen) {
            if (waiting == 0 && rate > 2.0) {
                score = interval;
                setAverage(ch, tc, score);
            } else score = waiting * wq;
        } else if (waiting > 0) score = waiting * wq;
        else {
            score = wq;
            if (rate > 2.0) { score = interval; setAverage(ch, tc, score); }
        }
        scores.push_back(score);
    }
    return chooseBest(this,channels, scores, true);
}
int ExampleService::seqFillCBR(std::vector<int> channels) {
    if (channels.empty()) return -1;
    if (getCbr(channels.front()) <= mSeqFillTh) return channels.front();
    for (size_t i = 1; i < channels.size(); ++i)
        if (getCbr(channels[i]) < mSeqFillTh) return channels[i];
    if (mdcPolicy == 1) return -1;
    if (mdcPolicy == 2) return minCBR(channels);
    return channels[intuniform(0, static_cast<int>(channels.size()) - 1)];
}
int ExampleService::casf(std::vector<int> channels) {
    if (channels.empty()) return -1;
    auto delay = [this](int ch) {
        int tc = ch == 180 ? tcPrim : tcAlt;
        return (getQueueOccupancy(ch, tc) + 1.0) * genInterval(ch, tc).dbl() + genGot(ch, tc).dbl();
    };
    if (delay(channels.front()) <= mCasfTh) return channels.front();
    for (size_t i = 1; i < channels.size(); ++i)
        if (delay(channels[i]) < mCasfTh) return channels[i];
    if (mdcPolicy == 1) return -1;
    if (mdcPolicy == 2) return minCBR(channels);
    return channels[intuniform(0, static_cast<int>(channels.size()) - 1)];
}
int ExampleService::decasf(std::vector<int> channels) {
    if (channels.empty()) return -1;
    auto acceptable = [this](int ch) {
        int tc = ch == 180 ? tcPrim : tcAlt;
        double interval = genInterval(ch, tc).dbl();
        return (getQueueOccupancy(ch, tc) + 1.0) * interval + genGot(ch, tc).dbl() <= dccQueueLength * interval;
    };
    if (acceptable(channels.front())) return channels.front();
    for (size_t i = 1; i < channels.size(); ++i)
        if (acceptable(channels[i])) return channels[i];
    if (mdcPolicy == 1) return -1;
    if (mdcPolicy == 2) return minCBR(channels);
    return channels[intuniform(0, static_cast<int>(channels.size()) - 1)];
}
int ExampleService::casfCLR(std::vector<int> channels) {
    if (channels.empty()) return -1;
    double threshold = dccQueueLength * queueTrigger;
    int first = channels.front();
    if (getCbr(first) <= mSeqFillTh && getQueueOccupancy(first, first == 180 ? tcPrim : tcAlt) <= threshold)
        return first;
    for (size_t i = 1; i < channels.size(); ++i) {
        int ch = channels[i];
        if (getCbr(ch) < mSeqFillTh && getQueueOccupancy(ch, ch == 180 ? tcPrim : tcAlt) <= threshold)
            return ch;
    }
    if (mdcPolicy == 1) return -1;
    if (mdcPolicy == 2) return minCBR(channels);
    return channels[intuniform(0, static_cast<int>(channels.size()) - 1)];
}

void ExampleService::sendExample(const SimTime& now, int channel) {
    ++countDesired;
    if (channel == -1) {
        ++genCh[3];
        mLastExaTimestamp = now;
        genRate = par("genRate");
        mGenExa = SimTime(std::min(1.0, std::max(genRate, 0.001)));
        return;
    }
    if (channel != 180 && channel != 172 && channel != 176)
        throw cRuntimeError("Invalid channel %d", channel);
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto network = networks.select(channel);
    if (!network) throw cRuntimeError("Network interface not found for channel %d", channel);
    seltc = channel == 180 ? tcPrim : tcAlt;
    btp::DataRequestB req;
    req.destination_port = host_cast(getPortNumber(channel));
    req.gn.transport_type = geonet::TransportType::SHB;
    req.gn.traffic_class.tc_id(static_cast<unsigned>(seltc));
    req.gn.communication_profile = geonet::CommunicationProfile::ITS_G5;
    req.gn.its_aid = exampleServiceAid;
    cPacket* packet = new cPacket("Example Service Packet");
    packet->setByteLength(packetSize);
    int index = channel == 180 ? 0 : channel == 172 ? 1 : 2;
    ++genCh[index];
    avgQueuePlace += getQueueOccupancy(channel, seltc) + 1.0;
    lastGen[index][0] = lastGen[index][1];
    lastGen[index][1] = now.dbl();
    if (simTime().dbl() >= recTime) {
        const auto& vdp = getFacilities().get_const<VehicleDataProvider>();
        const double txLatitude = vdp.latitude() / vanetza::units::degree;
        const double txLongitude = vdp.longitude() / vanetza::units::degree;
        FILE* f = fopen(TRIGGER_FILE, "a");
        if (f) {
            fprintf(f, "%s,%f,%ld,%f,%f,%f,%d,%f,%f,%f,%f,%d,%d,%d,%f,%f,%f,%f,%f,%f,%.9f,%.9f\n",
                findHost()->getFullName(), now.dbl(), packet->getTreeId(),
                getCbr(180), getCbr(172), getCbr(176), channel, genGot(channel, seltc).dbl(),
                getWq(180, tcPrim), getWq(172, tcAlt), getWq(176, tcAlt),
                getQueueOccupancy(180, tcPrim), getQueueOccupancy(172, tcAlt), getQueueOccupancy(176, tcAlt),
                getLastTxT(180, tcPrim), lastGen[0][0], getLastTxT(172, tcAlt), lastGen[1][0],
                getLastTxT(176, tcAlt), lastGen[2][0], txLatitude, txLongitude);
            fclose(f);
        }
    }
    request(req, packet, network.get());
    mLastExaTimestamp = now;
    genRate = par("genRate");
    mGenExa = SimTime(std::min(1.0, std::max(genRate, 0.001)));
}
void ExampleService::indicate(const btp::DataIndication&, cPacket* packet, const NetworkInterface& net) {
    Enter_Method("indicate");
    if (packet->getByteLength() == packetSize && simTime().dbl() >= recTime) {
        const auto& vdp = getFacilities().get_const<VehicleDataProvider>();
        const double rxLatitude = vdp.latitude() / vanetza::units::degree;
        const double rxLongitude = vdp.longitude() / vanetza::units::degree;
        FILE* f = fopen(REC_FILE, "a");
        if (f) {
            fprintf(f, "%s,%f,%ld,%d,%d,%f,%.9f,%.9f\n",
                findHost()->getFullName(), simTime().dbl(), packet->getTreeId(),
                static_cast<int>(net.channel), packet->getByteLength(),
                simTime().dbl() - packet->getCreationTime().dbl(), rxLatitude, rxLongitude);
            fclose(f);
        }
    }
    delete packet;
}
void ExampleService::finish() {
    FILE* f = fopen(SENT_FILE, "a");
    if (f) {
        int total = genCh[0] + genCh[1] + genCh[2];
        fprintf(f, "%s,%d,%d,%d,%d,%d,%f\n", findHost()->getFullName(),
                genCh[0], genCh[1], genCh[2], countDesired, genCh[3],
                total ? avgQueuePlace / total : 0.0);
        fclose(f);
    }
    ItsG5Service::finish();
}
void ExampleService::receiveSignal(cComponent*, simsignal_t signal, cObject*, cObject*) {
    Enter_Method("receiveSignal");
    if (signal == scSignalCamReceived) {
        auto& vehicle = getFacilities().get_const<traci::VehicleController>();
        EV_INFO << "Vehicle " << vehicle.getVehicleId() << " received a CAM\n";
    }
}
SimTime ExampleService::genInterval(int channel, int tc) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto network = networks.select(channel);
    auto* trc = network ? network->getDccEntity().getTransmitRateThrottle() : nullptr;
    if (!trc) throw cRuntimeError("No DCC TRC found for channel %d", channel);
    vanetza::dcc::Profile profile = tc == 0 ? vanetza::dcc::Profile::DP0 :
        tc == 1 ? vanetza::dcc::Profile::DP1 : tc == 2 ? vanetza::dcc::Profile::DP2 : vanetza::dcc::Profile::DP3;
    vanetza::dcc::TransmissionLite tx(profile, 0);
    auto interval = trc->interval(tx);
    return SimTime(std::chrono::duration_cast<std::chrono::milliseconds>(interval).count(), SIMTIME_MS);
}
SimTime ExampleService::genGot(int channel, int tc) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto network = networks.select(channel);
    auto* trc = network ? network->getDccEntity().getTransmitRateThrottle() : nullptr;
    if (!trc) throw cRuntimeError("No DCC TRC found for channel %d", channel);
    vanetza::dcc::Profile profile = tc == 0 ? vanetza::dcc::Profile::DP0 :
        tc == 1 ? vanetza::dcc::Profile::DP1 : tc == 2 ? vanetza::dcc::Profile::DP2 : vanetza::dcc::Profile::DP3;
    vanetza::dcc::TransmissionLite tx(profile, 0);
    auto interval = trc->delay(tx);
    return SimTime(std::chrono::duration_cast<std::chrono::milliseconds>(interval).count(), SIMTIME_MS);
}
int ExampleService::getQueueOccupancy(int channel, int tc) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto net = networks.select(channel);
    if (!net) return 0;
    auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(net->getDccEntity().getRequestInterface());
    if (!fc) return 0;
    int size = fc->get_size(vanetza::access::AccessCategory::VO);
    if (tc >= 1) size += fc->get_size(vanetza::access::AccessCategory::VI);
    if (tc >= 2) size += fc->get_size(vanetza::access::AccessCategory::BE);
    if (tc >= 3) size += fc->get_size(vanetza::access::AccessCategory::BK);
    return size;
}
int ExampleService::getTCOccupancy(int channel, int tc) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto net = networks.select(channel);
    if (!net) return 0;
    auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(net->getDccEntity().getRequestInterface());
    return fc ? fc->get_size(accessCategory(tc)) : 0;
}
int ExampleService::getWeighedQueueOccupancy(int channel, int tc) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto net = networks.select(channel);
    if (!net) return 0;
    auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(net->getDccEntity().getRequestInterface());
    if (!fc) return 0;
    int size = fc->get_size(vanetza::access::AccessCategory::VO);
    if (tc >= 1) size = size * 2 + fc->get_size(vanetza::access::AccessCategory::VI);
    if (tc >= 2) size = size * 2 + fc->get_size(vanetza::access::AccessCategory::BE);
    if (tc >= 3) size = size * 2 + fc->get_size(vanetza::access::AccessCategory::BK);
    return size;
}
double ExampleService::getWq(int channel, int tc) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto net = networks.select(channel);
    if (!net) return 0.0;
    auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(net->getDccEntity().getRequestInterface());
    return fc ? fc->get_average_tx_interval(accessCategory(tc)) / 1000.0 : 0.0;
}
void ExampleService::setAverage(int channel, int tc, double interval) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto net = networks.select(channel);
    if (!net) return;
    auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(net->getDccEntity().getRequestInterface());
    if (fc) fc->set_average_interval(accessCategory(tc), interval);
}
double ExampleService::getLastInterval(int channel, int tc) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto net = networks.select(channel);
    if (!net) return 0.0;
    auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(net->getDccEntity().getRequestInterface());
    return fc ? fc->get_last_tx_interval(accessCategory(tc)) / 1000.0 : 0.0;
}
double ExampleService::getLastTxT(int channel, int tc) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto net = networks.select(channel);
    if (!net) return 0.0;
    auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(net->getDccEntity().getRequestInterface());
    if (!fc) return 0.0;
    double value = fc->get_last_tx_t(accessCategory(tc));
    return value < 0.0 ? 0.0 : value;
}
double ExampleService::getCbr(int channel) {
    auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
    auto net = networks.select(channel);
    return net ? net->getDccEntity().getChannelLoad().value() : -100.0;
}
} // namespace artery
