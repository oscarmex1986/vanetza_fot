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
    static int recFlagFlow = 0;
    static const simsignal_t scSignalCamReceived = cComponent::registerSignal("CamReceived");
    Define_Module(PeriodicService)
    static const char* REC_FILE = "RecFlow.csv";
    static const char* SENT_FILE = "SentFlowCh.csv";
    static const char* TRIGGER_FILE = "MessageTriggerFlowCLR.csv";
    static constexpr vanetza::ItsAid periodicServiceAid = 16481;

    PeriodicService::PeriodicService() {
        if (recFlagFlow == 0) {
            FILE* file = fopen(REC_FILE, "w");
            if (file) { fprintf(file, "nodeName,timestamp,messageID,channel,size,e2e,rxLatitude,rxLongitude\n"); fclose(file); }
            file = fopen(SENT_FILE, "w");
            if (file) { fprintf(file, "nodeName,ch180,ch172,ch176,Triggered,Discarded,avgPlace\n"); fclose(file); }
            file = fopen(TRIGGER_FILE, "w");
            if (file) {
                fprintf(file, "nodeName,timestamp,messageID,180,172,176,Selected,tgo,"
                              "Wq_180,Wq_172,Wq_176,Lq_180,Lq_172,Lq_176,"
                              "ltx_180,lrq_180,ltx_172,lrq_172,ltx_176,lrq_176,txLatitude,txLongitude\n");
                fclose(file);
            }
            recFlagFlow = 1;
        }
        lastChannel = 0;
        roundRobin = 0;
        mFlowActive = false;
        mFlowChannel = -1;
    }
    PeriodicService::~PeriodicService() {
        cancelAndDelete(m_startFlowMsg);
        cancelAndDelete(m_sendMsg);
        cancelAndDelete(m_endFlowMsg);
    }
    void PeriodicService::initialize() {
        ItsG5Service::initialize();
        subscribe(scSignalCamReceived);
        m_startFlowMsg = new cMessage("Start Flow");
        m_sendMsg = new cMessage("Send Flow Packet");
        m_endFlowMsg = new cMessage("End Flow");
        mWarmupTime = par("warmupTime");
        mWarmupTime += uniform(0.025,1.0);
        mMeanFlowInterval = par("meanFlowInterval");
        mFlowDuration = par("flowDuration");
        mMessageInterval = par("messageInterval");
        tcPrim = par("tcPrimary");
        tcAlt = par("tcAlternate");
        if (tcPrim < 0 || tcPrim > 3 || tcAlt < 0 || tcAlt > 3)
            throw cRuntimeError("Traffic classes must be between 0 and 3");
        if (mWarmupTime < SIMTIME_ZERO || mMeanFlowInterval <= SIMTIME_ZERO ||
            mFlowDuration <= SIMTIME_ZERO || mMessageInterval <= SIMTIME_ZERO)
            throw cRuntimeError("Invalid flow timing parameters");
        mAliSelection = par("aliSelection");
        if (mAliSelection < 0 || mAliSelection > 9) mAliSelection = 0;
        mSeqFillTh = par("seqFillThreshold");
        mCasfTh = par("casfThreshold");
        queueTrigger = par("queueFactor");
        mdcPolicy = par("handlingPolicy");
        occPolicy = par("occPolicy");
        recTime = par("recTime");
        packetSize = par("messageSize");
        cModule* dccEntity = getModuleByPath("^.^.vanetza[0].dcc");
        if (!dccEntity) throw cRuntimeError("DCC module not found");
        dccQueueLength = dccEntity->par("queueLength");
        roundRobin = intuniform(0, 1);
        EV_INFO << "PeriodicService initialized\n";
        scheduleAt(std::max(simTime() + uniform(0.025,1.0), mWarmupTime), m_startFlowMsg);
        mFlowChannel = -1;
    }
    void PeriodicService::handleMessage(cMessage* msg) {
        if (msg == m_startFlowMsg) {
            if (mFlowChannel == -1 && !mFlowActive &&
                simTime() == std::max(SIMTIME_ZERO, mWarmupTime)) {
                mFlowChannel = 0;
                scheduleNextFlow();
                return;
            }
            startFlow();
        } else if (msg == m_sendMsg) {
            if (mFlowActive && simTime() < mFlowEndTime) {
                sendFlow(simTime(), mFlowChannel);
                SimTime nextTime = simTime() + mMessageInterval;
                if (nextTime < mFlowEndTime) scheduleAt(nextTime, m_sendMsg);
            }
        } else if (msg == m_endFlowMsg) endFlow();
    }
    void PeriodicService::scheduleNextFlow() {
        double waitingTime = exponential(mMeanFlowInterval.dbl());
        waitingTime = std::max(waitingTime, 0.000001);
        scheduleAt(simTime() + SimTime(waitingTime), m_startFlowMsg);
    }
    void PeriodicService::startFlow() {
        if (mFlowActive) return;
        mFlowStartTime = simTime();
        mFlowEndTime = mFlowStartTime + mFlowDuration;
        mFlowChannel = selectFlowChannel();
        ++countDesired;
        if (mFlowChannel == -1) {
            ++genCh[3];
            EV_INFO << "Flow discarded at " << simTime() << "\n";
            scheduleNextFlow();
            return;
        }
        mFlowActive = true;
        EV_INFO << "Flow started at " << simTime() << " on channel " << mFlowChannel << "\n";
        scheduleAt(simTime(), m_sendMsg);
        scheduleAt(mFlowEndTime, m_endFlowMsg);
    }
    void PeriodicService::endFlow() {
        if (!mFlowActive) return;
        mFlowActive = false;
        EV_INFO << "Flow ended at " << simTime() << " on channel " << mFlowChannel << "\n";
        scheduleNextFlow();
    }
    int PeriodicService::selectFlowChannel() {
        std::vector<int> candidates;
        double clrLimit = par("clrLimit");
        const auto allowedChannels = getFacilities().get_const<MultiChannelPolicy>().allChannels(periodicServiceAid);
        for (int channel : {180, 172, 176}) {
            const bool allowed = std::find(allowedChannels.begin(), allowedChannels.end(), channel) != allowedChannels.end();
            if (allowed && (occPolicy != 1 || getCbr(channel) < clrLimit)) candidates.push_back(channel);
        }
        if (candidates.empty()) { selch = -1; return -1; }
        int selected = -1;
        switch (mAliSelection) {
            case 0: selected = loadBalancing(candidates); break;
            case 1: selected = seqFillCBR(candidates); break;
            case 2: selected = calis(candidates); break;
            case 3: selected = casf(candidates); break;
            case 4: selected = minCBR(candidates); break;
            case 5: selected = minTRC(candidates); break;
            case 6: selected = casfCLR(candidates); break;
            case 7: selected = minWq(candidates); break;
            case 8: selected = qalis(candidates); break;
            case 9: selected = decasf(candidates); break;
        }
        selch = selected == 180 ? 0 : selected == 172 ? 1 : selected == 176 ? 2 : -1;
        return selch < 0 ? -1 : selected;
    }
    int PeriodicService::trafficClassForChannel(int channel) const {
        return channel == 180 ? tcPrim : tcAlt;
    }
    int PeriodicService::loadBalancing(std::vector<int> channels) {
        if (channels.empty()) return -1;
        int n = static_cast<int>(channels.size());
        int selected = channels[roundRobin % n];
        ++roundRobin;
        lastChannel = selected;
        return selected;
    }
    int PeriodicService::minCBR(std::vector<int> channels) {
        if (channels.empty()) return -1;
        double minimum = std::numeric_limits<double>::max();
        std::vector<int> best;
        for (int channel : channels) {
            double value = getCbr(channel);
            if (value < minimum) { minimum = value; best.clear(); best.push_back(channel); }
            else if (value == minimum) best.push_back(channel);
        }
        return best[intuniform(0, static_cast<int>(best.size()) - 1)];
    }
    int PeriodicService::minTRC(std::vector<int> channels) {
        if (channels.empty()) return -1;
        double minimum = std::numeric_limits<double>::max();
        std::vector<int> best;
        for (int channel : channels) {
            double value = genInterval(channel, trafficClassForChannel(channel)).dbl();
            if (value < minimum) { minimum = value; best.clear(); best.push_back(channel); }
            else if (value == minimum) best.push_back(channel);
        }
        return best[intuniform(0, static_cast<int>(best.size()) - 1)];
    }
    int PeriodicService::calis(std::vector<int> channels) {
        if (channels.empty()) return -1;
        double minimum = std::numeric_limits<double>::max();
        double minimumCBR = std::numeric_limits<double>::max();
        std::vector<int> best;
        for (int channel : channels) {
            int tc = trafficClassForChannel(channel);
            double interval = genInterval(channel, tc).dbl();
            double value = (getQueueOccupancy(channel, tc) + 1.0) * interval + genGot(channel, tc).dbl();
            double cbr = getCbr(channel);
            if (value < minimum || (value == minimum && cbr < minimumCBR)) {
                minimum = value; minimumCBR = cbr; best.clear(); best.push_back(channel);
            } else if (value == minimum && cbr == minimumCBR) best.push_back(channel);
        }
        return best[intuniform(0, static_cast<int>(best.size()) - 1)];
    }
    int PeriodicService::qalis(std::vector<int> channels) {
        if (channels.empty()) return -1;
        double minimum = std::numeric_limits<double>::max();
        double minimumCBR = std::numeric_limits<double>::max();
        std::vector<int> best;
        for (int channel : channels) {
            int tc = trafficClassForChannel(channel);
            double interval = genInterval(channel, tc).dbl();
            double value = (getWeighedQueueOccupancy(channel, tc) + 1.0) * interval + genGot(channel, tc).dbl();
            double cbr = getCbr(channel);
            if (value < minimum || (value == minimum && cbr < minimumCBR)) {
                minimum = value; minimumCBR = cbr; best.clear(); best.push_back(channel);
            } else if (value == minimum && cbr == minimumCBR) best.push_back(channel);
        }
        return best[intuniform(0, static_cast<int>(best.size()) - 1)];
    }
    int PeriodicService::minWq(std::vector<int> channels) {
        if (channels.empty()) return -1;
        double minimum = std::numeric_limits<double>::max();
        double minimumCBR = std::numeric_limits<double>::max();
        std::vector<int> best;
        for (int channel : channels) {
            int index = channel == 180 ? 0 : channel == 172 ? 1 : 2;
            double lastGeneration = lastGen[index][0];
            int tc = trafficClassForChannel(channel);
            int waiting = getTCOccupancy(channel, tc);
            double wq = getWq(channel, tc);
            double timeSinceTx = simTime().dbl() - getLastTxT(channel, tc);
            double timeSinceGeneration = simTime().dbl() - lastGeneration;
            double interval = genInterval(channel, tc).dbl();
            double availableRate = interval > 0.0 ? 1.0 / interval : 0.0;
            double value;
            if (timeSinceTx > timeSinceGeneration) {
                if (waiting == 0 && availableRate > 2.0) {
                    value = interval; setAverage(channel, tc, value);
                } else value = waiting * wq;
            } else if (waiting > 0) value = waiting * wq;
            else {
                value = wq;
                if (availableRate > 2.0) { value = interval; setAverage(channel, tc, value); }
            }
            double cbr = getCbr(channel);
            if (value < minimum || (value == minimum && cbr < minimumCBR)) {
                minimum = value; minimumCBR = cbr; best.clear(); best.push_back(channel);
            } else if (value == minimum && cbr == minimumCBR) best.push_back(channel);
        }
        return best[intuniform(0, static_cast<int>(best.size()) - 1)];
    }
    int PeriodicService::seqFillCBR(std::vector<int> channels) {
        if (channels.empty()) return -1;
        if (getCbr(channels[0]) <= mSeqFillTh) return channels[0];
        for (size_t i = 1; i < channels.size(); ++i)
            if (getCbr(channels[i]) < mSeqFillTh) return channels[i];
        if (mdcPolicy == 1) return -1;
        if (mdcPolicy == 2) return minCBR(channels);
        return channels[intuniform(0, static_cast<int>(channels.size()) - 1)];
    }
    int PeriodicService::casf(std::vector<int> channels) {
        if (channels.empty()) return -1;
        auto estimatedDelay = [this](int channel) {
            int tc = trafficClassForChannel(channel);
            double interval = genInterval(channel, tc).dbl();
            return (getQueueOccupancy(channel, tc) + 1.0) * interval + genGot(channel, tc).dbl();
        };
        if (estimatedDelay(channels[0]) <= mCasfTh) return channels[0];
        for (size_t i = 1; i < channels.size(); ++i)
            if (estimatedDelay(channels[i]) < mCasfTh) return channels[i];
        if (mdcPolicy == 1) return -1;
        if (mdcPolicy == 2) return minCBR(channels);
        return channels[intuniform(0, static_cast<int>(channels.size()) - 1)];
    }
    int PeriodicService::decasf(std::vector<int> channels) {
        if (channels.empty()) return -1;
        auto acceptable = [this](int channel) {
            int tc = trafficClassForChannel(channel);
            double interval = genInterval(channel, tc).dbl();
            double estimated = (getQueueOccupancy(channel, tc) + 1.0) * interval + genGot(channel, tc).dbl();
            return estimated <= dccQueueLength * interval;
        };
        if (acceptable(channels[0])) return channels[0];
        for (size_t i = 1; i < channels.size(); ++i)
            if (acceptable(channels[i])) return channels[i];
        if (mdcPolicy == 1) return -1;
        if (mdcPolicy == 2) return minCBR(channels);
        return channels[intuniform(0, static_cast<int>(channels.size()) - 1)];
    }
    int PeriodicService::casfCLR(std::vector<int> channels) {
        if (channels.empty()) return -1;
        double threshold = dccQueueLength * queueTrigger;
        if (getCbr(channels[0]) <= mSeqFillTh &&
            getQueueOccupancy(channels[0], trafficClassForChannel(channels[0])) <= threshold)
            return channels[0];
        for (size_t i = 1; i < channels.size(); ++i)
            if (getCbr(channels[i]) < mSeqFillTh &&
                getQueueOccupancy(channels[i], trafficClassForChannel(channels[i])) <= threshold)
                return channels[i];
        if (mdcPolicy == 1) return -1;
        if (mdcPolicy == 2) return minCBR(channels);
        return channels[intuniform(0, static_cast<int>(channels.size()) - 1)];
    }
    void PeriodicService::sendFlow(const SimTime& T_now, int selectedChannel) {
        if (selectedChannel != 180 && selectedChannel != 172 && selectedChannel != 176) return;
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(selectedChannel);
        if (!network) throw cRuntimeError("Network interface not found for channel %d", selectedChannel);
        const int tc = trafficClassForChannel(selectedChannel);
        btp::DataRequestB req;
        req.destination_port = host_cast(getPortNumber(selectedChannel));
        req.gn.transport_type = geonet::TransportType::SHB;
        req.gn.traffic_class.tc_id(static_cast<unsigned>(tc));
        req.gn.communication_profile = geonet::CommunicationProfile::ITS_G5;
        req.gn.its_aid = periodicServiceAid;
        cPacket* packet = new cPacket("Flow Service Packet");
        packet->setByteLength(packetSize);
        int index = selectedChannel == 180 ? 0 : selectedChannel == 172 ? 1 : 2;
        ++genCh[index];
        avgQueuePlace += getQueueOccupancy(selectedChannel, tc) + 1.0;
        lastGen[index][0] = lastGen[index][1];
        lastGen[index][1] = T_now.dbl();
        if (simTime().dbl() >= recTime) {
            const auto& vdp = getFacilities().get_const<VehicleDataProvider>();
            double txLatitude = vdp.latitude() / vanetza::units::degree;
            double txLongitude = vdp.longitude() / vanetza::units::degree;
            FILE* file = fopen(TRIGGER_FILE, "a");
            if (file) {
                fprintf(file, "%s,%f,%ld,%f,%f,%f,%d,%f,%f,%f,%f,%d,%d,%d,%f,%f,%f,%f,%f,%f,%.9f,%.9f\n",
                    findHost()->getFullName(), T_now.dbl(), packet->getTreeId(),
                    getCbr(180), getCbr(172), getCbr(176), selectedChannel,
                    genGot(selectedChannel, tc).dbl(),
                    getWq(180, tcPrim), getWq(172, tcAlt), getWq(176, tcAlt),
                    getQueueOccupancy(180, tcPrim), getQueueOccupancy(172, tcAlt),
                    getQueueOccupancy(176, tcAlt),
                    getLastTxT(180, tcPrim), lastGen[0][0],
                    getLastTxT(172, tcAlt), lastGen[1][0],
                    getLastTxT(176, tcAlt), lastGen[2][0], txLatitude, txLongitude);
                fclose(file);
            }
        }
        request(req, packet, network.get());
    }
    void PeriodicService::indicate(const btp::DataIndication&, cPacket* packet, const NetworkInterface& net) {
        Enter_Method("indicate");
        if (packet->getByteLength() == packetSize && simTime().dbl() >= recTime) {
            const auto& vdp = getFacilities().get_const<VehicleDataProvider>();
            double rxLatitude = vdp.latitude() / vanetza::units::degree;
            double rxLongitude = vdp.longitude() / vanetza::units::degree;
            FILE* file = fopen(REC_FILE, "a");
            if (file) {
                fprintf(file, "%s,%f,%ld,%d,%d,%f,%.9f,%.9f\n",
                    findHost()->getFullName(), simTime().dbl(), packet->getTreeId(),
                    static_cast<int>(net.channel), packet->getByteLength(),
                    simTime().dbl() - packet->getCreationTime().dbl(), rxLatitude, rxLongitude);
                fclose(file);
            }
        }
        delete packet;
    }
    void PeriodicService::trigger() {
        Enter_Method("trigger");
        // Flow generation is controlled exclusively by self-messages.
    }
    void PeriodicService::finish() {
        FILE* file = fopen(SENT_FILE, "a");
        if (file) {
            int total = genCh[0] + genCh[1] + genCh[2];
            double averagePlace = total > 0 ? avgQueuePlace / total : 0.0;
            fprintf(file, "%s,%d,%d,%d,%d,%d,%f\n", findHost()->getFullName(),
                genCh[0], genCh[1], genCh[2], countDesired, genCh[3], averagePlace);
            fclose(file);
        }
        ItsG5Service::finish();
    }
    void PeriodicService::receiveSignal(cComponent*, simsignal_t signal, cObject*, cObject*) {
        Enter_Method("receiveSignal");
        if (signal == scSignalCamReceived) {
            auto& vehicle = getFacilities().get_const<traci::VehicleController>();
            EV_INFO << "Vehicle " << vehicle.getVehicleId() << " received a CAM\n";
        }
    }
    SimTime PeriodicService::genInterval(int channel, int tc) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        auto* trc = network ? network->getDccEntity().getTransmitRateThrottle() : nullptr;
        if (!trc) throw cRuntimeError("No DCC TRC found for channel %d", channel);
        vanetza::Clock::duration interval;
        switch (tc) {
            case 0: { vanetza::dcc::TransmissionLite tx(vanetza::dcc::Profile::DP0, 0); interval = trc->interval(tx); break; }
            case 1: { vanetza::dcc::TransmissionLite tx(vanetza::dcc::Profile::DP1, 0); interval = trc->interval(tx); break; }
            case 2: { vanetza::dcc::TransmissionLite tx(vanetza::dcc::Profile::DP2, 0); interval = trc->interval(tx); break; }
            default: { vanetza::dcc::TransmissionLite tx(vanetza::dcc::Profile::DP3, 0); interval = trc->interval(tx); break; }
        }
        return SimTime(std::chrono::duration_cast<std::chrono::milliseconds>(interval).count(), SIMTIME_MS);
    }
    SimTime PeriodicService::genGot(int channel, int tc) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        auto* trc = network ? network->getDccEntity().getTransmitRateThrottle() : nullptr;
        if (!trc) throw cRuntimeError("No DCC TRC found for channel %d", channel);
        vanetza::Clock::duration interval;
        switch (tc) {
            case 0: { vanetza::dcc::TransmissionLite tx(vanetza::dcc::Profile::DP0, 0); interval = trc->delay(tx); break; }
            case 1: { vanetza::dcc::TransmissionLite tx(vanetza::dcc::Profile::DP1, 0); interval = trc->delay(tx); break; }
            case 2: { vanetza::dcc::TransmissionLite tx(vanetza::dcc::Profile::DP2, 0); interval = trc->delay(tx); break; }
            default: { vanetza::dcc::TransmissionLite tx(vanetza::dcc::Profile::DP3, 0); interval = trc->delay(tx); break; }
        }
        return SimTime(std::chrono::duration_cast<std::chrono::milliseconds>(interval).count(), SIMTIME_MS);
    }
    static vanetza::access::AccessCategory getAccessCategory(int tc) {
        switch (tc) {
            case 0: return vanetza::access::AccessCategory::VO;
            case 1: return vanetza::access::AccessCategory::VI;
            case 2: return vanetza::access::AccessCategory::BE;
            default: return vanetza::access::AccessCategory::BK;
        }
    }
    int PeriodicService::getQueueOccupancy(int channel, int tc) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        if (!network) return 0;
        auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(network->getDccEntity().getRequestInterface());
        if (!fc) return 0;
        int size = fc->get_size(vanetza::access::AccessCategory::VO);
        if (tc >= 1) size += fc->get_size(vanetza::access::AccessCategory::VI);
        if (tc >= 2) size += fc->get_size(vanetza::access::AccessCategory::BE);
        if (tc >= 3) size += fc->get_size(vanetza::access::AccessCategory::BK);
        return size;
    }
    int PeriodicService::getTCOccupancy(int channel, int tc) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        if (!network) return 0;
        auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(network->getDccEntity().getRequestInterface());
        return fc ? fc->get_size(getAccessCategory(tc)) : 0;
    }
    int PeriodicService::getWeighedQueueOccupancy(int channel, int tc) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        if (!network) return 0;
        auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(network->getDccEntity().getRequestInterface());
        if (!fc) return 0;
        int size = fc->get_size(vanetza::access::AccessCategory::VO);
        if (tc >= 1) size = size * 2 + fc->get_size(vanetza::access::AccessCategory::VI);
        if (tc >= 2) size = size * 2 + fc->get_size(vanetza::access::AccessCategory::BE);
        if (tc >= 3) size = size * 2 + fc->get_size(vanetza::access::AccessCategory::BK);
        return size;
    }
    double PeriodicService::getWq(int channel, int tc) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        if (!network) return 0.0;
        auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(network->getDccEntity().getRequestInterface());
        return fc ? fc->get_average_tx_interval(getAccessCategory(tc)) / 1000.0 : 0.0;
    }
    void PeriodicService::setAverage(int channel, int tc, double interval) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        if (!network) return;
        auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(network->getDccEntity().getRequestInterface());
        if (fc) fc->set_average_interval(getAccessCategory(tc), interval);
    }
    double PeriodicService::getLastInterval(int channel, int tc) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        if (!network) return 0.0;
        auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(network->getDccEntity().getRequestInterface());
        return fc ? fc->get_last_tx_interval(getAccessCategory(tc)) / 1000.0 : 0.0;
    }
    double PeriodicService::getLastTxT(int channel, int tc) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        if (!network) return 0.0;
        auto* fc = dynamic_cast<vanetza::dcc::FlowControl*>(network->getDccEntity().getRequestInterface());
        if (!fc) return 0.0;
        double value = fc->get_last_tx_t(getAccessCategory(tc));
        return value < 0.0 ? 0.0 : value;
    }
    double PeriodicService::getCbr(int channel) {
        auto& networks = getFacilities().get_const<NetworkInterfaceTable>();
        auto network = networks.select(channel);
        return network ? network->getDccEntity().getChannelLoad().value() : -100.0;
    }
} // namespace artery
