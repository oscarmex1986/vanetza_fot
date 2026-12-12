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

#ifndef PERIODICSERVICE_H_
#define PERIODICSERVICE_H_

#include "artery/application/ItsG5Service.h"
#include "artery/application/NetworkInterface.h"
#include "artery/application/ItsG5BaseService.h"
#include "artery/application/CaService.h"
#include "artery/utility/Channel.h"
#include "artery/utility/Geometry.h"

#include <vanetza/asn1/cam.hpp>
#include <vanetza/btp/data_interface.hpp>
#include <vanetza/units/angle.hpp>
#include <vanetza/units/velocity.hpp>

#include <omnetpp/simtime.h>
#include <vector>

namespace artery
{

class PeriodicService : public ItsG5Service
{
public:

    PeriodicService();
    ~PeriodicService();

    void indicate(
        const vanetza::btp::DataIndication&,
        omnetpp::cPacket*,
        const NetworkInterface&
    ) override;

    void trigger() override;

    void receiveSignal(
        omnetpp::cComponent*,
        omnetpp::simsignal_t,
        omnetpp::cObject*,
        omnetpp::cObject*
    ) override;

    // DCC information
    int getQueueOccupancy(int channel, int tc);
    int getWeighedQueueOccupancy(int channel, int tc);
    int getTCOccupancy(int channel, int tc);

    double getWq(int channel, int tc);
    double getLastInterval(int channel, int tc);
    double getLastTxT(int channel, int tc);
    double getCbr(int channel);

    omnetpp::SimTime genInterval(int channel, int tc);
    omnetpp::SimTime genGot(int channel, int tc);

    void setAverage(int channel, int tc, double interval);

protected:

    void initialize() override;
    void finish() override;
    void handleMessage(omnetpp::cMessage*) override;

private:

    // --------------------------------------------------
    // Flow scheduling
    // --------------------------------------------------

    // Starts a new flow and selects its channel
    void startFlow();

    // Ends the current flow and schedules the next one
    void endFlow();

    // Generates a message within the current flow
    void sendFlow(const omnetpp::SimTime&, int);

    // Selects a channel at the beginning of each flow
    int selectFlowChannel();

    // Schedules the next flow after an exponential delay
    void scheduleNextFlow();

    // Self-message used to start flows
    omnetpp::cMessage* m_startFlowMsg = nullptr;

    // Self-message used to generate packets within a flow
    omnetpp::cMessage* m_sendMsg = nullptr;

    // Self-message used to end flows
    omnetpp::cMessage* m_endFlowMsg = nullptr;

    // --------------------------------------------------
    // Configurable flow parameters
    // --------------------------------------------------

    // Simulation warmup time
    omnetpp::SimTime mWarmupTime;

    // Mean exponential waiting time between flows
    omnetpp::SimTime mMeanFlowInterval;

    // Duration of each flow
    omnetpp::SimTime mFlowDuration;

    // Time between consecutive messages within a flow
    omnetpp::SimTime mMessageInterval;

    // Traffic class used for flow messages (DP0-DP3)
    int mFlowTrafficClass = 0;

    // --------------------------------------------------
    // Current flow state
    // --------------------------------------------------

    // Indicates whether a flow is currently active
    bool mFlowActive = false;

    // Channel selected for the current flow
    // Only 172 and 176 are allowed
    int mFlowChannel = -1;

    // Start and end timestamps of the current flow
    omnetpp::SimTime mFlowStartTime;
    omnetpp::SimTime mFlowEndTime;

    // --------------------------------------------------
    // Channel selection parameters
    // --------------------------------------------------

    int mAliSelection = 0;

    double mSeqFillTh = 0.50;
    double mCasfTh = 0.300;

    int packetSize = 160;

    double recTime = 0.0;

    // Traffic class used by channel-selection algorithms
    int tcAlt = 0;

    // --------------------------------------------------
    // Channel selection algorithms
    // --------------------------------------------------

    int calis(std::vector<int>);
    int casf(std::vector<int>);
    int casfCLR(std::vector<int>);
    int loadBalancing(std::vector<int>);
    int seqFillCBR(std::vector<int>);
    int minCBR(std::vector<int>);
    int minTRC(std::vector<int>);
    int minWq(std::vector<int>);
    int qalis(std::vector<int>);
    int decasf(std::vector<int>);

    // --------------------------------------------------
    // Channel selection state
    // --------------------------------------------------

    int lastChannel = 0;
    long roundRobin = 0;

    // Channel indices:
    // 0 = 180 (unused for flow transmission)
    // 1 = 172
    // 2 = 176
    // 3 = discarded
    int genCh[4] = {0, 0, 0, 0};

    double lastGen[3][2] = {};

    int selch = -1;
    int seltc = 0;

    // --------------------------------------------------
    // Statistics
    // --------------------------------------------------

    double avgQueuePlace = 0.0;

    int countDesired = 0;
    int countSent = 0;

    // --------------------------------------------------
    // DCC configuration
    // --------------------------------------------------

    double queueTrigger = 0.8;

    int dccQueueLength = 0;

    int mdcPolicy = 0;
    int occPolicy = 0;

};

} // namespace artery

#endif /* PERIODICSERVICE_H_ */
