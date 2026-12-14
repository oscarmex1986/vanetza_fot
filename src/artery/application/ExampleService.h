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

#ifndef EXAMPLESERVICE_H_
#define EXAMPLESERVICE_H_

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

class ExampleService : public ItsG5Service
{
public:

    ExampleService();
    ~ExampleService();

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

    // --------------------------------------------------
    // DCC information
    // --------------------------------------------------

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
    // Message generation
    // --------------------------------------------------

    // Checks whether a new message should be generated
    void checkTriggeringConditions(const omnetpp::SimTime&);

    // Generates and transmits an ExampleService message
    void sendExample(const omnetpp::SimTime&, int);

    // Selects a channel independently for each message
    int selectChannel();

    // Self-message retained from the original implementation
    omnetpp::cMessage* m_self_msg = nullptr;

    // --------------------------------------------------
    // Message generation parameters
    // --------------------------------------------------

    // Timestamp of the last generation attempt
    omnetpp::SimTime mLastExaTimestamp;

    // No example messages are generated before this time
    omnetpp::SimTime mWarmupTime;

    // Current inter-message generation interval
    omnetpp::SimTime mGenExa;

    // Exponentially distributed generation interval
    double genRate = 0.025;

    // Message size in bytes
    int packetSize = 320;

    // Recording start time
    double recTime = 0.0;

    // --------------------------------------------------
    // Traffic class configuration
    // --------------------------------------------------

    // Primary channel (180)
    int tcPrim = 3;

    // Alternate channels (172 and 176)
    int tcAlt = 0;

    // --------------------------------------------------
    // Channel selection parameters
    // --------------------------------------------------

    int mAliSelection = 2;

    double mSeqFillTh = 0.50;
    double mCasfTh = 0.300;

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
    // 0 = 180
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

    // --------------------------------------------------
    // CAM rate information
    // --------------------------------------------------

    CaService* mCaService = nullptr;

    double mRequestedCamRate = 0.0;
    double mRequestedExaRate = 0.0;
};

} // namespace artery

#endif /* EXAMPLESERVICE_H_ */
