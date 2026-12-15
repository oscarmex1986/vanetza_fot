#ifndef ARTERY_UWBRADIODRIVER_H
#define ARTERY_UWBRADIODRIVER_H

#include "artery/nic/RadioDriverBase.h"

namespace inet {
class IdealMac;
}

namespace artery
{

class UwbRadioDriver : public RadioDriverBase
{
public:
    int numInitStages() const override;
    void initialize(int stage) override;

protected:
    void handleMessage(omnetpp::cMessage*) override;
    void handleDataRequest(omnetpp::cMessage*) override;
    void handleDataIndication(omnetpp::cMessage*);

private:
    inet::IdealMac* mLinkLayer = nullptr;
};

} // namespace artery

#endif /* ARTERY_UWBRADIODRIVER_H */
