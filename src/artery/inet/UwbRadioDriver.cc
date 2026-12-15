#include "artery/inet/UwbRadioDriver.h"
#include "artery/networking/GeoNetIndication.h"
#include "artery/networking/GeoNetRequest.h"
#include "artery/nic/RadioDriverProperties.h"
#include <inet/common/InitStages.h>
#include <inet/common/ModuleAccess.h>
#include <inet/linklayer/common/Ieee802Ctrl.h>
#include <inet/linklayer/ideal/IdealMac.h>

using namespace omnetpp;

namespace artery
{

Register_Class(UwbRadioDriver)

namespace {

vanetza::MacAddress convert(const inet::MACAddress& mac)
{
    vanetza::MacAddress result;
    mac.getAddressBytes(result.octets.data());
    return result;
}

inet::MACAddress convert(const vanetza::MacAddress& mac)
{
    inet::MACAddress result;
    result.setAddressBytes(const_cast<uint8_t*>(mac.octets.data()));
    return result;
}

} // namespace

int UwbRadioDriver::numInitStages() const
{
    return inet::InitStages::NUM_INIT_STAGES;
}

void UwbRadioDriver::initialize(int stage)
{
    if (stage == inet::INITSTAGE_LOCAL) {
        RadioDriverBase::initialize();
        cModule* host = inet::getContainingNode(this);
        mLinkLayer = inet::findModuleFromPar<inet::IdealMac>(par("macModule"), host);
    } else if (stage == inet::InitStages::INITSTAGE_LINK_LAYER_2) {
        if (!mLinkLayer->interfaceEntry) {
            throw cRuntimeError("UWB IdealMac interface is not initialized");
        }
        auto properties = new RadioDriverProperties();
        properties->LinkLayerAddress = convert(mLinkLayer->interfaceEntry->getMacAddress());
        properties->ServingChannel = par("servingChannel").intValue();
        indicateProperties(properties);
    }
}

void UwbRadioDriver::handleMessage(cMessage* msg)
{
    if (msg->getArrivalGate() == gate("lowerLayerIn")) {
        handleDataIndication(msg);
    } else {
        RadioDriverBase::handleMessage(msg);
    }
}

void UwbRadioDriver::handleDataRequest(cMessage* packet)
{
    auto request = check_and_cast<GeoNetRequest*>(packet->removeControlInfo());
    auto ctrl = new inet::Ieee802Ctrl();
    ctrl->setDest(convert(request->destination_addr));
    ctrl->setSourceAddress(convert(request->source_addr));
    packet->setControlInfo(ctrl);
    delete request;

    send(packet, "lowerLayerOut");
}

void UwbRadioDriver::handleDataIndication(cMessage* packet)
{
    auto* info = check_and_cast<inet::Ieee802Ctrl*>(packet->removeControlInfo());
    auto* indication = new GeoNetIndication();
    indication->source = convert(info->getSrc());
    indication->destination = convert(info->getDest());
    packet->setControlInfo(indication);
    delete info;

    indicateData(packet);
}

} // namespace artery
