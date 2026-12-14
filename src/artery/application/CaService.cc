/*
 * Artery V2X Simulation Framework
 * Copyright 2014-2019 Raphael Riebl et al.
 * Licensed under GPLv2, see COPYING file for detailed license and warranty terms.
 */
#include "artery/application/CaObject.h"
#include "artery/application/CaService.h"
#include "artery/application/Asn1PacketVisitor.h"
#include "artery/application/MultiChannelPolicy.h"
#include "artery/application/VehicleDataProvider.h"
#include "artery/utility/simtime_cast.h"
#include "veins/base/utils/Coord.h"
#include <boost/units/cmath.hpp>
#include <boost/units/systems/si/prefixes.hpp>
#include <omnetpp/cexception.h>
#include <vanetza/btp/ports.hpp>
#include <vanetza/dcc/transmission.hpp>
#include <vanetza/dcc/transmit_rate_control.hpp>
#include <vanetza/facilities/cam_functions.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

namespace artery {
using namespace omnetpp;

// Original research statistics and configuration.
int flag = 1;
int headerFlag = 1;
int flagCounter = 1;
int messageID;
static const int numCars = 4000 + 1;
static const int centralNode = 150;
long double lldm[numCars][2];
int messageCounter = 3;
long double xlima = 98603640;
long double xlimb = 98611880;
long double xlimc = 99128000;
long double xlimd = 99150360;
long double ylim = 5437300;
FILE* myfile;
FILE* myfile2;

auto microdegree = vanetza::units::degree * boost::units::si::micro;
auto decidegree = vanetza::units::degree * boost::units::si::deci;
auto degree_per_second = vanetza::units::degree / vanetza::units::si::second;
auto centimeter_per_second = vanetza::units::si::meter_per_second * boost::units::si::centi;
static const simsignal_t scSignalCamReceived = cComponent::registerSignal("CamReceived");
static const simsignal_t scSignalCamSent = cComponent::registerSignal("CamSent");
static const auto scLowFrequencyContainerInterval = std::chrono::milliseconds(500);

template<typename T, typename U>
long round(const boost::units::quantity<T>& q, const U& u)
{
    boost::units::quantity<U> v { q };
    return std::round(v.value());
}

// Haversine great-circle distance. Inputs are decimal degrees; result is metres.
static double geographicDistance(double lat1, double lon1, double lat2, double lon2)
{
    constexpr double radius = 6371000.0;
    constexpr double radians = 3.14159265358979323846 / 180.0;
    lat1 *= radians;
    lon1 *= radians;
    lat2 *= radians;
    lon2 *= radians;
    const double dlat = lat2 - lat1;
    const double dlon = lon2 - lon1;
    double a = std::pow(std::sin(dlat / 2.0), 2.0)
        + std::cos(lat1) * std::cos(lat2) * std::pow(std::sin(dlon / 2.0), 2.0);
    a = std::max(0.0, std::min(1.0, a));
    return 2.0 * radius * std::asin(std::sqrt(a));
}

// CAM position values use units of 10^-7 degrees, not microdegrees.
static double camDegrees(long double encoded)
{
    return static_cast<double>(encoded / 10000000.0L);
}

SpeedValue_t buildSpeedValue(const vanetza::units::Velocity& v)
{
    static const vanetza::units::Velocity lower { 0.0 * boost::units::si::meter_per_second };
    static const vanetza::units::Velocity upper { 163.82 * boost::units::si::meter_per_second };
    SpeedValue_t speed = SpeedValue_unavailable;
    if (v >= upper) speed = 16382;
    else if (v >= lower) speed = round(v, centimeter_per_second) * SpeedValue_oneCentimeterPerSec;
    return speed;
}

Define_Module(CaService)
CaService::CaService() :
    mGenCamMin { 100, SIMTIME_MS },
    mGenCamMax { 1000, SIMTIME_MS },
    mGenCam(mGenCamMax),
    mGenCamLowDynamicsCounter(0),
    mGenCamLowDynamicsLimit(3)
{
}

void CaService::initialize()
{
    ItsG5BaseService::initialize();
    mNetworkInterfaceTable = &getFacilities().get_const<NetworkInterfaceTable>();
    mVehicleDataProvider = &getFacilities().get_const<VehicleDataProvider>();
    mTimer = &getFacilities().get_const<Timer>();
    mLocalDynamicMap = &getFacilities().get_mutable<artery::LocalDynamicMap>();
    mLastCamTimestamp = simTime();
    mLastLowCamTimestamp = mLastCamTimestamp - artery::simtime_cast(scLowFrequencyContainerInterval);
    mGenCamMin = par("minInterval");
    mGenCamMax = par("maxInterval");
    mGenCam = mGenCamMax;
    tgoExtension = par("applyGot");
    mTriggerCompensation = par("triggerCompensation");
    mHeadingDelta = vanetza::units::Angle { par("headingDelta").doubleValue() * vanetza::units::degree };
    mPositionDelta = par("positionDelta").doubleValue() * vanetza::units::si::meter;
    mSpeedDelta = par("speedDelta").doubleValue() * vanetza::units::si::meter_per_second;
    mDccRestriction = par("withDccRestriction");
    mFixedRate = par("fixedRate");
    recTime = par("recTime");
    mPrimaryChannel = getFacilities().get_const<MultiChannelPolicy>().primaryChannel(vanetza::aid::CA);
    nodeName = findHost()->getFullName();
    nodeName = &nodeName[5];
    std::string hostName(nodeName);
    hostName = hostName.substr(0, hostName.size() - 1);
    nodeIndex = std::stoi(hostName);
    if (headerFlag == 1) {
        myfile = fopen("RecCam.csv", "w");
        if (myfile) {
            fprintf(myfile, "nodeName, RxStationID, timestamp, TxStationID, messageID, distance\n");
            fclose(myfile);
        }
        myfile2 = fopen("SentCam.csv", "w");
        if (myfile2) {
            fprintf(myfile2, "nodeName, TxStationID, messageID, timestamp, T_elapsed, T_GO,x,y, delayDcc, T_GenCam, EarlyReq, CamType");
            for (int upper = 25; upper <= 1475; upper += 50)
                fprintf(myfile2, ", %dm", upper);
            fprintf(myfile2, "\n");
            fclose(myfile2);
        }
        headerFlag = 0;
    }

}

void CaService::trigger()
{
    Enter_Method("trigger");
    // Retain the existing LLDM encoding (10^-7 degrees).
    lldm[nodeIndex][0] = round(mVehicleDataProvider->longitude(), microdegree) * Longitude_oneMicrodegreeEast;
    lldm[nodeIndex][1] = round(mVehicleDataProvider->latitude(), microdegree) * Latitude_oneMicrodegreeNorth;
    checkTriggeringConditions(simTime());
}

void CaService::indicate(const vanetza::btp::DataIndication& ind, std::unique_ptr<vanetza::UpPacket> packet)
{
    Enter_Method("indicate");
    Asn1PacketVisitor<vanetza::asn1::Cam> visitor;
    const vanetza::asn1::Cam* cam = boost::apply_visitor(visitor, *packet);
    if (cam && cam->validate()) {
        CaObject obj = visitor.shared_wrapper;
        emit(scSignalCamReceived, &obj);
        mLocalDynamicMap->updateAwareness(obj);
        if (simTime().dbl() > recTime) {
            const vanetza::asn1::Cam& msg = obj.asn1();
            if (msg->header.messageID > 3) {
                const double rxLat = mVehicleDataProvider->latitude() / vanetza::units::degree;
                const double rxLon = mVehicleDataProvider->longitude() / vanetza::units::degree;
                const double txLat = camDegrees(msg->cam.camParameters.basicContainer.referencePosition.latitude);
                const double txLon = camDegrees(msg->cam.camParameters.basicContainer.referencePosition.longitude);
                const double separation = geographicDistance(rxLat, rxLon, txLat, txLon);
                myId = mVehicleDataProvider->station_id();
                myfile = fopen("RecCam.csv", "a");
                if (myfile) {
                    fprintf(myfile, "%s, %li, %f, %lu, %li, %.6f\n", findHost()->getFullName(),
                            myId, SIMTIME_DBL(simTime()), msg->header.stationID,
                            msg->header.messageID, separation);
                    fclose(myfile);
                }
            }
        }
    }
}

void CaService::checkTriggeringConditions(const SimTime& T_now)
{
    SimTime& T_GenCam = mGenCam;
    const SimTime& T_GenCamMin = mGenCamMin;
    const SimTime& T_GenCamMax = mGenCamMax;
    const SimTime T_GenCamDcc = mDccRestriction ? genCamDcc() : mGenCamMin;
    const SimTime T_elapsed = T_now - mLastCamTimestamp;
    const SimTime T_GO = whenWillGateOpen();
    mTCam = T_elapsed;
    mTGo = T_GO;
    if (T_elapsed < T_GenCamDcc) return;
    const bool dynamicsChanged = checkHeadingDelta() || checkPositionDelta() || checkSpeedDelta();

    if (!tgoExtension) {
        if (mFixedRate) {
            flagProcedence = 3;
            sendCam(T_now, T_elapsed);
        } else if (dynamicsChanged) {
            flagProcedence = 1;
            sendCam(T_now, T_elapsed);
            T_GenCam = std::min(T_elapsed, T_GenCamMax);
            mGenCamLowDynamicsCounter = 0;
        } else if (T_elapsed >= T_GenCam) {
            flagProcedence = 2;
            sendCam(T_now, T_elapsed);
            if (++mGenCamLowDynamicsCounter >= mGenCamLowDynamicsLimit)
                T_GenCam = T_GenCamMax;
        }
        return;
    }

    const bool gateOpeningSoon = T_GO >= SIMTIME_ZERO;
    if (mFixedRate) {
        if (gateOpeningSoon) {
            flagProcedence = 3;
            sendCam(T_now, T_elapsed);
            flagReqCam = 0;
        } else if (flagReqCam == 0) {
            mTReqCam = T_now;
            mLastReqPosition = mVehicleDataProvider->position();
            mLastReqSpeed = mVehicleDataProvider->speed();
            mLastReqHeading = mVehicleDataProvider->heading();
            flagReqCam = 2;
        }
        return;
    }

    if (flagReqCam == 1) {
        if (gateOpeningSoon) {
            flagProcedence = 1;
            sendCam(T_now, T_elapsed);
            mGenCamLowDynamicsCounter = 0;
            flagReqCam = 0;
        }
        return;
    }

    if (flagReqCam == 2) {
        if (T_elapsed >= mGenCam && gateOpeningSoon) {
            flagProcedence = 2;
            sendCam(T_now, T_elapsed);
            if (++mGenCamLowDynamicsCounter >= mGenCamLowDynamicsLimit)
                mGenCam = T_GenCamMax;
            flagReqCam = 0;
        }
        return;
    }

    if (dynamicsChanged) {
        if (gateOpeningSoon) {
            flagProcedence = 1;
            sendCam(T_now, T_elapsed);
            mGenCamLowDynamicsCounter = 0;
        } else {
            mTReqCam = T_now;
            mLastReqPosition = mVehicleDataProvider->position();
            mLastReqSpeed = mVehicleDataProvider->speed();
            mLastReqHeading = mVehicleDataProvider->heading();
            flagReqCam = 1;
        }
    } else if (T_elapsed >= mGenCam) {
        if (gateOpeningSoon) {
            flagProcedence = 2;
            sendCam(T_now, T_elapsed);
            if (++mGenCamLowDynamicsCounter >= mGenCamLowDynamicsLimit)
                mGenCam = T_GenCamMax;
        } else {
            mTReqCam = T_now;
            mLastReqPosition = mVehicleDataProvider->position();
            mLastReqSpeed = mVehicleDataProvider->speed();
            mLastReqHeading = mVehicleDataProvider->heading();
            flagReqCam = 2;
        }
    }
}

bool CaService::checkHeadingDelta() const
{
    return !vanetza::facilities::similar_heading(mLastCamHeading, mVehicleDataProvider->heading(), mHeadingDelta);
}
bool CaService::checkPositionDelta() const
{
    return distance(mLastCamPosition, mVehicleDataProvider->position()) > mPositionDelta;
}
bool CaService::checkSpeedDelta() const
{
    return abs(mLastCamSpeed - mVehicleDataProvider->speed()) > mSpeedDelta;
}

void CaService::sendCam(const SimTime& T_now, const SimTime& T_elapsed)
{
    uint16_t genDeltaTimeMod = countTaiMilliseconds(mTimer->getTimeFor(mVehicleDataProvider->updated()));
    auto cam = createCooperativeAwarenessMessage(*mVehicleDataProvider, genDeltaTimeMod, recTime);
    mLastCamPosition = mVehicleDataProvider->position();
    mLastCamSpeed = mVehicleDataProvider->speed();
    mLastCamHeading = mVehicleDataProvider->heading();
    mLastCamTimestamp = T_now;
    if (T_now - mLastLowCamTimestamp >= artery::simtime_cast(scLowFrequencyContainerInterval)) {
        addLowFrequencyContainer(cam, par("pathHistoryLength"));
        mLastLowCamTimestamp = T_now;
    }
    using namespace vanetza;
    btp::DataRequestB request;
    request.destination_port = btp::ports::CAM;
    request.gn.its_aid = aid::CA;
    request.gn.transport_type = geonet::TransportType::SHB;
    request.gn.maximum_lifetime = geonet::Lifetime { geonet::Lifetime::Base::One_Second, 1 };
    request.gn.traffic_class.tc_id(static_cast<unsigned>(dcc::Profile::DP2));
    request.gn.communication_profile = geonet::CommunicationProfile::ITS_G5;

    if (simTime().dbl() > recTime) {
        // The LLDM contains encoded 10^-7 degree coordinates.
        const double myLat = mVehicleDataProvider->latitude() / vanetza::units::degree;
        const double myLon = mVehicleDataProvider->longitude() / vanetza::units::degree;
        int bins[30] = {};
        // Exclude the transmitting vehicle explicitly rather than subtracting one.
        for (int i = 0; i < numCars; ++i) {
            if (i == nodeIndex) continue;
            const long double visitorX = lldm[i][0];
            const long double visitorY = lldm[i][1];
            // An LLDM entry of (0,0) denotes an uninitialized vehicle.
            if (visitorX == 0.0L && visitorY == 0.0L) continue;
            const double separation = geographicDistance(myLat, myLon,
                camDegrees(visitorY), camDegrees(visitorX));
            if (separation <= 25.0) ++bins[0];
            else if (separation <= 1475.0) {
                const int bin = static_cast<int>(std::ceil((separation - 25.0) / 50.0));
                if (bin >= 1 && bin < 30) ++bins[bin];
            }
        }
        myId = mVehicleDataProvider->station_id();
        myfile2 = fopen("SentCam.csv", "a");
        if (myfile2) {
            fprintf(myfile2, "%s, %li, %i, %f, %f, %f, %Lf, %Lf, %f, %f, %i, %i",
                findHost()->getFullName(), myId, messageID, SIMTIME_DBL(T_now),
                SIMTIME_DBL(mTCam), SIMTIME_DBL(mTGo),
                static_cast<long double>(round(mVehicleDataProvider->longitude(), microdegree) * Longitude_oneMicrodegreeEast),
                static_cast<long double>(round(mVehicleDataProvider->latitude(), microdegree) * Latitude_oneMicrodegreeNorth),
                delayCamDcc, SIMTIME_DBL(mGenCam), flagReqCam, flagProcedence);
            for (int bin : bins) fprintf(myfile2, ", %i", bin);
            fprintf(myfile2, "\n");
            fclose(myfile2);
        }
    }
    CaObject obj(std::move(cam));
    emit(scSignalCamSent, &obj);
    using CamByteBuffer = convertible::byte_buffer_impl<asn1::Cam>;
    std::unique_ptr<geonet::DownPacket> payload { new geonet::DownPacket() };
    std::unique_ptr<convertible::byte_buffer> buffer { new CamByteBuffer(obj.shared_ptr()) };
    payload->layer(OsiLayer::Application) = std::move(buffer);
    this->request(request, std::move(payload));
    if (flagReqCam > 0) {
        if (flagProcedence == 1 || flagProcedence == 3)
            mGenCam = std::min(T_elapsed - (T_now - mTReqCam), mGenCamMax);
        mLastCamTimestamp = mTReqCam;
        mLastCamPosition = mLastReqPosition;
        mLastCamSpeed = mLastReqSpeed;
        mLastCamHeading = mLastReqHeading;
    } else if (flagProcedence == 1) {
        mGenCam = std::min(T_elapsed, mGenCamMax);
    } else if (flagProcedence == 3) {
        mGenCam = std::min(T_elapsed, mGenCamMax);
    }
}

double CaService::getRequestedCamRate() const
{
    const double period = mGenCam.dbl();
    return period <= 0.0 ? 0.0 : 1.0 / period;
}
SimTime CaService::genCamDcc()
{
    auto netifc = mNetworkInterfaceTable->select(mPrimaryChannel);
    vanetza::dcc::TransmitRateThrottle* trc = netifc ? netifc->getDccEntity().getTransmitRateThrottle() : nullptr;
    if (!trc) throw cRuntimeError("No DCC TRC found for CA's primary channel %i", mPrimaryChannel);
    static const vanetza::dcc::TransmissionLite ca_tx(vanetza::dcc::Profile::DP2, 0);
    vanetza::Clock::duration interval = trc->interval(ca_tx);
    SimTime dcc { std::chrono::duration_cast<std::chrono::milliseconds>(interval).count(), SIMTIME_MS };
    delayCamDcc = SIMTIME_DBL(dcc);
    return std::min(mGenCamMax, std::max(mGenCamMin, dcc));
}
SimTime CaService::whenWillGateOpen()
{
    auto netifc = mNetworkInterfaceTable->select(mPrimaryChannel);
    vanetza::dcc::TransmitRateThrottle* trc = netifc ? netifc->getDccEntity().getTransmitRateThrottle() : nullptr;
    if (!trc) throw cRuntimeError("No DCC TRC found for CA's primary channel %i", mPrimaryChannel);
    static const vanetza::dcc::TransmissionLite ca_tx(vanetza::dcc::Profile::DP2, 0);
    vanetza::Clock::duration delay = trc->delay(ca_tx);
    SimTime dccDelay = artery::simtime_cast(delay);
    dccDelay = mTriggerCompensation - dccDelay;
    return dccDelay;
}

vanetza::asn1::Cam createCooperativeAwarenessMessage(const VehicleDataProvider& vdp, uint16_t genDeltaTime, double recTime)
{
    vanetza::asn1::Cam message;
    ItsPduHeader_t& header = (*message).header;
    header.protocolVersion = 2;
    long double myX = round(vdp.longitude(), microdegree) * Longitude_oneMicrodegreeEast;
    long double myY = round(vdp.latitude(), microdegree) * Latitude_oneMicrodegreeNorth;
    if (simTime().dbl() > recTime) {
        header.messageID = messageCounter;
        messageID = messageCounter;
        ++messageCounter;
    } else {
        header.messageID = ItsPduHeader__messageID_cam;
        messageID = header.messageID;
    }
    header.stationID = vdp.station_id();
    CoopAwareness_t& cam = (*message).cam;
    cam.generationDeltaTime = genDeltaTime * GenerationDeltaTime_oneMilliSec;
    BasicContainer_t& basic = cam.camParameters.basicContainer;
    HighFrequencyContainer_t& hfc = cam.camParameters.highFrequencyContainer;
    basic.stationType = StationType_passengerCar;
    basic.referencePosition.altitude.altitudeValue = AltitudeValue_unavailable;
    basic.referencePosition.altitude.altitudeConfidence = AltitudeConfidence_unavailable;
    basic.referencePosition.longitude = round(vdp.longitude(), microdegree) * Longitude_oneMicrodegreeEast;
    basic.referencePosition.latitude = round(vdp.latitude(), microdegree) * Latitude_oneMicrodegreeNorth;
    basic.referencePosition.positionConfidenceEllipse.semiMajorOrientation = HeadingValue_unavailable;
    basic.referencePosition.positionConfidenceEllipse.semiMajorConfidence = SemiAxisLength_unavailable;
    basic.referencePosition.positionConfidenceEllipse.semiMinorConfidence = SemiAxisLength_unavailable;
    hfc.present = HighFrequencyContainer_PR_basicVehicleContainerHighFrequency;
    BasicVehicleContainerHighFrequency& bvc = hfc.choice.basicVehicleContainerHighFrequency;
    bvc.heading.headingValue = round(vdp.heading(), decidegree);
    bvc.heading.headingConfidence = HeadingConfidence_equalOrWithinOneDegree;
    bvc.speed.speedValue = buildSpeedValue(vdp.speed());
    bvc.speed.speedConfidence = SpeedConfidence_equalOrWithinOneCentimeterPerSec * 3;
    bvc.driveDirection = vdp.speed().value() >= 0.0 ? DriveDirection_forward : DriveDirection_backward;
    const double lonAccelValue = vdp.acceleration() / vanetza::units::si::meter_per_second_squared;
    if (lonAccelValue >= -160.0 && lonAccelValue <= 161.0)
        bvc.longitudinalAcceleration.longitudinalAccelerationValue = lonAccelValue * LongitudinalAccelerationValue_pointOneMeterPerSecSquaredForward;
    else
        bvc.longitudinalAcceleration.longitudinalAccelerationValue = LongitudinalAccelerationValue_unavailable;
    bvc.longitudinalAcceleration.longitudinalAccelerationConfidence = AccelerationConfidence_unavailable;
    bvc.curvature.curvatureValue = abs(vdp.curvature() / vanetza::units::reciprocal_metre) * 10000.0;
    if (bvc.curvature.curvatureValue >= 1023) bvc.curvature.curvatureValue = 1023;
    bvc.curvature.curvatureConfidence = CurvatureConfidence_unavailable;
    bvc.curvatureCalculationMode = CurvatureCalculationMode_yawRateUsed;
    bvc.yawRate.yawRateValue = round(vdp.yaw_rate(), degree_per_second) * YawRateValue_degSec_000_01ToLeft * 100.0;
    if (bvc.yawRate.yawRateValue < -32766 || bvc.yawRate.yawRateValue > 32766)
        bvc.yawRate.yawRateValue = YawRateValue_unavailable;
    bvc.vehicleLength.vehicleLengthValue = VehicleLengthValue_unavailable;
    bvc.vehicleLength.vehicleLengthConfidenceIndication = VehicleLengthConfidenceIndication_noTrailerPresent;
    bvc.vehicleWidth = VehicleWidth_unavailable;
    std::string error;
    if (!message.validate(error)) throw cRuntimeError("Invalid High Frequency CAM: %s", error.c_str());
    return message;
}
void addLowFrequencyContainer(vanetza::asn1::Cam& message, unsigned pathHistoryLength)
{
    if (pathHistoryLength > 40) {
        EV_WARN << "path history can contain 40 elements at maximum";
        pathHistoryLength = 40;
    }
    LowFrequencyContainer_t*& lfc = message->cam.camParameters.lowFrequencyContainer;
    lfc = vanetza::asn1::allocate<LowFrequencyContainer_t>();
    lfc->present = LowFrequencyContainer_PR_basicVehicleContainerLowFrequency;
    BasicVehicleContainerLowFrequency& bvc = lfc->choice.basicVehicleContainerLowFrequency;
    bvc.vehicleRole = VehicleRole_default;
    bvc.exteriorLights.buf = static_cast<uint8_t*>(vanetza::asn1::allocate(1));
    assert(nullptr != bvc.exteriorLights.buf);
    bvc.exteriorLights.size = 1;
    bvc.exteriorLights.buf[0] |= 1 << (7 - ExteriorLights_daytimeRunningLightsOn);
    for (unsigned i = 0; i < pathHistoryLength; ++i) {
        PathPoint* pathPoint = vanetza::asn1::allocate<PathPoint>();
        pathPoint->pathDeltaTime = vanetza::asn1::allocate<PathDeltaTime_t>();
        *(pathPoint->pathDeltaTime) = (i + 1) * PathDeltaTime_tenMilliSecondsInPast * 10;
        pathPoint->pathPosition.deltaLatitude = DeltaLatitude_unavailable;
        pathPoint->pathPosition.deltaLongitude = DeltaLongitude_unavailable;
        pathPoint->pathPosition.deltaAltitude = DeltaAltitude_unavailable;
        ASN_SEQUENCE_ADD(&bvc.pathHistory, pathPoint);
    }
    std::string error;
    if (!message.validate(error)) throw cRuntimeError("Invalid Low Frequency CAM: %s", error.c_str());
}
} // namespace artery
