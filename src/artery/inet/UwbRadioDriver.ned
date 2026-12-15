package artery.inet;

import artery.nic.IRadioDriver;

simple UwbRadioDriver like IRadioDriver
{
    parameters:
        @class(UwbRadioDriver);
        @signal[ChannelLoad](type=double);
        string macModule;
        string radioModule;
        int servingChannel = default(186);

    gates:
        inout upperLayer;
        input lowerLayerIn @labels(Ieee802Ctrl/up);
        output lowerLayerOut @labels(Ieee802Ctrl/down);
        output properties;
}
