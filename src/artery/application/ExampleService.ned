//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//

package artery.application;

simple ExampleService like ItsG5Service
{
    parameters:

        // --------------------------------------------------
        // Recording parameters
        // --------------------------------------------------

        double recTime @unit(s) = default(180.0s);

        // No example messages are generated before this time
        double warmupTime @unit(s) = default(180.0s);

        // --------------------------------------------------
        // Message generation parameters
        // --------------------------------------------------

        // Exponentially distributed inter-message interval
        volatile double genRate = exponential(0.100);

        // Message size in bytes
        int messageSize = default(320);

        // --------------------------------------------------
        // Traffic class configuration
        // --------------------------------------------------

        // 0: DP0
        // 1: DP1
        // 2: DP2
        // 3: DP3

        // Primary channel (180)
        int tcPrimary = default(3);

        // Alternate channels (172 and 176)
        int tcAlternate = default(0);

        // --------------------------------------------------
        // Channel selection parameters
        // --------------------------------------------------

        // 0: Load Balancing
        // 1: CLR-based Sequential Filling
        // 2: CALIS
        // 3: Time-based CASF
        // 4: Minimum CLR
        // 5: Minimum TRC
        // 6: CLR-based CASF with queue factor
        // 7: Minimum average Wq
        // 8: CALIS with weighted queue occupancy
        // 9: Time-variant CASF

        int aliSelection = default(2);

        // CLR threshold for sequential filling
        double seqFillThreshold = default(0.50);

        // CASF delay threshold
        double casfThreshold @unit(s) = default(0.300s);

        // Queue occupancy factor
        double queueFactor = default(0.8);

        // --------------------------------------------------
        // Message generation rate policy
        // --------------------------------------------------

        // 0: Do not generate when available rate is insufficient
        // 1: Generate regardless of available rate
        int ratePolicy = default(1);

        // --------------------------------------------------
        // Channel occupancy policy
        // --------------------------------------------------

        // Maximum allowed channel load ratio
        double clrLimit = default(0.68);

        // 0: Use channel regardless of CLR
        // 1: Exclude channels exceeding clrLimit
        int occPolicy = default(0);

        // --------------------------------------------------
        // Handling policy
        // --------------------------------------------------

        // Applied when channel-selection conditions are not met
        // 0: Select a random channel
        // 1: Discard the message
        // 2: Select the channel with minimum CLR
        int handlingPolicy = default(0);
}
