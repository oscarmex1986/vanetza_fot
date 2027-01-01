//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//

package artery.application;

simple PeriodicService like ItsG5Service
{
    parameters:

        // Recording start time
        double recTime @unit(s) = default(180.0s);

        // --------------------------------------------------
        // Flow generation parameters
        // --------------------------------------------------

        // No flows are generated before this time
        double warmupTime @unit(s) = default(210.0s);

        // Mean exponential waiting time between flows
        double meanFlowInterval @unit(s) = default(10.0s);

        // Duration of each flow
        double flowDuration @unit(s) = default(5s);

        // Interval between consecutive messages within a flow
        double messageInterval @unit(s) = default(0.050s);

        // Message size in bytes
        int messageSize = default(160);

        // Traffic class used on channel 180
        // 0: DP0
        // 1: DP1
        // 2: DP2
        // 3: DP3
        int tcPrimary = default(3);

        // Traffic class used on channels 172 and 176
        int tcAlternate = default(0);

        // --------------------------------------------------
        // Channel selection parameters
        // Channel 180 uses tcPrimary; channels 172 and 176 use tcAlternate
        // One channel is selected at the beginning of each flow
        // All messages within the flow use that channel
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
        // Channel occupancy policy
        // --------------------------------------------------

        // Maximum allowed channel load ratio
        double clrLimit = default(0.68);

        // 0: Use channel regardless of CLR
        // 1: Exclude channels exceeding clrLimit
        int occPolicy = default(0);

        // --------------------------------------------------
        // Handling policy when selection conditions fail
        // --------------------------------------------------

        // 0: Select a random channel
        // 1: Discard the flow
        // 2: Select the channel with minimum CLR
        int handlingPolicy = default(0);
}
