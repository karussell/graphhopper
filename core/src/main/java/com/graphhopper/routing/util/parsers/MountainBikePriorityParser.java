package com.graphhopper.routing.util.parsers;

import com.graphhopper.reader.ReaderWay;
import com.graphhopper.routing.ev.*;

import static com.graphhopper.routing.ev.RouteNetwork.*;
import static com.graphhopper.routing.util.PriorityCode.*;

public class MountainBikePriorityParser extends BikeCommonPriorityParser {

    public MountainBikePriorityParser(EncodedValueLookup lookup) {
        this(lookup.getDecimalEncodedValue(VehiclePriority.key("mtb")));
    }

    protected MountainBikePriorityParser(DecimalEncodedValue priorityEnc) {
        super(priorityEnc);

        avoidHighwayTags.put("primary", BAD);
        avoidHighwayTags.put("primary_link", BAD);

        preferHighwayTags.add("road");
        preferHighwayTags.add("track");
        preferHighwayTags.add("path");
        preferHighwayTags.add("service");
        preferHighwayTags.add("tertiary");
        preferHighwayTags.add("tertiary_link");
        preferHighwayTags.add("residential");
        preferHighwayTags.add("unclassified");
        preferHighwayTags.add("cycleway");

        setSpecificClassBicycle("mtb");
    }

    @Override
    void collect(ReaderWay way, boolean bikeDesignated, WeightedPriority weightToPrio) {
        super.collect(way, bikeDesignated, weightToPrio);

        String highway = way.getTag("highway");
        if ("track".equals(highway)) {
            String trackType = way.getTag("tracktype");
            if ("grade1".equals(trackType) || goodSurface.contains(way.getTag("surface","")))
                weightToPrio.put(50d, SLIGHT_PREFER);
            else if (trackType == null)
                weightToPrio.put(90d, PREFER);
            else if (trackType.startsWith("grade"))
                weightToPrio.put(100d, VERY_NICE);
        }
    }
}
