package com.graphhopper.routing.util.parsers;

import com.graphhopper.reader.ReaderWay;
import com.graphhopper.routing.ev.DecimalEncodedValue;
import com.graphhopper.routing.ev.EdgeIntAccess;
import com.graphhopper.routing.ev.MaxSpeed;
import com.graphhopper.routing.util.FerrySpeedCalculator;
import com.graphhopper.routing.util.PriorityCode;
import com.graphhopper.storage.IntsRef;

import java.util.*;

import static com.graphhopper.routing.util.PriorityCode.*;
import static com.graphhopper.routing.util.parsers.AbstractAccessParser.INTENDED;

public abstract class BikeCommonPriorityParser implements TagParser {
    private static final List<String> CYCLEWAY_KEYS = List.of("cycleway", "cycleway:left", "cycleway:both", "cycleway:right");
    private static final Set<String> CYCLEWAY_LANE_VALUES = Set.of("lane", "opposite_track", "shared_lane", "share_busway", "shoulder");

    // rare use case when a bicycle lane has access tag
    private static final List<String> CYCLEWAY_BICYCLE_KEYS = List.of("cycleway:bicycle", "cycleway:both:bicycle", "cycleway:left:bicycle", "cycleway:right:bicycle");

    // pushing section highways are parts where you need to get off your bike and push it
    protected final Set<String> pushingSectionsHighways = new HashSet<>();
    protected final Set<String> preferHighwayTags = new HashSet<>();
    protected final Map<String, PriorityCode> avoidHighwayTags = new HashMap<>();
    protected final DecimalEncodedValue priorityEnc;
    protected final Set<String> goodSurface = Set.of("paved", "asphalt", "concrete");

    // This is the specific bicycle class
    private String classBicycleKey;

    protected BikeCommonPriorityParser(DecimalEncodedValue priorityEnc) {
        this.priorityEnc = priorityEnc;

        addPushingSection("footway");
        addPushingSection("pedestrian");
        addPushingSection("steps");
        addPushingSection("platform");

        avoidHighwayTags.put("motorway", REACH_DESTINATION);
        avoidHighwayTags.put("motorway_link", REACH_DESTINATION);
        avoidHighwayTags.put("trunk", REACH_DESTINATION);
        avoidHighwayTags.put("trunk_link", REACH_DESTINATION);
        avoidHighwayTags.put("secondary", AVOID);
        avoidHighwayTags.put("secondary_link", AVOID);
        avoidHighwayTags.put("bridleway", AVOID);
    }

    @Override
    public void handleWayTags(int edgeId, EdgeIntAccess edgeIntAccess, ReaderWay way, IntsRef relationFlags) {
        String highwayValue = way.getTag("highway");
        if (highwayValue == null && !FerrySpeedCalculator.isFerry(way)) return;

        WeightedPriority weightToPrio = new WeightedPriority();
        collect(way, isBikeDesignated(way), weightToPrio);

        // pick priority with the biggest order value
        double prio = PriorityCode.getValue(weightToPrio.prio.getValue());
        priorityEnc.setDecimal(false, edgeId, edgeIntAccess, prio);
    }

    // Conversion of class value to priority. See http://wiki.openstreetmap.org/wiki/Class:bicycle
    PriorityCode convertClassValueToPriority(String tagvalue) {
        try {
            return switch (Integer.parseInt(tagvalue)) {
                case 3 -> BEST;
                case 2 -> VERY_NICE;
                case 1 -> PREFER;
                case -1 -> AVOID;
                case -2 -> BAD;
                case -3 -> REACH_DESTINATION;
                default -> UNCHANGED;
            };
        } catch (NumberFormatException e) {
            return UNCHANGED;
        }
    }

    /**
     * @param weightToPrio associates a weight with the priority. The highest weight wins, which allows
     *                     subclasses to 'insert' more important priorities as well as overwrite determined priorities.
     */
    void collect(ReaderWay way, boolean bikeDesignated, WeightedPriority weightToPrio) {
        String highway = way.getTag("highway");
        if (bikeDesignated) {
            boolean isGoodSurface = way.getTag("tracktype", "").equals("grade1") || goodSurface.contains(way.getTag("surface", ""));
            if ("path".equals(highway) || "track".equals(highway) && isGoodSurface)
                weightToPrio.put(100d, VERY_NICE);
            else
                weightToPrio.put(100d, PREFER);
        }

        double maxSpeed = Math.max(OSMMaxSpeedParser.parseMaxSpeed(way, false), OSMMaxSpeedParser.parseMaxSpeed(way, true));
        boolean highSpeed = maxSpeed != MaxSpeed.MAXSPEED_MISSING && maxSpeed >= 71;
        if ("cycleway".equals(highway)) {
            if (way.hasTag("foot", INTENDED) && !way.hasTag("segregated", "yes"))
                weightToPrio.put(100d, PREFER);
            else
                weightToPrio.put(100d, VERY_NICE);
        } else if (preferHighwayTags.contains(highway) || maxSpeed <= 30) {
            if (!highSpeed) {
                weightToPrio.put(40d, SLIGHT_PREFER);
                if (way.hasTag("tunnel", INTENDED))
                    weightToPrio.put(40d, UNCHANGED);
            }
        } else if (avoidHighwayTags.containsKey(highway) || highSpeed && !"track".equals(highway)) {
            PriorityCode priorityCode = avoidHighwayTags.getOrDefault(highway, AVOID);
            weightToPrio.put(50d, priorityCode);
            if (way.hasTag("tunnel", INTENDED)) {
                PriorityCode worse = priorityCode.worse().worse();
                weightToPrio.put(50d, worse == EXCLUDE ? REACH_DESTINATION : worse);
            }
        }

        if (way.hasTag("bicycle", "use_sidepath")) {
            weightToPrio.put(100d, REACH_DESTINATION);
        } else if (way.hasTag("bicycle", "optional_sidepath")) {
            weightToPrio.put(100d, AVOID);
        }

        if (way.hasTag(CYCLEWAY_KEYS, "track")) {
            weightToPrio.put(100d, VERY_NICE);
        } else if (way.hasTag(CYCLEWAY_KEYS, CYCLEWAY_LANE_VALUES)) {
            PriorityCode current = weightToPrio.prio;
            if (current.getValue() < PREFER.getValue())
                weightToPrio.put(100d, current.better());
        } else if (pushingSectionsHighways.contains(highway) || "parking_aisle".equals(way.getTag("service"))) {
            PriorityCode pushingSectionPrio = SLIGHT_AVOID;
            if (way.hasTag("highway", "steps"))
                pushingSectionPrio = BAD;
            else if (way.hasTag("bicycle", "yes") || way.hasTag("bicycle", "permissive"))
                pushingSectionPrio = PREFER;
            else if (bikeDesignated)
                pushingSectionPrio = VERY_NICE;

            if (way.hasTag("foot", "yes") && !way.hasTag("segregated", "yes"))
                pushingSectionPrio = pushingSectionPrio.worse();

            weightToPrio.put(100d, pushingSectionPrio);
        }

        if (way.hasTag("railway", "tram"))
            weightToPrio.put(50d, AVOID_MORE);

        String classBicycleValue = way.getTag(classBicycleKey);
        if (classBicycleValue == null) classBicycleValue = way.getTag("class:bicycle");

        // We assume that humans are better in classifying preferences compared to our algorithm above
        if (classBicycleValue != null) {
            PriorityCode prio = convertClassValueToPriority(classBicycleValue);
            // do not overwrite a better priority with weight 100 (e.g. designated)
            if (weightToPrio.weight < 100 || weightToPrio.prio.getValue() < prio.getValue())
                weightToPrio.put(100d, prio);
        }
    }

    static boolean isBikeDesignated(ReaderWay way) {
        return way.hasTag("bicycle", "designated")
                || way.hasTag("bicycle", "official")
                || way.hasTag("segregated", "yes")
                || way.hasTag("bicycle_road", "yes")
                || way.hasTag("cyclestreet", "yes")
                || way.hasTag(CYCLEWAY_KEYS, "track")
                || way.hasTag(CYCLEWAY_BICYCLE_KEYS, "designated");
    }

    void addPushingSection(String highway) {
        pushingSectionsHighways.add(highway);
    }

    void setSpecificClassBicycle(String subkey) {
        classBicycleKey = "class:bicycle:" + subkey;
    }

    public final DecimalEncodedValue getPriorityEnc() {
        return priorityEnc;
    }
}
