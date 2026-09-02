package com.graphhopper.routing.util.parsers;

import com.graphhopper.routing.util.PriorityCode;

/**
 * Replaces the per-edge TreeMap<Double, PriorityCode> of the priority parsers: only the priority put with the
 * highest weight is used and an equal weight overwrites, so one (weight, priority) pair is sufficient.
 */
final class WeightedPriority {
    double weight;
    PriorityCode prio = PriorityCode.UNCHANGED;

    void put(double weight, PriorityCode prio) {
        if (weight >= this.weight) {
            this.weight = weight;
            this.prio = prio;
        }
    }
}
