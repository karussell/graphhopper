/*
 *  Licensed to GraphHopper GmbH under one or more contributor
 *  license agreements. See the NOTICE file distributed with this work for
 *  additional information regarding copyright ownership.
 *
 *  GraphHopper GmbH licenses this file to you under the Apache License,
 *  Version 2.0 (the "License"); you may not use this file except in
 *  compliance with the License. You may obtain a copy of the License at
 *
 *       http://www.apache.org/licenses/LICENSE-2.0
 *
 *  Unless required by applicable law or agreed to in writing, software
 *  distributed under the License is distributed on an "AS IS" BASIS,
 *  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *  See the License for the specific language governing permissions and
 *  limitations under the License.
 */
package com.graphhopper.reader.dem;

import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.RoadEnvironment;
import com.graphhopper.routing.util.AllEdgesIterator;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.storage.NodeAccess;
import com.graphhopper.util.*;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

/**
 * Prototype replacement for {@link EdgeElevationInterpolator}. Instead of walking outward from
 * each bridge/tunnel tower-end with custom slope/bearing/cap heuristics, this smooths the
 * elevation field on the tower-node graph using confidence-weighted Gauss-Seidel iteration.
 * <p>
 * Idea: recover the true elevation z[n] from the (biased) DEM observation obs[n] by minimising
 * <pre>
 *     sum_n  w[n] · (z[n] − obs[n])²
 *   + λ · sum_{(u,v)∈E}  (z[u] − z[v])²
 * </pre>
 * The confidence w[n] is the only place OSM-tag knowledge enters the algorithm:
 * <ul>
 *   <li>{@code w = 0}   for interior nodes (only structure edges attached — DEM is wrong, e.g. valley below bridge deck).</li>
 *   <li>{@code w = 0.3} for outer nodes (some structure + some non-structure edges — DEM is mostly right but can be 1-2 m off).</li>
 *   <li>{@code w = 1}   for ground nodes (no structure edges — trust DEM, never update).</li>
 * </ul>
 * Solved by Gauss-Seidel iteration (per-node update with current neighbour values). Outer
 * nodes only see non-structure neighbours during their update so they're anchored to the
 * surrounding ground rather than dragged toward the (also-biased) other end of the bridge.
 * Interior nodes see all neighbours.
 * <p>
 * After the field has converged the pillar nodes on bridge/tunnel edges get linearly
 * interpolated between the (now-corrected) tower endpoints, same as the original Phase 2.
 */
public class LaplaceElevationSmoother {

    private static final Logger LOGGER = LoggerFactory.getLogger(LaplaceElevationSmoother.class);

    // Larger λ pulls outers more strongly toward their non-structure neighbours, which
    // we want — the outer's DEM is often biased low/high but the surrounding ground is
    // not, so we should follow ground. At λ=3 an outer with obs=113.8 surrounded by
    // ground at 115 converges to ~114.9 (vs ~114.7 at λ=1).
    private static final int ITERATIONS = 100;
    private static final double LAMBDA = 3.0;
    private static final double WEIGHT_INTERIOR = 0.0;
    private static final double WEIGHT_OUTER = 1.0;
    private static final double WEIGHT_GROUND = 1.0;

    private final BaseGraph graph;
    private final EnumEncodedValue<RoadEnvironment> roadEnvEnc;
    private final ElevationInterpolator elevationInterpolator = new ElevationInterpolator();

    public LaplaceElevationSmoother(BaseGraph graph, EnumEncodedValue<RoadEnvironment> roadEnvEnc) {
        this.graph = graph;
        this.roadEnvEnc = roadEnvEnc;
    }

    public void execute() {
        NodeAccess na = graph.getNodeAccess();
        int numNodes = graph.getNodes();

        double[] weights = computeWeights(numNodes);

        // snapshot the original DEM observations before iterating, otherwise the iteration
        // would "drift" because z[n] would be both observation and prior simultaneously.
        double[] obs = new double[numNodes];
        for (int n = 0; n < numNodes; n++) obs[n] = na.getEle(n);

        int interior = 0, outer = 0, ground = 0;
        for (int n = 0; n < numNodes; n++) {
            if (weights[n] == WEIGHT_INTERIOR) interior++;
            else if (weights[n] == WEIGHT_OUTER) outer++;
            else ground++;
        }
        LOGGER.info("LaplaceElevationSmoother: nodes (interior={}, outer={}, ground={}), iterating {} times",
                interior, outer, ground, ITERATIONS);

        EdgeExplorer explorer = graph.createEdgeExplorer();
        for (int iter = 0; iter < ITERATIONS; iter++) {
            for (int n = 0; n < numNodes; n++) {
                if (weights[n] >= WEIGHT_GROUND) continue;
                updateNode(n, weights[n], obs[n], na, explorer);
            }
        }

        interpolatePillarsOnStructureEdges(na);
    }

    private double[] computeWeights(int numNodes) {
        // A node is "interior" if every incident edge is bridge/tunnel; "outer" if at least
        // one is bridge/tunnel and at least one is not; "ground" if none are bridge/tunnel.
        boolean[] hasStructure = new boolean[numNodes];
        boolean[] hasNonStructure = new boolean[numNodes];
        AllEdgesIterator edges = graph.getAllEdges();
        while (edges.next()) {
            boolean isStructure = isStructureEdge(edges);
            int base = edges.getBaseNode();
            int adj = edges.getAdjNode();
            if (isStructure) {
                hasStructure[base] = true;
                hasStructure[adj] = true;
            } else {
                hasNonStructure[base] = true;
                hasNonStructure[adj] = true;
            }
        }
        double[] weights = new double[numNodes];
        for (int n = 0; n < numNodes; n++) {
            if (hasStructure[n] && hasNonStructure[n]) weights[n] = WEIGHT_OUTER;
            else if (hasStructure[n]) weights[n] = WEIGHT_INTERIOR;
            else weights[n] = WEIGHT_GROUND;
        }
        return weights;
    }

    private void updateNode(int n, double w, double obs, NodeAccess na, EdgeExplorer explorer) {
        // Outer nodes use ONLY non-structure neighbours for their update — otherwise they
        // get dragged toward the (also biased) opposite end of the bridge. Interior nodes
        // use every neighbour, which is fine because interior neighbours are dominated by
        // the outers anchoring the boundary.
        // Distance-weighted (1/d): with unevenly spaced graph nodes (some edges 30 m, others
        // 300 m), this makes the converged smoothing geometrically correct (linear-by-distance
        // rather than linear-by-node-index).
        boolean outerOnlyGroundNeighbours = (w == WEIGHT_OUTER);
        double weightedSum = 0;
        double totalWeight = 0;
        EdgeIterator it = explorer.setBaseNode(n);
        while (it.next()) {
            if (outerOnlyGroundNeighbours && isStructureEdge(it)) continue;
            double d = it.getDistance();
            if (d <= 0) continue;
            double nw = 1.0 / d;
            weightedSum += nw * na.getEle(it.getAdjNode());
            totalWeight += nw;
        }
        if (totalWeight == 0) return;
        double avg = weightedSum / totalWeight;
        double newZ = (w * obs + LAMBDA * avg) / (w + LAMBDA);
        na.setNode(n, na.getLat(n), na.getLon(n), newZ);
    }

    private boolean isStructureEdge(EdgeIteratorState edge) {
        RoadEnvironment re = edge.get(roadEnvEnc);
        return re == RoadEnvironment.BRIDGE || re == RoadEnvironment.TUNNEL;
    }

    private void interpolatePillarsOnStructureEdges(NodeAccess na) {
        EdgeIterator edge = graph.getAllEdges();
        while (edge.next()) {
            if (!isStructureEdge(edge)) continue;
            int first = edge.getBaseNode();
            int second = edge.getAdjNode();
            double lat0 = na.getLat(first), lon0 = na.getLon(first), ele0 = na.getEle(first);
            double lat1 = na.getLat(second), lon1 = na.getLon(second), ele1 = na.getEle(second);
            PointList pl = edge.fetchWayGeometry(FetchMode.ALL);
            int count = pl.size();
            for (int i = 1; i < count - 1; i++) {
                double lat = pl.getLat(i);
                double lon = pl.getLon(i);
                double ele = elevationInterpolator.calculateElevationBasedOnTwoPoints(lat, lon,
                        lat0, lon0, ele0, lat1, lon1, ele1);
                pl.set(i, lat, lon, ele);
            }
            if (count > 2) edge.setWayGeometry(pl.shallowCopy(1, count - 1, false));
            edge.setDistance(DistanceCalcEarth.DIST_EARTH.calcDistance(pl));
        }
    }
}
