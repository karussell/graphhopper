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

package com.graphhopper.routing.lm;

import com.graphhopper.routing.Dijkstra;
import com.graphhopper.routing.Path;
import com.graphhopper.routing.ev.DecimalEncodedValue;
import com.graphhopper.routing.ev.DecimalEncodedValueImpl;
import com.graphhopper.routing.ev.Subnetwork;
import com.graphhopper.routing.ev.TurnCost;
import com.graphhopper.routing.querygraph.QueryGraph;
import com.graphhopper.routing.util.EdgeFilter;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.routing.util.TraversalMode;
import com.graphhopper.routing.weighting.*;
import com.graphhopper.storage.*;
import com.graphhopper.storage.index.LocationIndexTree;
import com.graphhopper.storage.index.Snap;
import com.graphhopper.util.EdgeIterator;
import com.graphhopper.util.RandomGraph;
import org.junit.jupiter.api.RepeatedTest;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

public class LMApproximatorTest {

    @Test
    public void reverseApproximationWithAsymmetricSnappedEdge() {
        Directory dir = new GHDirectory("", DAType.RAM);
        DecimalEncodedValue speedEnc = new DecimalEncodedValueImpl("speed", 5, 5, true);
        EncodingManager encodingManager = new EncodingManager.Builder().add(speedEnc).add(Subnetwork.create("car")).build();
        BaseGraph graph = new BaseGraph.Builder(encodingManager).setDir(dir).create();
        // 0-1-2-3, edge 1-2 is fast towards 2 but slow towards 1
        for (int i = 0; i < 4; i++)
            graph.getNodeAccess().setNode(i, 49.0, 9.0 + 0.01 * i);
        graph.edge(0, 1).setDistance(1000).set(speedEnc, 60, 60);
        graph.edge(1, 2).setDistance(1000).set(speedEnc, 60, 5);
        graph.edge(2, 3).setDistance(1000).set(speedEnc, 60, 60);
        Weighting weighting = new SpeedWeighting(speedEnc);
        PrepareLandmarks lm = new PrepareLandmarks(dir, graph, encodingManager, new LMConfig("car", weighting), 2);
        lm.setMaximumWeight(10000);
        lm.doWork();

        Snap snap = new LocationIndexTree(graph, dir).prepareIndex().findClosest(49.0, 9.015, EdgeFilter.ALL_EDGES);
        QueryGraph queryGraph = QueryGraph.create(graph, snap);
        int s = snap.getClosestNode();
        Weighting qgWeighting = queryGraph.wrapWeighting(weighting);
        // the reverse approximator estimates the weight from s to v, so it must correct with the weight from the tower node to s
        WeightApproximator reverse = new LMApproximator(queryGraph, qgWeighting, qgWeighting, lm.getLandmarkStorage(), 2, true);
        reverse.setTo(s);
        double real = new Dijkstra(queryGraph, qgWeighting, TraversalMode.NODE_BASED).calcPath(s, 1).getWeight();
        assertTrue(reverse.approximate(1) <= real, reverse.approximate(1) + " > " + real);
    }

    @RepeatedTest(value = 10)
    public void randomGraph() {
        final long seed = System.nanoTime();
        run(seed);
    }

    private void run(long seed) {
        Directory dir = new GHDirectory("", DAType.RAM);
        DecimalEncodedValue speedEnc = new DecimalEncodedValueImpl("speed", 5, 5, true);
        DecimalEncodedValue turnCostEnc = TurnCost.create("car", 1);
        EncodingManager encodingManager = new EncodingManager.Builder().add(speedEnc).addTurnCostEncodedValue(turnCostEnc).add(Subnetwork.create("car")).build();
        BaseGraph graph = new BaseGraph.Builder(encodingManager).setDir(dir).withTurnCosts(true).create();

        RandomGraph.start().seed(seed).nodes(50).curviness(0.1).speedZero(0.1).fill(graph, speedEnc);

        Weighting weighting = new SpeedWeighting(speedEnc);

        PrepareLandmarks lm = new PrepareLandmarks(dir, graph, encodingManager, new LMConfig("car", weighting), 16);
        lm.setMaximumWeight(10000);
        lm.doWork();
        LandmarkStorage landmarkStorage = lm.getLandmarkStorage();

        for (int t = 0; t < graph.getNodes(); t++) {
            LMApproximator lmApproximator = new LMApproximator(graph, weighting, weighting, landmarkStorage, 8, false);
            WeightApproximator reverseLmApproximator = lmApproximator.reverse();
            BeelineWeightApproximator beelineApproximator = new BeelineWeightApproximator(graph.getNodeAccess(), weighting);
            WeightApproximator reverseBeelineApproximator = beelineApproximator.reverse();
            PerfectApproximator perfectApproximator = new PerfectApproximator(graph, weighting, TraversalMode.NODE_BASED, false);
            PerfectApproximator reversePerfectApproximator = new PerfectApproximator(graph, weighting, TraversalMode.NODE_BASED, true);
            BalancedWeightApproximator balancedWeightApproximator = new BalancedWeightApproximator(new LMApproximator(graph, weighting, weighting, landmarkStorage, 8, false));

            lmApproximator.setTo(t);
            beelineApproximator.setTo(t);
            reverseLmApproximator.setTo(t);
            reverseBeelineApproximator.setTo(t);
            perfectApproximator.setTo(t);
            reversePerfectApproximator.setTo(t);
            balancedWeightApproximator.setFromTo(0, t);
            int nOverApproximatedWeights = 0;
            int nInconsistentWeights = 0;
            for (int v = 0; v < graph.getNodes(); v++) {
                Dijkstra dijkstra = new Dijkstra(graph, weighting, TraversalMode.NODE_BASED);
                Path path = dijkstra.calcPath(v, t);
                if (path.isFound()) {
                    // Give the beelineApproximator some slack, because the map distance of an edge
                    // can be _smaller_ than its Euklidean distance, due to rounding.
                    double slack = path.getEdgeCount() * (10 / 1000.0);
                    double realRemainingWeight = path.getWeight();
                    double approximatedRemainingWeight = lmApproximator.approximate(v);
                    if (approximatedRemainingWeight - slack > realRemainingWeight) {
                        System.out.printf("LM: %f\treal: %f\n", approximatedRemainingWeight, realRemainingWeight);
                        nOverApproximatedWeights++;
                    }
                    double beelineApproximatedRemainingWeight = beelineApproximator.approximate(v);
                    if (beelineApproximatedRemainingWeight - slack > realRemainingWeight) {
                        System.out.printf("beeline: %f\treal: %f\n", beelineApproximatedRemainingWeight, realRemainingWeight);
                        nOverApproximatedWeights++;
                    }
                    double approximate = perfectApproximator.approximate(v);
                    if (approximate > realRemainingWeight) {
                        System.out.printf("perfect: %f\treal: %f\n", approximate, realRemainingWeight);
                        nOverApproximatedWeights++;
                    }

                    // Triangle inequality for approximator. This is what makes it 'consistent'.
                    // That's a requirement for normal A*-implementations, because if it is violated,
                    // the heap-weight of settled nodes can decrease, and that would mean our
                    // stopping criterion is not sufficient.
                    EdgeIterator neighbors = graph.createEdgeExplorer(edge -> edge.get(speedEnc) > 0).setBaseNode(v);
                    while (neighbors.next()) {
                        int w = neighbors.getAdjNode();
                        double vw = weighting.calcEdgeWeight(neighbors, false);
                        double vwApprox = lmApproximator.approximate(v) - lmApproximator.approximate(w);
                        if (vwApprox - lm.getLandmarkStorage().getFactor() > vw) {
                            System.out.printf("%f\t%f\n", vwApprox - lm.getLandmarkStorage().getFactor(), vw);
                            nInconsistentWeights++;
                        }
                    }

                    neighbors = graph.createEdgeExplorer(edge -> edge.get(speedEnc) > 0).setBaseNode(v);
                    while (neighbors.next()) {
                        int w = neighbors.getAdjNode();
                        double vw = weighting.calcEdgeWeight(neighbors, false);
                        double vwApprox = balancedWeightApproximator.approximate(v, false) - balancedWeightApproximator.approximate(w, false);
                        if (vwApprox - lm.getLandmarkStorage().getFactor() > vw) {
                            System.out.printf("%f\t%f\n", vwApprox - lm.getLandmarkStorage().getFactor(), vw);
                            nInconsistentWeights++;
                        }
                    }
                }
                Dijkstra reverseDijkstra = new Dijkstra(graph, weighting, TraversalMode.NODE_BASED);
                Path reversePath = reverseDijkstra.calcPath(t, v);
                if (reversePath.isFound()) {
                    // Give the beelineApproximator some slack, because the map distance of an edge
                    // can be _smaller_ than its Euklidean distance, due to rounding.
                    double slack = reversePath.getEdgeCount() * (10 / 1000.0);
                    double realRemainingWeight = reversePath.getWeight();
                    double approximatedRemainingWeight = reverseLmApproximator.approximate(v);
                    if (approximatedRemainingWeight - slack > realRemainingWeight) {
                        System.out.printf("LM: %f\treal: %f\n", approximatedRemainingWeight, realRemainingWeight);
                        nOverApproximatedWeights++;
                    }
                    double beelineApproximatedRemainingWeight = reverseBeelineApproximator.approximate(v);
                    if (beelineApproximatedRemainingWeight - slack > realRemainingWeight) {
                        System.out.printf("beeline: %f\treal: %f\n", beelineApproximatedRemainingWeight, realRemainingWeight);
                        nOverApproximatedWeights++;
                    }
                    double approximate = reversePerfectApproximator.approximate(v);
                    if (approximate > realRemainingWeight) {
                        System.out.printf("perfect: %f\treal: %f\n", approximate, realRemainingWeight);
                        nOverApproximatedWeights++;
                    }
                }

            }

            assertEquals(0, nOverApproximatedWeights, "too many over approximated weights, seed: " + seed);
            assertEquals(0, nInconsistentWeights, "too many inconsistent weights, seed: " + seed);
        }
    }

}
