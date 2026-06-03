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

import com.graphhopper.routing.ev.*;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.storage.NodeAccess;
import com.graphhopper.util.EdgeIteratorState;
import com.graphhopper.util.GHUtility;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Sanity tests for the Gauss-Seidel prototype. Tolerances are deliberately loose because
 * the algorithm converges asymptotically — the exact post-iteration value depends on the
 * number of iterations and λ. The tests assert behaviour direction, not exact value.
 */
public class LaplaceElevationSmootherTest {

    private static final double LOOSE = 0.5;

    private BaseGraph graph;
    private EnumEncodedValue<RoadEnvironment> roadEnvEnc;
    private BooleanEncodedValue accessEnc;
    private DecimalEncodedValue speedEnc;

    @BeforeEach
    void setUp() {
        accessEnc = new SimpleBooleanEncodedValue("access", true);
        speedEnc = new DecimalEncodedValueImpl("speed", 5, 5, false);
        EncodingManager em = EncodingManager.start().add(accessEnc).add(speedEnc).add(RoadEnvironment.create()).build();
        graph = new BaseGraph.Builder(em).set3D(true).create();
        roadEnvEnc = em.getEnumEncodedValue(RoadEnvironment.KEY, RoadEnvironment.class);
    }

    /** With WEIGHT_OUTER=1.0 (the current setting that prevents neudorf/Thiergarten regression),
     *  outers are NOT smoothed — they're kept at their DEM observation. So this case (both outers
     *  1-2 m below local ground) is NOT fixed by Laplace as currently configured. Test documents
     *  that tradeoff. To fix this case we'd need WEIGHT_OUTER<1, which regresses other cases. */
    @org.junit.jupiter.api.Disabled("Intentionally not handled: would require WEIGHT_OUTER<1 which regresses neudorf/Thiergarten")
    @Test
    public void liftsBridgePlateauWhenBothOutersAreSmallDipBelowGround() {
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 100);
        na.setNode(1, 1, 0, 100);
        na.setNode(2, 2, 0, 98);   // bridge outer south — DEM ~2m low
        na.setNode(3, 3, 0, 98);   // bridge outer north — DEM ~2m low
        na.setNode(4, 4, 0, 100);
        na.setNode(5, 5, 0, 100);

        EdgeIteratorState e01, e12, e23, e34, e45;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(20),
                e12 = graph.edge(1, 2).setDistance(20),
                e23 = graph.edge(2, 3).setDistance(10),
                e34 = graph.edge(3, 4).setDistance(20),
                e45 = graph.edge(4, 5).setDistance(20));

        e01.set(roadEnvEnc, RoadEnvironment.ROAD);
        e12.set(roadEnvEnc, RoadEnvironment.ROAD);
        e23.set(roadEnvEnc, RoadEnvironment.BRIDGE);
        e34.set(roadEnvEnc, RoadEnvironment.ROAD);
        e45.set(roadEnvEnc, RoadEnvironment.ROAD);

        new LaplaceElevationSmoother(graph, roadEnvEnc).execute();

        // Both outers should have lifted noticeably from 98 toward 100. Don't assert exact
        // value — depends on λ and iteration count — but require they're both > 99.
        assertTrue(na.getEle(2) > 99.0, "outer south should lift from 98: " + na.getEle(2));
        assertTrue(na.getEle(3) > 99.0, "outer north should lift from 98: " + na.getEle(3));
        // Ground nodes untouched.
        assertEquals(100.0, na.getEle(0), 1e-9);
        assertEquals(100.0, na.getEle(5), 1e-9);
    }

    /** A single interior pillar in a tunnel must lose its DEM-of-surface-above value and be
     *  smoothed toward the surrounding outers (a classic tunnel-on-ridge case). */
    @Test
    public void smoothsInteriorTunnelNodeTowardOuterElevations() {
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 100);
        na.setNode(1, 1, 0, 100); // tunnel outer
        na.setNode(2, 2, 0, 500); // tunnel interior — DEM of ridge above
        na.setNode(3, 3, 0, 100); // tunnel outer
        na.setNode(4, 4, 0, 100);

        EdgeIteratorState e01, e12, e23, e34;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(20),
                e12 = graph.edge(1, 2).setDistance(15),
                e23 = graph.edge(2, 3).setDistance(15),
                e34 = graph.edge(3, 4).setDistance(20));

        e01.set(roadEnvEnc, RoadEnvironment.ROAD);
        e12.set(roadEnvEnc, RoadEnvironment.TUNNEL);
        e23.set(roadEnvEnc, RoadEnvironment.TUNNEL);
        e34.set(roadEnvEnc, RoadEnvironment.ROAD);

        new LaplaceElevationSmoother(graph, roadEnvEnc).execute();

        // Interior must be far from 500 and close to outer level. Loose: |ele - 100| < 5.
        assertEquals(100, na.getEle(2), 5.0);
        // Ground untouched.
        assertEquals(100.0, na.getEle(0), 1e-9);
        assertEquals(100.0, na.getEle(4), 1e-9);
    }

    /** A tunnel→bridge→tunnel sequence with NO road in between has all its inner nodes as
     *  Laplace "interior" (every incident edge is a structure). Laplace smooths the entire
     *  chain together between the two road outers (this is the real advantage over the
     *  old per-key passes, which each treated the boundary node as an outer with its own
     *  bad DEM and never fixed it). Verifies the bridge node in the middle is far from
     *  its raw DEM value of 1000 (= bad surface-above-tunnel sample). */
    @Test
    public void smoothsTunnelBridgeTunnelChainBetweenRoadOuters() {
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 200); // road
        na.setNode(1, 1, 0, 200); // tunnel outer (touches road)
        na.setNode(2, 2, 0, 1000); // tunnel interior (bad DEM)
        na.setNode(3, 3, 0, 1000); // tunnel→bridge boundary (BAD DEM, all structure edges) — like user's index 14
        na.setNode(4, 4, 0, 1000); // bridge→tunnel boundary
        na.setNode(5, 5, 0, 1000); // tunnel interior
        na.setNode(6, 6, 0, 100); // tunnel outer (touches road)
        na.setNode(7, 7, 0, 100); // road

        EdgeIteratorState e01, e12, e23, e34, e45, e56, e67;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(50),
                e12 = graph.edge(1, 2).setDistance(50),
                e23 = graph.edge(2, 3).setDistance(50),
                e34 = graph.edge(3, 4).setDistance(50),
                e45 = graph.edge(4, 5).setDistance(50),
                e56 = graph.edge(5, 6).setDistance(50),
                e67 = graph.edge(6, 7).setDistance(50));

        e01.set(roadEnvEnc, RoadEnvironment.ROAD);
        e12.set(roadEnvEnc, RoadEnvironment.TUNNEL);
        e23.set(roadEnvEnc, RoadEnvironment.TUNNEL);
        e34.set(roadEnvEnc, RoadEnvironment.BRIDGE);  // a bridge in the middle of the tunnel
        e45.set(roadEnvEnc, RoadEnvironment.TUNNEL);
        e56.set(roadEnvEnc, RoadEnvironment.TUNNEL);
        e67.set(roadEnvEnc, RoadEnvironment.ROAD);

        new LaplaceElevationSmoother(graph, roadEnvEnc).execute();

        // Inner nodes 2-5 must be brought far down from 1000 toward the 100-200 range.
        // With outers at 200 and 100, linear-by-distance puts node 3 at ~150 (3 segments from one, 4 from the other).
        for (int n = 2; n <= 5; n++) {
            assertTrue(na.getEle(n) < 250, "interior node " + n + " not smoothed: " + na.getEle(n));
        }
        // Endpoints untouched.
        assertEquals(200, na.getEle(1), 1.0);
        assertEquals(100, na.getEle(6), 1.0);
    }

    /** A bridge with both tower-ends already at the correct elevation must be left alone
     *  (no false-positive smoothing). The bridge sits over a real valley, so DEM looks
     *  identical to ground there — both outers at 100, surrounding ground also at 100. */
    @Test
    public void doesNotMoveOuterWhenItAlreadyMatchesGround() {
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 100);
        na.setNode(1, 1, 0, 100);
        na.setNode(2, 2, 0, 100); // bridge outer
        na.setNode(3, 3, 0, 100); // bridge outer
        na.setNode(4, 4, 0, 100);
        na.setNode(5, 5, 0, 100);

        EdgeIteratorState e01, e12, e23, e34, e45;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(20),
                e12 = graph.edge(1, 2).setDistance(20),
                e23 = graph.edge(2, 3).setDistance(10),
                e34 = graph.edge(3, 4).setDistance(20),
                e45 = graph.edge(4, 5).setDistance(20));

        e01.set(roadEnvEnc, RoadEnvironment.ROAD);
        e12.set(roadEnvEnc, RoadEnvironment.ROAD);
        e23.set(roadEnvEnc, RoadEnvironment.BRIDGE);
        e34.set(roadEnvEnc, RoadEnvironment.ROAD);
        e45.set(roadEnvEnc, RoadEnvironment.ROAD);

        new LaplaceElevationSmoother(graph, roadEnvEnc).execute();

        for (int n = 0; n < 6; n++) {
            assertEquals(100.0, na.getEle(n), LOOSE, "node " + n + " moved unexpectedly");
        }
    }
}
