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

import com.graphhopper.coll.GHIntHashSet;
import com.graphhopper.routing.ev.RoadEnvironment;
import com.graphhopper.storage.NodeAccess;
import com.graphhopper.util.*;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

/**
 * @author Alexey Valikov
 */
public class BridgeElevationInterpolatorTest extends EdgeElevationInterpolatorTest {

    @Override
    protected RoadEnvironment getInterpolatableRoadEnvironment() {
        return RoadEnvironment.BRIDGE;
    }

    @Override
    protected EdgeElevationInterpolator createEdgeElevationInterpolator() {
        return new EdgeElevationInterpolator(graph, roadEnvEnc, RoadEnvironment.BRIDGE);
    }

    @Test
    public void interpolatesElevationOfPillarNodes() {

        // @formatter:off
        /*
         * Graph structure:
         * 0-----1-----2-----3-----4
         *        \    |    /
         *         \   |   /
         *          T  T  T
         *           \ | /
         *            \|/
         * 5-----6--T--7--T--8-----9
         */
        // @formatter:on
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 0);
        na.setNode(1, 10, 0, 10);
        na.setNode(2, 20, 0, 20);
        na.setNode(3, 30, 0, 30);
        na.setNode(4, 40, 0, 40);
        na.setNode(5, 0, 10, 40);
        na.setNode(6, 10, 10, 30);
        na.setNode(7, 20, 10, 1000);
        na.setNode(8, 30, 10, 10);
        na.setNode(9, 40, 10, 0);

        EdgeIteratorState edge01, edge12, edge23, edge34, edge56, edge67, edge78, edge89, edge17, edge27, edge37;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                edge01 = graph.edge(0, 1).setDistance(10),
                edge12 = graph.edge(1, 2).setDistance(10),
                edge23 = graph.edge(2, 3).setDistance(10),
                edge34 = graph.edge(3, 4).setDistance(10),
                edge56 = graph.edge(5, 6).setDistance(10),
                edge67 = graph.edge(6, 7).setDistance(10),
                edge78 = graph.edge(7, 8).setDistance(10),
                edge89 = graph.edge(8, 9).setDistance(10),
                edge17 = graph.edge(1, 7).setDistance(10),
                edge27 = graph.edge(2, 7).setDistance(10),
                edge37 = graph.edge(3, 7).setDistance(10));

        edge17.setWayGeometry(Helper.createPointList3D(12, 2, 200, 14, 4, 400, 16, 6, 600, 18, 8, 800));

        edge01.set(roadEnvEnc, normalRoadEnvironment);
        edge12.set(roadEnvEnc, normalRoadEnvironment);
        edge23.set(roadEnvEnc, normalRoadEnvironment);
        edge34.set(roadEnvEnc, normalRoadEnvironment);

        edge56.set(roadEnvEnc, normalRoadEnvironment);
        edge67.set(roadEnvEnc, interpolatableRoadEnvironment);
        edge78.set(roadEnvEnc, interpolatableRoadEnvironment);
        edge89.set(roadEnvEnc, normalRoadEnvironment);

        edge17.set(roadEnvEnc, interpolatableRoadEnvironment);
        edge27.set(roadEnvEnc, interpolatableRoadEnvironment);
        edge37.set(roadEnvEnc, interpolatableRoadEnvironment);

        final GHIntHashSet outerNodeIds = new GHIntHashSet();
        final GHIntHashSet innerNodeIds = new GHIntHashSet();
        gatherOuterAndInnerNodeIdsOfStructure(edge27, outerNodeIds, innerNodeIds);

        assertEquals(GHIntHashSet.from(1, 2, 3, 6, 8), outerNodeIds);
        assertEquals(GHIntHashSet.from(7), innerNodeIds);

        edgeElevationInterpolator.execute();
        assertEquals(0, na.getEle(0), PRECISION);
        assertEquals(10, na.getEle(1), PRECISION);
        assertEquals(20, na.getEle(2), PRECISION);
        assertEquals(30, na.getEle(3), PRECISION);
        assertEquals(40, na.getEle(4), PRECISION);
        assertEquals(40, na.getEle(5), PRECISION);
        assertEquals(30, na.getEle(6), PRECISION);
        assertEquals(20, na.getEle(7), PRECISION);
        assertEquals(10, na.getEle(8), PRECISION);
        assertEquals(0, na.getEle(9), PRECISION);

        final PointList edge17PointList = edge17.fetchWayGeometry(FetchMode.ALL);
        assertEquals(6, edge17PointList.size());
        assertEquals(10, edge17PointList.getEle(0), PRECISION);
        assertEquals(12, edge17PointList.getEle(1), PRECISION);
        assertEquals(14, edge17PointList.getEle(2), PRECISION);
        assertEquals(16, edge17PointList.getEle(3), PRECISION);
        assertEquals(18, edge17PointList.getEle(4), PRECISION);
        assertEquals(20, edge17PointList.getEle(5), PRECISION);
    }

    /**
     * Mirrors the user's first real-world example (50.854967,13.114693 → 50.855216,13.114617):
     * a short residential bridge where one tower-end node has a too-low DEM elevation,
     * producing a fake >10% incline. The ramp-extension walk should absorb that bad tower
     * into the bridge interior and re-interpolate using anchors further out on the ramp.
     */
    @Test
    public void interpolatesBadTowerEndOfBridge() {
        // 0----1----2----3==B==4----5----6   lat axis →
        // 100  100  100   90  100  100  100
        // Edge distances chosen so the walk from outer 3 needs nodes 2,1,0 to satisfy
        // 2 consecutive low-slope edges totalling >= 30m.
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 100);
        na.setNode(1, 1, 0, 100);
        na.setNode(2, 2, 0, 100);
        na.setNode(3, 3, 0, 90);   // bridge tower-end with BAD DEM
        na.setNode(4, 4, 0, 100);  // bridge tower-end (good)
        na.setNode(5, 5, 0, 100);
        na.setNode(6, 6, 0, 100);

        EdgeIteratorState e01, e12, e23, e34, e45, e56;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(20),
                e12 = graph.edge(1, 2).setDistance(20),
                e23 = graph.edge(2, 3).setDistance(15),
                e34 = graph.edge(3, 4).setDistance(10),
                e45 = graph.edge(4, 5).setDistance(15),
                e56 = graph.edge(5, 6).setDistance(20));

        e01.set(roadEnvEnc, normalRoadEnvironment);
        e12.set(roadEnvEnc, normalRoadEnvironment);
        e23.set(roadEnvEnc, normalRoadEnvironment);
        e34.set(roadEnvEnc, interpolatableRoadEnvironment);
        e45.set(roadEnvEnc, normalRoadEnvironment);
        e56.set(roadEnvEnc, normalRoadEnvironment);

        edgeElevationInterpolator.execute();

        // Bad tower-end is now interpolated between the two good anchors.
        assertEquals(100, na.getEle(0), PRECISION);
        assertEquals(100, na.getEle(1), PRECISION);
        assertEquals(100, na.getEle(2), PRECISION); // unchanged — became the new anchor
        assertEquals(100, na.getEle(3), PRECISION); // re-interpolated (was 90)
        assertEquals(100, na.getEle(4), PRECISION); // unchanged — good outer, walk gave up as "consistent"
        assertEquals(100, na.getEle(5), PRECISION);
        assertEquals(100, na.getEle(6), PRECISION);
    }

    /**
     * Mirrors the user's second real-world example (51.058746,13.752574 → 51.05833,13.753299):
     * the bridge tower has a too-low DEM elevation AND a pillar node on the approach
     * ramp has a too-low DEM. Both need correcting. The walk should absorb both the bad
     * tower-end and the ramp edge that carries the bad pillar; Phase 2's pillar
     * re-interpolation on the absorbed edge then fixes the pillar.
     */
    @Test
    public void interpolatesBadRampPillarTowardsBridge() {
        // 0----1----2----3----4==B==5----6----7
        // 100  100  100  100   90  100  100  100
        // Edge 2-3 carries a pillar with bad elevation (92) — this is the "ramp pillar".
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 100);
        na.setNode(1, 1, 0, 100);
        na.setNode(2, 2, 0, 100);
        na.setNode(3, 3, 0, 100);
        na.setNode(4, 4, 0, 90);   // bridge tower-end with BAD DEM
        na.setNode(5, 5, 0, 100);  // bridge tower-end (good)
        na.setNode(6, 6, 0, 100);
        na.setNode(7, 7, 0, 100);

        EdgeIteratorState e01, e12, e23, e34, e45, e56, e67;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(20),
                e12 = graph.edge(1, 2).setDistance(15),
                e23 = graph.edge(2, 3).setDistance(15),
                e34 = graph.edge(3, 4).setDistance(10),
                e45 = graph.edge(4, 5).setDistance(10),
                e56 = graph.edge(5, 6).setDistance(15),
                e67 = graph.edge(6, 7).setDistance(20));

        // Bad pillar (lat 3.5, ele 92) on the ramp edge 3-4 — the edge directly leading
        // to the bad bridge tower. This is the absorbed edge whose pillar Phase 2 must fix.
        e34.setWayGeometry(Helper.createPointList3D(3.5, 0, 92));

        e01.set(roadEnvEnc, normalRoadEnvironment);
        e12.set(roadEnvEnc, normalRoadEnvironment);
        e23.set(roadEnvEnc, normalRoadEnvironment);
        e34.set(roadEnvEnc, normalRoadEnvironment);
        e45.set(roadEnvEnc, interpolatableRoadEnvironment);
        e56.set(roadEnvEnc, normalRoadEnvironment);
        e67.set(roadEnvEnc, normalRoadEnvironment);

        edgeElevationInterpolator.execute();

        // Tower-end fixed.
        assertEquals(100, na.getEle(4), PRECISION);
        // Anchor and the unchanged side stay at 100.
        assertEquals(100, na.getEle(3), PRECISION);
        assertEquals(100, na.getEle(5), PRECISION);
        // Bad pillar on the absorbed ramp edge has been re-interpolated.
        final PointList e34PointList = e34.fetchWayGeometry(FetchMode.ALL);
        assertEquals(3, e34PointList.size());
        assertEquals(100, e34PointList.getEle(1), PRECISION); // the pillar (was 92)
    }

    /**
     * Regression test for the Albertbrücke (Dresden) case. The bridge approach has a parallel
     * cycleway/footway that splits off from the car road at the tower-end. With the old
     * "give up on any fork" rule, every ramp extension on that bridge aborted at the first
     * step and the bad tower-end DEM stayed put (observed: a 41% incline). The bearing-based
     * fork resolution must pick the onward edge that continues the incoming direction even
     * when several candidates are present, as long as one is clearly "straight ahead".
     *
     *           N1                      bridge tower-end
     *            \                     /
     *  0----1-----2====================3==B==4----5----6
     *            /
     *           N2  (parallel path that splits off from 2 in the same direction
     *                — both onward bearings are similar; this used to abort)
     */
    @Test
    public void resolvesForkWhenParallelPathSplitsOffAtBridgeApproach() {
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0.0, 0, 100);
        na.setNode(1, 1.0, 0, 100);
        na.setNode(2, 2.0, 0, 100);          // fork node: car continues + parallel branch leaves
        na.setNode(3, 3.0, 0, 90);           // bridge tower-end with BAD DEM
        na.setNode(4, 4.0, 0, 100);          // bridge tower-end (good)
        na.setNode(5, 5.0, 0, 100);
        na.setNode(6, 6.0, 0, 100);
        // The parallel branch — same direction (north-ish) but slightly off, so both
        // onward bearings at node 2 are within tolerance and the bearing pick must
        // not abort.
        na.setNode(7, 2.5, 0.0001, 100);
        na.setNode(8, 3.5, 0.0001, 100);

        EdgeIteratorState e01, e12, e23, e34, e45, e56, e27, e78;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(20),
                e12 = graph.edge(1, 2).setDistance(20),
                e23 = graph.edge(2, 3).setDistance(15),
                e34 = graph.edge(3, 4).setDistance(10),
                e45 = graph.edge(4, 5).setDistance(15),
                e56 = graph.edge(5, 6).setDistance(20),
                e27 = graph.edge(2, 7).setDistance(20),  // parallel branch from node 2
                e78 = graph.edge(7, 8).setDistance(20));

        e01.set(roadEnvEnc, normalRoadEnvironment);
        e12.set(roadEnvEnc, normalRoadEnvironment);
        e23.set(roadEnvEnc, normalRoadEnvironment);
        e34.set(roadEnvEnc, interpolatableRoadEnvironment);
        e45.set(roadEnvEnc, normalRoadEnvironment);
        e56.set(roadEnvEnc, normalRoadEnvironment);
        e27.set(roadEnvEnc, normalRoadEnvironment);
        e78.set(roadEnvEnc, normalRoadEnvironment);

        edgeElevationInterpolator.execute();

        // Bad tower-end is fixed: the bearing-based pick at node 2 takes the straight
        // car-road branch (toward node 1) rather than aborting on the fork.
        assertEquals(100, na.getEle(3), PRECISION);
        assertEquals(100, na.getEle(4), PRECISION);
    }

    /**
     * Regression test for a bug discovered during review. If a bridge outer's DEM is
     * actually fine but the approach has many short edges whose slopes happen to sit
     * right at the cutoff, the stable-run criterion only flips true some way into the
     * scan. The algorithm must keep scanning back to confirm the outer itself is
     * consistent, otherwise it wrongly anchors mid-ramp and "fixes" a value that was
     * already correct.
     */
    @Test
    public void doesNotExtendWhenOuterIsAlreadyConsistent() {
        // 0----1----2==B==3   (all towers at ele 100, gentle real ramp on the left)
        //            ^-- short first edge (5m) keeps the 2-edge scan below 30m
        // Distances 5, 15, 20 are chosen so the criterion is NOT met after 2 edges,
        // is met after 3 edges starting at i=1, and is ALSO met at i=0 — so the
        // backward scan must keep going. With the buggy early-return this used to
        // anchor at N1 (= node 2 in the second walk path) and absorb the outer.
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 100);
        na.setNode(1, 1, 0, 100);
        na.setNode(2, 2, 0, 100);
        na.setNode(3, 3, 0, 100); // bridge outer — DEM is correct, do not move it
        na.setNode(4, 4, 0, 100); // bridge outer
        na.setNode(5, 5, 0, 100);
        na.setNode(6, 6, 0, 100);

        EdgeIteratorState e01, e12, e23, e34, e45, e56;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(20),
                e12 = graph.edge(1, 2).setDistance(15),
                e23 = graph.edge(2, 3).setDistance(5),
                e34 = graph.edge(3, 4).setDistance(10),
                e45 = graph.edge(4, 5).setDistance(15),
                e56 = graph.edge(5, 6).setDistance(20));

        e01.set(roadEnvEnc, normalRoadEnvironment);
        e12.set(roadEnvEnc, normalRoadEnvironment);
        e23.set(roadEnvEnc, normalRoadEnvironment);
        e34.set(roadEnvEnc, interpolatableRoadEnvironment);
        e45.set(roadEnvEnc, normalRoadEnvironment);
        e56.set(roadEnvEnc, normalRoadEnvironment);

        edgeElevationInterpolator.execute();

        // No node should have moved — outer was already consistent.
        assertEquals(100, na.getEle(3), PRECISION);
        assertEquals(100, na.getEle(4), PRECISION);
        assertEquals(100, na.getEle(2), PRECISION);
        assertEquals(100, na.getEle(5), PRECISION);
    }

    /**
     * Mirrors the user's third example (51.071602,13.770117 → 51.059059,13.776902): a
     * tunnel and a bridge connected by a short non-structure road. The two extensions
     * must not merge across the gap — each must stop at the boundary node that touches
     * the other structure. Verifies the elevations at both boundary tower-ends stay at
     * their original DEM values (we'd rather leave a slightly off DEM in place than
     * smooth across two unrelated structures).
     */
    @Test
    public void doesNotMergeTunnelAndBridgeAcrossShortRoad() {
        // 0---1==T==2==T==3---4==B==5---6
        // 100 100  1000 90 100  100  100
        // Short road 3-4 (5m) connects a tunnel exit (3, bad DEM 90) and a bridge
        // entrance (4, good 100). Neither interpolator may extend across this gap.
        NodeAccess na = graph.getNodeAccess();
        na.setNode(0, 0, 0, 100);
        na.setNode(1, 1, 0, 100);  // tunnel outer
        na.setNode(2, 2, 0, 1000); // tunnel inner
        na.setNode(3, 3, 0, 90);   // tunnel outer with BAD DEM
        na.setNode(4, 4, 0, 100);  // bridge outer
        na.setNode(5, 5, 0, 100);  // bridge outer
        na.setNode(6, 6, 0, 100);

        EdgeIteratorState e01, e12, e23, e34, e45, e56;
        GHUtility.setSpeed(60, 60, accessEnc, speedEnc,
                e01 = graph.edge(0, 1).setDistance(30),
                e12 = graph.edge(1, 2).setDistance(10),
                e23 = graph.edge(2, 3).setDistance(10),
                e34 = graph.edge(3, 4).setDistance(5),
                e45 = graph.edge(4, 5).setDistance(10),
                e56 = graph.edge(5, 6).setDistance(30));

        e01.set(roadEnvEnc, normalRoadEnvironment);
        e12.set(roadEnvEnc, RoadEnvironment.TUNNEL);
        e23.set(roadEnvEnc, RoadEnvironment.TUNNEL);
        e34.set(roadEnvEnc, normalRoadEnvironment);
        e45.set(roadEnvEnc, RoadEnvironment.BRIDGE);
        e56.set(roadEnvEnc, normalRoadEnvironment);

        // Run both interpolators back-to-back, as in production GraphHopper.importPublicTransit().
        new EdgeElevationInterpolator(graph, roadEnvEnc, RoadEnvironment.TUNNEL).execute();
        new EdgeElevationInterpolator(graph, roadEnvEnc, RoadEnvironment.BRIDGE).execute();

        // Tunnel outers (1, 3) unchanged: bridge interpolator must not extend across the short road.
        assertEquals(100, na.getEle(1), PRECISION);
        assertEquals(90, na.getEle(3), PRECISION); // bad DEM intentionally kept — better than fighting
        // Bridge outers (4, 5) unchanged: tunnel interpolator must not extend across the short road.
        assertEquals(100, na.getEle(4), PRECISION);
        assertEquals(100, na.getEle(5), PRECISION);
        // Tunnel inner re-interpolated between the tunnel's own (potentially bad) outers.
        assertEquals(95, na.getEle(2), PRECISION);
        assertNotEquals(1000, na.getEle(2), PRECISION); // the DEM-on-tunnel-roof artifact is gone
    }
}
