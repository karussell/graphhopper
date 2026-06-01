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

import com.carrotsearch.hppc.DoubleArrayList;
import com.carrotsearch.hppc.IntArrayList;
import com.carrotsearch.hppc.IntSet;
import com.carrotsearch.hppc.cursors.IntCursor;
import com.graphhopper.coll.GHBitSet;
import com.graphhopper.coll.GHBitSetImpl;
import com.graphhopper.coll.GHIntHashSet;
import com.graphhopper.coll.GHTBitSet;
import com.graphhopper.routing.ev.EnumEncodedValue;
import com.graphhopper.routing.ev.RoadEnvironment;
import com.graphhopper.routing.util.AllEdgesIterator;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.storage.NodeAccess;
import com.graphhopper.util.*;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.util.Locale;

/**
 * Estimates elevation of inner nodes of a tunnel/bridge based on
 * elevations of entry nodes. See #713 for more information.
 * <p>
 * Since inner nodes of tunnel or bridge do not lie on the Earth surface, we
 * should not use elevations returned by the elevation provider for these
 * points. Instead, we'll estimate elevations of these points based on
 * elevations of entry/exit nodes of the tunnel/bridge.
 * <p>
 * To do this, we'll iterate over the graph looking for tunnel or bridge edges
 * using {@link #isInterpolatableEdge(EdgeIteratorState)}. Once such an edge is
 * found, we'll calculate a connected component of tunnel/bridge edges starting
 * from the base node of this edge, using simple {@link BreadthFirstSearch}.
 * Nodes which only have interpolatable edges connected to them are inner nodes
 * and are considered to not lie on the Earth surface. Nodes which also have
 * non-interpolatable edges are outer nodes and are considered to lie on the
 * Earth surface. Elevations of inner nodes are then interpolated from the outer
 * nodes using {@link NodeElevationInterpolator}. Elevations of pillar nodes are
 * calculated using linear interpolation on distances from tower nodes.
 * <p>
 * In addition, the component is grown into its approach ramps: from each outer
 * (tower) node we walk outward along non-interpolatable edges while the slope is
 * suspiciously high, and stop on a stable elevation run.
 * This catches two common DEM failure modes that the basic algorithm cannot:
 * (1) the bridge/tunnel end node itself has a bad DEM sample (e.g. the cell
 * fell into the valley below the bridge deck), and (2) the ramp leading to
 * the bridge/tunnel is elevated above natural terrain but is not tagged as
 * bridge in OSM, so its tower/pillar nodes sample bad DEM too.
 *
 * @author Alexey Valikov
 * @author Peter Karich
 */
public class EdgeElevationInterpolator {

    private static final Logger LOGGER = LoggerFactory.getLogger(EdgeElevationInterpolator.class);

    // Ramp-extension parameters. Slope cutoff intentionally not class-dependent for now.
    // Cut-off slightly above typical highway-link design (~6 %).
    private static final double RAMP_SLOPE_CUTOFF = 0.061;
    private static final double RAMP_MAX_WALK_DIST = 200.0;
    private static final double RAMP_MIN_STABLE_DIST = 30.0;
    private static final int RAMP_MIN_STABLE_EDGES = 2;
    // At a junction with multiple onward edges we pick the one whose bearing most closely
    // continues the incoming direction. If no candidate is within this tolerance (i.e. nothing
    // looks like "straight ahead"), we treat it as a real fork and abort the extension.
    // We DO NOT abort when two onward edges are both within tolerance — that's the normal
    // shape of OSM bridge approaches (car road + parallel footway/cycleway), and both
    // branches lead to the same local terrain anyway.
    private static final double RAMP_FORK_BEARING_TOLERANCE_RAD = Math.toRadians(45);

    private final BaseGraph graph;
    protected final EnumEncodedValue<RoadEnvironment> roadEnvironmentEnc;
    private final NodeElevationInterpolator nodeElevationInterpolator;
    private final RoadEnvironment interpolateKey;
    private final ElevationInterpolator elevationInterpolator = new ElevationInterpolator();
    private final GHIntHashSet extensionEdgeIds = new GHIntHashSet();

    public EdgeElevationInterpolator(BaseGraph graph, EnumEncodedValue<RoadEnvironment> roadEnvironmentEnc, RoadEnvironment interpolateKey) {
        this.graph = graph;
        this.roadEnvironmentEnc = roadEnvironmentEnc;
        this.interpolateKey = interpolateKey;
        this.nodeElevationInterpolator = new NodeElevationInterpolator(graph);
    }

    protected boolean isInterpolatableEdge(EdgeIteratorState edge) {
        return edge.get(roadEnvironmentEnc) == interpolateKey;
    }

    private boolean isAnyStructureEdge(EdgeIteratorState edge) {
        RoadEnvironment re = edge.get(roadEnvironmentEnc);
        return re == RoadEnvironment.BRIDGE || re == RoadEnvironment.TUNNEL;
    }

    public BaseGraph getGraph() {
        return graph;
    }

    public void execute() {
        extensionEdgeIds.clear();
        interpolateElevationsOfTowerNodes();
        interpolateElevationsOfPillarNodes();
    }

    private void interpolateElevationsOfTowerNodes() {
        final AllEdgesIterator edge = graph.getAllEdges();
        final GHBitSet visitedEdgeIds = new GHBitSetImpl(edge.length());
        final EdgeExplorer edgeExplorer = graph.createEdgeExplorer();

        while (edge.next()) {
            final int edgeId = edge.getEdge();
            if (isInterpolatableEdge(edge)) {
                if (!visitedEdgeIds.contains(edgeId)) {
                    interpolateEdge(edge, visitedEdgeIds, edgeExplorer);
                }
            }
            visitedEdgeIds.add(edgeId);
        }
    }

    private void interpolateEdge(final EdgeIteratorState interpolatableEdge,
                                 final GHBitSet visitedEdgeIds, final EdgeExplorer edgeExplorer) {
        final GHIntHashSet outerNodeIds = new GHIntHashSet();
        final GHIntHashSet innerNodeIds = new GHIntHashSet();
        gatherOuterAndInnerNodeIds(edgeExplorer, interpolatableEdge, visitedEdgeIds, outerNodeIds, innerNodeIds);
        extendComponentIntoRamps(outerNodeIds, innerNodeIds, edgeExplorer);
        nodeElevationInterpolator.interpolateElevationsOfInnerNodes(outerNodeIds.toArray(), innerNodeIds.toArray());
    }

    public void gatherOuterAndInnerNodeIds(final EdgeExplorer edgeExplorer,
                                           final EdgeIteratorState interpolatableEdge, final GHBitSet visitedEdgesIds,
                                           final IntSet outerNodeIds, final GHIntHashSet innerNodeIds) {
        final BreadthFirstSearch gatherOuterAndInnerNodeIdsSearch = new BreadthFirstSearch() {
            @Override
            protected GHBitSet createBitSet() {
                return new GHTBitSet();
            }

            @Override
            protected boolean checkAdjacent(EdgeIteratorState edge) {
                visitedEdgesIds.add(edge.getEdge());
                final int baseNodeId = edge.getBaseNode();
                boolean isInterpolatable = isInterpolatableEdge(edge);
                if (!isInterpolatable) {
                    innerNodeIds.remove(baseNodeId);
                    outerNodeIds.add(baseNodeId);
                } else if (!outerNodeIds.contains(baseNodeId)) {
                    innerNodeIds.add(baseNodeId);
                }
                return isInterpolatable;
            }
        };
        gatherOuterAndInnerNodeIdsSearch.start(edgeExplorer, interpolatableEdge.getBaseNode());
    }

    /**
     * Grow the bridge/tunnel component into its approach ramps. For each outer node we
     * extend outward along non-interpolatable edges; once we see a stable run
     * (>= {@value #RAMP_MIN_STABLE_EDGES} consecutive sub-cutoff edges, total length
     * >= {@value #RAMP_MIN_STABLE_DIST} m) the first node of that run becomes the new
     * outer (anchor). The extension gives up if it (a) hits the
     * {@value #RAMP_MAX_WALK_DIST}-m cap without stabilising, (b) reaches a node that
     * touches another bridge/tunnel (we never want to merge two structures), (c) forks,
     * or (d) dead-ends. Failed branches leave the original outer node in place.
     */
    private void extendComponentIntoRamps(GHIntHashSet outerNodeIds, GHIntHashSet innerNodeIds, EdgeExplorer edgeExplorer) {
        final NodeAccess nodeAccess = graph.getNodeAccess();
        final GHIntHashSet newOuter = new GHIntHashSet();

        for (IntCursor outerCursor : outerNodeIds) {
            int outer = outerCursor.value;

            // Snapshot all non-interpolatable branches leaving this outer before extending,
            // because the extensions reuse edgeExplorer and would invalidate a live iterator.
            IntArrayList branchEdgeIds = new IntArrayList();
            IntArrayList branchAdjNodes = new IntArrayList();
            DoubleArrayList branchDistances = new DoubleArrayList();
            EdgeIterator iter = edgeExplorer.setBaseNode(outer);
            while (iter.next()) {
                if (isAnyStructureEdge(iter)) continue;
                branchEdgeIds.add(iter.getEdge());
                branchAdjNodes.add(iter.getAdjNode());
                branchDistances.add(iter.getDistance());
            }

            boolean anyBranchSucceeded = false;
            for (int i = 0; i < branchEdgeIds.size(); i++) {
                int anchor = extendBranch(outer, branchEdgeIds.get(i), branchAdjNodes.get(i), branchDistances.get(i),
                        edgeExplorer, nodeAccess, innerNodeIds);
                if (anchor >= 0) {
                    anyBranchSucceeded = true;
                    newOuter.add(anchor);
                }
            }

            if (anyBranchSucceeded) {
                innerNodeIds.add(outer);
            } else {
                newOuter.add(outer);
            }
        }

        // Anchor wins over extension if a node ends up in both sets (degenerate topology).
        for (IntCursor c : newOuter) {
            int n = c.value;
            if (innerNodeIds.contains(n)) {
                LOGGER.info("{} ramp extension: node {} (at {}) is both anchor and extension; keeping as anchor",
                        interpolateKey, n, latLon(n, nodeAccess));
                innerNodeIds.remove(n);
            }
        }

        outerNodeIds.clear();
        outerNodeIds.addAll(newOuter);
    }

    /**
     * Extend one branch outward from {@code startOuter}. Returns the anchor node id on
     * success, -1 on failure. On success, intermediate extension nodes are added to
     * {@code innerNodeIds} and extension edge ids are added to {@link #extensionEdgeIds}
     * so Phase 2 will re-interpolate pillar nodes on them.
     */
    private int extendBranch(int startOuter, int firstEdgeId, int firstAdjNode, double firstEdgeDist,
                             EdgeExplorer edgeExplorer, NodeAccess nodeAccess, GHIntHashSet innerNodeIds) {
        IntArrayList branchNodes = new IntArrayList();
        IntArrayList branchEdges = new IntArrayList();
        DoubleArrayList branchEdgeDist = new DoubleArrayList();
        GHIntHashSet visited = new GHIntHashSet();

        branchNodes.add(startOuter);
        visited.add(startOuter);

        int prevEdgeId = firstEdgeId;
        int curNode = firstAdjNode;
        double curEdgeDist = firstEdgeDist;
        double totalDist = 0;

        while (true) {
            if (visited.contains(curNode)) {
                LOGGER.info("{} ramp extension: cycle back to {} (start outer {})",
                        interpolateKey, latLon(curNode, nodeAccess), latLon(startOuter, nodeAccess));
                return -1;
            }
            visited.add(curNode);

            // Pre-check the cap: if consuming the next edge would push us over, stop here
            // without polluting totalDist with the long edge. Avoids "walked 1263m" log noise
            // when the next OSM segment is e.g. a long highway link.
            if (totalDist + curEdgeDist > RAMP_MAX_WALK_DIST) {
                LOGGER.info("{} ramp extension: cap reached at {} (start outer {}, walked {}m of {}m, next edge {}m)",
                        interpolateKey, latLon(curNode, nodeAccess), latLon(startOuter, nodeAccess),
                        fmt(totalDist), fmt(RAMP_MAX_WALK_DIST), fmt(curEdgeDist));
                return -1;
            }

            branchNodes.add(curNode);
            branchEdges.add(prevEdgeId);
            branchEdgeDist.add(curEdgeDist);
            totalDist += curEdgeDist;

            if (nodeTouchesAnyStructure(curNode, prevEdgeId, edgeExplorer)) {
                LOGGER.info("{} ramp extension: would merge with another bridge/tunnel at {} (start outer {})",
                        interpolateKey, latLon(curNode, nodeAccess), latLon(startOuter, nodeAccess));
                return -1;
            }

            int anchorIdx = findStableAnchorIdx(branchEdges, branchEdgeDist, branchNodes, nodeAccess);
            if (anchorIdx >= 1) {
                for (int i = 1; i < anchorIdx; i++) innerNodeIds.add(branchNodes.get(i));
                for (int i = 0; i < anchorIdx; i++) extensionEdgeIds.add(branchEdges.get(i));
                return branchNodes.get(anchorIdx);
            }
            if (anchorIdx == 0) {
                // Outer's DEM is already consistent with its neighbourhood; no extension needed.
                return -1;
            }

            // Find the onward edge that best continues the incoming direction. Real OSM
            // bridge approaches usually have parallel cycle/foot paths splitting off at
            // every node, so a "give up on any fork" rule kills almost every extension
            // (verified on the Albertbrücke). Instead we pick the straightest branch and
            // only abort if the straight choice is ambiguous (two near-straight options)
            // or nothing looks straight at all.
            int prevNode = branchNodes.get(branchNodes.size() - 2);
            double incomingBearing = bearing(nodeAccess, prevNode, curNode);

            int onwardCount = 0;
            int onwardEdgeId = -1;
            int onwardAdjNode = -1;
            double onwardEdgeDist = 0;
            double bestDiff = Double.POSITIVE_INFINITY;
            EdgeIterator it = edgeExplorer.setBaseNode(curNode);
            while (it.next()) {
                if (it.getEdge() == prevEdgeId) continue;
                if (isAnyStructureEdge(it)) continue;
                onwardCount++;
                double outBearing = bearing(nodeAccess, curNode, it.getAdjNode());
                double diff = angleDiff(incomingBearing, outBearing);
                if (diff < bestDiff) {
                    bestDiff = diff;
                    onwardEdgeId = it.getEdge();
                    onwardAdjNode = it.getAdjNode();
                    onwardEdgeDist = it.getDistance();
                }
            }
            if (onwardCount == 0) {
                LOGGER.info("{} ramp extension: dead-end at {} (start outer {})",
                        interpolateKey, latLon(curNode, nodeAccess), latLon(startOuter, nodeAccess));
                return -1;
            }
            if (bestDiff > RAMP_FORK_BEARING_TOLERANCE_RAD) {
                LOGGER.info("{} ramp extension: no straight onward edge at {} (start outer {}, best bearing diff {}°)",
                        interpolateKey, latLon(curNode, nodeAccess), latLon(startOuter, nodeAccess),
                        fmt(Math.toDegrees(bestDiff)));
                return -1;
            }

            prevEdgeId = onwardEdgeId;
            curNode = onwardAdjNode;
            curEdgeDist = onwardEdgeDist;
        }
    }

    /**
     * Approximate compass bearing from {@code from} to {@code to} in radians. Uses a flat-earth
     * cos(lat) correction on longitude; good enough at the scale we walk (&lt; ~150 m).
     */
    private static double bearing(NodeAccess na, int from, int to) {
        double dy = na.getLat(to) - na.getLat(from);
        double dx = (na.getLon(to) - na.getLon(from)) * Math.cos(Math.toRadians(na.getLat(from)));
        return Math.atan2(dx, dy);
    }

    private static double angleDiff(double a, double b) {
        double d = Math.abs(a - b);
        if (d > Math.PI) d = 2 * Math.PI - d;
        return d;
    }

    private static String latLon(int node, NodeAccess na) {
        return String.format(Locale.ROOT, "%.6f,%.6f", na.getLat(node), na.getLon(node));
    }

    private static String fmt(double meters) {
        return String.format(Locale.ROOT, "%.1f", meters);
    }

    /**
     * Scan branch edges backward from the path tip, counting consecutive low-slope edges
     * until a high-slope edge breaks the run (or we run out). After the scan, if the
     * accumulated run is long enough, return its first index in {@code branchNodes} as
     * the anchor; otherwise return -1 (= "not stable yet, keep extending"). An anchor
     * index of 0 means the entire branch is consistent — the outer's DEM is already fine
     * and no extension is needed. NOTE: we intentionally do NOT return the first index
     * that satisfies the criterion mid-scan; we keep scanning so the anchor moves as far
     * back as possible. Otherwise a perfectly fine outer can be wrongly anchored further
     * out just because the criterion happened to flip true at i &gt; 0.
     */
    private int findStableAnchorIdx(IntArrayList branchEdges, DoubleArrayList branchEdgeDist,
                                    IntArrayList branchNodes, NodeAccess nodeAccess) {
        int n = branchEdges.size();
        double stableDist = 0;
        int stableEdges = 0;
        int firstStableIdx = -1;

        for (int i = n - 1; i >= 0; i--) {
            int baseNode = branchNodes.get(i);
            int adjNode = branchNodes.get(i + 1);
            double edgeDist = branchEdgeDist.get(i);
            double eleDiff = Math.abs(nodeAccess.getEle(baseNode) - nodeAccess.getEle(adjNode));
            double slope = edgeDist > 0 ? eleDiff / edgeDist : Double.POSITIVE_INFINITY;
            if (slope > RAMP_SLOPE_CUTOFF) break;
            stableEdges++;
            stableDist += edgeDist;
            firstStableIdx = i;
        }

        if (stableEdges >= RAMP_MIN_STABLE_EDGES && stableDist >= RAMP_MIN_STABLE_DIST) {
            return firstStableIdx;
        }
        return -1;
    }

    private boolean nodeTouchesAnyStructure(int node, int excludeEdgeId, EdgeExplorer edgeExplorer) {
        EdgeIterator iter = edgeExplorer.setBaseNode(node);
        while (iter.next()) {
            if (iter.getEdge() == excludeEdgeId) continue;
            if (isAnyStructureEdge(iter)) return true;
        }
        return false;
    }

    private void interpolateElevationsOfPillarNodes() {
        final EdgeIterator edge = graph.getAllEdges();
        final NodeAccess nodeAccess = graph.getNodeAccess();
        while (edge.next()) {
            if (isInterpolatableEdge(edge) || extensionEdgeIds.contains(edge.getEdge())) {
                int firstNodeId = edge.getBaseNode();
                int secondNodeId = edge.getAdjNode();

                double lat0 = nodeAccess.getLat(firstNodeId);
                double lon0 = nodeAccess.getLon(firstNodeId);
                double ele0 = nodeAccess.getEle(firstNodeId);

                double lat1 = nodeAccess.getLat(secondNodeId);
                double lon1 = nodeAccess.getLon(secondNodeId);
                double ele1 = nodeAccess.getEle(secondNodeId);

                final PointList pointList = edge.fetchWayGeometry(FetchMode.ALL);
                final int count = pointList.size();
                for (int index = 1; index < count - 1; index++) {
                    double lat = pointList.getLat(index);
                    double lon = pointList.getLon(index);
                    double ele = elevationInterpolator.calculateElevationBasedOnTwoPoints(lat, lon,
                            lat0, lon0, ele0, lat1, lon1, ele1);
                    pointList.set(index, lat, lon, ele);
                }
                if (count > 2)
                    edge.setWayGeometry(pointList.shallowCopy(1, count - 1, false));
                edge.setDistance(DistanceCalcEarth.DIST_EARTH.calcDistance(pointList));
            }
        }
    }
}
