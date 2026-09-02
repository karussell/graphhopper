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

package com.graphhopper.routing.ch;

import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.ev.DecimalEncodedValue;
import com.graphhopper.routing.ev.DecimalEncodedValueImpl;
import com.graphhopper.routing.ev.TurnRestriction;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.routing.weighting.DefaultTurnCostProvider;
import com.graphhopper.routing.weighting.Weighting;
import com.graphhopper.routing.weighting.custom.CustomModelParser;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.util.CustomModel;
import com.graphhopper.util.GHUtility;
import com.graphhopper.util.TurnCostsConfig;
import org.junit.jupiter.api.Test;

import static com.graphhopper.json.Statement.If;
import static com.graphhopper.json.Statement.Op.LIMIT;
import static org.junit.jupiter.api.Assertions.*;

/**
 * So far there aren't many tests but the graph should be very easy to test as it has basically no dependencies and
 * if a problem arises it should be easy to write a test here.
 */
class CHPreparationGraphTest {

    @Test
    void basic() {
        // 0->4<-2
        // |
        // 3<-1
        CHPreparationGraph pg = CHPreparationGraph.nodeBased(5, 10);
        double inf = Double.POSITIVE_INFINITY;
        pg.addEdge(0, 4, 3, 10, inf);
        pg.addEdge(4, 2, 0, inf, 5);
        pg.addEdge(0, 3, 1, 6, 6);
        pg.addEdge(1, 3, 2, 9, inf);
        pg.prepareForContraction();

        assertEquals(3, pg.getDegree(0));
        assertEquals(2, pg.getDegree(4));

        pg.addShortcut(3, 4, 1, 3, 1, 3, 16, 2);
        pg.disconnect(0);
        PrepareGraphEdgeIterator iter = pg.createOutEdgeExplorer().setBaseNode(3);
        StringBuilder res = new StringBuilder();
        while (iter.next()) {
            res.append(iter).append(",");
        }
        assertEquals("3-4 16.0,", res.toString());
    }

    @Test
    void turnCostFunctionSkipsNodesWithoutTurnCostEntries() {
        DecimalEncodedValue speedEnc = new DecimalEncodedValueImpl("speed", 5, 5, false);
        BooleanEncodedValue turnRestrictionEnc = TurnRestriction.create("car");
        EncodingManager em = EncodingManager.start().add(speedEnc).addTurnCostEncodedValue(turnRestrictionEnc).build();
        BaseGraph graph = new BaseGraph.Builder(em).withTurnCosts(true).create();
        // 0-1-2-3, restriction 0->1->2
        for (int i = 0; i < 3; i++)
            graph.edge(i, i + 1).setDistance(100).set(speedEnc, 10);
        graph.getTurnCostStorage().set(turnRestrictionEnc, 0, 1, 1, true);
        Weighting weighting = CustomModelParser.createWeighting(em, new DefaultTurnCostProvider(turnRestrictionEnc, graph,
                new TurnCostsConfig().setUTurnCosts(40), null), new CustomModel().addToSpeed(If("true", LIMIT, "speed")));
        CHPreparationGraph.TurnCostFunction tcf = CHPreparationGraph.buildTurnCostFunctionFromTurnCostStorage(graph, weighting);
        assertEquals(Double.POSITIVE_INFINITY, tcf.getTurnWeight(0, 1, 1));
        assertEquals(0, tcf.getTurnWeight(1, 2, 2));
        assertEquals(400, tcf.getTurnWeight(1, 2, 1));
        assertEquals(400, tcf.getTurnWeight(0, 1, 0));
    }

    @Test
    void useLargeEdgeId() {
        CHPreparationGraph.OrigGraph.Builder builder = new CHPreparationGraph.OrigGraph.Builder();
        int largeEdgeID = Integer.MAX_VALUE >> 1;
        assertEquals(1_073_741_823, largeEdgeID);
        // 0->1
        builder.addEdge(0, 1, largeEdgeID, true, false);
        CHPreparationGraph.OrigGraph g = builder.build();
        PrepareGraphOrigEdgeIterator iter = g.createOutOrigEdgeExplorer().setBaseNode(0);
        assertTrue(iter.next());
        assertEquals(largeEdgeID, GHUtility.getEdgeFromEdgeKey(iter.getOrigEdgeKeyFirst()));
        iter = g.createInOrigEdgeExplorer().setBaseNode(0);
        assertFalse(iter.next());

        IllegalArgumentException e = assertThrows(IllegalArgumentException.class, () ->
                new CHPreparationGraph.OrigGraph.Builder().addEdge(0, 1, largeEdgeID + 1, true, false)
        );
        assertTrue(e.getMessage().contains("Maximum node or edge key exceeded: -2147483648, max: 2147483647"), e.getMessage());
    }
}
