/*
 *
 * Copyright (c) 2021 Ghent University.
 * Copyright (c) 2022-2025, Advanced Micro Devices, Inc.
 * All rights reserved.
 *
 * Author: Yun Zhou, Ghent University.
 *
 * This file is part of RapidWright.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

package com.xilinx.rapidwright.rwroute;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.Collections;
import java.util.Comparator;
import java.util.EnumSet;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Queue;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.function.Function;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;

import com.xilinx.rapidwright.design.Design;
import com.xilinx.rapidwright.design.DesignTools;
import com.xilinx.rapidwright.design.Net;
import com.xilinx.rapidwright.design.SitePinInst;
import com.xilinx.rapidwright.device.ClockRegion;
import com.xilinx.rapidwright.device.IntentCode;
import com.xilinx.rapidwright.device.Node;
import com.xilinx.rapidwright.device.PIP;
import com.xilinx.rapidwright.device.Series;
import com.xilinx.rapidwright.router.UltraScaleClockRouting;
import com.xilinx.rapidwright.tests.CodePerfTracker;
import com.xilinx.rapidwright.timing.ClkRouteTiming;
import com.xilinx.rapidwright.timing.TimingManager;
import com.xilinx.rapidwright.timing.delayestimator.DelayEstimatorBase;
import com.xilinx.rapidwright.timing.delayestimator.InterconnectInfo;
import com.xilinx.rapidwright.util.Pair;

/**
 * A class extending {@link RWRoute} for partial routing.
 * In partial routing mode, nets that are already fully- or partially- routed
 * will be preserved and only the unrouted connections (as specified by the
 * pinsToRoute parameter in the constructor) are tackled.
 * Enabling soft preserve allows preserved routing that may be the cause of any
 * unroutable connections to be ripped up and re-routed.
 */
public class PartialRouter extends RWRoute {

    protected final boolean softPreserve;

    protected Set<NetWrapper> partiallyPreservedNets;

    protected Map<Net, List<SitePinInst>> netToPins;

    protected static class RouteNodeGraphPartial extends RouteNodeGraph {

        public RouteNodeGraphPartial(Design design, RWRouteConfig config) {
            super(design, config);
        }

        @Override
        protected boolean isExcluded(RouteNode parent, Node child) {
            // Routing part of an existing (preserved) route are never excluded
            if (isPartOfExistingRoute(this, parent, child)) {
                return false;
            }
            return super.isExcluded(parent, child);
        }
    }

    protected static class RouteNodeGraphPartialTimingDriven extends RouteNodeGraphTimingDriven {
        public RouteNodeGraphPartialTimingDriven(Design design,
                                                 RWRouteConfig config,
                                                 DelayEstimatorBase<InterconnectInfo> delayEstimator) {
            super(design, config, delayEstimator);
        }

        @Override
        protected boolean isExcluded(RouteNode parent, Node child) {
            if (isPartOfExistingRoute(this, parent, child)) {
                return false;
            }
            return super.isExcluded(parent, child);
        }
    }

    public PartialRouter(Design design, RWRouteConfig config, Collection<SitePinInst> pinsToRoute, boolean softPreserve) {
        super(design, config);
        this.softPreserve = softPreserve;
        partiallyPreservedNets = new HashSet<>();
        netToPins = pinsToRoute.stream()
                .filter((spi) -> !spi.isOutPin())
                .collect(Collectors.groupingBy(SitePinInst::getNet));
    }

    public PartialRouter(Design design, RWRouteConfig config, Collection<SitePinInst> pinsToRoute) {
        this(design, config, pinsToRoute, false);
    }

    @Override
    protected void preprocess() {
        // By default, preprocessing is expected to be performed manually and added to pinsToRoute
        // ahead of constructing this PartialRouter class.
        // Preprocessing can be invoked manually with preprocess(Design), as done by
        // routeDesignWithUserDefinedArguments() which needs to infer pinsToRoute.
    }

    @Override
    protected Collection<Net> getTimingNets() {
        return Collections.unmodifiableSet(netToPins.keySet());
    }

    /**
     * Checks whether this arc is part of an existing route.
     * For Nets containing at least one Connection to be routed, all fully routed
     * Connections and their associated Nodes (if any) are preserved. Any such
     * Nodes can (and are encouraged) to be used as part of routing such incomplete
     * Connections. In these cases, the RouteNode.prev member is used to restrict
     * incoming arcs to just the RouteNode already used by the Net; this method
     * detects this case and allows the preserved state to be masked.
     * @param start Start Node of arc.
     * @param end End Node of arc.
     * @return True if arc is part of an existing route.
     */
    protected static boolean isPartOfExistingRoute(RouteNodeGraph routingGraph, RouteNode start, Node end) {
        // End node can only be part of existing route if it is in the graph already
        RouteNode endRnode = routingGraph.getNode(end);
        if (endRnode == null) {
            return false;
        }

        // Presence of a prev pointer means that:
        //   (a) end node has been visited before
        //   (b) only that arc is allowed to enter this end node
        RouteNode prev = endRnode.getPrev();
        if (prev != null) {
            // A visited value of 0 means "never visited", not a search. A search that does not mark the nodes it
            // expands (HoldFixRouter's budgeted one) would otherwise find both ends "visited by 0" and drop the
            // net's own route from the cached children of its source for the rest of the pass.
            if (start.getVisited() != 0 && endRnode.isVisited(start.getVisited())) {
                // Visited possibly from a different arc uphill of end, or possibly from
                // the same start -> end arc during prepareRouteConnection()
                return false;
            }

            if (prev == start && routingGraph.isPreserved(end)) {
                // Arc matches start node and end node is preserved
                // This implies that both start and end nodes must be preserved for the same net
                // (which assumedly is the net we're currently routing, and is asserted upstream)
                assert(routingGraph.getPreservedNet(start) == routingGraph.getPreservedNet(end));
                return true;
            }
        }

        // No presence means that it cannot be a preserved node belonging to the current net's routing
        return false;
    }

    @Override
    protected RouteNodeGraph createRouteNodeGraph() {
        if (config.isTimingDriven()) {
            /* An instantiated delay estimator that is used to calculate delay of routing resources */
            DelayEstimatorBase<InterconnectInfo> estimator = RouterHelper.createDelayEstimator(design, config);
            return new RouteNodeGraphPartialTimingDriven(design, config, estimator);
        } else {
            return new RouteNodeGraphPartial(design, config);
        }
    }

    @Override
    protected TimingManager createTimingManager(ClkRouteTiming clkTiming, Collection<Net> timingNets) {
        final boolean isPartialRouting = true;
        return new TimingManager(design, routerTimer, config, clkTiming, timingNets, isPartialRouting,
                routingGraph.getDelayEstimator());
    }

    @Override
    protected int getNumIndirectConnectionPins() {
        int totalSitePins = 0;
        for (Connection connection : indirectConnections) {
            totalSitePins += (connection.isRouted() && !connection.isCongested()) ? 0 : 1;
        }
        return totalSitePins;
    }

    @Override
    protected int getNumConnectionsCrossingSLRs() {
        int numCrossingSLRs = 0;
        for (Connection c : indirectConnections) {
            numCrossingSLRs += (!c.isCrossSLR() || (c.isRouted() && !c.isCongested())) ? 0 : 1;
        }
        return numCrossingSLRs;
    }

    @Override
    protected void routeGlobalClkNets() {
        Map<Integer, Set<ClockRegion>> usedRoutingTracks = new HashMap<>();
        if (clkNets.isEmpty())
            return;
        reservePreservedClockTracks(usedRoutingTracks);

        for (Net clk : clkNets) {
            List<SitePinInst> clkPins = netToPins.get(clk);
            if (clkPins == null || clkPins.isEmpty()) {
                continue;
            }

            if (!clk.hasPIPs()) {
                super.routeGlobalClkNet(clk, usedRoutingTracks);
            } else {
                System.out.println("INFO: Routing " + clkPins.size() + " pins of clock " + clk + " (non timing-driven)");
                Function<Node, NodeStatus> gns = (node) -> getGlobalRoutingNodeStatus(clk, node);
                UltraScaleClockRouting.incrementalClockRouter(clk, clkPins, gns);
                preserveNet(clk, false);
            }
        }
    }

    /** Versal clock routing and distribution nodes, whose wire names end in their track index. */
    private static final Set<IntentCode> CLOCK_TRACK_INTENTS = EnumSet.of(IntentCode.NODE_GLOBAL_VROUTE,
            IntentCode.NODE_GLOBAL_HROUTE, IntentCode.NODE_GLOBAL_HROUTE_HSR, IntentCode.NODE_GLOBAL_VDISTR,
            IntentCode.NODE_GLOBAL_VDISTR_LVL1, IntentCode.NODE_GLOBAL_VDISTR_LVL2, IntentCode.NODE_GLOBAL_VDISTR_LVL21,
            IntentCode.NODE_GLOBAL_VDISTR_LVL3, IntentCode.NODE_GLOBAL_HDISTR);
    private static final Pattern TRAILING_TRACK = Pattern.compile("(\\d+)$");

    /**
     * Marks the clock tracks that already-routed (preserved) clock nets use, in the clock regions
     * they use them in, so that a clock routed now picks a track free wherever it distributes.
     * Otherwise the Versal clock router avoids only the tracks of clocks routed in the same run.
     * Beside a precompiled shell whose own clocks hold tracks in its regions, it could then pick one
     * of those and leave the clock's distribution there unfinished (antennas, loads unreached).
     */
    private void reservePreservedClockTracks(Map<Integer, Set<ClockRegion>> usedRoutingTracks) {
        if (design.getSeries() != Series.Versal) return;
        Set<Net> toRoute = new HashSet<>(clkNets);
        int nets = 0;
        for (Net n : design.getNets()) {
            if (toRoute.contains(n) || n.isStaticNet() || !n.hasPIPs()) continue;
            boolean counted = false;
            for (PIP pip : n.getPIPs()) {
                Node end = pip.getEndNode();
                if (end == null || !CLOCK_TRACK_INTENTS.contains(end.getIntentCode())) continue;
                Matcher m = TRAILING_TRACK.matcher(end.getWireName());
                ClockRegion cr = end.getTile().getClockRegion();
                if (!m.find() || cr == null) continue;
                usedRoutingTracks.computeIfAbsent(Integer.parseInt(m.group(1)), k -> new HashSet<>()).add(cr);
                counted = true;
            }
            if (counted) nets++;
        }
        if (nets > 0) {
            System.out.println("INFO: " + nets + " routed clock nets already hold tracks " + new TreeSet<>(usedRoutingTracks.keySet())
                    + " in their clock regions; clocks routed now avoid them there");
        }
    }

    /**
     * Nodes no routed connection may use, reserved under a placeholder net before routing: a
     * caller's way to keep a route off resources that are not equivalent everywhere a module
     * relocates (Versal SLL columns differ between otherwise identical column ranges).
     */
    private Collection<Node> blockedNodes = Collections.emptyList();

    /** Sets the nodes to keep every routed connection off (see {@link #blockedNodes}); call before routing. */
    public void setBlockedNodes(Collection<Node> nodes) {
        this.blockedNodes = nodes == null ? Collections.emptyList() : nodes;
    }

    private void preserveBlockedNodes() {
        if (blockedNodes.isEmpty()) {
            return;
        }
        Net blocker = new Net("RWROUTE_BLOCKED_NODES");
        int reserved = 0;
        for (Node node : blockedNodes) {
            if (routingGraph.getPreservedNet(node) == null) {
                routingGraph.preserve(node, blocker);
                reserved++;
            }
        }
        System.out.println("INFO: Blocked " + reserved + " of " + blockedNodes.size() + " nodes from routing");
    }

    @Override
    protected Set<Net> ensureSinkRoutability() {
        preserveBlockedNodes();
        reserveDriversOfUnroutedPins();
        // With all routingGraph.preserveAsync() calls having completed,
        // now check that no sinks are preserved by another net
        // (e.g. a pin was moved from one net to the other, but
        // its old routing was not ripped up and got preserved)
        // if so, unpreserve that blocking net
        Set<Net> unpreserveNets = new HashSet<>();
        for (Connection connection : indirectConnections) {
            if (connection.hasAltSinks()) {
                // Skip connections that have alternate sinks
                continue;
            }
            Net net = connection.getNet();
            Net preservedNet;
            assert((preservedNet = routingGraph.getPreservedNet(connection.getSourceRnode())) == null || preservedNet == net);

            RouteNode sinkRnode = connection.getSinkRnode();
            assert(sinkRnode.getType().isAnyExclusiveSink());
            preservedNet = routingGraph.getPreservedNet(sinkRnode);
            if (preservedNet != null && preservedNet != net) {
                if (preservedNet.isStaticNet()) {
                    System.err.println("ERROR: Unable to unpreserve " + preservedNet + " to allow " + connection.getSink().getSitePinName() + " to be reached. Expect unrouteable connection.");
                    continue;
                }
                unpreserveNets.add(preservedNet);
            }
        }

        if (!unpreserveNets.isEmpty()) {
            System.out.println("INFO: Unpreserving " + unpreserveNets.size() + " nets to ensure sink routability");
            for (Net net : unpreserveNets) {
                System.out.println("\t" + net);
                assert(!net.isStaticNet());
                NetWrapper netWrapper = unpreserveNet(net);
                for (Connection connection : netWrapper.getConnections()) {
                    List<RouteNode> rnodes = connection.getRnodes();
                    if (rnodes.size() < 3) {
                        continue;
                    }
                    // Look for overused exclusive sinks within
                    // this connection's used nodes (except for the first and last used node,
                    // corresponding to source and sink)
                    for (RouteNode rnode : rnodes.subList(1, rnodes.size() - 1)) {
                        if (!rnode.getType().isAnyExclusiveSink() || !rnode.isOverUsed()) {
                            continue;
                        }

                        // If an overused exclusive sink is found -- it must also be used
                        // by the net to which that sink belongs to, so rip up this connection's
                        // routing
                        ripUp(connection);
                        connection.resetRoute();
                        connection.setRouted(false);
                        break;
                    }
                }
            }
        }
        return unpreserveNets;
    }

    @Override
    protected void addGlobalClkRoutingTargets(Net clk) {
        if (!clk.hasPIPs()) {
            super.addGlobalClkRoutingTargets(clk);
        } else {
            preserveNet(clk, true);
            numPreservedClks++;

            List<SitePinInst> clkPins = netToPins.get(clk);
            if (clkPins != null && !clkPins.isEmpty()) {
                clkNets.add(clk);
                numPreservedRoutableNets++;
            } else {
                numNotNeedingRoutingNets++;
            }
        }
    }

    @Override
    protected void addStaticNetRoutingTargets(Net staticNet) {
        if (staticNet.hasPIPs()) {
            // Preserve only the static net's PIPs and its output pins; its input pins will be
            // preserved by routeStaticNets()
            List<SitePinInst> outputPins = new ArrayList<>();
            for (SitePinInst spi : staticNet.getPins()) {
                if (!spi.isOutPin()) {
                    continue;
                }
                outputPins.add(spi);
            }
            routingGraph.preserveAsync(staticNet, outputPins);
            numPreservedStaticNets++;
        }

        List<SitePinInst> staticPins = netToPins.get(staticNet);
        if (staticPins == null || staticPins.isEmpty()) {
            if (staticNet.hasPIPs()) {
                numPreservedRoutableNets++;
            } else {
                numNotNeedingRoutingNets++;
            }
            return;
        }

        staticNetAndRoutingTargets.put(staticNet, staticPins);
    }

    @Override
    protected void preserveNet(Net net, boolean async) {
        List<SitePinInst> pinsToRoute = null;
        if (!net.isStaticNet()) {
            // For signal nets, only preserve those pins that are not to be routed
            // All sink pins must be preserved for static nets since the static router does not resolve conflicts
            pinsToRoute = netToPins.get(net);
            if (pinsToRoute == null && !net.isClockNet() && !net.getSinkPins().isEmpty()) {
                synchronized (preservedNonTargetNets) {
                    preservedNonTargetNets.add(net);
                }
            }
        }
        List<SitePinInst> pinsToPreserve;
        if (pinsToRoute == null) {
            pinsToPreserve = net.getPins();
        } else {
            pinsToPreserve = new ArrayList<>();
            Set<SitePinInst> pinsToRouteSet = new HashSet<>(pinsToRoute);
            for (SitePinInst spi : net.getPins()) {
                if (!pinsToRouteSet.contains(spi)) {
                    pinsToPreserve.add(spi);
                }
            }
        }
        if (async) {
            routingGraph.preserveAsync(net, pinsToPreserve);
        } else {
            routingGraph.preserve(net, pinsToPreserve);
        }
    }

    @Override
    protected void addNetConnectionToRoutingTargets(Net net) {
        List<SitePinInst> pinsToRoute = netToPins.get(net);
        if (pinsToRoute != null) {
            assert(!pinsToRoute.isEmpty());

            NetWrapper netWrapper = createNetWrapperAndConnections(net);

            List<SitePinInst> sinkPins = net.getSinkPins();
            boolean partiallyPreserved = (pinsToRoute.size() < sinkPins.size());
            if (partiallyPreserved) {
                partiallyPreservedNets.add(netWrapper);
            }

            if (net.hasPIPs()) {
                // Create all nodes used by this net and set its previous pointer so that:
                // (a) the routing for each connection can be recovered by
                //      finishRouteConnection()
                // (b) RouteNode.setChildren() will know to only allow this incoming
                //     arc on these nodes
                for (PIP pip : net.getPIPs()) {
                    Node start = (pip.isReversed()) ? pip.getEndNode() : pip.getStartNode();
                    Node end = (pip.isReversed()) ? pip.getStartNode() : pip.getEndNode();

                    // Do not include arcs that the router wouldn't explore
                    // e.g. those that leave the INT tile, since we project pins to their INT tile
                    // Except for routethru PIPs where the start node is not in an excluded tile.
                    if (RouteNodeGraph.isExcludedTile(end) &&
                            (!pip.isRouteThru() || RouteNodeGraph.isExcludedTile(start))) {
                        continue;
                    }

                    // Skip PIPs that would otherwise get projected away
                    if (isExcludedPip(start, end)) {
                        continue;
                    }

                    RouteNode rstart = routingGraph.getOrCreate(start);
                    RouteNode rend = routingGraph.getOrCreate(end);
                    if (pip.isPIPFixed()) {
                        rend.setArcLocked(true);
                    }
                    assert(rend.getPrev() == null);
                    rend.setPrev(rstart);

                    // When lutRoutethru is disabled, RWRoute does not normally explore non-sink PINFEED nodes.
                    // Here, these nodes exist because they were on a previously-preserved net: mark these as
                    // INACCESSIBLE such that once this connection gets rerouted, this node can't be used again.
                    if (!routingGraph.lutRoutethru && pip.isRouteThru()) {
                        assert(rstart.getIntentCode() == IntentCode.NODE_PINFEED);
                        assert(rstart.getType() == RouteNodeType.LOCAL_EAST || rstart.getType() == RouteNodeType.LOCAL_WEST);
                        rstart.setType(RouteNodeType.INACCESSIBLE);
                    }
                }

                // Use the prev pointers to attempt to recover routing for all indirect connections
                for (Connection connection : netWrapper.getConnections()) {
                    if (connection.isDirect()) {
                        continue;
                    }

                    RouteNode sinkRnode = connection.getSinkRnode();
                    finishRouteConnection(connection, sinkRnode);
                }
            }
        }

        if (net.hasPIPs()) {
            preserveNet(net, true);
            numPreservedWire++;
            numPreservedRoutableNets++;
        }
    }

    /** Nets that are not routing targets and whose sink pins were preserved (routed or not). */
    private final List<Net> preservedNonTargetNets = new ArrayList<>();

    /**
     * For each preserved sink pin of a net that is not a routing target and does not reach the pin
     * yet (a port net of a template whose proxy flop was removed), reserves one free node that can
     * drive the pin's uphill node when that is a bounce node: a bounce node has a handful of
     * drivers, and once the nets routed now have taken all of them the pin cannot be reached later.
     * Runs after every preserved route is in the graph.
     */
    private void reserveDriversOfUnroutedPins() {
        if (!routingGraph.isVersal || preservedNonTargetNets.isEmpty()) {
            return;
        }
        int reserved = 0, missing = 0;
        // Finding the pins without a driver of their own only reads the graph and covers every preserved pin
        // (millions beside the V80 shell), so the nets are scanned in parallel. Those pins are few, and their
        // reservations are made serially below, in a fixed order.
        Queue<SitePinInst> candidates = new ConcurrentLinkedQueue<>();
        preservedNonTargetNets.parallelStream().forEach(net -> {
            for (SitePinInst pin : net.getSinkPins()) {
                Node pinNode = pin.getConnectedNode();
                if (pinNode == null) continue;
                List<Node> uphill = pinNode.getAllUphillNodes();
                if (uphill.size() != 1 || uphill.get(0).getIntentCode() != IntentCode.NODE_PINBOUNCE) continue;
                boolean has = false;
                for (Node driver : uphill.get(0).getAllUphillNodes()) {
                    if (driver.getIntentCode() == IntentCode.NODE_INODE && routingGraph.getPreservedNet(driver) == net) { has = true; break; }
                }
                if (!has) candidates.add(pin);
            }
        });
        List<SitePinInst> ordered = new ArrayList<>(candidates);
        ordered.sort(Comparator.comparing((SitePinInst q) -> q.getNet().getName()).thenComparing(SitePinInst::getName).thenComparing(q -> q.getSiteInst().getSiteName()));
        for (SitePinInst pin : ordered) {
            Net net = pin.getNet();
            List<Node> uphill = pin.getConnectedNode().getAllUphillNodes();
            if (uphill.size() != 1 || uphill.get(0).getIntentCode() != IntentCode.NODE_PINBOUNCE) {
                continue;
            }
            Node bounce = uphill.get(0);
            boolean has = false;
            Node free = null;
            for (Node driver : bounce.getAllUphillNodes()) {
                if (driver.getIntentCode() != IntentCode.NODE_INODE) {
                    continue;
                }
                Net owner = routingGraph.getPreservedNet(driver);
                if (owner == net) {
                    has = true;
                    break;
                }
                if (owner == null && free == null) {
                    free = driver;
                }
            }
            if (has) {
                continue;
            }
            if (free == null) {
                missing++;
                continue;
            }
            routingGraph.preserve(free, net);
            reserved++;
        }
        if (reserved > 0 || missing > 0) {
            System.out.println("INFO: Reserved a driver node for " + reserved + " sink pins of unrouted nets"
                    + (missing > 0 ? "; " + missing + " have none left" : ""));
        }
    }

    protected boolean isExcludedPip(Node start, Node end) {
        if (!routingGraph.isVersal) {
            return false;
        }

        // Skip all PIPs downstream from a NODE_INTF_CTRL/NODE_IMUX (since these are the intents that
        // RouterHelper.projectInputPinToINTNode() will terminate at)
        // {NODE_INTF_CTRL,NODE_IMUX} -> NODE_PINFEED -> NODE_IRI -> NODE_IRI -> NODE_PINFEED (site pin)
        IntentCode startIntent = start.getIntentCode();
        if (startIntent == IntentCode.NODE_INTF_CTRL || startIntent == IntentCode.NODE_IMUX ||
                startIntent == IntentCode.NODE_IRI) {
            return true;
        }

        IntentCode endIntent = end.getIntentCode();
        if (endIntent == IntentCode.NODE_IRI ||
                // Skip NODE_OUTPUT -> NODE_INTF[24] since RouterHelper.projectOutputPinToINTNode()
                // terminates at the latter
                endIntent == IntentCode.NODE_INTF2 || endIntent == IntentCode.NODE_INTF4) {
            return true;
        }
        return false;
    }

    @Override
    protected boolean saveRouting(Connection connection, RouteNode rnode) {
        if (super.saveRouting(connection, rnode)) {
            return true;
        }

        List<RouteNode> rnodes = connection.getRnodes();
        RouteNode sourceRnode = rnodes.get(rnodes.size() - 1);
        assert(sourceRnode != connection.getSourceRnode()); // Would have returned already
        if (sourceRnode == rnode) {
            // No back-tracking beyond the first node
            assert(rnodes.size() == 1);
            return false;
        }
        assert(rnodes.size() > 1);

        // Check if alternate source exists (without creating one if it doesn't)
        if (connection.getNet().getAlternateSource() != null) {
            Pair<SitePinInst,RouteNode> altSourceAndRnode = connection.getOrCreateAlternateSource(routingGraph);
            assert(altSourceAndRnode != null);
            RouteNode altSourceRnode = altSourceAndRnode.getSecond();
            if (sourceRnode == altSourceRnode) {
                // We backtracked to the alternate source
                SitePinInst altSource = altSourceAndRnode.getFirst();
                connection.setSource(altSource);
                connection.setSourceRnode(altSourceRnode);
                return true;
            }
        }
        return false;
    }

    @Override
    protected void finishRouteConnection(Connection connection, RouteNode rnode) {
        super.finishRouteConnection(connection, rnode);

        if (!connection.isRouted()) {
            connection.resetRoute();
        }
    }

    /**
     * Return preserved nets that are using resources immediately downhill of the source and
     * immediately uphill of the sink of the connection.
     * @param connection The connection in question.
     * @return Collection of nets.
     */
    protected Collection<Net> pickNetsToUnpreserve(Connection connection) {
        Set<Net> unpreserveNets = new HashSet<>();

        RouteNode sourceRnode = connection.getSourceRnode();
        RouteNode sinkRnode = connection.getSinkRnode();

        List<Node> candidateNodes = new ArrayList<>();
        // Consider the cases of [A-H](X|_I) site pins which are accessed through a bounce node,
        // meaning this connection may be unroutable because another net is preserving this node
        candidateNodes.add(sinkRnode);
        // Find those reserved signals that are using uphill nodes of the target pin node
        candidateNodes.addAll(sinkRnode.getAllUphillNodes());
        // Find those preserved nets that are using downhill nodes of the source pin node
        candidateNodes.addAll(sourceRnode.getAllDownhillNodes());
        // A LUT pin's IMUX is fed by INODEs. When those (or the wires into the one still free) are
        // all a macro's own routing, the pin has no way in from the fabric, and the nets two levels
        // up are the ones that have to move.
        for (Node up : sinkRnode.getAllUphillNodes()) {
            for (Node up2 : up.getAllUphillNodes()) {
                candidateNodes.add(up2);
                if (routingGraph.getPreservedNet(up2) == null) {
                    for (Node up3 : up2.getAllUphillNodes()) candidateNodes.add(up3);
                }
            }
        }

        for(Node node : candidateNodes) {
            Net toRoute = routingGraph.getPreservedNet(node);
            if(toRoute == null) continue;
            if(toRoute.isClockNet() || toRoute.isStaticNet()) continue;
            if(crossesSlr(toRoute)) continue;   // a precompiled SLR crossing's SLL path: routed for hold at the precompile, not to be redone here
            if(onGlobalNodes(toRoute)) continue;   // a net on clock-leaf nodes: the routing graph has no cost for those (RouteNode.setBaseCost throws)
            unpreserveNets.add(toRoute);
        }

        unpreserveNets.removeIf((net) -> {
            NetWrapper netWrapper = nets.get(net);
            if (netWrapper == null)
                return false;
            if (partiallyPreservedNets.contains(netWrapper))
                return false;
            // Net already seen and is fully unpreserved
            return true;
        });

        return unpreserveNets;
    }

    /**
     * Summarises the sink-side candidate nodes of {@link #pickNetsToUnpreserve} for the soft-preserve log
     * message: how many there are, how many a net preserves, and how many of those belong to a static or
     * clock net, to an SLL net, or to a net that is already a routing target.
     */
    private String pickNetsToUnpreserveDiagnostic(Connection connection) {
        RouteNode sinkRnode = connection.getSinkRnode();
        int nodes = 0, preserved = 0, staticOrClock = 0, sll = 0, target = 0;
        List<Node> candidates = new ArrayList<>();
        candidates.add(sinkRnode);
        candidates.addAll(sinkRnode.getAllUphillNodes());
        for (Node up : sinkRnode.getAllUphillNodes()) {
            for (Node up2 : up.getAllUphillNodes()) {
                candidates.add(up2);
                if (routingGraph.getPreservedNet(up2) == null) candidates.addAll(up2.getAllUphillNodes());
            }
        }
        for (Node node : candidates) {
            nodes++;
            Net n = routingGraph.getPreservedNet(node);
            if (n == null) continue;
            preserved++;
            if (n.isClockNet() || n.isStaticNet()) staticOrClock++;
            else if (crossesSlr(n)) sll++;
            else if (nets.get(n) != null && !partiallyPreservedNets.contains(nets.get(n))) target++;
        }
        return nodes + " candidate nodes, " + preserved + " preserved, " + staticOrClock + " static/clock, " + sll + " SLL, " + target + " already routing targets";
    }

    /** Whether any of the net's PIPs is on a global (clock) node, which the routing graph cannot represent. */
    private static boolean onGlobalNodes(Net net) {
        for (PIP pip : net.getPIPs()) {
            if (pip.getStartNode().getIntentCode().name().startsWith("NODE_GLOBAL") || pip.getEndNode().getIntentCode().name().startsWith("NODE_GLOBAL")) return true;
        }
        return false;
    }

    /** Whether any of the net's PIPs is on a super long line between SLRs. */
    private static boolean crossesSlr(Net net) {
        for (PIP pip : net.getPIPs()) {
            String w = pip.getStartWireName();
            if (w.contains("SLL") || w.contains("LAG") || pip.getEndWireName().contains("SLL") || pip.getEndWireName().contains("LAG")) return true;
        }
        return false;
    }

    /**
     * Unpreserves nets to release routing resource to resolve congestion that blocks the
     * routablity of a connection.
     * The {@link #pickNetsToUnpreserve} method is called to get which nets are to be
     * unpreserved and its resources released for consideration by others.
     * @param connection The connection in question.
     * @return The number of unrouted nets.
     */
    protected int unpreserveNetsAndReleaseResources(Connection connection) {
        Collection<Net> unpreserveNets = pickNetsToUnpreserve(connection);
        if (unpreserveNets.isEmpty()) {
            return 0;
        }

        System.out.println("INFO: Unpreserving " + unpreserveNets.size() + " nets due to unroutable connection");
        for (Net net : unpreserveNets) {
            System.out.println("\t" + net);
            unpreserveNet(net);
        }

        return unpreserveNets.size();
    }

    protected NetWrapper unpreserveNet(Net net) {
        assert(!net.getName().equals(Net.Z_NET));

        Set<RouteNode> rnodes = new HashSet<>();
        NetWrapper netWrapper = nets.get(net);
        if (netWrapper != null) {
            // Net already exists -- any unrouted connection will cause the
            // net to exist, but already routed connections will already have
            // been preserved

            boolean removed = partiallyPreservedNets.remove(netWrapper);
            assert(removed);

            // Collect all nodes used by this net
            for (PIP pip : net.getPIPs()) {
                Node start = (pip.isReversed()) ? pip.getEndNode() : pip.getStartNode();
                Node end = (pip.isReversed()) ? pip.getStartNode() : pip.getEndNode();

                // Do not include arcs that the router wouldn't explore
                // e.g. those that leave the INT tile, since we project pins to their INT tile.
                // Except for routethru PIPs.
                if (RouteNodeGraph.isExcludedTile(end) && !pip.isRouteThru()) {
                    continue;
                }

                // Skip PIPs that would otherwise get projected away
                if (isExcludedPip(start, end)) {
                    continue;
                }

                // Since net already exists, all the nodes it uses must already
                // have been created
                RouteNode rend = routingGraph.getNode(end);
                assert(rend != null);
                if (pip.isPIPFixed()) {
                    // Do not unpreserve locked nodes
                    assert(rend.isArcLocked());
                    continue;
                }

                RouteNode rstart = routingGraph.getNode(start);
                assert(rstart != null);
                boolean rstartAdded = rnodes.add(rstart);
                boolean startPreserved = routingGraph.unpreserve(start);
                assert(rstartAdded == startPreserved);

                boolean rendAdded = rnodes.add(rend);
                boolean endPreserved = routingGraph.unpreserve(end);
                assert(rendAdded == endPreserved);

                // Check the prev pointer is consistent with PIP
                assert(rend.getPrev() == rstart);
            }
        } else {
            // Net needs to be created
            netWrapper = createNetWrapperAndConnections(net);

            // Collect all nodes used by this net
            for (PIP pip : net.getPIPs()) {
                Node start = (pip.isReversed()) ? pip.getEndNode() : pip.getStartNode();
                Node end = (pip.isReversed()) ? pip.getStartNode() : pip.getEndNode();

                // Do not include arcs that the router wouldn't explore
                // e.g. those that leave the INT tile, since we project pins to their INT tile
                // Except for routethru PIPs where the start node is not in an excluded tile.
                if (RouteNodeGraph.isExcludedTile(end) &&
                        (!pip.isRouteThru() || RouteNodeGraph.isExcludedTile(start))) {
                    continue;
                }

                if (pip.isPIPFixed()) {
                    // Do not unpreserve locked nodes
                    RouteNode rend = routingGraph.getNode(end);
                    assert(rend == null);
                    continue;
                }

                // Skip PIPs that would otherwise get projected away
                if (isExcludedPip(start, end)) {
                    continue;
                }

                boolean startPreserved = routingGraph.unpreserve(start);
                boolean endPreserved = routingGraph.unpreserve(end);

                RouteNode rstart = routingGraph.getOrCreate(start);
                RouteNode rend = routingGraph.getOrCreate(end);
                boolean rstartAdded = rnodes.add(rstart);
                boolean rendAdded = rnodes.add(rend);
                assert(rstartAdded == startPreserved);
                assert(rendAdded == endPreserved);

                // Also set the prev pointer according to the PIP
                assert (rend.getPrev() == null);
                rend.setPrev(rstart);

                // When lutRoutethru is disabled, RWRoute does not normally explore non-sink PINFEED nodes.
                // Here, these nodes exist because they were on a previously-preserved net: mark these as
                // INACCESSIBLE such that once this connection gets rerouted, this node can't be used again.
                if (!routingGraph.lutRoutethru && pip.isRouteThru()) {
                    assert(rstart.getIntentCode() == IntentCode.NODE_PINFEED);
                    assert(rstart.getType() == RouteNodeType.LOCAL_EAST || rstart.getType() == RouteNodeType.LOCAL_WEST);
                    rstart.setType(RouteNodeType.INACCESSIBLE);
                }
            }

            // Try and use prev pointers to recover the routing for each connection
            for (Connection connection : netWrapper.getConnections()) {
                assert(!connection.isDirect());
                RouteNode sourceRnode = connection.getSourceRnode();
                RouteNode sinkRnode = connection.getSinkRnode();
                assert(sourceRnode.getType() == RouteNodeType.EXCLUSIVE_SOURCE);
                assert(sinkRnode.getType().isAnyExclusiveSink());

                finishRouteConnection(connection, sinkRnode);
            }

            netToPins.put(net, net.getSinkPins());

            // Update the timing graph
            if (timingManager != null) {
                timingManager.getTimingGraph().addNetDelayEdges(net);
                timingManager.setTimingEdgesOfConnections(netWrapper.getConnections());
                for (Connection netnewConnection : netWrapper.getConnections()) {
                    netnewConnection.updateRouteDelay();
                }
            }
        }

        for (RouteNode rnode : rnodes) {
            // Check already unpreserved above
            assert(!routingGraph.isPreserved(rnode));

            if (rnode.getType() == RouteNodeType.INACCESSIBLE) {
                continue;
            }

            // Each rnode should be added as a child to all of its parents
            // that already exist
            for (Node uphill : rnode.getAllUphillNodes()) {
                RouteNode parent = routingGraph.getNode(uphill);
                if (parent == null)
                    continue;

                // Reset its list of children so that they may be regenerated to include the
                // newly unpreserved node
                parent.resetChildren();
            }
        }

        numPreservedWire--;
        numPreservedRoutableNets--;
        return netWrapper;
    }

    /** How many iterations each connection has been unroutable in. */
    private final Map<Connection, Integer> unroutableCount = new HashMap<>();
    /** Connections soft preserve has already unpreserved nets for. */
    private final Set<Connection> unpreservedFor = new HashSet<>();

    @Override
    protected boolean handleUnroutableConnection(Connection connection) {
        enlargeBoundingBox(connection);
        if (routeIteration == 1 && swapOutputPin(connection)) {
            return true;
        }
        // A connection that stays unroutable while its bounding box grows has no path at all, not a
        // congested one. A sink whose only ways in are held by a preserved net can get through the
        // first iterations on a route that congestion resolution later rips up (a LUT route-through
        // of a slice the preserved macro fills), and only then show as unroutable. So soft preserve
        // also acts the second time a connection is unroutable, once per connection.
        int count = unroutableCount.merge(connection, 1, Integer::sum);
        if (softPreserve && !unpreservedFor.contains(connection) && (
                // First iteration, without alternate source
                (routeIteration == 1 && connection.getNet().getAlternateSource() == null) ||
                // Second iteration, with alternate source
                (routeIteration == 2 && connection.getNet().getAlternateSource() != null) ||
                count >= 2)
        ) {
             int netsUnpreserved = unpreserveNetsAndReleaseResources(connection);
             if (netsUnpreserved > 0) {
                 unpreservedFor.add(connection);
                 return true;
             }
             if (count == 2) System.out.println("INFO: soft preserve found no net to unpreserve for " + connection.getSink() + " of " + connection.getNet().getName()
                     + " (iteration " + routeIteration + ", " + pickNetsToUnpreserveDiagnostic(connection) + ")");
        }
        abandonConnectionIfUnroutable(connection);
        return false;
    }

    /**
     * Partially routes all unrouted sinks in a {@link Design} instance; fully-routed sinks will have their routing preserved.
     * @param design The {@link Design} instance to be routed.
     * @param args An array of string arguments, can be null.
     * If null, the design will be routed in the full timing-driven routing mode with default a {@link RWRouteConfig} instance.
     * The "--softPreserve" argument, if present, is consumed here (and not forwarded to {@link RWRouteConfig})
     * to allow routed nets to be unrouted and subsequently rerouted in order to improve routability.
     * For more options of the configuration, please refer to the {@link RWRouteConfig} class.
     * @return Routed design.
     */
    public static Design routeDesignWithUserDefinedArguments(Design design, String[] args) {
        boolean softPreserve = false;
        if (args != null) {
            // Splice out every occurrence, since RWRouteConfig would not recognize this argument.
            // No copying occurs when absent (the common case)
            for (int i = 0; i < args.length; i++) {
                if (!args[i].equals("--softPreserve")) {
                    continue;
                }
                softPreserve = true;
                String[] filtered = new String[args.length - 1];
                System.arraycopy(args, 0, filtered, 0, i);
                System.arraycopy(args, i + 1, filtered, i, filtered.length - i);
                args = filtered;
                i--;
            }
        }
        List<SitePinInst> pinsToRoute = null;

        // Uses the default configuration if basic usage only.
        return routeDesignWithUserDefinedArguments(design, args, pinsToRoute, softPreserve);
    }

    /**
     * Partially routes all given sinks in a {@link Design} instance; fully-routed sinks will have their routing preserved
     * if "softPreserve" is false, otherwise such sinks may be lazily-rerouted when attempting to route other congested sinks.
     * @param design The {@link Design} instance to be routed.
     * @param args An array of string arguments, can be null.
     * If null, the design will be routed in the full timing-driven routing mode with default a {@link RWRouteConfig} instance.
     * For more options of the configuration, please refer to the {@link RWRouteConfig} class.
     * @param pinsToRoute Collection of {@link SitePinInst}-s to be routed. If null, route all unrouted pins in the design.
     * @param softPreserve Allow routed nets to be unrouted and subsequently rerouted in order to improve routability.
     * @return Routed design.
     */
    public static Design routeDesignWithUserDefinedArguments(Design design,
                                                             String[] args,
                                                             Collection<SitePinInst> pinsToRoute,
                                                             boolean softPreserve) {
        return routeDesignWithUserDefinedArguments(design, args, pinsToRoute, softPreserve, null);
    }

    /** As above, keeping every routed connection off {@code blockedNodes} (see {@link #setBlockedNodes}). */
    public static Design routeDesignWithUserDefinedArguments(Design design,
                                                             String[] args,
                                                             Collection<SitePinInst> pinsToRoute,
                                                             boolean softPreserve,
                                                             Collection<Node> blockedNodes) {
        // Instantiates a RWRouteConfig Object and parses the arguments.
        // Uses the default configuration if basic usage only.
        RWRouteConfig config = new RWRouteConfig(args);
        if (pinsToRoute == null) {
            preprocess(design);
            pinsToRoute = getUnroutedPins(design);
        }

        if (config.isMaskNodesCrossRCLK()) {
            System.out.println("WARNING: Masking nodes across RCLK for partial routing could result in routability problems.");
        }

        PartialRouter router = new PartialRouter(design, config, pinsToRoute, softPreserve);
        router.setBlockedNodes(blockedNodes);
        return routeDesign(router);
    }

    /**
     * Return all SitePinInst objects belonging to fully unrouted nets (containing no routing PIPs).
     * @param design The {@link Design} instance to be examined.
     * @return A list of unrouted SitePinInst objects.
     */
    public static List<SitePinInst> getUnroutedPins(Design design) {
        List<SitePinInst> pinsToRoute = new ArrayList<>();
        for (Net net : design.getNets()) {
            if (net.getSource() == null && !net.isStaticNet()) {
                // Source-less nets may exist since this is an out-of-context design
                continue;
            }
            for (SitePinInst spi : net.getPins()) {
                if (spi.isRouted() || spi.isOutPin()) {
                    continue;
                }
                pinsToRoute.add(spi);
            }
        }
        return pinsToRoute;
    }

    /**
     * Calls {@link RWRoute#preprocess(Design)} to preprocess the design, and furthermore
     * update the SitePinInst.isRouted() result for all pins in the design.
     * @param design Design to preprocess
     */
    public static void preprocess(Design design) {
        RWRoute.preprocess(design);
        DesignTools.updatePinsIsRouted(design);
    }

    /**
     * Routes a design in the partial non-timing-driven routing mode.
     * @param design The {@link Design} instance to be routed.
     * @param pinsToRoute Collection of {@link SitePinInst}-s to be routed. If null, route all unrouted pins in the design.
     */
    public static Design routeDesignPartialNonTimingDriven(Design design, Collection<SitePinInst> pinsToRoute) {
        boolean softPreserve = false;
        return routeDesignPartialNonTimingDriven(design, pinsToRoute, softPreserve);
    }

    /**
     * Routes a design in the partial non-timing-driven routing mode.
     * @param design The {@link Design} instance to be routed.
     * @param pinsToRoute Collection of {@link SitePinInst}-s to be routed. If null, route all unrouted pins in the design.
     * @param softPreserve Allow routed nets to be unrouted and subsequently rerouted in order to improve routability.
     */
    public static Design routeDesignPartialNonTimingDriven(Design design, Collection<SitePinInst> pinsToRoute, boolean softPreserve) {
        return routeDesignWithUserDefinedArguments(design, new String[] {
                "--fixBoundingBox",
                // use U-turn nodes and no masking of nodes cross RCLK
                // Pros: maximum routability
                // Con: might result in delay optimism and a slight increase in runtime
                "--useUTurnNodes",
                "--nonTimingDriven",
                "--verbose"},
                pinsToRoute, softPreserve);
    }

    /**
     * Routes a design in the partial timing-driven routing mode.
     * @param design The {@link Design} instance to be routed.
     * @param pinsToRoute Collection of {@link SitePinInst}-s to be routed. If null, route all unrouted pins in the design.
     * @param softPreserve Allow routed nets to be unrouted and subsequently rerouted in order to improve routability.
     */
    public static Design routeDesignPartialTimingDriven(Design design, Collection<SitePinInst> pinsToRoute, boolean softPreserve) {
        return routeDesignWithUserDefinedArguments(design, new String[] {
                "--fixBoundingBox",
                // use U-turn nodes and no masking of nodes cross RCLK
                // Pros: maximum routability
                // Con: might result in delay optimism and a slight increase in runtime
                "--useUTurnNodes",
                "--verbose"},
                pinsToRoute, softPreserve);
    }

    /**
     * The main interface of {@link PartialRouter} that reads in a {@link Design} checkpoint,
     * and parses the arguments for the {@link RWRouteConfig} object of the router.
     * Specifically, only unrouted sinks will be tackled; all routed sinks will have their routing preserved
     * and not be re-routed.
     * @param args An array of strings that are used to create a {@link RWRouteConfig} object for the router.
     */
    public static void main(String[] args) {
        if (args.length < 2) {
            System.out.println("USAGE: <input.dcp> <output.dcp> [--softPreserve]");
            return;
        }
        // Reads the output directory and set the output design checkpoint file name
        String routedDCPfileName = args[1];

        CodePerfTracker t = new CodePerfTracker("PartialRouter", true);

        // Reads in a design checkpoint and routes it
        String[] rwrouteArgs = Arrays.copyOfRange(args, 2, args.length);
        Design routed = routeDesignWithUserDefinedArguments(Design.readCheckpoint(args[0]), rwrouteArgs);

        // Writes out the routed design checkpoint
        routed.writeCheckpoint(routedDCPfileName,t);
        System.out.println("\nINFO: Wrote routed design\n " + routedDCPfileName + "\n");
    }
}
