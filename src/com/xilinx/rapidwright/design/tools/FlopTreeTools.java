/*
 * Copyright (c) 2026, Advanced Micro Devices, Inc.
 * All rights reserved.
 *
 * Author: Andrew Butt, AMD Advanced Research and Development.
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
package com.xilinx.rapidwright.design.tools;

import com.xilinx.rapidwright.design.Cell;
import com.xilinx.rapidwright.design.Design;
import com.xilinx.rapidwright.design.DesignTools;
import com.xilinx.rapidwright.design.Net;
import com.xilinx.rapidwright.design.RelocatableTileRectangle;
import com.xilinx.rapidwright.design.SiteInst;
import com.xilinx.rapidwright.design.SitePinInst;
import com.xilinx.rapidwright.design.Unisim;
import com.xilinx.rapidwright.device.BEL;
import com.xilinx.rapidwright.device.ClockRegion;
import com.xilinx.rapidwright.device.BELPin;
import com.xilinx.rapidwright.device.Device;
import com.xilinx.rapidwright.device.Node;
import com.xilinx.rapidwright.device.PIP;
import com.xilinx.rapidwright.device.Wire;
import com.xilinx.rapidwright.device.SLR;
import com.xilinx.rapidwright.device.Series;
import com.xilinx.rapidwright.device.Site;
import com.xilinx.rapidwright.device.SiteTypeEnum;
import com.xilinx.rapidwright.device.Tile;
import com.xilinx.rapidwright.eco.ECOPlacementHelper;
import com.xilinx.rapidwright.eco.ECOTools;
import com.xilinx.rapidwright.edif.EDIFHierCellInst;
import com.xilinx.rapidwright.edif.EDIFHierNet;
import com.xilinx.rapidwright.edif.EDIFHierPortInst;
import com.xilinx.rapidwright.edif.EDIFNet;
import com.xilinx.rapidwright.edif.EDIFNetlist;
import com.xilinx.rapidwright.edif.EDIFPortInst;
import com.xilinx.rapidwright.edif.EDIFTools;
import com.xilinx.rapidwright.placer.blockplacer.Point;
import com.xilinx.rapidwright.util.Pair;
import org.jetbrains.annotations.NotNull;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.Collections;
import java.util.EnumSet;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.NoSuchElementException;
import java.util.function.Predicate;
import java.util.Set;
import java.util.stream.Collectors;

public class FlopTreeTools {

    private static final Set<SiteTypeEnum> VALID_CENTROID_SITE_TYPES = EnumSet.of(
            SiteTypeEnum.SLICEL, SiteTypeEnum.SLICEM);

    /**
     * Approximate tile-row distance spanned by a single SLL super-long-line on
     * Versal devices. Used by {@link #insertSourceChainToSLR} to place the bottom
     * SLR-crossing flop one SLL hop away from the top one so that the boundary
     * crossing uses a single SLL wire rather than a multi-hop detour.
     */
    private static final int SLL_WIRE_LENGTH_ROWS = 87;

    /**
     * Max acceptable tile-row distance from the SLR boundary for the
     * {@code slr_xing_top} flop. Constrains the spiral search so this flop
     * lands close enough to the boundary to use an SLL endpoint.
     */
    private static final int MAX_SLR_XING_TOP_FROM_BOUNDARY_ROWS = 30;

    private static class PortInstQuadrants implements Iterable<List<EDIFHierPortInst>> {
        List<EDIFHierPortInst> topLeft;
        List<EDIFHierPortInst> topRight;
        List<EDIFHierPortInst> bottomLeft;
        List<EDIFHierPortInst> bottomRight;

        PortInstQuadrants() {
            topLeft = new ArrayList<>();
            topRight = new ArrayList<>();
            bottomLeft = new ArrayList<>();
            bottomRight = new ArrayList<>();
        }

        @Override
        public @NotNull Iterator<List<EDIFHierPortInst>> iterator() {
            return Arrays.asList(topLeft, topRight, bottomLeft, bottomRight).iterator();
        }
    }

    private static Pair<Cell, Net> createAndPlaceFlopForTree(Design design, EDIFHierNet logicalNet, String newNetName,
                                                             Pair<Site, BEL> loc, EDIFHierNet clk,
                                                             List<EDIFHierPortInst> portInsts) {
        Cell flop = design.createAndPlaceCell(design.getTopEDIFCell(), newNetName, Unisim.FDRE, loc.getFirst(),
                loc.getSecond());
        Net net = design.createNet(newNetName);
        net.connect(flop, "Q");
        design.getGndNet().connect(flop, "R");
        design.getVccNet().connect(flop, "CE");
        EDIFHierCellInst flopHierCellInst = flop.getEDIFHierCellInst();
        EDIFHierPortInst clkHierPortInst = flopHierCellInst.getPortInst("C");
        if (clkHierPortInst == null) {
            clk.getNet().createPortInst("C", flopHierCellInst.getInst());
            clkHierPortInst = flopHierCellInst.getPortInst("C");
        }
        EDIFTools.connectPortInstsThruHier(clk, clkHierPortInst, newNetName + "_clk");
        // and physically, as its other pins below: its site pin and the site route to the flop, which
        // SiteInst.routeSite would otherwise add after the fact, finding the net through the
        // netlist's parent net map (rebuilt after every ECO, a pass over the whole netlist). Net.connect
        // leaves the logical connection made above as it is.
        Net physClk = clockPhysicalNet(design, clk.getHierarchicalNetName());
        if (physClk != null) physClk.connect(flop, "C");
        EDIFNet origNet = logicalNet.getNet();
        if (!portInsts.isEmpty()) {
            ECOTools.disconnectNet(design, portInsts.stream().filter(EDIFHierPortInst::isInput).collect(Collectors.toList()));
            Map<EDIFHierNet, List<EDIFHierPortInst>> netToPortInsts = new HashMap<>();
            netToPortInsts.put(net.getLogicalHierNet(), portInsts);
            ECOTools.connectNet(design, netToPortInsts, null);
        }
        Net origPhysNet = design.getNet(logicalNet.getHierarchicalNetName());
        if (origPhysNet == null) {
            if (origNet.isGND()) {
                origPhysNet = design.getGndNet();
            } else if (origNet.isVCC()) {
                origPhysNet = design.getVccNet();
            } else {
                origPhysNet = design.createNet(logicalNet);
            }
        }
        origPhysNet.connect(flop, "D");
        return new Pair<>(flop, net);
    }

    private static Site findCentroidOfPortInsts(Design design, List<EDIFHierPortInst> portInsts) {
        List<Point> points = new ArrayList<>();
        for (EDIFHierPortInst leafInst : portInsts) {
            Cell cell = design.getCell(leafInst.getFullHierarchicalInstName());
            if (cell != null && cell.isPlaced()) {
                Tile t = cell.getTile();
                Point p = new Point(t.getColumn(), t.getRow());
                points.add(p);
            }
        }

        return ECOPlacementHelper.getCentroidOfPoints(design.getDevice(), points, VALID_CENTROID_SITE_TYPES);
    }

    private static PortInstQuadrants splitPortInstsIntoQuadrants(Design design, List<EDIFHierPortInst> portInsts,
                                                                 Site centroid) {
        return splitPortInstsIntoQuadrants(design, portInsts, centroid, false);
    }

    /**
     * The sinks by quadrant around {@code centroid}; with {@code keepSharedPinRouting}, sinks whose
     * pins share routing across the column cut kept together ({@link #keepSharedPinRoutingTogether}),
     * as the tree's levels split them (not where the split only locates a flop).
     */
    private static PortInstQuadrants splitPortInstsIntoQuadrants(Design design, List<EDIFHierPortInst> portInsts,
                                                                 Site centroid, boolean keepSharedPinRouting) {
        PortInstQuadrants quadrants = new PortInstQuadrants();

        Tile tile = centroid.getTile();
        int tileColumn = tile.getColumn();
        int tileRow = tile.getRow();

        for (EDIFHierPortInst portInst : portInsts) {
            Cell cell = design.getCell(portInst.getFullHierarchicalInstName());
            if (cell != null && cell.isPlaced()) {
                Tile t = cell.getTile();
                int portColumn = t.getColumn();
                int portRow = t.getRow();

                if (portColumn <= tileColumn && portRow < tileRow) {
                    quadrants.topLeft.add(portInst);
                } else if (portColumn < tileColumn) {
                    quadrants.bottomLeft.add(portInst);
                } else if (portColumn > tileColumn && portRow <= tileRow) {
                    quadrants.topRight.add(portInst);
                } else {
                    quadrants.bottomRight.add(portInst);
                }
            }
        }

        if (keepSharedPinRouting) {
            keepSharedPinRoutingTogether(design, quadrants, tileColumn);
        }
        return quadrants;
    }

    /**
     * Columns either side of the quadrants' column cut searched for pins that share routing across it
     * (a group of slices sharing control nodes spans 2-3 tile columns).
     */
    private static final int SHARED_PIN_ROUTING_WINDOW_COLUMNS = 8;

    /**
     * Keeps sinks whose pins share routing in one quadrant, so that they end on one leaf: two leaves
     * that each need the same node to reach their pins cannot both have it. On Versal the four slices
     * around an INT tile take their reset and clock-enable pins from one SLL tile's control nodes
     * (its CNODE_OUTS drive each slice's NODE_CLE_CTRL), and the quadrants' column cut, at the sinks'
     * centroid, can fall inside such a group: in a 2x8 GEMM's weight edge buffer SLICE_X252Y895.RST
     * went to one reset leaf and SLICE_X254Y895.RST to another, both needing SLL_X85Y899/CNODE_OUTS_W6,
     * and RWRoute left both nets in conflict (twice, in a 32x32 and a 92x80 array built from another
     * precompile run of the same macros, whose flops Vivado had placed differently). Pins share
     * routing where the nodes up to two hops up from them meet (tie-offs aside); only sinks near the
     * column cut are looked at, since a row cut separates INT tiles, which share no such nodes. A group
     * the cut splits goes whole to the quadrant that holds most of it.
     */
    private static void keepSharedPinRoutingTogether(Design design, PortInstQuadrants quadrants, int cutColumn) {
        List<List<EDIFHierPortInst>> qs = Arrays.asList(quadrants.topLeft, quadrants.topRight,
                quadrants.bottomLeft, quadrants.bottomRight);
        List<EDIFHierPortInst> near = new ArrayList<>();
        List<Integer> nearQuadrant = new ArrayList<>();
        Set<Integer> quadrantsNear = new HashSet<>();
        for (int q = 0; q < qs.size(); q++) {
            for (EDIFHierPortInst p : qs.get(q)) {
                Cell cell = design.getCell(p.getFullHierarchicalInstName());
                if (cell == null || !cell.isPlaced()) continue;
                if (Math.abs(cell.getTile().getColumn() - cutColumn) > SHARED_PIN_ROUTING_WINDOW_COLUMNS) continue;
                near.add(p);
                nearQuadrant.add(q);
                quadrantsNear.add(q);
            }
        }
        if (quadrantsNear.size() < 2) return;
        // union-find over the sinks near the cut, joined by the routing nodes above their pins
        int[] parent = new int[near.size()];
        for (int i = 0; i < parent.length; i++) parent[i] = i;
        Map<Node, Integer> firstUser = new HashMap<>();
        for (int i = 0; i < near.size(); i++) {
            Cell cell = design.getCell(near.get(i).getFullHierarchicalInstName());
            Node pinNode;
            try {
                String sitePin = cell.getCorrespondingSitePinName(near.get(i).getPortInst().getName());
                pinNode = sitePin == null ? null : cell.getSite().getConnectedNode(sitePin);
            } catch (RuntimeException e) {
                pinNode = null;
            }
            if (pinNode == null) continue;
            Set<Node> above = new HashSet<>();
            above.add(pinNode);
            for (Node u : pinNode.getAllUphillNodes()) {
                if (u.isTied()) continue;
                above.add(u);
                for (Node v : u.getAllUphillNodes()) {
                    if (!v.isTied()) above.add(v);
                }
            }
            for (Node n : above) {
                Integer j = firstUser.putIfAbsent(n, i);
                if (j != null) {
                    int a = find(parent, i), b = find(parent, j);
                    if (a != b) parent[a] = b;
                }
            }
        }
        Map<Integer, List<Integer>> groups = new HashMap<>();
        for (int i = 0; i < near.size(); i++) {
            groups.computeIfAbsent(find(parent, i), k -> new ArrayList<>()).add(i);
        }
        for (List<Integer> g : groups.values()) {
            int[] count = new int[qs.size()];
            for (int i : g) count[nearQuadrant.get(i)]++;
            int best = 0;
            for (int q = 1; q < count.length; q++) {
                if (count[q] > count[best]) best = q;
            }
            for (int i : g) {
                int q = nearQuadrant.get(i);
                if (q != best) {
                    qs.get(q).remove(near.get(i));
                    qs.get(best).add(near.get(i));
                }
            }
        }
    }

    private static int find(int[] parent, int i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    }

    private static Map<SLR, List<EDIFHierPortInst>> splitPortInstsBySLR(Design design,
                                                                        List<EDIFHierPortInst> portInsts) {
        Map<SLR, List<EDIFHierPortInst>> portInstMap = new HashMap<>();

        for (EDIFHierPortInst portInst : portInsts) {
            Cell cell = portInst.getPhysicalCell(design);
            if (cell == null || !cell.isPlaced()) {
                throw new RuntimeException("Port inst: " + portInst + " is not placed");
            }
            Tile t = cell.getTile();
            SLR slr = t.getSLR();
            portInstMap.computeIfAbsent(slr, k -> new ArrayList<>()).add(portInst);
        }

        return portInstMap;
    }

    /**
     * A no-go test over tiles from a list of rectangles: the tiles inside them, collected once
     * (a footprint list of a few hundred placed modules covers ~100k tiles; testing every
     * candidate site of a spiral search against every rectangle is what made a tree of a few
     * thousand flops take minutes). Null or empty means no restriction.
     */
    public static Predicate<Tile> noGoPredicate(Device device, List<RelocatableTileRectangle> noGoBboxes) {
        if (noGoBboxes == null || noGoBboxes.isEmpty()) return t -> false;
        Set<Tile> tiles = new HashSet<>();
        for (RelocatableTileRectangle bb : noGoBboxes) {
            for (int r = bb.getMinRow(); r <= bb.getMaxRow(); r++) {
                for (int c = bb.getMinColumn(); c <= bb.getMaxColumn(); c++) {
                    Tile t = device.getTile(r, c);
                    if (t != null) tiles.add(t);
                }
            }
        }
        return tiles::contains;
    }

    /**
     * Wraps a site iterator so that only sites whose tile {@code noGo} rejects are yielded.
     */
    private static Iterator<Site> applyNoGoFilter(Iterator<Site> base, Predicate<Tile> noGo) {
        return new Iterator<Site>() {
            private Site nextSite;
            private boolean exhausted = false;

            private void advance() {
                while (base.hasNext()) {
                    Site s = base.next();
                    if (!noGo.test(s.getTile())) {
                        nextSite = s;
                        return;
                    }
                }
                exhausted = true;
            }

            @Override
            public boolean hasNext() {
                if (nextSite == null && !exhausted) advance();
                return nextSite != null;
            }

            @Override
            public Site next() {
                if (!hasNext()) throw new NoSuchElementException();
                Site s = nextSite;
                nextSite = null;
                return s;
            }
        };
    }

    private static Iterator<Site> sitesWithinRowRange(Iterator<Site> base,
                                                      int minRow, int maxRow, int maxScans) {
        return new Iterator<Site>() {
            private Site nextSite;
            private int scanned = 0;
            private boolean exhausted = false;

            private void advance() {
                while (base.hasNext() && scanned < maxScans) {
                    Site s = base.next();
                    scanned++;
                    int r = s.getTile().getRow();
                    if (r >= minRow && r <= maxRow) {
                        nextSite = s;
                        return;
                    }
                }
                exhausted = true;
            }

            @Override
            public boolean hasNext() {
                if (nextSite == null && !exhausted) advance();
                return nextSite != null;
            }

            @Override
            public Site next() {
                if (!hasNext()) throw new NoSuchElementException();
                Site s = nextSite;
                nextSite = null;
                return s;
            }
        };
    }

    private static java.lang.ref.WeakReference<Design> routedThroughDesign = new java.lang.ref.WeakReference<>(null);
    private static Set<Node> routedThroughNodes = Collections.emptySet();

    /**
     * The slice pin nodes the design's routes hold, by its PIPs inside CLE tiles: a net's own source
     * pin, and the flop outputs a route to an SLL passes through. Such a slice can be without a site
     * instance and look free, and a flop placed on that output is a second driver of the node (a reset
     * chain flop in a GEMM crossing's landing rows: Vivado's "Invalid Programming for Site"). Found
     * once per design: the trees and chains are inserted between routing steps, not during one.
     */
    private static Set<Node> routedThroughNodes(Design design) {
        if (routedThroughDesign.get() != design) {
            Set<Node> nodes = java.util.concurrent.ConcurrentHashMap.newKeySet();
            design.getNets().parallelStream().forEach(net -> {
                for (PIP pip : net.getPIPs()) {
                    if (!pip.getTile().getTileTypeEnum().name().startsWith("CLE")) continue;
                    Node a = pip.getStartNode(), b = pip.getEndNode();
                    if (a != null) nodes.add(a);
                    if (b != null) nodes.add(b);
                }
            });
            routedThroughNodes = nodes;
            routedThroughDesign = new java.lang.ref.WeakReference<>(design);
        }
        return routedThroughNodes;
    }

    private static Pair<Site, BEL> nextAvailFlopPlacement(Design design, Iterator<Site> itr, SLR slr, String clkName) {
        Set<String> clock = clockAliases(design, clkName);
        Set<Node> routedThrough = routedThroughNodes(design);
        while (itr.hasNext()) {
            Site curr = itr.next();
            if (slr != null && curr.getTile().getSLR() != slr) {
                continue;
            }
            SiteInst candidate = design.getSiteInstFromSite(curr);
            Set<String> usedBelNames = new HashSet<>();
            if (candidate != null) {
                for (Cell c : candidate.getCells()) {
                    if (c.isPlaced() && c.getBEL() != null) {
                        usedBelNames.add(c.getBEL().getName());
                    }
                }
                if (!sharesClockWith(design, candidate, clock)) continue;
            }
            for (BEL b : curr.getBELs()) {
                if (!b.isFF() || b.isAnyIMR()) continue;
                if (usedBelNames.contains(b.getName())) continue;
                // the flop's letter's LUTs in use: their outputs may take the flop's input and output
                // muxes (Vivado: "L6 does not drive FF" on FFMUXA1_L6O6 and OUTMUXA1_FF)
                String letter = b.getName().substring(0, 1);
                if (usedBelNames.contains(letter + "6LUT") || usedBelNames.contains(letter + "5LUT")) continue;
                if (!isControlSetCompatibleForInsertedFDRE(candidate, b)) continue;
                String belName = b.getName();
                if (belName.length() >= 3 && belName.charAt(1) == 'F' && belName.charAt(2) == 'F' && !usedBelNames.contains(belName)) {
                    // its output's node already on some net's route (through this slice to an SLL)
                    Node out = curr.getConnectedNode(belName.charAt(0) + "Q" + belName.substring(3));
                    if (out != null && routedThrough.contains(out)) continue;
                }
                if (candidate != null) {
                    // Verify the FF's output site pin is not already in use. Relies on the
                    // SLICE FF naming convention (BEL "AFF"->"AQ", "AFF2"->"AQ2", etc.) since
                    // there is no direct BEL-pin -> site-pin accessor to derive it from.
                    String sitePinName = null;
                    if (belName.length() >= 3 && belName.charAt(1) == 'F' && belName.charAt(2) == 'F') {
                        sitePinName = belName.charAt(0) + "Q" + belName.substring(3);
                    }
                    if (sitePinName != null && candidate.getSitePinInst(sitePinName) != null) {
                        continue;
                    }
                    // nor its site wire: an output a LUT of the slice drives through the output mux
                    // has the wire while the net's site pin may be missing (a crossing tile's
                    // accum_out on AQ, where a reset chain flop then made a second driver)
                    if (sitePinName != null && candidate.getNetFromSiteWire(sitePinName) != null) {
                        continue;
                    }
                    // nor the input site pin its D takes from outside the site (another cell of the
                    // slice may already bring a net, or a constant, in on it)
                    if (dInputSitePinInUse(candidate, b)) {
                        continue;
                    }
                }
                return new Pair<>(curr, b);
            }
        }
        return null;
    }

    /** A clock as the tools need it: the names of its segments and its physical net. */
    private static final class ClockNets {
        final Set<String> aliases;
        final Net physical;

        ClockNets(Set<String> aliases, Net physical) {
            this.aliases = aliases;
            this.physical = physical;
        }
    }

    /** {@link #clockNets}' cache: the netlist its names are of, and each clock by name. */
    private static java.lang.ref.WeakReference<EDIFNetlist> clockAliasNetlist = new java.lang.ref.WeakReference<>(null);
    private static final Map<String, ClockNets> clockAliasCache = new HashMap<>();

    /**
     * The hierarchical names of every segment of a clock net given by one of them, or null for no
     * such net: a used slice's flops must all be on one of these to take a flop of that clock.
     * Computed once per clock between public entry points ({@link #resetClockAliases}): asking the
     * netlist for each flop's parent clock net instead rebuilt its parent net map after every flop
     * inserted (ECOTools' connectNet and disconnectNet reset the map), a pass over all 334k cells
     * of the 32x8 GEMM beside the V80 shell per flop, most of its reset tree's time. A flop
     * connected to the clock through an alias made since counts as on another clock: its slice is
     * not shared.
     */
    private static Set<String> clockAliases(Design design, String clkName) {
        ClockNets c = clockNets(design, clkName);
        return c == null ? null : c.aliases;
    }

    /**
     * The physical net of a clock given by the name of one of its segments: that of its parent net,
     * the segment its driver (a leaf cell's output or a top-level input) is on, as physical nets take
     * their parent's name, created if there is none yet; or null. Other segments may carry physical
     * nets too, empty ones a module's relocation left behind (each tile's clk in the merged mesh).
     */
    private static Net clockPhysicalNet(Design design, String clkName) {
        ClockNets c = clockNets(design, clkName);
        return c == null ? null : c.physical;
    }

    /** Whether a net segment carries its net's driver: a leaf cell's output, or a top-level input. */
    private static boolean drivesNet(EDIFHierNet segment) {
        boolean top = segment.getHierarchicalInst().isTopLevelInst();
        for (EDIFPortInst p : segment.getNet().getPortInsts()) {
            if (p.getCellInst() == null) {
                if (top && p.isInput()) return true;
            } else if (p.isOutput() && p.getCellInst().getCellType().isLeafCellOrBlackBox()) {
                return true;
            }
        }
        return false;
    }

    private static ClockNets clockNets(Design design, String clkName) {
        if (clkName == null) return null;
        EDIFNetlist netlist = design.getNetlist();
        if (clockAliasNetlist.get() != netlist) {
            clockAliasCache.clear();
            clockAliasNetlist = new java.lang.ref.WeakReference<>(netlist);
        }
        if (clockAliasCache.containsKey(clkName)) return clockAliasCache.get(clkName);
        EDIFHierNet clk = netlist.getHierNetFromName(clkName);
        ClockNets c = null;
        if (clk != null) {
            Set<String> aliases = new HashSet<>();
            EDIFHierNet parent = null;
            for (EDIFHierNet a : netlist.getNetAliases(clk)) {
                aliases.add(a.getHierarchicalNetName());
                if (parent == null && drivesNet(a)) parent = a;
            }
            Net physical = null;
            if (parent != null) {
                physical = design.getNet(parent.getHierarchicalNetName());
                if (physical == null) {
                    // none yet (the GEMM's clk before its buffer): created as routeSite's lookup would
                    physical = design.createNet(parent.getHierarchicalNetName());
                    physical.setLogicalHierNet(parent);
                }
            }
            c = new ClockNets(aliases, physical);
        }
        clockAliasCache.put(clkName, c);
        return c;
    }

    /**
     * Site-routes the sites the tools placed flops in, of those that need it: a flop is created with
     * every pin connected and routed in its site, so only one whose clock had no single physical net
     * to connect to is left, and a site of other cells a caller added. {@link SiteInst#routeSite}
     * finds each pin's net through the netlist's parent net map, rebuilt by the first call after an
     * ECO: about 6 s on the 32x8 GEMM, three times over when each tree routed its own sites.
     */
    public static void routeSites(Collection<SiteInst> siteInsts) {
        for (SiteInst si : siteInsts) {
            if (needsSiteRoute(si)) si.routeSite();
        }
    }

    /**
     * Whether a site has a flop whose clock is not routed in the site: the one pin the tools may
     * leave (the other cells of a shared slice may map pins that nothing drives).
     */
    private static boolean needsSiteRoute(SiteInst si) {
        for (Cell c : si.getCells()) {
            if (!c.isPlaced() || c.getBEL() == null || c.isRoutethru() || !c.getBEL().isFF() || c.getBEL().isAnyIMR()) continue;
            BELPin clk = c.getBEL().getPin("CLK");
            if (clk != null && c.getPinMappingsP2L().containsKey("CLK") && si.getNetFromSiteWire(clk.getSiteWireName()) == null) return true;
        }
        return false;
    }

    /** Forgets {@link #clockAliases}' names: each public entry point starts from the netlist as it is. */
    private static void resetClockAliases() {
        clockAliasCache.clear();
        clockAliasNetlist = new java.lang.ref.WeakReference<>(null);
    }

    /**
     * Whether a used slice may take a flop of the given clock: it has flops of its own (a slice of
     * logic only has no clock brought in, and its control set's wires can carry the constants its
     * cells tie: Vivado could not route the clock to it, "prohibited IMUX pin CLK"), all on that
     * clock. An empty slice (no cells) may.
     */
    private static boolean sharesClockWith(Design design, SiteInst candidate, Set<String> clock) {
        boolean flops = false, cells = false;
        for (Cell c : candidate.getCells()) {
            if (!c.isPlaced() || c.getBEL() == null || c.isRoutethru() || c.getBEL().isAnyIMR()) continue;
            cells = true;
            if (!c.getBEL().isFF()) continue;
            flops = true;
            if (clock == null || c.getEDIFHierCellInst() == null) continue;
            EDIFHierPortInst cp = c.getEDIFHierCellInst().getPortInst("C");
            EDIFHierNet net = cp == null ? null : cp.getHierarchicalNet();
            if (net == null || !clock.contains(net.getHierarchicalNetName())) return false;
        }
        return !cells || flops;
    }

    /**
     * Whether the flop BEL's way in from outside the site is taken: its D is fed through the flop's
     * input mux and, on Versal, an input register mux (IMR) from a bypass site pin, and a LUTRAM
     * in the slice may already bring its data in on that pin and IMR while the flop itself is free.
     * Walks back from D through the routing and IMR BELs (not through LUTs or flops) to the site
     * ports.
     */
    private static boolean dInputSitePinInUse(SiteInst candidate, BEL ff) {
        BELPin d = ff.getPin("D");
        if (d == null) return false;
        List<BELPin> frontier = new ArrayList<>();
        frontier.add(d);
        for (int level = 0; level < 4 && !frontier.isEmpty(); level++) {
            List<BELPin> next = new ArrayList<>();
            for (BELPin in : frontier) {
                BELPin src = in.getSourcePin();
                if (src == null) continue;
                if (src.isSitePort()) {
                    if (candidate.getSitePinInst(src.getName()) != null
                            || candidate.getNetFromSiteWire(src.getSiteWireName()) != null) return true;
                    continue;
                }
                BEL b = src.getBEL();
                if (b.isLUT() || (b.isFF() && !b.isAnyIMR())) continue;   // logic, not a way in (an IMR reports isFF)
                if (candidate.getCell(b) != null) return true;   // an IMR on the way holds a cell
                for (BELPin p : b.getPins()) {
                    if (p.isInput()) next.add(p);
                }
            }
            frontier = next;
        }
        return false;
    }

    private static boolean isExpectedStaticControlNet(Net net, boolean expectGnd) {
        if (net == null) {
            return true;
        }
        return expectGnd ? net.isGNDNet() : net.isVCCNet();
    }

    private static boolean isExpectedStaticControlNet(SiteInst candidate, String sitePinName, boolean expectGnd) {
        SitePinInst sitePin = candidate.getSitePinInst(sitePinName);
        return sitePin == null || isExpectedStaticControlNet(sitePin.getNet(), expectGnd);
    }

    /**
     * An inserted FDRE buffer ties its clock enable high and set/reset low, and
     * inherits the candidate SLICE's shared control set. The site is only usable
     * if its clock-enable site pin is driven by VCC (or absent) and its set/reset
     * site pin is driven by GND (or absent); otherwise connecting the new FDRE's
     * CE/R would collide with the control net already on that site pin.
     * <p>
     * Only applies on Versal; returns {@code true} for other series (no control-set
     * guard), since the CE/SR site-pin mapping used here is Versal-specific.
     */
    static boolean isControlSetCompatibleForInsertedFDRE(SiteInst candidate, BEL bel) {
        if (candidate == null || bel == null || candidate.getDesign().getSeries() != Series.Versal) {
            return true;
        }
        Pair<String, String> sitePinNames =
                DesignTools.belTypeSitePinNameMapping.get(Series.Versal).get(bel.getName());
        if (sitePinNames == null) {
            return true;
        }
        // first = clock-enable site pin (expect VCC), second = set/reset site pin (expect GND)
        return isExpectedStaticControlNet(candidate, sitePinNames.getFirst(), false)
                && isExpectedStaticControlNet(candidate, sitePinNames.getSecond(), true);
    }

    /**
     * Whether a tree flop goes to a slice nothing else uses, when one is within
     * {@link #EMPTY_SITE_REACH} tiles of its sinks' centroid, before a free flop in a used slice. A
     * tree whose sinks are inside densely packed tiles (a reset) otherwise lands in the tiles'
     * slices, where the new flop's clock, reset and bypass must share the slice's control set and
     * input muxes with the tile's cells; Vivado could not lay out several such slices.
     */
    public static boolean TREE_PREFERS_EMPTY_SITES = false;
    /** Tiles (Manhattan) from the centroid within which an empty slice is preferred. */
    public static int EMPTY_SITE_REACH = 20;

    private static Iterator<Site> withinDistance(Site centre, Iterator<Site> base, int reach) {
        Tile c = centre.getTile();
        return new Iterator<Site>() {
            private Site nextSite;
            private void advance() {
                while (nextSite == null && base.hasNext()) {
                    Site s = base.next();
                    Tile t = s.getTile();
                    int d = Math.abs(t.getRow() - c.getRow()) + Math.abs(t.getColumn() - c.getColumn());
                    if (d > 3 * reach) { while (base.hasNext()) base.next(); return; }   // the spiral has moved past
                    if (d <= reach) nextSite = s;
                }
            }
            @Override
            public boolean hasNext() {
                advance();
                return nextSite != null;
            }
            @Override
            public Site next() {
                advance();
                if (nextSite == null) throw new NoSuchElementException();
                Site s = nextSite;
                nextSite = null;
                return s;
            }
        };
    }

    private static Pair<Site, Net> placeFlopNearCentroidOfPortInsts(Design design, String clkName, Net inputNet,
                                                                    String newNetName, List<EDIFHierPortInst> portInsts,
                                                                    Set<SiteInst> siteInstsToRoute, SLR requiredSLR,
                                                                    Predicate<Tile> noGo) {
        return placeFlopNearCentroidOfPortInsts(design, clkName, inputNet, newNetName, portInsts, siteInstsToRoute, requiredSLR, noGo, null);
    }

    /**
     * As above, the flop near {@code target} instead when it is given; the sinks' centroid is returned
     * either way (the point their quadrants split at).
     */
    private static Pair<Site, Net> placeFlopNearCentroidOfPortInsts(Design design, String clkName, Net inputNet,
                                                                    String newNetName, List<EDIFHierPortInst> portInsts,
                                                                    Set<SiteInst> siteInstsToRoute, SLR requiredSLR,
                                                                    Predicate<Tile> noGo, Site target) {
        Site centroid = findCentroidOfPortInsts(design, portInsts);

        if (centroid == null) {
            throw new RuntimeException("Failed to find centroid of net " + inputNet);
        }
        Site near = target != null ? target : centroid;

        Pair<Site, BEL> loc = null;
        if (TREE_PREFERS_EMPTY_SITES) {
            // within reach of the centroid, a slice nothing else uses
            Iterator<Site> emptyItr = applyNoGoFilter(unusedSitesOnly(design, withinDistance(near,
                    ECOPlacementHelper.spiralOutFrom(near).iterator(), EMPTY_SITE_REACH)), noGo);
            loc = nextAvailFlopPlacement(design, emptyItr, requiredSLR, clkName);
        }
        if (loc == null) {
            Iterator<Site> siteItr = applyNoGoFilter(ECOPlacementHelper.spiralOutFrom(near).iterator(), noGo);
            loc = nextAvailFlopPlacement(design, siteItr, requiredSLR, clkName);
        }
        if (loc == null) {
            throw new RuntimeException("Failed to find location to place flop in flop tree"
                    + (requiredSLR != null ? " (required SLR " + requiredSLR.getId() + ")" : ""));
        }
        if (requiredSLR != null && loc.getFirst().getTile().getSLR() != requiredSLR) {
            throw new RuntimeException("Placed flop " + newNetName + " at site " + loc.getFirst()
                    + " in SLR " + loc.getFirst().getTile().getSLR().getId()
                    + " but required SLR " + requiredSLR.getId());
        }
        Pair<Cell, Net> flopNetPair = createAndPlaceFlopForTree(design, inputNet.getLogicalHierNet(), newNetName, loc,
                design.getNetlist().getHierNetFromName(clkName), portInsts);
        if (requiredSLR != null) {
            Site placed = flopNetPair.getFirst().getSiteInst().getSite();
            if (placed.getTile().getSLR() != requiredSLR) {
                throw new RuntimeException("Flop tree flop " + newNetName + " landed at " + placed
                        + " (SLR " + placed.getTile().getSLR().getId() + ") but required SLR "
                        + requiredSLR.getId());
            }
        }
        siteInstsToRoute.add(flopNetPair.getFirst().getSiteInst());
        return new Pair<>(centroid, flopNetPair.getSecond());
    }

    /**
     * Whether the tree's last level has one flop per clock region its sinks occupy. A quadrant of
     * sinks ignores clock-region boundaries, and a leaf driving sinks in two regions sees the skew
     * between their branches of the clock tree: 0.77 ns between neighbouring regions under a root
     * two rows away, which neither hold detours nor the setup side could absorb.
     */
    public static boolean TREE_LEAVES_PER_CLOCK_REGION = false;

    /**
     * Whether a flop above the tree's last level sits midway between its children (the centre of its
     * quadrants' centroids) rather than at its sinks' centroid. Sinks in a ring around an empty middle
     * pull the centroid toward the heavier side: the reset of a GEMM, whose sinks are its edge buffers
     * above and to the right and its drains below, had its root 71 rows above the lower children and
     * 194 below the upper, and that hop missed setup at 2 ns by 0.17 ns (the 2x8-PE tile's 16x4 array).
     */
    public static boolean TREE_FLOPS_BETWEEN_CHILDREN = false;

    /** The centre of the bounding box of the sinks' quadrants' centroids (the quadrants split at the sinks' centroid). */
    private static Site centreOfQuadrantCentroids(Design design, List<EDIFHierPortInst> portInsts) {
        Site centroid = findCentroidOfPortInsts(design, portInsts);
        if (centroid == null) return null;
        int minRow = Integer.MAX_VALUE, maxRow = Integer.MIN_VALUE, minCol = Integer.MAX_VALUE, maxCol = Integer.MIN_VALUE;
        for (List<EDIFHierPortInst> quadrant : splitPortInstsIntoQuadrants(design, portInsts, centroid)) {
            if (quadrant.isEmpty()) continue;
            Site c = findCentroidOfPortInsts(design, quadrant);
            if (c == null) continue;
            Tile t = c.getTile();
            minRow = Math.min(minRow, t.getRow());
            maxRow = Math.max(maxRow, t.getRow());
            minCol = Math.min(minCol, t.getColumn());
            maxCol = Math.max(maxCol, t.getColumn());
        }
        return minRow > maxRow ? centroid : getNearestValidSite(design, (minRow + maxRow) / 2, (minCol + maxCol) / 2);
    }

    /**
     * Longest hop between two flops of a tree or chain, in tile rows plus tile columns (0: no limit,
     * and the depth is spent as before: a quadrant tree of the given levels, the rest as chains before
     * it). A quadrant tree's first hop spans a quarter of its sinks' region however deep the tree, and
     * its flops land off their targets where tiles are in the way: the GEMM 32x8 of 2x8-PE tiles had
     * root hops of 180 and 190 tiles in SLR1 and SLR2 (1.6 ns of routing and 0.38 ns of skew across a
     * clock region row, 0.18 ns short at 2 ns) behind chains of 80-tile hops. With a limit, the tree is
     * built first, each level's edges get the flops their longest hop needs, and what the depth has
     * left goes to the chains, to each segment by its length. See {@link #maxHopTilesFor}.
     */
    public static int MAX_HOP_TILES = 0;

    /** Of a clock period, what a hop's routing does not get: skew across clock regions, uncertainty, the flops, margin. */
    private static final int HOP_RESERVE_PS = 1000;
    /** Routing delay per tile of a long RWRoute route, slow corner (the failing 180-tile hop: 1.61 ns). */
    private static final int HOP_PS_PER_TILE = 11;

    /** The hop limit for a clock period: 90 tiles at 2 ns, 181 at 3 ns. */
    public static int maxHopTilesFor(double periodNs) {
        return Math.max(40, (int) ((periodNs * 1000 - HOP_RESERVE_PS) / HOP_PS_PER_TILE));
    }

    /** The share of the limit hops are planned at. */
    private static final double HOP_FILL = 0.85;

    /** How far off its target a tree flop lands among placed tiles, as a factor on the ideal quadrant hop. */
    private static final double HOP_PLACEMENT_FACTOR = 1.4;

    /**
     * The depth {@link #insertFlopTreeForNet} needs for {@code netName} to keep every hop within
     * {@link #MAX_HOP_TILES}, estimated from where its source and sinks are: per SLR the two flops of
     * each crossing on the way, the chain over the rest of the way to the sinks' middle, the tree's
     * levels, and the flops inside the tree's edges (a level's edge is half the one above, the first a
     * quarter of the sinks' height plus width). 0 without a limit.
     */
    public static int requiredDepth(Design design, String netName, int maxDepthPerSLR) {
        if (MAX_HOP_TILES <= 0) return 0;
        EDIFNetlist netlist = design.getNetlist();
        EDIFHierNet parentNet = netlist.getHierNetFromName(netName).getLeafSourcePortInst().getHierarchicalNet();
        Net topNet = design.getNet(parentNet.getHierarchicalNetName());
        List<EDIFHierPortInst> sinks = topNet.getLogicalHierNet().getLeafHierPortInsts(false);
        Cell source = topNet.getLogicalHierNet().getSourcePortInsts(false).get(0).getPhysicalCell(design);
        Tile src = source.getSite().getTile();
        int need = 0;
        for (Map.Entry<SLR, List<EDIFHierPortInst>> e : splitPortInstsBySLR(design, sinks).entrySet()) {
            int minRow = Integer.MAX_VALUE, maxRow = Integer.MIN_VALUE, minCol = Integer.MAX_VALUE, maxCol = Integer.MIN_VALUE;
            for (EDIFHierPortInst p : e.getValue()) {
                Tile t = p.getPhysicalCell(design).getTile();
                minRow = Math.min(minRow, t.getRow()); maxRow = Math.max(maxRow, t.getRow());
                minCol = Math.min(minCol, t.getColumn()); maxCol = Math.max(maxCol, t.getColumn());
            }
            int crossings = Math.abs(e.getKey().getId() - src.getSLR().getId());
            int way = Math.abs((minRow + maxRow) / 2 - src.getRow()) + Math.abs((minCol + maxCol) / 2 - src.getColumn());
            int chain = (int) Math.ceil(Math.max(0, way - crossings * DEFAULT_SLL_SPAN_ROWS) / (HOP_FILL * MAX_HOP_TILES));
            int inEdges = 0;
            double edge = HOP_PLACEMENT_FACTOR * ((maxRow - minRow) + (maxCol - minCol)) / 4.0;
            for (int level = 1; level < maxDepthPerSLR; level++, edge /= 2) {
                inEdges += Math.max(0, (int) Math.ceil(edge / (HOP_FILL * MAX_HOP_TILES)) - 1);
            }
            need = Math.max(need, 2 * crossings + chain + maxDepthPerSLR + inEdges);
        }
        return need;
    }

    /**
     * The stages {@link #insertFlopChain} needs from {@code net}'s source to the middle of
     * {@code portInsts} under {@link #MAX_HOP_TILES}: two per SLR crossing and one per limit's worth of
     * the rest of the way. 0 without a limit.
     */
    public static int requiredChainDepth(Design design, Net net, List<EDIFHierPortInst> portInsts) {
        if (MAX_HOP_TILES <= 0) return 0;
        Tile src = net.getLogicalHierNet().getLeafHierPortInsts(true, false).get(0).getPhysicalCell(design).getTile();
        Site c = findCentroidOfPortInsts(design, portInsts);
        if (c == null) return 0;
        Tile dst = c.getTile();
        int crossings = Math.abs(dst.getSLR().getId() - src.getSLR().getId());
        int way = Math.abs(dst.getRow() - src.getRow()) + Math.abs(dst.getColumn() - src.getColumn());
        return 2 * crossings + (int) Math.ceil(Math.max(0, way - crossings * DEFAULT_SLL_SPAN_ROWS) / (HOP_FILL * MAX_HOP_TILES));
    }

    /**
     * The longest hop out of the flops in {@code flopSites} (a tree's or chain's, as
     * {@code siteInstsToRoute} collects them) to a load in the same SLR, printed per name in {@code names}
     * (a flop counts for the name its own contains), with a warning for each hop over {@link #MAX_HOP_TILES}. An SLL hop is as long
     * as the SLL and not counted.
     */
    public static void reportHops(Design design, Collection<SiteInst> flopSites, List<String> names) {
        Map<String, int[]> longest = new java.util.LinkedHashMap<>();
        Map<String, String> where = new HashMap<>();
        for (String n : names) longest.put(n.replace(EDIFTools.EDIF_HIER_SEP, "_"), new int[2]);
        for (SiteInst si : flopSites) {
            for (Cell c : si.getCells()) {
                if (!"FDRE".equals(c.getType())) continue;
                String key = null;
                for (String n : longest.keySet()) if (c.getName().contains(n)) key = n;
                if (key == null) continue;
                Net net = design.getNet(c.getName());
                if (net == null) continue;
                for (EDIFHierPortInst p : net.getLogicalHierNet().getLeafHierPortInsts(false)) {
                    Cell load = p.getPhysicalCell(design);
                    if (load == null || !load.isPlaced() || load.getTile().getSLR() != c.getTile().getSLR()) continue;
                    int d = tileDistance(c.getSite(), load.getSite());
                    int[] l = longest.get(key);
                    if (d > l[0]) { l[0] = d; where.put(key, c.getName() + " (" + c.getSite() + ") -> " + load.getSite()); }
                    if (MAX_HOP_TILES > 0 && d > MAX_HOP_TILES) {
                        l[1]++;
                        if (l[1] <= 5) System.out.println("WARNING: [FlopTree] hop of " + d + " tiles (limit " + MAX_HOP_TILES + "): "
                                + c.getName() + " (" + c.getSite() + ") -> " + p.getFullHierarchicalInstName() + " (" + load.getSite() + ")");
                    }
                }
            }
        }
        for (Map.Entry<String, int[]> e : longest.entrySet()) {
            System.out.println("[FlopTree] " + e.getKey() + ": longest hop " + e.getValue()[0] + " tiles"
                    + (MAX_HOP_TILES > 0 ? " (limit " + MAX_HOP_TILES + ", " + e.getValue()[1] + " over)" : "")
                    + (where.containsKey(e.getKey()) ? ", " + where.get(e.getKey()) : ""));
        }
    }

    /**
     * Most sink pins one flop of the tree's last level drives (0: no limit). The quadrants split at
     * the sinks' centroid, not their median, so a dense cluster keeps its sinks together; a larger
     * group at the last level is bisected at its median along its longer side until each part fits,
     * and each part gets its own leaf, all fed by the same previous level. Beside the V80 shell a
     * reset leaf drove 236 pins of a GEMM input edge buffer over 45 rows, and the route to the far
     * ones took 1.5 ns (Vivado: 1.59 ns, 70 ps short of setup at 2 ns).
     */
    public static int TREE_MAX_LEAF_FANOUT = 0;

    /**
     * Tiles of a row closer than this many columns can share routing to their pins: on Versal a CLE
     * tile shares its INT tile with the CLE three columns over and an SLL tile, whose control nodes
     * feed the reset and clock-enable pins on both sides, with the CLE two columns over.
     */
    private static final int SHARED_PIN_ROUTING_COLUMNS = 3;

    /**
     * The sinks in parts of at most {@code max}, halved near the median along their longer side, only
     * where the tiles on the two sides share no routing to their pins: between rows, or across more
     * than {@link #SHARED_PIN_ROUTING_COLUMNS} columns. Across a cut between neighbouring CLEs two
     * leaves can each need the same control node: a 2x8 GEMM drain's reset pins, split between slices
     * X301 and X302 of a row (an SLL tile's control nodes serve both), left RWRoute three nodes it could
     * not share. A cut through a slice's flops would also put two of its reset pins, one RST site pin,
     * on two leaves. When the longer side has no such cut the rows are tried; a part with none (a single
     * row of neighbouring tiles) is kept whole.
     */
    private static List<List<EDIFHierPortInst>> bisectToFanout(Design design, List<EDIFHierPortInst> portInsts, int max) {
        List<List<EDIFHierPortInst>> parts = new ArrayList<>();
        if (max <= 0 || portInsts.size() <= max) {
            parts.add(portInsts);
            return parts;
        }
        Map<EDIFHierPortInst, Tile> tiles = new HashMap<>();
        int minRow = Integer.MAX_VALUE, maxRow = Integer.MIN_VALUE, minCol = Integer.MAX_VALUE, maxCol = Integer.MIN_VALUE;
        for (EDIFHierPortInst p : portInsts) {
            Cell cell = p.getPhysicalCell(design);
            if (cell == null || !cell.isPlaced()) continue;
            Tile t = cell.getTile();
            tiles.put(p, t);
            minRow = Math.min(minRow, t.getRow());
            maxRow = Math.max(maxRow, t.getRow());
            minCol = Math.min(minCol, t.getColumn());
            maxCol = Math.max(maxCol, t.getColumn());
        }
        boolean byRow = maxRow - minRow >= maxCol - minCol;
        List<EDIFHierPortInst> sorted = sortedAlong(portInsts, tiles, byRow);
        int cut = separatingCut(sorted, tiles, byRow);
        if (cut < 0 && !byRow) {
            sorted = sortedAlong(portInsts, tiles, true);
            cut = separatingCut(sorted, tiles, true);
        }
        if (cut < 0) {
            parts.add(portInsts);
            return parts;
        }
        parts.addAll(bisectToFanout(design, sorted.subList(0, cut), max));
        parts.addAll(bisectToFanout(design, sorted.subList(cut, sorted.size()), max));
        return parts;
    }

    /** By rows, then columns (or by columns, then rows): each tile's sinks contiguous. */
    private static List<EDIFHierPortInst> sortedAlong(List<EDIFHierPortInst> portInsts, Map<EDIFHierPortInst, Tile> tiles, boolean byRow) {
        List<EDIFHierPortInst> sorted = new ArrayList<>(portInsts);
        sorted.sort(java.util.Comparator.<EDIFHierPortInst>comparingInt(p -> {
            Tile t = tiles.get(p);
            return t == null ? -1 : byRow ? t.getRow() : t.getColumn();
        }).thenComparingInt(p -> {
            Tile t = tiles.get(p);
            return t == null ? -1 : byRow ? t.getColumn() : t.getRow();
        }));
        return sorted;
    }

    /**
     * The cut nearest the median of {@code sorted} whose two sides share no pin routing (see
     * {@link #bisectToFanout}), or -1. Sorted by rows, a cut between rows qualifies, as does one inside
     * a row across a column gap; sorted by columns, only a column gap does, since the rows of the
     * neighbouring columns fall on both sides of any other cut.
     */
    private static int separatingCut(List<EDIFHierPortInst> sorted, Map<EDIFHierPortInst, Tile> tiles, boolean byRow) {
        int n = sorted.size();
        for (int d = 0; d < n; d++) {
            for (int c : new int[] {n / 2 + d, n / 2 - d}) {
                if (c <= 0 || c >= n) continue;
                Tile a = tiles.get(sorted.get(c - 1)), b = tiles.get(sorted.get(c));
                if (a == null || b == null) {
                    if (a != b) return c;
                    continue;
                }
                boolean gap = Math.abs(a.getColumn() - b.getColumn()) > SHARED_PIN_ROUTING_COLUMNS;
                if (gap || (byRow && a.getRow() != b.getRow())) return c;
            }
        }
        return -1;
    }

    private static Map<ClockRegion, List<EDIFHierPortInst>> splitPortInstsByClockRegion(Design design,
                                                                                       List<EDIFHierPortInst> portInsts) {
        Map<ClockRegion, List<EDIFHierPortInst>> m = new java.util.TreeMap<>(java.util.Comparator.comparing(ClockRegion::getName));
        for (EDIFHierPortInst p : portInsts) {
            Cell cell = p.getPhysicalCell(design);
            if (cell == null || !cell.isPlaced()) continue;
            m.computeIfAbsent(cell.getTile().getClockRegion(), k -> new ArrayList<>()).add(p);
        }
        return m;
    }

    private static void insertFlopTreeForNetInSLR(Design design, SLR slr, String netName, String clkName, int depth,
                                                  List<EDIFHierPortInst> sinkHierPortInsts,
                                                  Set<SiteInst> siteInstsToRoute,
                                                  Predicate<Tile> noGo) {
        insertFlopTreeForNetInSLR(design, slr, netName, clkName, depth, sinkHierPortInsts, siteInstsToRoute, noGo, 0);
    }

    /** Tile rows plus tile columns between two sites. */
    private static int tileDistance(Site a, Site b) {
        return Math.abs(a.getTile().getRow() - b.getTile().getRow()) + Math.abs(a.getTile().getColumn() - b.getTile().getColumn());
    }

    /**
     * As above, with every hop between two levels held to {@link #MAX_HOP_TILES} where that is set:
     * once a level's flops are placed, the longest distance from a flop of the level above to one of
     * these decides how many flops go into each of the level's edges (the same number in every edge,
     * evenly spaced along it, so all sinks stay behind the same number of flops), up to
     * {@code maxExtra} stages over all levels. Returns the stages added.
     */
    private static int insertFlopTreeForNetInSLR(Design design, SLR slr, String netName, String clkName, int depth,
                                                  List<EDIFHierPortInst> sinkHierPortInsts,
                                                  Set<SiteInst> siteInstsToRoute,
                                                  Predicate<Tile> noGo, int maxExtra) {
        int extraUsed = 0;
        Net topNet = design.getNet(netName);
        List<Pair<Net, List<EDIFHierPortInst>>> currPortInstList = new ArrayList<>();
        currPortInstList.add(new Pair<>(topNet, sinkHierPortInsts));

        List<Pair<Net, List<EDIFHierPortInst>>> nextPortInstList = new ArrayList<>();

        for (int currDepth = 0; currDepth < depth; currDepth++) {
            int i = 0;
            // this level's flops (by name) with the net of the level above that feeds each
            List<Pair<Net, String>> levelFlops = new ArrayList<>();
            for (Pair<Net, List<EDIFHierPortInst>> pair : currPortInstList) {
                Net net = pair.getFirst();
                List<EDIFHierPortInst> portInsts = pair.getSecond();
                if (currDepth == depth - 1 && (TREE_LEAVES_PER_CLOCK_REGION || TREE_MAX_LEAF_FANOUT > 0)) {
                    // one leaf per clock region its sinks occupy, each inside that region, and per part
                    // of at most TREE_MAX_LEAF_FANOUT sinks, all fed by the same previous level (so every
                    // sink keeps the same depth)
                    List<Pair<ClockRegion, List<EDIFHierPortInst>>> leaves = new ArrayList<>();
                    Map<ClockRegion, List<EDIFHierPortInst>> byRegion = TREE_LEAVES_PER_CLOCK_REGION
                            ? splitPortInstsByClockRegion(design, portInsts) : Collections.emptyMap();
                    if (byRegion.size() > 1) {
                        for (Map.Entry<ClockRegion, List<EDIFHierPortInst>> g : byRegion.entrySet()) {
                            for (List<EDIFHierPortInst> part : bisectToFanout(design, g.getValue(), TREE_MAX_LEAF_FANOUT)) {
                                leaves.add(new Pair<>(g.getKey(), part));
                            }
                        }
                    } else {
                        for (List<EDIFHierPortInst> part : bisectToFanout(design, portInsts, TREE_MAX_LEAF_FANOUT)) {
                            leaves.add(new Pair<>(null, part));
                        }
                    }
                    if (leaves.size() > 1) {
                        for (Pair<ClockRegion, List<EDIFHierPortInst>> leaf : leaves) {
                            ClockRegion cr = leaf.getFirst();
                            String leafNetName = netName.replace(EDIFTools.EDIF_HIER_SEP, "_") + "_slr" + slr.getId() + "_d" + currDepth + "_" + i;
                            Predicate<Tile> where = cr == null ? noGo : tile -> noGo.test(tile) || !cr.equals(tile.getClockRegion());
                            placeFlopNearCentroidOfPortInsts(design, clkName, net, leafNetName, leaf.getSecond(), siteInstsToRoute, slr, where);
                            levelFlops.add(new Pair<>(net, leafNetName));
                            i++;
                        }
                        continue;
                    }
                }
                String newNetName = netName.replace(EDIFTools.EDIF_HIER_SEP, "_") + "_slr" + slr.getId() + "_d" + currDepth + "_" + i;
                // above the last level the flop drives the next level's flops, one per quadrant
                Site target = TREE_FLOPS_BETWEEN_CHILDREN && currDepth < depth - 1 ? centreOfQuadrantCentroids(design, portInsts) : null;
                Pair<Site, Net> centroidNetPair = placeFlopNearCentroidOfPortInsts(design, clkName, net, newNetName,
                        portInsts, siteInstsToRoute, slr, noGo, target);

                levelFlops.add(new Pair<>(net, newNetName));
                Site centroid = centroidNetPair.getFirst();
                Net newNet = centroidNetPair.getSecond();
                PortInstQuadrants quadrants = splitPortInstsIntoQuadrants(design, portInsts, centroid, true);
                for (List<EDIFHierPortInst> quadrant : quadrants) {
                    if (!quadrant.isEmpty()) {
                        nextPortInstList.add(new Pair<>(newNet, quadrant));
                    }
                }
                i++;
            }
            if (MAX_HOP_TILES > 0 && currDepth > 0) {
                int longest = 0;
                for (Pair<Net, String> f : levelFlops) {
                    Cell parent = design.getCell(f.getFirst().getName()), child = design.getCell(f.getSecond());
                    if (parent != null && child != null) longest = Math.max(longest, tileDistance(parent.getSite(), child.getSite()));
                }
                // flops inside each edge, for hops of 85% of the limit: they land off their targets too
                int want = (int) Math.ceil(longest / (HOP_FILL * MAX_HOP_TILES)) - 1;
                int stages = Math.min(want, maxExtra - extraUsed);
                if (stages < want) {
                    System.out.println("WARNING: [FlopTree] " + netName + " SLR" + slr.getId() + " level " + currDepth + ": hops of up to "
                            + longest + " tiles want " + want + " more stage(s), the depth leaves " + stages);
                }
                if (stages > 0) {
                    for (Pair<Net, String> f : levelFlops) {
                        Cell child = design.getCell(f.getSecond());
                        EDIFHierPortInst d = child.getEDIFHierCellInst().getPortInst("D");
                        insertFlopChain(design, f.getFirst(), clkName, stages, new ArrayList<>(Collections.singletonList(d)),
                                siteInstsToRoute, noGo, f.getSecond() + "_hop");
                    }
                    extraUsed += stages;
                }
                System.out.println("[FlopTree] " + netName + " SLR" + slr.getId() + " level " + currDepth + ": " + levelFlops.size()
                        + " flops, longest hop " + longest + " tiles, " + stages + " flop(s) inside each");
            }
            currPortInstList = nextPortInstList;
            nextPortInstList = new ArrayList<>();
        }
        return extraUsed;
    }

    private static Site getNearestValidSite(Design design, int row, int col) {
        return ECOPlacementHelper.getCentroidOfPoints(design.getDevice(),
                Collections.singletonList(new Point(col, row)), VALID_CENTROID_SITE_TYPES);
    }

    /**
     * Builds a per-destination chain of SLR crossings from the source SLR to a
     * single {@code targetSLR}, below it (larger tile rows) or above it, with the
     * given source-side pacing depth in each pre-crossing segment. Each crossing is
     * a flop within {@link #MAX_SLR_XING_TOP_FROM_BOUNDARY_ROWS} rows of the
     * boundary on the near side and one an SLL hop away on the far side. Returns
     * the far flop's net of the final crossing (the tap usable as the
     * in-target-SLR fanout source). {@code srcSegmentDepths.length} must equal
     * the number of crossings (i.e. {@code |targetSLR.id - sourceSLR.id|}).
     */
    private static Net insertSourceChainToSLR(Design design, Net net, String clkName,
                                              int[] srcSegmentDepths,
                                              SLR targetSLR,
                                              List<EDIFHierPortInst> targetSLRPortInsts,
                                              Set<SiteInst> siteInstsToRoute,
                                              Predicate<Tile> noGo) {
        int numCrossings = srcSegmentDepths.length;
        if (numCrossings == 0) return net;

        Cell sourceCell = net.getLogicalHierNet().getSourcePortInsts(false).get(0).getPhysicalCell(design);
        Site sourceSite = sourceCell.getSite();
        SLR sourceSLR = sourceSite.getTile().getSLR();
        String slrCrossingNamePrefix = net.getName().replace(EDIFTools.EDIF_HIER_SEP, "_")
                + "_slr_xing_to_slr" + targetSLR.getId();

        Net currentNet = net;
        int currentRow = sourceSite.getTile().getRow();
        int currentCol = sourceSite.getTile().getColumn();
        SLR currentSLR = sourceSLR;

        // down: the sinks are below the source (larger tile rows); up, above it (a reset from a
        // shell in the bottom SLR to an array over all three)
        boolean down = targetSLR.getUpperLeft().getRow() > sourceSLR.getLowerRight().getRow();
        for (int crossingIdx = 0; crossingIdx < numCrossings; crossingIdx++) {
            int boundaryRow = down ? currentSLR.getLowerRight().getRow() : currentSLR.getUpperLeft().getRow();
            int thisChainDepth = srcSegmentDepths[crossingIdx];

            // Source-side pacing chain for THIS segment: from currentRow → boundaryRow.
            for (int i = 0; i < thisChainDepth; i++) {
                double frac = (double) (i + 1) / (thisChainDepth + 1);
                int row = (int) Math.round(currentRow + frac * (boundaryRow - currentRow));
                List<Point> points = new ArrayList<>();
                points.add(new Point(currentCol, row));
                Site target = ECOPlacementHelper.getCentroidOfPoints(design.getDevice(), points, VALID_CENTROID_SITE_TYPES);
                // a slice nothing else uses where one is near, as the chains: among a tile's cells the
                // flop's pins can be taken in ways the shared-slice checks miss
                Pair<Site, BEL> chainLoc = nextAvailFlopPlacement(design, applyNoGoFilter(unusedSitesOnly(design, withinDistance(target,
                        ECOPlacementHelper.spiralOutFrom(target).iterator(), 40)), noGo), currentSLR, clkName);
                Iterator<Site> chainItr = applyNoGoFilter(ECOPlacementHelper.spiralOutFrom(target).iterator(), noGo);
                if (chainLoc == null) chainLoc = nextAvailFlopPlacement(design, chainItr, currentSLR, clkName);
                if (chainLoc == null) {
                    throw new RuntimeException("Failed to place src pacing flop in SLR " + currentSLR.getId()
                            + " for crossing " + crossingIdx + " of net " + net.getName());
                }
                Pair<Cell, Net> chainPair = createAndPlaceFlopForTree(design, currentNet.getLogicalHierNet(),
                        slrCrossingNamePrefix + "_xing" + crossingIdx + "_src_ff" + i, chainLoc,
                        design.getNetlist().getHierNetFromName(clkName), Collections.emptyList());
                siteInstsToRoute.add(chainPair.getFirst().getSiteInst());
                currentNet = chainPair.getSecond();
            }

            // Top flop at the SLR boundary, constrained to land within
            // MAX_SLR_XING_TOP_FROM_BOUNDARY_ROWS tile rows of the boundary.
            String topName = slrCrossingNamePrefix + (numCrossings == 1
                    ? ""
                    : "_xing" + crossingIdx) + "_top";
            Site firstSLRSite = getNearestValidSite(design, boundaryRow, currentCol);
            Iterator<Site> siteItr = applyNoGoFilter(ECOPlacementHelper.spiralOutFrom(firstSLRSite).iterator(), noGo);
            Iterator<Site> boundedItr = sitesWithinRowRange(siteItr,
                    down ? boundaryRow - MAX_SLR_XING_TOP_FROM_BOUNDARY_ROWS : boundaryRow,
                    down ? boundaryRow : boundaryRow + MAX_SLR_XING_TOP_FROM_BOUNDARY_ROWS,
                    100_000);
            Pair<Site, BEL> loc = nextAvailFlopPlacement(design, boundedItr, null, clkName);
            if (loc == null) {
                throw new RuntimeException("Could not place " + topName + " within "
                        + MAX_SLR_XING_TOP_FROM_BOUNDARY_ROWS
                        + " rows of SLR boundary at row " + boundaryRow
                        + " (col " + currentCol + "); consider relaxing MAX_SLR_XING_TOP_FROM_BOUNDARY_ROWS"
                        + " or freeing sites near the boundary");
            }
            Pair<Cell, Net> topNetCellPair = createAndPlaceFlopForTree(design, currentNet.getLogicalHierNet(),
                    topName, loc,
                    design.getNetlist().getHierNetFromName(clkName), Collections.emptyList());
            siteInstsToRoute.add(topNetCellPair.getFirst().getSiteInst());

            // Far-side ("bottom") flop one SLL hop across from where the near-side ("top") one landed.
            Site placedTopSite = topNetCellPair.getFirst().getSiteInst().getSite();
            int actualTopRow = placedTopSite.getTile().getRow();
            int actualTopCol = placedTopSite.getTile().getColumn();
            int bottomTargetRow = actualTopRow + (down ? SLL_WIRE_LENGTH_ROWS : -SLL_WIRE_LENGTH_ROWS);

            String bottomName = slrCrossingNamePrefix + (numCrossings == 1
                    ? ""
                    : "_xing" + crossingIdx) + "_bottom";
            Site secondSLRSite = getNearestValidSite(design, bottomTargetRow, actualTopCol);
            Iterator<Site> bottomItr = applyNoGoFilter(ECOPlacementHelper.spiralOutFrom(secondSLRSite).iterator(), noGo);
            Pair<Site, BEL> bottomLoc = nextAvailFlopPlacement(design, bottomItr, null, clkName);
            if (bottomLoc == null) {
                throw new RuntimeException("Failed to place " + bottomName + " for crossing " + crossingIdx
                        + " of net " + net.getName());
            }
            // the sinks move once, onto the final crossing's far flop (as insertFlopChain)
            Pair<Cell, Net> bottomNetCellPair = createAndPlaceFlopForTree(design,
                    topNetCellPair.getSecond().getLogicalHierNet(), bottomName, bottomLoc,
                    design.getNetlist().getHierNetFromName(clkName),
                    crossingIdx == numCrossings - 1 ? targetSLRPortInsts : Collections.emptyList());
            siteInstsToRoute.add(bottomNetCellPair.getFirst().getSiteInst());

            // Advance state for the next crossing iteration.
            currentNet = bottomNetCellPair.getSecond();
            Site placedBottomSite = bottomNetCellPair.getFirst().getSiteInst().getSite();
            if (placedBottomSite.getTile().getSLR() == currentSLR) {
                throw new RuntimeException("Bottom crossing flop " + bottomName
                        + " did not cross into a new SLR; landed in SLR " + currentSLR.getId());
            }
            currentRow = placedBottomSite.getTile().getRow();
            currentCol = placedBottomSite.getTile().getColumn();
            currentSLR = placedBottomSite.getTile().getSLR();
        }

        if (currentSLR != targetSLR) {
            throw new RuntimeException("Source chain to SLR " + targetSLR.getId()
                    + " ended in SLR " + currentSLR.getId() + " for net " + net.getName());
        }
        return currentNet;
    }

    /**
     * Inserts a chain of {@code depth} flops between the source of {@code net}
     * and {@code portInsts}, evenly spaced along the line from the source to the
     * sinks' centroid. Returns the net driven by the final flop of the chain.
     */
    public static Net insertFlopChain(Design design, Net net, String clkName, int depth,
                                      List<EDIFHierPortInst> portInsts, Set<SiteInst> siteInstsToRoute) {
        return insertFlopChain(design, net, clkName, depth, portInsts, siteInstsToRoute,
                Collections.emptyList());
    }

    /**
     * As {@link #insertFlopChain(Design, Net, String, int, List, Set)}, but the
     * inserted flops will not be placed inside any of {@code noGoBboxes} (may be
     * null or empty for no restriction).
     */
    public static Net insertFlopChain(Design design, Net net, String clkName, int depth,
                                      List<EDIFHierPortInst> portInsts, Set<SiteInst> siteInstsToRoute,
                                      List<RelocatableTileRectangle> noGoBboxes) {
        return insertFlopChain(design, net, clkName, depth, portInsts, siteInstsToRoute,
                noGoPredicate(design.getDevice(), noGoBboxes));
    }

    /** As above, with the no-go test as a predicate over tiles (see {@link #noGoPredicate}). */
    public static Net insertFlopChain(Design design, Net net, String clkName, int depth,
                                      List<EDIFHierPortInst> portInsts, Set<SiteInst> siteInstsToRoute,
                                      Predicate<Tile> noGo) {
        return insertFlopChain(design, net, clkName, depth, portInsts, siteInstsToRoute, noGo,
                net.getName().replace(EDIFTools.EDIF_HIER_SEP, "_"));
    }

    /**
     * As above, the first flop and its net named {@code name + "_ff0"} (each next one after the
     * previous: {@code _ff1}, ...) instead of after {@code net}: two chains from one net, each to its
     * own sinks, would otherwise take the same names.
     */
    public static Net insertFlopChain(Design design, Net net, String clkName, int depth,
                                      List<EDIFHierPortInst> portInsts, Set<SiteInst> siteInstsToRoute,
                                      Predicate<Tile> noGo, String name) {
        resetClockAliases();
        List<EDIFHierPortInst> sources = net.getLogicalHierNet().getLeafHierPortInsts(true, false);
        if (sources.isEmpty()) {
            throw new RuntimeException("Net " + net.getName() + " does not have a source");
        }
        Cell sourceCell = sources.get(0).getPhysicalCell(design);
        Site sourceSite = sourceCell.getSite();
        Site portInstCentroid = findCentroidOfPortInsts(design, portInsts);

        if (portInstCentroid == null) {
            throw new RuntimeException("Failed to find centroid of sinks for net " + net.getName());
        }

        int srcCol = sourceSite.getTile().getColumn();
        int srcRow = sourceSite.getTile().getRow();
        int dstCol = portInstCentroid.getTile().getColumn();
        int dstRow = portInstCentroid.getTile().getRow();

        List<Point> targets = chainStageTargets(design.getDevice(), net.getName(), srcRow, srcCol, dstRow, dstCol, depth);

        Net currentNet = net;
        EDIFNetlist netlist = design.getNetlist();
        // Under a hop limit, a chain inside one SLR places each stage from where the one before
        // actually landed (among placed tiles a flop can land tens of tiles off its target, and the
        // even spacing then left one hop half as long again as the rest): the rest of the way split
        // evenly over the stages left, on a site no further than the limit from the stage before.
        boolean bounded = MAX_HOP_TILES > 0 && sourceSite.getTile().getSLR() == portInstCentroid.getTile().getSLR();
        Site prev = sourceSite;
        for (int i = 0; i < depth; i++) {
            Point pt = targets.get(i);
            if (bounded) {
                double frac = 1.0 / (depth - i + 1);
                pt = new Point((int) Math.round(prev.getTile().getColumn() + frac * (dstCol - prev.getTile().getColumn())),
                               (int) Math.round(prev.getTile().getRow() + frac * (dstRow - prev.getTile().getRow())));
            }
            Site target = getNearestValidSite(design, pt.y, pt.x);

            // Prefer slices nothing else uses, so two chains placed along the same line (e.g. a
            // request and its reply) never share a slice: the deskew must be able to move each
            // stage on its own. Fall back to any free flop BEL if no empty slice is in reach.
            Pair<Site, BEL> loc = null;
            if (bounded) {
                Tile from = prev.getTile();
                Predicate<Tile> tooFar = tile -> noGo.test(tile)
                        || Math.abs(tile.getRow() - from.getRow()) + Math.abs(tile.getColumn() - from.getColumn()) > MAX_HOP_TILES;
                loc = nextAvailFlopPlacement(design, applyNoGoFilter(unusedSitesOnly(design, withinDistance(target,
                        ECOPlacementHelper.spiralOutFrom(target).iterator(), 2 * MAX_HOP_TILES)), tooFar), null, clkName);
            }
            Iterator<Site> siteItr = applyNoGoFilter(unusedSitesOnly(design,
                    ECOPlacementHelper.spiralOutFrom(target).iterator()), noGo);
            if (loc == null) loc = nextAvailFlopPlacement(design, siteItr, null, clkName);
            if (loc == null) {
                siteItr = applyNoGoFilter(ECOPlacementHelper.spiralOutFrom(target).iterator(), noGo);
                loc = nextAvailFlopPlacement(design, siteItr, null, clkName);
            }

            if (loc == null) {
                throw new RuntimeException("Failed to find location to place chain flop " + i
                        + " for net " + currentNet.getName());
            }

            // the stages in series, the sinks moved once onto the last: moving them at every stage
            // cost a pass over their net per sink sharing a site pin (the V80 shell's reset: 8442
            // sinks, 13 stages, half an hour)
            Pair<Cell, Net> netCellPair = createAndPlaceFlopForTree(design, currentNet.getLogicalHierNet(),
                    (i == 0 ? name : currentNet.getName().replace(EDIFTools.EDIF_HIER_SEP, "_")) + "_ff" + i, loc,
                    netlist.getHierNetFromName(clkName), i == depth - 1 ? portInsts : Collections.emptyList());

            siteInstsToRoute.add(netCellPair.getFirst().getSiteInst());
            currentNet = netCellPair.getSecond();
            prev = loc.getFirst();
        }

        return currentNet;
    }

    /** Wraps a site iterator so it only yields sites with no SiteInst in the design. */
    private static Iterator<Site> unusedSitesOnly(Design design, Iterator<Site> base) {
        return new Iterator<Site>() {
            private Site nextSite;
            private boolean exhausted = false;
            private void advance() {
                while (nextSite == null && !exhausted) {
                    if (!base.hasNext()) { exhausted = true; return; }
                    Site s = base.next();
                    if (design.getSiteInstFromSite(s) == null) nextSite = s;
                }
            }
            @Override public boolean hasNext() { advance(); return nextSite != null; }
            @Override public Site next() {
                advance();
                if (nextSite == null) throw new NoSuchElementException();
                Site s = nextSite; nextSite = null; return s;
            }
        };
    }

    /** Fallback tile-row span of one SLL when the device query finds no crossing UBUMP node. */
    private static final int DEFAULT_SLL_SPAN_ROWS = 94;

    private static SLR slrOfRow(Device dev, int row) {
        for (SLR slr : dev.getSLRs()) {
            if (row >= slr.getUpperLeft().getRow() && row <= slr.getLowerRight().getRow()) return slr;
        }
        return null;
    }

    /**
     * Stage positions (x = tile column, y = tile row) for a {@code depth}-stage chain from
     * (srcRow, srcCol) to (dstRow, dstCol). Within one SLR the stages are evenly spaced along
     * the straight line. Where the line crosses an SLR boundary, two consecutive stages are
     * pinned to the two ends of an SLL: one next to the SLL column on the near side, the next
     * exactly one SLL span away on the far side, so the crossing hop is the SLL itself plus a
     * few local hops rather than the SLL wrapped in tens of rows of ordinary routing. The
     * remaining stages are spread evenly over the rest of the line on each side.
     */
    static List<Point> chainStageTargets(Device dev, String netName, int srcRow, int srcCol,
                                         int dstRow, int dstCol, int depth) {
        List<Point> out = new ArrayList<>();
        int dir = Integer.signum(dstRow - srcRow);
        // boundaries the line crosses, as the last near-side row, in walking order
        List<Integer> nearRows = new ArrayList<>();
        if (dir != 0) {
            SLR prev = slrOfRow(dev, srcRow);
            for (int r = srcRow + dir; r != dstRow + dir; r += dir) {
                SLR cur = slrOfRow(dev, r);
                if (cur != null && prev != null && cur != prev) nearRows.add(r - dir);
                if (cur != null) prev = cur;
            }
        }
        if (nearRows.isEmpty() || depth < 2 * nearRows.size()) {
            if (!nearRows.isEmpty()) {
                System.out.println("[FlopChain] " + netName + ": " + nearRows.size() + " SLR crossing(s) but only "
                        + depth + " stages; falling back to even spacing");
            }
            for (int i = 0; i < depth; i++) {
                double frac = (double) (i + 1) / (depth + 1);
                out.add(new Point((int) Math.round(srcCol + frac * (dstCol - srcCol)),
                                  (int) Math.round(srcRow + frac * (dstRow - srcRow))));
            }
            return out;
        }

        int placed = 0;
        double posRow = srcRow;
        for (int b = 0; b < nearRows.size(); b++) {
            int nearRow = nearRows.get(b);
            int remainingCross = nearRows.size() - b;
            int remainingStages = depth - placed;
            // hops left: remainingStages + 1 (to dst), of which remainingCross are SLLs
            int plainHops = remainingStages + 1 - remainingCross;
            double h = Math.max(0, (Math.abs(dstRow - posRow) - remainingCross * DEFAULT_SLL_SPAN_ROWS)) / Math.max(1, plainHops);
            // choose the launch as the evenly spaced position whose distance to the boundary is
            // closest to half an SLL span, so launch and landing sit symmetrically about it
            int stagesToBoundary = Math.max(1, (int) Math.round(Math.abs(nearRow - posRow) / Math.max(1e-6, h)));
            int bestK = -1; double bestScore = Double.MAX_VALUE;
            for (int k = 1; k <= Math.min(stagesToBoundary + 1, remainingStages - 1 - 2 * (remainingCross - 1)); k++) {
                double launch = posRow + dir * k * h;
                double dist = Math.abs(nearRow - launch) + 0.5;   // rows from the launch to the far side
                if (dir * (nearRow - launch) < 0 || dist > DEFAULT_SLL_SPAN_ROWS - 1) continue;
                double score = Math.abs(dist - DEFAULT_SLL_SPAN_ROWS / 2.0);
                if (score < bestScore) { bestScore = score; bestK = k; }
            }
            if (bestK < 0) bestK = 1;
            double launchRowIdeal = Math.min(Math.max(posRow + dir * bestK * h, Math.min(posRow, nearRow)), Math.max(posRow, nearRow));
            // stages before the launch, evenly spaced from the current position to the launch
            for (int k = 1; k < bestK; k++) {
                double frac = (double) k / bestK;
                out.add(new Point((int) Math.round(colAt(srcRow, srcCol, dstRow, dstCol, posRow + (launchRowIdeal - posRow) * frac)),
                                  (int) Math.round(posRow + (launchRowIdeal - posRow) * frac)));
                placed++;
            }
            // the SLL: nearest SLL column to the line at the launch row, actual span from the device
            int lineCol = (int) Math.round(colAt(srcRow, srcCol, dstRow, dstCol, launchRowIdeal));
            int[] sll = findSLL(dev, (int) Math.round(launchRowIdeal), lineCol, dir, nearRow);
            int launchRow = sll[0], landRow = sll[1], sllCol = sll[2];
            System.out.printf("[FlopChain] %s: SLR crossing %d/%d at rows %d->%d (boundary after row %d), SLL column %d, span %d rows; stages %d and %d%n",
                    netName, b + 1, nearRows.size(), launchRow, landRow, nearRow, sllCol, Math.abs(landRow - launchRow), placed, placed + 1);
            out.add(new Point(sllCol, launchRow)); placed++;
            out.add(new Point(sllCol, landRow)); placed++;
            posRow = landRow;
            // after the last crossing the columns drift back towards the line from the SLL column
            if (b == nearRows.size() - 1) {
                int rest = depth - placed;
                for (int k = 1; k <= rest; k++) {
                    double frac = (double) k / (rest + 1);
                    out.add(new Point((int) Math.round(sllCol + frac * (dstCol - sllCol)),
                                      (int) Math.round(posRow + frac * (dstRow - posRow))));
                    placed++;
                }
            } else {
                srcRow = landRow; srcCol = sllCol;   // the line to the next boundary starts at the landing
            }
        }
        return out;
    }

    private static double colAt(int r0, int c0, int r1, int c1, double row) {
        if (r1 == r0) return c0;
        return c0 + (c1 - c0) * (row - r0) / (double) (r1 - r0);
    }

    /**
     * Finds an SLL crossing the boundary after {@code nearRow} in the SLL column nearest to
     * {@code col}, launching from a tile at or near {@code wantRow} on the near side. Returns
     * {launchRow, landingRow, sllColumn}; falls back to the default span if the device query
     * finds no UBUMP node there.
     */
    private static int[] findSLL(Device dev, int wantRow, int col, int dir, int nearRow) {
        int sllCol = -1;
        for (int d = 0; d < 400 && sllCol < 0; d++) {
            for (int c : new int[] {col - d, col + d}) {
                Tile t = dev.getTile(nearRow, c);
                if (t != null && t.getName().startsWith("SLL_")) { sllCol = c; break; }
            }
        }
        SLR near = slrOfRow(dev, nearRow);
        if (sllCol >= 0) {
            // search rows around the wanted launch row, staying on the near side
            for (int d = 0; d < DEFAULT_SLL_SPAN_ROWS; d++) {
                for (int r : new int[] {wantRow - d, wantRow + d}) {
                    if (slrOfRow(dev, r) != near) continue;
                    Tile t = dev.getTile(r, sllCol);
                    if (t == null || !t.getName().startsWith("SLL_")) continue;
                    for (int w = 0; w < t.getWireCount(); w++) {
                        if (!t.getWireName(w).startsWith("UBUMP")) continue;
                        Node n = Node.getNode(t, w);
                        if (n == null) continue;
                        for (Wire x : n.getAllWiresInNode()) {
                            Tile xt = x.getTile();
                            if (xt.getSLR() != near && Integer.signum(xt.getRow() - r) == dir) {
                                return new int[] {r, xt.getRow(), sllCol};
                            }
                        }
                    }
                }
            }
        }
        int launch = wantRow;
        return new int[] {launch, launch + dir * DEFAULT_SLL_SPAN_ROWS, sllCol >= 0 ? sllCol : col};
    }

    /**
     * Inserts a pipelined fanout tree of {@code depth} flop levels between the
     * source of {@code netName} and all of its sinks. Sinks in other SLRs are
     * reached through SLR-crossing flop chains; within each SLR a quadrant-based
     * tree of at most {@code maxDepthPerSLR} levels is built, with any remaining
     * depth inserted as pacing chains.
     */
    public static void insertFlopTreeForNet(Design design, String netName, String clkName, int depth,
                                            int maxDepthPerSLR) {
        insertFlopTreeForNet(design, netName, clkName, depth, maxDepthPerSLR, Collections.emptyList());
    }

    /**
     * As {@link #insertFlopTreeForNet(Design, String, String, int, int)}, but the
     * inserted flops will not be placed inside any of {@code noGoBboxes} — typically
     * the bounding boxes of placed kernel/array modules, inside which the local INT
     * routing is too congested to escape from a fresh flop's site pin (may be null
     * or empty for no restriction).
     */
    public static void insertFlopTreeForNet(Design design, String netName, String clkName, int depth,
                                            int maxDepthPerSLR,
                                            List<RelocatableTileRectangle> noGoBboxes) {
        insertFlopTreeForNet(design, netName, clkName, depth, maxDepthPerSLR, noGoPredicate(design.getDevice(), noGoBboxes));
    }

    /**
     * As above, with the no-go test as a predicate over tiles: a caller inserting trees on many
     * nets builds it once with {@link #noGoPredicate}.
     */
    public static void insertFlopTreeForNet(Design design, String netName, String clkName, int depth,
                                            int maxDepthPerSLR, Predicate<Tile> noGo) {
        insertFlopTreeForNet(design, netName, clkName, depth, maxDepthPerSLR, noGo, null);
    }

    /**
     * As above, but with {@code siteInstsToRoute} non-null the new flops' sites are added to it
     * instead of being site-routed here, for the caller to route after all its trees: the first
     * site route after an ECO regenerates the netlist's parent-net map, a pass over the whole
     * netlist, so routing per net costs a pass per net (about 1.5 s each on a 500k-cell design).
     */
    public static void insertFlopTreeForNet(Design design, String netName, String clkName, int depth,
                                            int maxDepthPerSLR, Predicate<Tile> noGo, Set<SiteInst> siteInstsToRoute) {
        if (noGo == null) noGo = t -> false;
        resetClockAliases();
        boolean routeHere = siteInstsToRoute == null;
        if (routeHere) siteInstsToRoute = new HashSet<>();
        EDIFNetlist netlist = design.getNetlist();
        EDIFHierNet parentNet = netlist.getHierNetFromName(netName).getLeafSourcePortInst().getHierarchicalNet();
        Net topNet = design.getNet(parentNet.getHierarchicalNetName());
        List<EDIFHierPortInst> sinkHierPortInsts = topNet.getLogicalHierNet().getLeafHierPortInsts(false);

        Map<SLR, List<EDIFHierPortInst>> slrPortInstMap = splitPortInstsBySLR(design, sinkHierPortInsts);
        List<EDIFHierPortInst> sourcePortInsts = topNet.getLogicalHierNet().getSourcePortInsts(false);
        if (sourcePortInsts.isEmpty()) {
            throw new RuntimeException("Net " + netName + " does not have a source");
        }
        if (sourcePortInsts.size() > 1) {
            throw new RuntimeException("Net " + netName + " has multiple sources");
        }
        EDIFHierPortInst sourcePortInst = sourcePortInsts.get(0);
        Cell sourceCell = sourcePortInst.getPhysicalCell(design);
        if (sourceCell == null || !sourceCell.isPlaced()) {
            throw new RuntimeException("Source cell of net " + netName + " must be placed to create flop tree");
        }
        Site sourceSite = sourceCell.getSite();
        SLR sourceSLR = sourceSite.getTile().getSLR();

        for (Map.Entry<SLR, List<EDIFHierPortInst>> slrPortInsts : slrPortInstMap.entrySet()) {
            SLR slr = slrPortInsts.getKey();
            List<EDIFHierPortInst> portInsts = slrPortInsts.getValue();
            int slrDistFromSource = Math.abs(slr.getId() - sourceSLR.getId());
            int newDepth = depth - (2 * slrDistFromSource);
            int extra = Math.max(0, newDepth - maxDepthPerSLR);
            int treeDepth = Math.min(newDepth, maxDepthPerSLR);
            if (MAX_HOP_TILES > 0 && treeDepth > 0) {
                insertBoundedInSLR(design, topNet, clkName, slr, portInsts, sourceSite, slrDistFromSource, treeDepth, extra,
                        siteInstsToRoute, noGo);
                continue;
            }

            // Even split across (slrDist + 1) segments
            int totalSegments = slrDistFromSource + 1;
            int basePerSegment = extra / totalSegments;
            int remainder = extra % totalSegments;
            int[] srcSegmentDepths = new int[slrDistFromSource];
            for (int i = 0; i < slrDistFromSource; i++) {
                srcSegmentDepths[i] = basePerSegment + (i < remainder ? 1 : 0);
            }
            int dstChainDepth = basePerSegment + (slrDistFromSource < remainder ? 1 : 0);

            Net slrCrossedNet;
            if (slrDistFromSource == 0) {
                slrCrossedNet = topNet;
            } else {
                slrCrossedNet = insertSourceChainToSLR(design, topNet, clkName, srcSegmentDepths,
                        slr, portInsts, siteInstsToRoute, noGo);
            }
            if (dstChainDepth > 0) {
                slrCrossedNet = insertFlopChain(design, slrCrossedNet, clkName, dstChainDepth, portInsts,
                        siteInstsToRoute, noGo);
            }
            insertFlopTreeForNetInSLR(design, slr, slrCrossedNet.getName(), clkName, treeDepth, portInsts,
                    siteInstsToRoute, noGo);
        }

        if (routeHere) {
            routeSites(siteInstsToRoute);
        }
    }

    /**
     * One SLR's part of a tree under {@link #MAX_HOP_TILES}: the quadrant tree first, straight on the
     * source's net, with the flops its edges need; then the chain from the source to the tree's root
     * with the stages left, each segment of the way (to each SLR boundary, and from the last landing
     * to the root) getting them by its length.
     */
    private static void insertBoundedInSLR(Design design, Net topNet, String clkName, SLR slr, List<EDIFHierPortInst> portInsts,
                                           Site sourceSite, int crossings, int treeDepth, int budget,
                                           Set<SiteInst> siteInstsToRoute, Predicate<Tile> noGo) {
        String base = topNet.getName().replace(EDIFTools.EDIF_HIER_SEP, "_");
        int inEdges = insertFlopTreeForNetInSLR(design, slr, topNet.getName(), clkName, treeDepth, portInsts, siteInstsToRoute, noGo, budget);
        Cell root = design.getCell(base + "_slr" + slr.getId() + "_d0_0");
        if (root == null) throw new RuntimeException("No root flop of the tree on " + topNet.getName() + " in SLR " + slr.getId());
        List<EDIFHierPortInst> rootD = new ArrayList<>(Collections.singletonList(root.getEDIFHierCellInst().getPortInst("D")));
        int left = budget - inEdges;

        // the segments of the way: rows to each boundary, then from the last landing to the root
        SLR sourceSLR = sourceSite.getTile().getSLR();
        boolean down = slr.getUpperLeft().getRow() > sourceSLR.getLowerRight().getRow();
        double[] length = new double[crossings + 1];
        int row = sourceSite.getTile().getRow();
        SLR at = sourceSLR;
        Device dev = design.getDevice();
        for (int i = 0; i < crossings; i++) {
            int boundary = down ? at.getLowerRight().getRow() : at.getUpperLeft().getRow();
            length[i] = Math.abs(boundary - row);
            row = boundary + (down ? SLL_WIRE_LENGTH_ROWS : -SLL_WIRE_LENGTH_ROWS);
            SLR next = slrOfRow(dev, row);
            if (next != null) at = next;
        }
        Tile rootTile = root.getSite().getTile();
        length[crossings] = Math.abs(rootTile.getRow() - row) + Math.abs(rootTile.getColumn() - sourceSite.getTile().getColumn());
        int[] stages = new int[crossings + 1];
        for (int k = 0; k < left; k++) {
            int best = 0;
            for (int i = 1; i <= crossings; i++) {
                if (length[i] / (stages[i] + 1) > length[best] / (stages[best] + 1)) best = i;
            }
            stages[best]++;
        }
        int longest = 0;
        for (int i = 0; i <= crossings; i++) longest = Math.max(longest, (int) Math.ceil(length[i] / (stages[i] + 1)));
        System.out.println("[FlopTree] " + topNet.getName() + " SLR" + slr.getId() + ": " + treeDepth + " tree levels, " + inEdges
                + " stage(s) inside its edges, " + (2 * crossings) + " on SLLs, chain stages " + Arrays.toString(stages)
                + " over " + Arrays.toString(length) + " tiles (hops of about " + longest + ", limit " + MAX_HOP_TILES + ")");
        if (longest > MAX_HOP_TILES) {
            System.out.println("WARNING: [FlopTree] " + topNet.getName() + " SLR" + slr.getId() + ": the depth leaves chain hops of about "
                    + longest + " tiles, over the limit of " + MAX_HOP_TILES);
        }
        Net net = topNet;
        if (crossings > 0) {
            net = insertSourceChainToSLR(design, topNet, clkName, Arrays.copyOf(stages, crossings), slr, rootD, siteInstsToRoute, noGo);
        }
        if (stages[crossings] > 0) {
            insertFlopChain(design, net, clkName, stages[crossings], rootD, siteInstsToRoute, noGo,
                    crossings > 0 ? net.getName().replace(EDIFTools.EDIF_HIER_SEP, "_") : base + "_slr" + slr.getId());
        }
    }

    public static void main(String[] args) {
        if (args.length < 4 || args.length > 6) {
            System.out.println("USAGE : <input.dcp> <output.dcp> <netName> <clkName> [depth=4] [maxDepthPerSLR=3]");
            return;
        }
        int depth = args.length > 4 ? Integer.parseInt(args[4]) : 4;
        int maxDepthPerSLR = args.length > 5 ? Integer.parseInt(args[5]) : 3;

        Design d = Design.readCheckpoint(args[0]);

        EDIFTools.uniqueifyNetlist(d);
        insertFlopTreeForNet(d, args[2], args[3], depth, maxDepthPerSLR);

        d.writeCheckpoint(args[1]);
    }
}
