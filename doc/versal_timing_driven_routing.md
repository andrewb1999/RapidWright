# Timing-driven RWRoute on Versal

`RWRoute --timingDriven` on a Versal (xcv80) design behaves as it does on UltraScale+: each
connection gets a criticality from a static timing analysis of the design, the A* cost includes a
per-node delay, critical connections are rerouted with a delay weight, and the critical path is
reported at the end. The UltraScale+ machinery in `rwroute` and `timing` is reused as is. Versal
plugs in at the three places where UltraScale+ delay data enters, and the Versal data-path model
in `timing.versal` (tables under `timing/versal/`) supplies the numbers.

## What is shared with UltraScale+

| Piece | Where | On Versal |
|---|---|---|
| Static timing analysis: `TimingGraph` (JGraphT) of `TimingVertex` (cell pins) and `TimingEdge` (logic, intra-site and net delay), arrival/required propagation, super source and sink, `Connection.calculateCriticality` | `timing/TimingGraph.java`, `TimingVertex.java`, `TimingEdge.java`, `TimingManager`, `rwroute/Connection.java` | shared; only the graph population is Versal-specific (A below) |
| Per-node delay used by the search, through `RouterHelper.computeNodeDelay`; `DelayEstimatorBase.isLong` / `getExtraDelay` | `rwroute/RouteNodeGraphTimingDriven.java`, `RouterHelper.java`, `timing/delayestimator/DelayEstimatorBase.java` | `VersalDelayEstimator` behind the same calls (B) |
| Cost function: `dlyWeight * (delay + extra)` in the known cost, a per-tile estimate in the heuristic, weights from criticality | `RWRoute.java` | shared; the heuristic constants come from the estimator (C) |
| Connection route delay as the sum of rnode delays, pre-route estimate | `Connection.java`, `TimingManager.java`, `RWRoute.java` | shared, plus an exact per-net refresh on Versal |
| Reroute selection by criticality, timing weight schedule, critical path printout | `RWRoute.java`, `TimingManager.getCriticalPathInfo` | shared |
| Construction of the estimator and the timing manager | `RouterHelper.createDelayEstimator`, `TimingManager` constructor | one series-aware factory, used by `RWRoute`, `PartialRouter`, `CUFR`, `PartialCUFR` and `TimingAndWirelengthReport` |

DSP58 stage arcs are built into `VersalTimingGraph`, so the UltraScale+ `--dspTimingDataFolder`
pin remaps are not used on Versal.

## A. The timing graph

`TimingManager` builds a `VersalRWTimingGraph` instead of a `TimingGraph` with a `TimingModel`
when the design is a Versal one. `VersalRWTimingGraph extends TimingGraph` builds a
`VersalTimingGraph` on a slow-max `VersalTimingModel` and copies it into JGraphT form:

- One `TimingVertex` per Versal vertex (`cell/pin`). Endpoint vertices are marked as flop inputs
  and launch vertices as flop outputs.
- One `TimingEdge` per edge. A `logic` arc sets the logic delay. An `intrasite` edge sets the
  intra-site and net delay to its term. A `net` edge sets the intra-site delay to the driver plus
  sink intra-site terms and the net delay to the intra-site plus interconnect delay.
- The super source connects to every launch with the clock-to-Q as the edge delay, and every
  endpoint connects to the super sink with its setup check (`buildSuperGraphPaths` is
  overridden). The required-time normalisation thus sees the same path delay
  `VersalSlackAnalysis` uses, without the clock arrivals.
- The graph is built with `edgesForUnroutedSinks`: a sink whose site pin has no route yet still
  gets a `net` edge carrying only the intra-site terms. RWRoute starts from an unrouted design, and
  `Connection.updateRouteDelay` completes the edge once the connection is routed. Partial routing
  keeps the real delays of nets that already have PIPs.
- `addNetDelayEdges(Net)` recomputes one net's edges from its PIPs
  (`VersalTimingModel.calcNetDelays`).
- `setTimingEdgesOfConnections` keys the edges by the connection's sink `SitePinInst` directly;
  `VersalTimingGraph.Edge` records the sink site pin of every `net` edge. A connection whose sink
  has no vertex in the graph is routed without criticality, with a warning.

## B. The per-node delay

The Versal hop delay is contextual (grandparent, the parent's child set, the child's own child
set), so it cannot be evaluated when A* expands a node. The router instead charges every node a
fixed marginal, read by `VersalDelayEstimator` from `timing/versal/node_delay_terms.txt`:

- `NODE <class> <ps> ...`: the mean increment into a node of that class over a set of training
  route trees. The class is `VersalTimingModel.parentClass`, so the model's classifier serves the
  lookup.
- `INTENT <intent> <ps>`: the fallback by bare intent code.
- `LONGLONG <ps>`: the extra delay of a long node entered from a long node (the UltraScale+
  estimator uses 45 ps).
- `HEURISTIC <ps per tile X> <ps per tile Y>`: the heuristic's per-tile delays.
- `SOURCE_HOP <ps>`: the constant of the pre-route estimate of a connection.

`VersalDelayEstimator.chargesEveryNode()` is true, so `RouterHelper.computeNodeDelay` charges
every node its marginal instead of only the exit node of a node group, the UltraScale+
convention. `DelayEstimatorBase.isLong` includes `NODE_HLONG6/10` and `NODE_VLONG7/12`, and
`getExtraDelay` returns the `LONGLONG` value for them.

## C. Heuristic constants

`RouteNodeGraphTimingDriven` takes the per-tile delays and the pre-route constant from the
`VersalDelayEstimator` (`getPsPerTileX/Y`, `getSourceHopPs`). On UltraScale+ they stay 0.32,
0.16 and 113 ps.

## Exact per-net refresh

The per-node sum cannot express the fan-out and sibling load terms, the grandparent slew or the
crossing corrections of the full model. With `--versalExactNetDelay` (the default on Versal),
`RWRoute.updateTiming` rebuilds each routed net's tree from its connections' node lists (the
net's PIPs are written only at the end) and evaluates the full model on it
(`VersalRWTimingGraph.calcNodeArrivals`). The connections' edge delays then come from the same
model as the final report. `--noVersalExactNetDelay` keeps the per-node sums.

## Clock skew

With `--versalClockSkew` (default off, xcv80 only, requires `--timingDriven`),
`VersalRWTimingGraph.applyClockArrivals` runs once after `routeGlobalClkNets`. The clock model
(`VersalClockArrivals`, shared with `VersalSlackAnalysis`) gives every launch its max-corner and
every endpoint its min-corner clock arrival. The two super edges become `L - L0 + Q` and
`S + K - (C - L0) - P`, with the launch clock `L`, the earliest launch clock `L0`, the
clock-to-Q `Q`, the capture clock `C`, the pessimism credit `P` minus the inter-SLR
compensation, and the setup check `S`. The requirement is raised by `K`, the smallest offset
keeping every edge non-negative. The critical-path printout takes `K` off again and prints the
path's skew, and the criticality scale excludes it. The router's model also carries the slow-min
corner for the capture clock.

The pessimism credit depends on the launch, which a vertex STA cannot carry per path. Each
endpoint therefore gets the smallest credit over the launch clock groups (clock-tree leaves) that
reach it, found with one topological pass. This is conservative for every launch. A vertex reached
by more than 64 groups gives its endpoints no credit. The routing iterations are unchanged.

## Tests

- `TestRWRoute.testTimingDrivenRoutingOnVersalDevice`: full timing-driven routing of a Versal
  design: the Versal timing graph is built, the design routes completely, and the router reports a
  critical path delay in a plausible range.
- `TestRWRoute.testTimingDrivenRoutingOnVersalDeviceWithClockSkew`: a BUFGCE clock across clock
  regions, with skew on the critical path.
- `TestRWRoute.testVersalClockSkewRejectsUnsupportedUse`: other devices and non-timing-driven
  routing are rejected.
- `TestVersalTimingModel.testNodeDelayEstimator`: the estimator's delays of known nodes, the
  long-node extra and the heuristic constants.

## Limitations

- The per-node marginal is least accurate on high-fanout nets (LOAD/FANOUT terms). The exact
  refresh corrects the criticality but not the search cost.
- `Connection.isDirect()` connections carry no timing edges, as on UltraScale+. RWRoute does not
  support LUT route-throughs on Versal (`--lutRoutethru`).
- Without a `create_clock` period in the checkpoint, the timing requirement is 0 and the required
  time is normalised to the maximum arrival, as on UltraScale+.
- The tables are for the -2MHP speed grade. The router uses the slow-max corner, and slow-min as
  well with clock skew.
