//! Per-spacecraft-node power gating for the N-node netflow march (N4,
//! plan DOMAIN layer — no `Context`, no RNG): the C7 power budget
//! generalized per node, gating every SPACECRAFT transmit edge inside
//! `NetworkFlowSim` (DYNAMIC — battery state depends on the actual
//! transfers, so it lives in the march, NOT in capacity lowering).
//!
//! SCAFFOLD-FROZEN N4 shapes and semantics (owner:
//! P2-network-power-gating; implementers MUST NOT diverge):
//! - REUSE, never reimplement: `transmit_gate_allows` /
//!   `battery_step_wh` / `battery_delta_wh` come from the single home
//!   `native/core/src/power/energy.rs` (the C7 math) and
//!   [`BatterySpec`] from `mission/power.rs` — this module adds ONLY
//!   the per-node/per-edge bookkeeping.
//! - Ground Tx is UNGATED (the FROZEN plan convention): power models
//!   attach to `NodeKind::Spacecraft` nodes ONLY —
//!   [`NetworkPowerInput::validate`] rejects a Ground/Relay node
//!   loudly.
//! - The battery starts at the spec-driven
//!   [`NodePowerModel::initial_battery_wh`] (the P7 per-node
//!   initial-SoC upgrade), validated into the closed interval
//!   `[floor_wh, capacity_wh]`; the frozen pre-P7 behavior is exactly
//!   `battery.capacity_wh()` (start FULL — the default
//!   `initial_soc = 1.0` reproduces it bit-identically).
//! - The solar series is PRECOMPUTED by the caller (the application
//!   layer owns `Context`/SPICE — the C6 precedent; the P4 service
//!   builds it via the single home
//!   `native/core/src/power/energy.rs::solar_input_w` from the
//!   lowest-index incident edge's node-side trajectory) and is
//!   parallel to the shared sim grid.
//! - FROZEN march hooks (the exact step numbering lives in the
//!   `comms/network/netflow.rs` module header): battery recorded
//!   state-at-sample in step 1; per-node gate computed BEFORE step 5
//!   via `transmit_gate_allows(battery, b, solar[i], base_load_w,
//!   would_be_tx_load_w, step_s)` with `would_be_tx_load_w` = the sum
//!   of `edge_transmit_loads_w` over the node's Tx edges whose step
//!   capacity is non-zero (`capacities.bits[e][i] > 0` stands in for
//!   `closed[i]` — a lowered grid carries capacity only on closed
//!   samples); in step 6 an assignment on a DECLARED Tx edge (an
//!   `edge_transmit_loads_w` entry — an undeclared Tx edge draws no
//!   transmit power and is never gated; the P4 service declares every
//!   Tx edge of a powered node) of a gate-OFF node live-clamps to ZERO
//!   transferred bits (policies stay unaware; `observe_step` feeds
//!   back actuals — the existing CGR bookkeeping hook); AFTER step 8
//!   `actual_load_w = base_load_w + sum(loads of
//!   Tx edges that moved > 0 bits this step)` and `b =
//!   battery_step_wh(battery, b, solar[i] - actual_load_w, step_s)`
//!   (the direct min/max ASSIGNMENT clamp — the C6 lesson);
//!   `transmit_suppressed[i]` = gate OFF AND `would_be_tx_load_w > 0`
//!   AND the node had forwardable bits for some destination.
//! - Conservation stays EXACT: power only zeroes whole-step edge
//!   transfers — NO new rounding point (`bits_per_step` in
//!   `comms/network/channel.rs` remains the single one).
//! - Errors via `LeibnizError::validation` naming the field, never
//!   silent clamps; fully deterministic — bit-identical replay is a
//!   REQUIRED test invariant.
//!
//! DOCUMENTED P7 DEFERRAL (a planner decision, not an oversight):
//! electrical-tier network power AND the trait-based
//! (`TransmitPowerModel`) network gate are DEFERRED. The N4 gate is
//! per-node and LOAD-VALUED — the would-be transmit load is summed
//! over the node's closed declared Tx edges at step start, and the
//! booked load is determined only AFTER routing (the edges that
//! actually moved bits — the `netflow.rs` `finish_step` hook), which
//! the single-spacecraft boolean-request trait cannot express. The
//! energy math stays the verbatim `power/energy.rs` single home
//! (bit-frozen EnergyBalance tier only); the P4 service rejects an
//! `Electrical`-tier node subsystem loudly at the request boundary.

use crate::{
    comms::network::{
        graph::NetworkTopology,
        node::{NodeId, NodeKind},
    },
    mission::power::BatterySpec,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// The power model of ONE spacecraft node: its battery, scalar loads,
/// per-Tx-edge transmit loads, and the precomputed solar-input series
/// on the shared sim grid.
///
/// SCAFFOLD-FROZEN N4 shape (owner: P2-network-power-gating).
#[derive(Debug, Clone, PartialEq)]
pub struct NodePowerModel {
    /// The powered node (must be registered and
    /// `NodeKind::Spacecraft` — ground Tx is ungated by the FROZEN
    /// convention).
    pub node: NodeId,
    /// Battery spec (capacity Wh, DoD floor, efficiencies) — the
    /// `mission/power.rs` single home, never reimplemented.
    pub battery: BatterySpec,
    /// Battery energy at march start, Wh (the P7 per-node initial-SoC
    /// upgrade): finite and within the closed interval
    /// `[battery.floor_wh(), battery.capacity_wh()]` (both boundaries
    /// accepted). The frozen pre-P7 behavior is exactly
    /// `battery.capacity_wh()` (start FULL); the P4 service lowers the
    /// mission single home `PowerSubsystem::initial_battery_wh()`
    /// (`initial_soc * capacity_wh`) here.
    pub initial_battery_wh: f64,
    /// Constant base (housekeeping) load, W (finite, >= 0).
    pub base_load_w: f64,
    /// Per-edge transmit loads `(edge_index, load_w)`: ONLY Tx edges
    /// of this node (`topology.edges[edge_index].from == node`), each
    /// load finite and >= 0.
    pub edge_transmit_loads_w: Vec<(usize, f64)>,
    /// Precomputed per-sample solar input, W, parallel to the shared
    /// sim grid (`sample_count` entries) — built by the caller through
    /// the C7 single home
    /// `native/core/src/power/energy.rs::solar_input_w` (the
    /// application layer owns `Context`/SPICE).
    pub solar_input_w: Vec<f64>,
}

/// The power input of one network flow march: one model per POWERED
/// spacecraft node (nodes without a model are ungated).
///
/// SCAFFOLD-FROZEN N4 shape (owner: P2-network-power-gating).
#[derive(Debug, Clone, PartialEq)]
pub struct NetworkPowerInput {
    /// Per-node power models (at most one per node).
    pub nodes: Vec<NodePowerModel>,
}

impl NetworkPowerInput {
    /// Validate the power input against the topology and the shared
    /// grid (SCAFFOLD-FROZEN N4 signature, owner:
    /// P2-network-power-gating).
    ///
    /// FROZEN rules (every rejection `LeibnizError::validation` naming
    /// `nodes[index]` and the field):
    /// - every `node` names a registered topology node of kind
    ///   `NodeKind::Spacecraft` (ground Tx is UNGATED by the frozen
    ///   convention — a ground node is rejected loudly);
    /// - at most one model per node (duplicates rejected);
    /// - `initial_battery_wh` finite and within the CLOSED interval
    ///   `[battery.floor_wh(), battery.capacity_wh()]` (both
    ///   boundaries accepted; the single-home getters, never
    ///   re-derived — the C6/C7 rule mirrored from the single-node
    ///   march);
    /// - every `edge_transmit_loads_w` index is in range and the edge
    ///   is FROM the node (a Tx edge of this node); loads finite and
    ///   `>= 0`; at most one entry per edge;
    /// - `base_load_w` finite and `>= 0`;
    /// - `solar_input_w.len() == sample_count`, every entry finite and
    ///   `>= 0`;
    /// - `battery.validate()` passes (defense in depth — the field is
    ///   public even though [`BatterySpec`] only builds validated).
    ///
    /// # Errors
    ///
    /// `LeibnizError::validation` naming `nodes[index]` and the
    /// offending field for every rule above.
    pub fn validate(&self, topology: &NetworkTopology, sample_count: usize) -> LeibnizResult<()> {
        for (k, model) in self.nodes.iter().enumerate() {
            // (a) The node is registered and a spacecraft (ground Tx is
            // UNGATED by the frozen convention — rejected loudly, never
            // silently ignored).
            let Some(node_index) = topology.node_index(&model.node) else {
                return Err(LeibnizError::validation(format!(
                    "network power nodes[{k}].node \"{}\" is not a registered \
                     topology node",
                    model.node
                )));
            };
            let kind = topology.nodes[node_index].kind;
            if kind != NodeKind::Spacecraft {
                return Err(LeibnizError::validation(format!(
                    "network power nodes[{k}].node \"{}\" is {kind:?} — power models \
                     attach to Spacecraft nodes only (ground Tx is UNGATED by the \
                     frozen convention)",
                    model.node
                )));
            }
            // (b) At most one model per node: name BOTH colliding
            // indices (the topology duplicate-id idiom).
            if let Some(j) = self.nodes[..k]
                .iter()
                .position(|prev| prev.node == model.node)
            {
                return Err(LeibnizError::validation(format!(
                    "network power nodes[{k}].node \"{}\" duplicates nodes[{j}].node — \
                     at most one power model per node",
                    model.node
                )));
            }
            // (c) Battery re-validated defensively (the field is public
            // — this seam never trusts silently).
            model.battery.validate().map_err(|err| {
                LeibnizError::validation(format!(
                    "network power nodes[{k}] (\"{}\") battery is invalid: {err}",
                    model.node
                ))
            })?;
            // (c') March start state within the closed battery interval
            //      (both bounds through the single-home getters, never
            //      re-derived; both boundaries accepted — starting
            //      exactly at the floor simply leaves the first step
            //      gated, the strictly-above-floor gate rule).
            let floor_wh = model.battery.floor_wh();
            let capacity_wh = model.battery.capacity_wh();
            if !model.initial_battery_wh.is_finite()
                || model.initial_battery_wh < floor_wh
                || model.initial_battery_wh > capacity_wh
            {
                return Err(LeibnizError::validation(format!(
                    "network power nodes[{k}].initial_battery_wh must be finite and \
                     within [floor_wh = {floor_wh}, capacity_wh = {capacity_wh}], \
                     got {}",
                    model.initial_battery_wh
                )));
            }
            // (d) Scalar base load.
            if !model.base_load_w.is_finite() || model.base_load_w < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "network power nodes[{k}].base_load_w must be finite and >= 0, \
                     got {}",
                    model.base_load_w
                )));
            }
            // (e) Per-edge transmit loads: in-range indices, Tx edges of
            // THIS node, finite non-negative loads, no duplicates.
            for (m, &(edge_index, load_w)) in model.edge_transmit_loads_w.iter().enumerate() {
                if edge_index >= topology.edges.len() {
                    return Err(LeibnizError::validation(format!(
                        "network power nodes[{k}].edge_transmit_loads_w[{m}] edge \
                         index {edge_index} is out of range (topology has {} edges)",
                        topology.edges.len()
                    )));
                }
                let edge = &topology.edges[edge_index];
                if edge.from != model.node {
                    return Err(LeibnizError::validation(format!(
                        "network power nodes[{k}].edge_transmit_loads_w[{m}] must \
                         name a Tx edge FROM \"{}\", but edges[{edge_index}] is \
                         \"{}\" -> \"{}\"",
                        model.node, edge.from, edge.to
                    )));
                }
                if !load_w.is_finite() || load_w < 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "network power nodes[{k}].edge_transmit_loads_w[{m}] load \
                         for edge {edge_index} must be finite and >= 0, got {load_w}"
                    )));
                }
                if let Some(prev) = model.edge_transmit_loads_w[..m]
                    .iter()
                    .position(|&(prev_edge, _)| prev_edge == edge_index)
                {
                    return Err(LeibnizError::validation(format!(
                        "network power nodes[{k}].edge_transmit_loads_w[{m}] edge \
                         index {edge_index} duplicates entry [{prev}] — at most one \
                         transmit load per edge"
                    )));
                }
            }
            // (f) Solar series parallel to the shared sim grid, every
            // entry finite and non-negative.
            if model.solar_input_w.len() != sample_count {
                return Err(LeibnizError::validation(format!(
                    "network power nodes[{k}].solar_input_w length ({}) must equal \
                     the shared sim grid sample_count ({sample_count})",
                    model.solar_input_w.len()
                )));
            }
            for (index, &solar_w) in model.solar_input_w.iter().enumerate() {
                if !solar_w.is_finite() || solar_w < 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "network power nodes[{k}].solar_input_w[{index}] must be \
                         finite and >= 0, got {solar_w}"
                    )));
                }
            }
        }
        Ok(())
    }
}

/// Per-node power telemetry of one march: battery and load series on
/// the shared sim grid (state-at-sample, like the buffer fills).
///
/// SCAFFOLD-FROZEN N4 shape (owner: P2-network-power-gating).
#[derive(Debug, Clone, PartialEq)]
pub struct NodePowerSeries {
    /// The powered node.
    pub node: NodeId,
    /// Battery energy at each sim sample, Wh (state-at-sample — the
    /// march step 1 record; `battery_wh[0] == initial_battery_wh`, the
    /// spec-driven start state, default FULL).
    pub battery_wh: Vec<f64>,
    /// Actual total load drawn during each step, W (`base_load_w` plus
    /// the loads of Tx edges that moved > 0 bits; the final sample is
    /// the base load — no step follows it).
    pub total_load_w: Vec<f64>,
    /// Per-step suppression flag: `true` iff the transmit gate was OFF
    /// while the node had a non-zero would-be transmit load AND
    /// forwardable bits for some destination.
    pub transmit_suppressed: Vec<bool>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::{
        link::budget::LinkDirection,
        network::{
            channel::DirectedChannel,
            node::{BufferCapacity, BufferSpec},
        },
    };

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("node id should build")
    }

    fn battery() -> BatterySpec {
        BatterySpec::new(100.0, 0.5, 1.0, 1.0).expect("battery spec should build")
    }

    /// Hand-built node spec (the P1 shapes; fields public): one
    /// infinite buffer keyed by the node's own id keeps the spec valid
    /// without mattering to power validation.
    fn node_spec(name: &str, kind: NodeKind) -> crate::comms::network::graph::NetworkNodeSpec {
        crate::comms::network::graph::NetworkNodeSpec {
            id: node(name),
            kind,
            buffers: [(
                node(name),
                BufferSpec::new(BufferCapacity::Infinite, 0).expect("buffer spec should build"),
            )]
            .into_iter()
            .collect(),
        }
    }

    fn edge(from: &str, to: &str, direction: LinkDirection, n: usize) -> DirectedChannel {
        DirectedChannel {
            from: node(from),
            to: node(to),
            direction,
            rate_bps: vec![0.0; n],
            closed: vec![true; n],
        }
    }

    /// gs, sat-a, sat-b with edges 0: gs -> sat-a (uplink),
    /// 1: sat-a -> gs (downlink), 2: sat-a -> sat-b (crosslink) on an
    /// `n`-sample grid.
    fn topology(n: usize) -> NetworkTopology {
        NetworkTopology {
            nodes: vec![
                node_spec("gs", NodeKind::GroundStation),
                node_spec("sat-a", NodeKind::Spacecraft),
                node_spec("sat-b", NodeKind::Spacecraft),
            ],
            edges: vec![
                edge("gs", "sat-a", LinkDirection::Uplink, n),
                edge("sat-a", "gs", LinkDirection::Downlink, n),
                edge("sat-a", "sat-b", LinkDirection::Crosslink, n),
            ],
            sample_count: n,
        }
    }

    fn model(name: &str, loads: &[(usize, f64)], n: usize) -> NodePowerModel {
        let battery = battery();
        // The same battery's capacity keeps every existing oracle
        // bit-identical to the frozen pre-P7 start-FULL behavior.
        let initial_battery_wh = battery.capacity_wh();
        NodePowerModel {
            node: node(name),
            battery,
            initial_battery_wh,
            base_load_w: 5.0,
            edge_transmit_loads_w: loads.to_vec(),
            solar_input_w: vec![0.0; n],
        }
    }

    fn expect_validation_error(result: LeibnizResult<()>, needles: &[&str]) {
        let err = result.expect_err("input should be rejected").to_string();
        for needle in needles {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    /// A well-formed input validates: both spacecraft powered, every
    /// declared edge a Tx edge of its node, solar parallel to the grid.
    #[test]
    fn valid_input_passes() {
        let topology = topology(4);
        let input = NetworkPowerInput {
            nodes: vec![
                model("sat-a", &[(1, 30.0), (2, 12.5)], 4),
                model("sat-b", &[], 4),
            ],
        };
        input
            .validate(&topology, 4)
            .expect("well-formed power input should validate");
        // An empty input is trivially valid (every node ungated).
        NetworkPowerInput { nodes: Vec::new() }
            .validate(&topology, 4)
            .expect("empty power input should validate");
    }

    /// Rule (a): unregistered node and ground node rejected loudly —
    /// ground Tx is UNGATED by the frozen convention.
    #[test]
    fn unregistered_and_ground_nodes_rejected() {
        let topology = topology(4);
        expect_validation_error(
            NetworkPowerInput {
                nodes: vec![model("nowhere", &[], 4)],
            }
            .validate(&topology, 4),
            &["nodes[0].node", "nowhere", "not a registered"],
        );
        expect_validation_error(
            NetworkPowerInput {
                nodes: vec![model("sat-a", &[(1, 30.0)], 4), model("gs", &[], 4)],
            }
            .validate(&topology, 4),
            &[
                "nodes[1].node",
                "gs",
                "GroundStation",
                "Spacecraft",
                "UNGATED",
            ],
        );
    }

    /// Rule (b): duplicate models for one node rejected naming BOTH
    /// indices.
    #[test]
    fn duplicate_node_models_rejected() {
        let topology = topology(4);
        expect_validation_error(
            NetworkPowerInput {
                nodes: vec![model("sat-a", &[(1, 30.0)], 4), model("sat-a", &[], 4)],
            }
            .validate(&topology, 4),
            &["nodes[1].node", "sat-a", "nodes[0]", "at most one"],
        );
    }

    /// Rule (c'): the P7 march start state must be finite and within
    /// the CLOSED battery interval `[floor_wh, capacity_wh]` (getters,
    /// never re-derived) — below-floor, above-capacity, and non-finite
    /// values each reject naming `nodes[k].initial_battery_wh` and the
    /// bounds; both exact boundaries are ACCEPTED (mirroring the C6/C7
    /// single-node rule).
    #[test]
    fn initial_battery_wh_bounds_rejected() {
        let topology = topology(4);
        // battery(): capacity 100 Wh, DoD 0.5 -> floor exactly 50 Wh.
        for bad in [49.0, 101.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut m = model("sat-a", &[], 4);
            m.initial_battery_wh = bad;
            expect_validation_error(
                NetworkPowerInput { nodes: vec![m] }.validate(&topology, 4),
                &[
                    "nodes[0].initial_battery_wh",
                    "floor_wh = 50",
                    "capacity_wh = 100",
                ],
            );
        }
        // Both closed-interval boundaries are accepted exactly.
        for boundary in [50.0, 100.0] {
            let mut m = model("sat-a", &[], 4);
            m.initial_battery_wh = boundary;
            NetworkPowerInput { nodes: vec![m] }
                .validate(&topology, 4)
                .expect("an exact-boundary initial_battery_wh is accepted");
        }
    }

    /// Rule (d): non-finite / negative base load rejected.
    #[test]
    fn bad_base_load_rejected() {
        let topology = topology(4);
        for bad in [f64::NAN, f64::INFINITY, -1.0] {
            let mut m = model("sat-a", &[], 4);
            m.base_load_w = bad;
            expect_validation_error(
                NetworkPowerInput { nodes: vec![m] }.validate(&topology, 4),
                &["nodes[0].base_load_w", "finite and >= 0"],
            );
        }
    }

    /// Rule (e): out-of-range edge index, a non-Tx edge (edge FROM
    /// another node), a bad load, and a duplicate edge entry each
    /// reject naming `nodes[k].edge_transmit_loads_w[m]`.
    #[test]
    fn edge_transmit_load_rules_rejected() {
        let topology = topology(4);
        // Out of range.
        expect_validation_error(
            NetworkPowerInput {
                nodes: vec![model("sat-a", &[(7, 30.0)], 4)],
            }
            .validate(&topology, 4),
            &[
                "nodes[0].edge_transmit_loads_w[0]",
                "edge index 7",
                "out of range",
                "3 edges",
            ],
        );
        // Edge 0 is gs -> sat-a: an Rx edge of sat-a, not a Tx edge.
        expect_validation_error(
            NetworkPowerInput {
                nodes: vec![model("sat-a", &[(1, 30.0), (0, 10.0)], 4)],
            }
            .validate(&topology, 4),
            &[
                "nodes[0].edge_transmit_loads_w[1]",
                "Tx edge FROM \"sat-a\"",
                "\"gs\" -> \"sat-a\"",
            ],
        );
        // Edge 1 is sat-a -> gs: not sat-b's Tx edge.
        expect_validation_error(
            NetworkPowerInput {
                nodes: vec![model("sat-b", &[(1, 30.0)], 4)],
            }
            .validate(&topology, 4),
            &[
                "nodes[0].edge_transmit_loads_w[0]",
                "Tx edge FROM \"sat-b\"",
            ],
        );
        // Non-finite / negative load.
        for bad in [f64::NAN, f64::NEG_INFINITY, -0.5] {
            expect_validation_error(
                NetworkPowerInput {
                    nodes: vec![model("sat-a", &[(1, bad)], 4)],
                }
                .validate(&topology, 4),
                &[
                    "nodes[0].edge_transmit_loads_w[0]",
                    "edge 1",
                    "finite and >= 0",
                ],
            );
        }
        // Duplicate entry per edge.
        expect_validation_error(
            NetworkPowerInput {
                nodes: vec![model("sat-a", &[(1, 30.0), (1, 40.0)], 4)],
            }
            .validate(&topology, 4),
            &[
                "nodes[0].edge_transmit_loads_w[1]",
                "edge index 1",
                "duplicates entry [0]",
                "at most one",
            ],
        );
    }

    /// Rule (f): solar series length must equal the shared grid's
    /// sample count; every entry finite and non-negative.
    #[test]
    fn solar_series_rules_rejected() {
        let topology = topology(4);
        expect_validation_error(
            NetworkPowerInput {
                nodes: vec![model("sat-a", &[], 3)],
            }
            .validate(&topology, 4),
            &["nodes[0].solar_input_w", "length (3)", "sample_count (4)"],
        );
        for bad in [f64::NAN, f64::INFINITY, -1.0] {
            let mut m = model("sat-a", &[], 4);
            m.solar_input_w[2] = bad;
            expect_validation_error(
                NetworkPowerInput { nodes: vec![m] }.validate(&topology, 4),
                &["nodes[0].solar_input_w[2]", "finite and >= 0"],
            );
        }
    }

    /// A zero-load Tx edge is a valid declaration (declared edges gate
    /// even when their draw is 0 W — the declared-edge rule the march
    /// documents).
    #[test]
    fn zero_load_tx_edge_is_valid() {
        let topology = topology(4);
        NetworkPowerInput {
            nodes: vec![model("sat-a", &[(2, 0.0)], 4)],
        }
        .validate(&topology, 4)
        .expect("a zero-load Tx edge is a valid declaration");
    }
}
