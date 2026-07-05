//! Contact Graph Routing (N3 v1 routing policy, plan DOMAIN layer —
//! no `Context`, no RNG): routing over the scheduled contact plan (the
//! CCSDS framing; a v1 policy, NOT deferred).
//!
//! FROZEN CGR route search (implementers MUST NOT diverge):
//! - `prepare` ingests `problem.contacts` (the P1 contact plan = the
//!   route table's contacts, each with residual `volume_bits`) and
//!   runs a label-setting Dijkstra over the contact graph (ONE label
//!   per contact) computing, per `(node, destination)`, a route with
//!   EARLIEST arrival time (arrival at a contact =
//!   `max(contact.start_sample, arrival at previous node) + 1` step
//!   transmission). The `(fewest hops, lexicographic edge_index
//!   sequence, contact sequence)` tail of the label key is a
//!   DETERMINISTIC LOCAL selection rule applied at each label
//!   replacement, NOT a global optimum claim — see the honest
//!   tie-break note below; fully deterministic either way;
//! - `step_assignments`: for each `(node, dest)` ascending
//!   `(node index, NodeId)` with forwardable bits, if the best route's
//!   FIRST contact is active at this step, assign `min(forwardable,
//!   contact residual volume, remaining step capacity)` over that
//!   contact's edge;
//! - `observe_step` decrements residual volumes by the ACTUAL clamped
//!   transfers; the route table is recomputed over the remaining
//!   contacts at EVERY step (see below — never a stale route);
//! - unroutable `(node, dest)` pairs get NO assignments — bits wait
//!   visibly (in-transit, never silent).
//!
//! This policy consumes ONLY `problem.contacts` / `problem.capacities`
//! (the scheduled plan) — it NEVER recomputes geometry or closure.
//!
//! Route search details (the FROZEN rules made operational):
//! - a contact is USABLE at recomputation sample `now` iff residual
//!   volume remains AND `end_sample >= now` (a fully future window
//!   stays usable — bits wait for it: the store-and-forward rule);
//! - the label comparison key is `(arrival, hops, edge_index
//!   sequence, contact index sequence)` — the trailing contact
//!   sequence (unique per contact vertex, appended for determinism
//!   when parallel contacts share one edge sequence) makes the order
//!   TOTAL, so the linear min-selection is unambiguous;
//! - HONEST tie-break scope: the EARLIEST-ARRIVAL metric is exact
//!   (arrival extension is monotone, so the label-setting Dijkstra is
//!   sound for it). The hops/edge-sequence components, however, only
//!   break ties AMONG THE LABELS THAT SURVIVE the one-label-per-contact
//!   replacement rule — they are NOT a global fewest-hops guarantee:
//!   window waiting (`max(start, arrival)`) can equalize arrivals
//!   downstream of a contact where a strictly-later-arriving but
//!   fewer-hop prefix was already discarded, so an equal-arrival route
//!   with globally fewer hops may be missed. A Pareto label SET per
//!   contact would recover the guarantee and is deliberately NOT
//!   implemented in v1 (deterministic selection is what the march
//!   needs);
//! - recomputation: the earliest-arrival metric is a FUNCTION OF `now`
//!   (`max(start_sample, now) + 1` per hop), so a table computed
//!   earlier can silently go stale as the march advances even when no
//!   contact exhausts or expires — `step_assignments` therefore
//!   rebuilds the WHOLE table over the remaining contacts at every
//!   step (deterministic; never a stale route);
//! - the route-search work is guarded STRUCTURALLY at `prepare`:
//!   `sample_count * node_count * contacts^2 * chain_bound` (the chain
//!   bound `min(contacts, sample_count)` charges the per-label-scan
//!   key comparisons and per-relaxation sequence clones, both
//!   O(chain length)) above [`MAX_CGR_ROUTE_SEARCH_WORK`] is rejected
//!   via `LeibnizError::validation` naming the fields — an effective
//!   hang (e.g. a fluttering closure gate scheduling one contact per
//!   open sample, or long relay chains) is never silently accepted;
//! - the destination set is THE ONE routable-destination rule
//!   (`routing::routable_destinations`, shared with max-flow): the
//!   demand destinations UNION every registered node's non-self buffer
//!   key with a non-zero initial fill (initial-fill bits are routable
//!   too), ascending `NodeId`.
//!
//! FROZEN N3 conventions restated: INTEGER BITS (`bits_per_step` in
//! `comms/network/channel.rs` is the single rounding point — consumed
//! pre-lowered here); ONE-HOP-PER-STEP (the `+ 1` step transmission in
//! the arrival rule matches the march and the max-flow arcs); errors
//! via `LeibnizError::validation` naming the field, never silent
//! clamps; fully deterministic (`BTreeMap` everywhere, no RNG, no
//! `HashMap`) — bit-identical replay is a REQUIRED test invariant.

use std::collections::BTreeMap;

use crate::{
    comms::network::{
        graph::Contact,
        node::NodeId,
        routing::{
            BufferSnapshot, EdgeAssignment, RoutingPolicy, RoutingProblem, before_prepare_error,
            routable_destinations, step_out_of_range_error, validate_problem_shape,
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Actor prefix of every CGR validation error (the shared shape /
/// lifecycle helpers splice it in front of their canonical messages).
const ACTOR: &str = "contact-graph-routing";

/// Guard on the CGR route-search work: the march recomputes the route
/// table every step, one recomputation costs up to
/// `node_count * contacts^2` label scans, and each scan compares (and
/// each relaxation clones) edge/contact sequences of up to the chain
/// length — bounded by `min(contacts, sample_count)` — so a problem
/// whose `sample_count * node_count * contacts^2 * chain_bound`
/// product exceeds this is rejected loudly at `prepare`
/// (`LeibnizError::validation` naming `sample_count`/contacts/nodes) —
/// never silently degraded into an effective hang (the sibling
/// max-flow policy's `MAX_TIME_EXPANDED_ARCS` precedent). Long relay
/// chains trip the guard through the chain factor even when the raw
/// contact count alone would not.
///
/// N3 const (owner: P5-routing-cgr).
pub const MAX_CGR_ROUTE_SEARCH_WORK: u128 = 1_000_000_000;

/// One row of the CGR route table exposed for tests: the best
/// (earliest-arrival) route from `node` to `destination` as its
/// contact-edge sequence plus the predicted arrival sample.
///
/// SCAFFOLD-FROZEN N3 shape (owner: P5-routing-cgr).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CgrRouteSummary {
    /// Route origin node.
    pub node: NodeId,
    /// Route destination node.
    pub destination: NodeId,
    /// Edge indices of the route's contacts, in traversal order.
    pub contact_edges: Vec<usize>,
    /// Earliest arrival sample the route search predicts.
    pub earliest_arrival_sample: usize,
}

/// One computed route of the CGR table: the traversal-ordered contact
/// indices (into the policy's ingested contact plan) plus the
/// predicted earliest arrival sample. `step_assignments` forwards over
/// the FIRST contact only — the tail is the prediction that justifies
/// the choice, re-planned hop by hop as the bits progress.
#[derive(Debug, Clone, PartialEq, Eq)]
struct CgrRoute {
    /// Indices into the ingested contact plan, in traversal order.
    contact_indices: Vec<usize>,
    /// Predicted earliest arrival sample at the destination.
    earliest_arrival_sample: usize,
}

/// Dijkstra label of one contact vertex during the route search:
/// earliest arrival at the contact's receiving node plus the FROZEN
/// tie-break components.
#[derive(Debug, Clone, PartialEq, Eq)]
struct SearchLabel {
    /// Arrival sample at the contact's receiving node
    /// (`departure + 1` — the one-hop-per-step transmission).
    arrival_sample: usize,
    /// Hops taken so far (first tie-break: fewest hops).
    hop_count: usize,
    /// Edge indices in traversal order (second tie-break:
    /// lexicographic edge sequence).
    edge_sequence: Vec<usize>,
    /// Contact indices in traversal order (final tie-break, unique per
    /// vertex — makes the label order TOTAL; also the route payload).
    contact_sequence: Vec<usize>,
}

impl SearchLabel {
    /// The FROZEN total comparison key: `(earliest arrival, fewest
    /// hops, lexicographic edge sequence, contact sequence)`.
    fn key(&self) -> (usize, usize, &[usize], &[usize]) {
        (
            self.arrival_sample,
            self.hop_count,
            &self.edge_sequence,
            &self.contact_sequence,
        )
    }
}

/// A contact is usable by the route search at sample `now` iff
/// residual volume remains AND its window has not fully passed
/// (`end_sample >= now`) — a fully future window stays usable: bits
/// wait for it (the store-and-forward rule).
fn contact_usable(contact: &Contact, residual_bits: u64, now: usize) -> bool {
    residual_bits > 0 && contact.end_sample >= now
}

/// The index of the ingested contact scheduled over `edge_index` and
/// covering `step` (`None` when the sample lies outside every run).
/// Contacts on one edge are disjoint maximal runs by construction
/// (`graph::contact_plan`), so at most one matches — the first match
/// is THE match.
fn contact_covering(contacts: &[Contact], edge_index: usize, step: usize) -> Option<usize> {
    contacts.iter().position(|contact| {
        contact.edge_index == edge_index
            && contact.start_sample <= step
            && step <= contact.end_sample
    })
}

/// The FROZEN CGR route search from one source node at sample `now`:
/// label-setting Dijkstra over the contact graph (vertices = usable
/// contacts, ONE label each) computing, per destination node index,
/// an earliest-arrival route (`None` = unroutable — the caller leaves
/// those bits waiting visibly, never errors).
///
/// Arrival rule (FROZEN): transmission over a contact departs at
/// `max(contact.start_sample, arrival at the contact's transmitting
/// node)` — never before the window opens, never before the bits are
/// there — and takes ONE step (the march's one-hop-per-step rule), so
/// arrival = departure + 1; a departure past `end_sample` is
/// infeasible. Extension strictly increases the arrival, so settling
/// labels in ascending key order is exact Dijkstra FOR THE ARRIVAL
/// METRIC; ties across vertices are impossible (the contact sequence
/// is unique per vertex), so the linear min-selection is fully
/// deterministic.
///
/// HONEST tie-break scope (the module-header note): the hops /
/// edge-sequence key components only order the labels that SURVIVE
/// the one-label-per-contact replacement — they are a deterministic
/// selection rule among equal-arrival candidates the search still
/// holds, NOT a global fewest-hops guarantee (window waiting can
/// equalize arrivals downstream of a discarded fewer-hop prefix). A
/// Pareto label set would recover the global guarantee and is
/// deliberately NOT implemented in v1.
///
/// Inputs are validated by `prepare` (edge indices in range, endpoint
/// indices < `node_count`); this private search indexes directly.
fn search_routes_from(
    source_index: usize,
    now: usize,
    contacts: &[Contact],
    residual_bits: &[u64],
    edge_endpoints: &[(usize, usize)],
    node_count: usize,
) -> Vec<Option<CgrRoute>> {
    // Adjacency: usable contact indices grouped by transmitting node
    // (ascending contact index within each group — deterministic).
    let mut contacts_by_from: Vec<Vec<usize>> = vec![Vec::new(); node_count];
    for (contact_index, contact) in contacts.iter().enumerate() {
        if contact_usable(contact, residual_bits[contact_index], now) {
            let (from_index, _) = edge_endpoints[contact.edge_index];
            contacts_by_from[from_index].push(contact_index);
        }
    }

    let mut labels: Vec<Option<SearchLabel>> = vec![None; contacts.len()];
    let mut settled = vec![false; contacts.len()];

    // Seed: contacts transmitting from the source. Departure waits for
    // the window to open (`max` with `now`) and cannot miss it — the
    // usable filter guarantees `end_sample >= now`, so
    // `max(start_sample, now) <= end_sample` always holds here.
    for &contact_index in &contacts_by_from[source_index] {
        let contact = &contacts[contact_index];
        let departure = contact.start_sample.max(now);
        labels[contact_index] = Some(SearchLabel {
            arrival_sample: departure + 1,
            hop_count: 1,
            edge_sequence: vec![contact.edge_index],
            contact_sequence: vec![contact_index],
        });
    }

    // Dijkstra main loop: settle the unsettled contact with the
    // smallest key, relax the usable contacts departing its receiving
    // node. The graphs are small (contacts <= runs over
    // MAX_NETWORK_EDGES edges), so a linear min-selection keeps the
    // code simple and obviously deterministic.
    loop {
        let mut best: Option<(usize, &SearchLabel)> = None;
        for (contact_index, entry) in labels.iter().enumerate() {
            if settled[contact_index] {
                continue;
            }
            let Some(label) = entry else { continue };
            if best.is_none_or(|(_, best_label)| label.key() < best_label.key()) {
                best = Some((contact_index, label));
            }
        }
        let Some((settle_index, _)) = best else { break };
        let base = labels[settle_index]
            .clone()
            .expect("the selected label exists by construction");
        settled[settle_index] = true;

        let (_, relay_node) = edge_endpoints[contacts[settle_index].edge_index];
        for &next_index in &contacts_by_from[relay_node] {
            if settled[next_index] {
                continue;
            }
            let next_contact = &contacts[next_index];
            // FROZEN arrival rule: depart when both the window and the
            // bits are there; a departure past the window is
            // infeasible.
            let departure = next_contact.start_sample.max(base.arrival_sample);
            if departure > next_contact.end_sample {
                continue;
            }
            let mut edge_sequence = base.edge_sequence.clone();
            edge_sequence.push(next_contact.edge_index);
            let mut contact_sequence = base.contact_sequence.clone();
            contact_sequence.push(next_index);
            let candidate = SearchLabel {
                arrival_sample: departure + 1,
                hop_count: base.hop_count + 1,
                edge_sequence,
                contact_sequence,
            };
            if labels[next_index]
                .as_ref()
                .is_none_or(|current| candidate.key() < current.key())
            {
                labels[next_index] = Some(candidate);
            }
        }
    }

    // Per destination node: the best label among the contacts arriving
    // there (routes back to the source itself are never needed).
    let mut best_by_node: Vec<Option<&SearchLabel>> = vec![None; node_count];
    for (contact_index, entry) in labels.iter().enumerate() {
        let Some(label) = entry else { continue };
        let (_, to_node) = edge_endpoints[contacts[contact_index].edge_index];
        if best_by_node[to_node].is_none_or(|current| label.key() < current.key()) {
            best_by_node[to_node] = Some(label);
        }
    }
    best_by_node
        .into_iter()
        .enumerate()
        .map(|(node_index, label)| {
            if node_index == source_index {
                return None;
            }
            label.map(|label| CgrRoute {
                contact_indices: label.contact_sequence.clone(),
                earliest_arrival_sample: label.arrival_sample,
            })
        })
        .collect()
}

/// Contact Graph Routing policy over the scheduled contact plan (the
/// FROZEN route search and volume bookkeeping in the module header).
///
/// SCAFFOLD-FROZEN N3 shape (owner: P5-routing-cgr — the private
/// route-table/residual-volume fields below are the owner's; the route
/// search and the volume bookkeeping live in small separately
/// unit-tested functions).
#[derive(Debug, Default)]
pub struct ContactGraphRoutingPolicy {
    /// The ingested contact plan (`problem.contacts`, copied at
    /// `prepare` — the route table's schedule).
    contacts: Vec<Contact>,
    /// Residual volume per contact (parallel to `contacts`), seeded
    /// from `volume_bits` and decremented by `observe_step` with the
    /// ACTUAL clamped transfers.
    residual_bits: Vec<u64>,
    /// `(from_index, to_index)` per topology edge.
    edge_endpoints: Vec<(usize, usize)>,
    /// Node ids by topology index (route-summary rendering).
    node_ids: Vec<NodeId>,
    /// Routable destinations as `(id, node index)`, ascending id: the
    /// demand destinations UNION every registered-node buffer key
    /// (initial-fill bits are routable too).
    destinations: Vec<(NodeId, usize)>,
    /// The current route table: best route per routable
    /// `(node index, destination)` (`BTreeMap` — deterministic
    /// ascending iteration; unroutable pairs are simply absent).
    routes: BTreeMap<(usize, NodeId), CgrRoute>,
    /// Shared sim-grid sample count (step bound re-guard).
    sample_count: usize,
    /// `prepare` completed (guards `step_assignments`).
    prepared: bool,
}

impl ContactGraphRoutingPolicy {
    /// Build a CGR policy (the route table is computed by
    /// [`RoutingPolicy::prepare`]).
    pub fn new() -> Self {
        Self::default()
    }

    /// The current route table (one row per routable
    /// `(node, destination)` pair, deterministic ascending
    /// `(node index, destination)` order) — exposed for tests. Empty
    /// before `prepare`.
    ///
    /// SCAFFOLD-FROZEN N3 signature (owner: P5-routing-cgr).
    pub fn route_summary(&self) -> Vec<CgrRouteSummary> {
        self.routes
            .iter()
            .map(|((node_index, destination), route)| CgrRouteSummary {
                node: self.node_ids[*node_index].clone(),
                destination: destination.clone(),
                contact_edges: route
                    .contact_indices
                    .iter()
                    .map(|&contact_index| self.contacts[contact_index].edge_index)
                    .collect(),
                earliest_arrival_sample: route.earliest_arrival_sample,
            })
            .collect()
    }

    /// Rebuild the WHOLE route table over the remaining contacts as
    /// seen from sample `now` — the earliest-arrival metric depends on
    /// `now`, so the march recomputes at every step (never a stale
    /// route).
    fn recompute_routes(&mut self, now: usize) {
        self.routes.clear();
        if !self.destinations.is_empty() {
            for source_index in 0..self.node_ids.len() {
                let per_node = search_routes_from(
                    source_index,
                    now,
                    &self.contacts,
                    &self.residual_bits,
                    &self.edge_endpoints,
                    self.node_ids.len(),
                );
                for (destination, dest_index) in &self.destinations {
                    if *dest_index == source_index {
                        continue;
                    }
                    if let Some(route) = per_node[*dest_index].clone() {
                        self.routes
                            .insert((source_index, destination.clone()), route);
                    }
                }
            }
        }
    }
}

impl RoutingPolicy for ContactGraphRoutingPolicy {
    /// SCAFFOLD-FROZEN policy name (march errors and cross-package
    /// tests reference it).
    fn name(&self) -> &'static str {
        "contact-graph-routing"
    }

    /// Ingest the scheduled contact plan and compute the initial route
    /// table at sample 0 (the FROZEN route search in the module
    /// header). Re-entrant: a reused policy re-ingests from scratch.
    ///
    /// # Errors
    ///
    /// Defensive input re-validation (`LeibnizError::validation`
    /// naming the field — the P1 constructors validate first, this
    /// seam never trusts silently): the shared
    /// `routing::validate_problem_shape` rules (capacity grid shape,
    /// edge/demand endpoint registration), a contact with an
    /// out-of-range `edge_index`, an inverted run, an `end_sample`
    /// past the grid, or one OVERLAPPING another contact of the same
    /// edge (the disjoint contact_plan-run invariant the
    /// residual-volume bookkeeping depends on), the full FROZEN demand
    /// matrix (`NetworkTopology::validate_demands` — the P1 home), and
    /// a route-search work product above
    /// [`MAX_CGR_ROUTE_SEARCH_WORK`] (never silently degraded into an
    /// effective hang).
    fn prepare(&mut self, problem: &RoutingProblem<'_>) -> LeibnizResult<()> {
        // Re-entrancy: drop every trace of a previous problem first.
        *self = Self::default();

        let topology = problem.topology;
        // The shared shape re-checks (capacity grid shape, edge/demand
        // endpoint registration) plus the resolved endpoint indices —
        // the ONE shape/resolution home
        // (`routing::validate_problem_shape`).
        let shape = validate_problem_shape(problem, ACTOR)?;
        self.edge_endpoints = shape.edge_endpoints;
        for (contact_index, contact) in problem.contacts.iter().enumerate() {
            if contact.edge_index >= topology.edges.len() {
                return Err(LeibnizError::validation(format!(
                    "contact-graph-routing contacts[{contact_index}].edge_index {} is \
                     out of range for {} topology edges",
                    contact.edge_index,
                    topology.edges.len()
                )));
            }
            if contact.start_sample > contact.end_sample {
                return Err(LeibnizError::validation(format!(
                    "contact-graph-routing contacts[{contact_index}].start_sample {} \
                     must be <= end_sample {}",
                    contact.start_sample, contact.end_sample
                )));
            }
            if contact.end_sample >= topology.sample_count {
                return Err(LeibnizError::validation(format!(
                    "contact-graph-routing contacts[{contact_index}].end_sample {} must \
                     be < the topology sample_count {}",
                    contact.end_sample, topology.sample_count
                )));
            }
        }
        // The FROZEN structural work guard: the march recomputes the
        // route table every step; one recomputation costs up to
        // node_count * contacts^2 label SCANS, and each scan compares
        // (and each relaxation clones) edge/contact sequences of up to
        // the chain length — bounded by BOTH the contact count (one
        // label per contact, no repeats on a chain) and the sample
        // count (arrival strictly increases per hop). Reject an
        // effective hang loudly BEFORE any search runs (u128: the
        // product cannot overflow for any representable input).
        let chain_bound = problem.contacts.len().min(topology.sample_count).max(1) as u128;
        let search_work = (topology.sample_count as u128)
            * (topology.nodes.len() as u128)
            * (problem.contacts.len() as u128)
            * (problem.contacts.len() as u128)
            * chain_bound;
        if search_work > MAX_CGR_ROUTE_SEARCH_WORK {
            return Err(LeibnizError::validation(format!(
                "contact-graph-routing route-search work {search_work} (sample_count \
                 {} x {} nodes x {} contacts^2 x chain bound {chain_bound}) exceeds \
                 MAX_CGR_ROUTE_SEARCH_WORK ({MAX_CGR_ROUTE_SEARCH_WORK}) — reduce \
                 sample_count (a coarser sim_step_s), the contact count, or the node \
                 count; never silently degraded",
                topology.sample_count,
                topology.nodes.len(),
                problem.contacts.len()
            )));
        }
        // FROZEN disjointness re-guard (after the size guard — the
        // O(contacts log contacts) sweep below is safe on any guarded
        // input): the contacts of ONE edge must be disjoint runs (the
        // `graph::contact_plan` construction). The volume bookkeeping
        // (`contact_covering` in `observe_step`) debits THE unique
        // contact covering a transfer's `(edge, step)` — under
        // overlapping same-edge contacts only the lowest-index one
        // would ever be debited, leaving PHANTOM residual volume on
        // the shadowed contact for the route search to spend twice.
        // Rejected loudly, never book-kept wrong.
        let mut runs_by_edge: BTreeMap<usize, Vec<(usize, usize, usize)>> = BTreeMap::new();
        for (contact_index, contact) in problem.contacts.iter().enumerate() {
            runs_by_edge.entry(contact.edge_index).or_default().push((
                contact.start_sample,
                contact.end_sample,
                contact_index,
            ));
        }
        for (edge_index, mut runs) in runs_by_edge {
            runs.sort_unstable();
            for pair in runs.windows(2) {
                let (start_a, end_a, index_a) = pair[0];
                let (start_b, end_b, index_b) = pair[1];
                if start_b <= end_a {
                    return Err(LeibnizError::validation(format!(
                        "contact-graph-routing contacts[{index_b}] (samples \
                         {start_b}..={end_b}) overlaps contacts[{index_a}] (samples \
                         {start_a}..={end_a}) on edge {edge_index} — contacts on one \
                         edge must be disjoint runs (the graph::contact_plan \
                         construction), or the residual-volume bookkeeping would \
                         double-count the shadowed contact"
                    )));
                }
            }
        }

        // The full FROZEN demand matrix is the P1 home
        // `NetworkTopology::validate_demands` (origin buffers the
        // destination, the destination self-stores) — re-run here,
        // never re-rolled, so route tables are never computed against
        // demands the march cannot execute.
        topology
            .validate_demands(problem.demands)
            .map_err(|err| LeibnizError::validation(format!("contact-graph-routing: {err}")))?;

        self.contacts = problem.contacts.to_vec();
        self.residual_bits = problem
            .contacts
            .iter()
            .map(|contact| contact.volume_bits)
            .collect();
        self.node_ids = topology.nodes.iter().map(|node| node.id.clone()).collect();
        self.sample_count = topology.sample_count;

        // Routable destinations: THE ONE rule
        // (`routing::routable_destinations`, shared with max-flow) —
        // the demand destinations UNION every registered node's
        // non-self buffer key carrying a NON-ZERO initial fill
        // (initial-fill bits are routable too; a zero fill without a
        // demand or a fill keyed by an unregistered id is provably
        // undeliverable/inert — pruned here, its bits wait visibly,
        // never an error).
        self.destinations = routable_destinations(problem)?
            .into_iter()
            .map(|(destination, dest_index)| (destination.clone(), dest_index))
            .collect();

        // The march starts at sample 0: the initial table is the
        // prepare-time route search over the full contact plan.
        self.recompute_routes(0);
        self.prepared = true;
        Ok(())
    }

    /// The FROZEN per-step rule: for each `(node, dest)` ascending
    /// `(node index, NodeId)` with forwardable bits, if the best
    /// route's FIRST contact is active at this step, assign
    /// `min(forwardable, contact residual volume, remaining step
    /// capacity)` over that contact's edge. Residual volume and step
    /// capacity are additionally tracked WITHIN the step (multiple
    /// destinations may share one contact), so the returned
    /// assignments are already feasible — the march's live clamp is a
    /// no-op on them. Unroutable pairs get no assignments: bits wait
    /// visibly.
    fn step_assignments(
        &mut self,
        step: usize,
        snapshot: &BufferSnapshot,
        problem: &RoutingProblem<'_>,
    ) -> LeibnizResult<Vec<EdgeAssignment>> {
        if !self.prepared {
            return Err(before_prepare_error(ACTOR));
        }
        if step >= self.sample_count {
            return Err(step_out_of_range_error(ACTOR, step, self.sample_count));
        }
        // FROZEN per-step recomputation: the earliest-arrival metric
        // is a function of `now`, so a table computed at an earlier
        // step can silently prefer a route that a fresh search from
        // THIS step would not (e.g. an aging always-open relay chain
        // versus a direct window that has since opened) — rebuild over
        // the remaining contacts every step: never a stale route.
        self.recompute_routes(step);

        // Intra-step feasibility trackers: volume reserved per contact
        // and capacity used per edge by the assignments built so far.
        let mut reserved_by_contact: BTreeMap<usize, u64> = BTreeMap::new();
        let mut used_by_edge: BTreeMap<usize, u64> = BTreeMap::new();
        let mut assignments = Vec::new();
        for (node_index, destination, forwardable_bits) in snapshot.entries() {
            if forwardable_bits == 0 {
                continue;
            }
            // Unroutable (or destination-resident) pairs are absent
            // from the table: no assignment — bits wait visibly.
            let Some(route) = self.routes.get(&(node_index, destination.clone())) else {
                continue;
            };
            let Some(&contact_index) = route.contact_indices.first() else {
                continue;
            };
            let contact = self.contacts[contact_index];
            // The FROZEN activity gate: the first contact must be
            // running at this very step (a future first contact means
            // the bits wait here — store-and-forward).
            if step < contact.start_sample || step > contact.end_sample {
                continue;
            }
            let reserved = reserved_by_contact
                .get(&contact_index)
                .copied()
                .unwrap_or(0);
            let residual = self.residual_bits[contact_index].saturating_sub(reserved);
            let used = used_by_edge.get(&contact.edge_index).copied().unwrap_or(0);
            let capacity = problem
                .capacities
                .bits
                .get(contact.edge_index)
                .and_then(|row| row.get(step))
                .copied()
                .ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "contact-graph-routing step {step}: capacities.bits[{}][{step}] \
                         is missing — the per-step problem view must match the prepared \
                         topology",
                        contact.edge_index
                    ))
                })?;
            let bits = forwardable_bits
                .min(residual)
                .min(capacity.saturating_sub(used));
            if bits == 0 {
                continue;
            }
            *reserved_by_contact.entry(contact_index).or_insert(0) += bits;
            *used_by_edge.entry(contact.edge_index).or_insert(0) += bits;
            assignments.push(EdgeAssignment {
                edge_index: contact.edge_index,
                destination: destination.clone(),
                bits,
            });
        }
        Ok(assignments)
    }

    /// The FROZEN volume bookkeeping: decrement contact residuals by
    /// the ACTUAL clamped transfers (the next step's recomputation
    /// drops exhausted contacts from the search).
    ///
    /// A transfer maps to the one scheduled contact covering its
    /// `(edge, step)` — contacts are disjoint maximal runs per edge. A
    /// transfer outside every run cannot occur through the march (the
    /// capacity there is zero by construction), so an unmatched entry
    /// is simply not book-kept.
    fn observe_step(&mut self, step: usize, executed: &[EdgeAssignment]) {
        for assignment in executed {
            if assignment.bits == 0 {
                continue;
            }
            let Some(contact_index) = contact_covering(&self.contacts, assignment.edge_index, step)
            else {
                continue;
            };
            let residual = &mut self.residual_bits[contact_index];
            *residual = residual.saturating_sub(assignment.bits);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::comms::{
        link::budget::LinkDirection,
        network::{
            channel::DirectedChannel,
            graph::{EdgeCapacityGrid, NetworkNodeSpec, NetworkTopology, TrafficDemand},
            node::{BufferCapacity, BufferSpec, NodeKind},
        },
        simulation::profile::DataGenerationProfile,
    };

    fn node(name: &str) -> NodeId {
        NodeId::new(name).expect("test node id is non-empty")
    }

    /// Hand-built node spec. CGR reads node ids and buffer KEYS (the
    /// destination set) — capacities/fills drive the march, not the
    /// route search — so a generous finite buffer keeps the fixtures
    /// topology-shaped without mattering here.
    fn node_spec(name: &str, kind: NodeKind, buffer_dests: &[&str]) -> NetworkNodeSpec {
        NetworkNodeSpec {
            id: node(name),
            kind,
            buffers: buffer_dests
                .iter()
                .map(|dest| {
                    (
                        node(dest),
                        BufferSpec {
                            capacity: BufferCapacity::FiniteBits(1_000_000),
                            initial_fill_bits: 0,
                        },
                    )
                })
                .collect(),
        }
    }

    /// Hand-built directed edge. The rate/closed series are inert to
    /// CGR (it consumes ONLY the pre-lowered capacity grid and contact
    /// plan), but stay shape-consistent with the fixture grid.
    fn edge(
        from: &str,
        to: &str,
        direction: LinkDirection,
        sample_count: usize,
    ) -> DirectedChannel {
        DirectedChannel {
            from: node(from),
            to: node(to),
            direction,
            rate_bps: vec![100.0; sample_count],
            closed: vec![true; sample_count],
        }
    }

    fn contact(
        edge_index: usize,
        start_sample: usize,
        end_sample: usize,
        volume_bits: u64,
    ) -> Contact {
        Contact {
            edge_index,
            start_sample,
            end_sample,
            volume_bits,
        }
    }

    fn demand(origin: &str, destination: &str) -> TrafficDemand {
        TrafficDemand {
            origin: node(origin),
            destination: node(destination),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 100.0 },
        }
    }

    /// Capacity grid where each `(edge, start, end, per_step_bits)`
    /// run contributes `per_step_bits` on its samples (0 elsewhere) —
    /// the hand-built mirror of `lower_capacities` for CGR-only tests.
    fn grid(
        edge_count: usize,
        sample_count: usize,
        runs: &[(usize, usize, usize, u64)],
    ) -> EdgeCapacityGrid {
        let mut bits = vec![vec![0_u64; sample_count]; edge_count];
        for &(edge_index, start, end, per_step) in runs {
            for slot in &mut bits[edge_index][start..=end] {
                *slot = per_step;
            }
        }
        EdgeCapacityGrid { bits }
    }

    /// The 3-node line: a (sc) -e0-> b (sc) -e1-> g (gs), everyone
    /// buffering for destination g.
    fn line_topology(sample_count: usize) -> NetworkTopology {
        NetworkTopology {
            nodes: vec![
                node_spec("a", NodeKind::Spacecraft, &["g"]),
                node_spec("b", NodeKind::Spacecraft, &["g"]),
                node_spec("g", NodeKind::GroundStation, &["g"]),
            ],
            edges: vec![
                edge("a", "b", LinkDirection::Crosslink, sample_count),
                edge("b", "g", LinkDirection::Downlink, sample_count),
            ],
            sample_count,
        }
    }

    fn snapshot(entries: &[(usize, &str, u64)]) -> BufferSnapshot {
        BufferSnapshot::new(
            entries
                .iter()
                .map(|&(node_index, dest, bits)| ((node_index, node(dest)), bits))
                .collect(),
        )
    }

    fn assignment(edge_index: usize, destination: &str, bits: u64) -> EdgeAssignment {
        EdgeAssignment {
            edge_index,
            destination: node(destination),
            bits,
        }
    }

    fn expect_validation_error<T: std::fmt::Debug>(result: LeibnizResult<T>, needles: &[&str]) {
        let err = result.expect_err("input should be rejected").to_string();
        for needle in needles {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    // -----------------------------------------------------------------
    // search_routes_from — the FROZEN route search
    // -----------------------------------------------------------------

    /// Line contact plan: the route sequences the scheduled contacts in
    /// traversal order and predicts arrival = departure + 1 per hop.
    #[test]
    fn route_search_sequences_line_contacts_and_predicts_arrival() {
        let contacts = [contact(0, 0, 6, 700), contact(1, 0, 6, 700)];
        let residual = [700, 700];
        let endpoints = [(0, 1), (1, 2)];

        let from_a = search_routes_from(0, 0, &contacts, &residual, &endpoints, 3);
        assert_eq!(from_a[0], None, "no route back to the source itself");
        assert_eq!(
            from_a[1],
            Some(CgrRoute {
                contact_indices: vec![0],
                earliest_arrival_sample: 1
            })
        );
        assert_eq!(
            from_a[2],
            Some(CgrRoute {
                contact_indices: vec![0, 1],
                earliest_arrival_sample: 2
            })
        );

        let from_b = search_routes_from(1, 0, &contacts, &residual, &endpoints, 3);
        assert_eq!(from_b[0], None, "no edge points back toward a");
        assert_eq!(
            from_b[2],
            Some(CgrRoute {
                contact_indices: vec![1],
                earliest_arrival_sample: 1
            })
        );
    }

    /// Disjoint sequential contacts: the arrival rule waits for the
    /// downstream window (`max(start, arrival) + 1`) — store-and-forward
    /// is predicted, not an error.
    #[test]
    fn route_search_waits_for_future_contacts() {
        let contacts = [contact(0, 0, 1, 200), contact(1, 4, 5, 200)];
        let residual = [200, 200];
        let endpoints = [(0, 1), (1, 2)];

        // From a at 0: hop to b arrives at 1, then wait for the
        // downlink window opening at 4 — arrival max(4, 1) + 1 = 5.
        let from_a = search_routes_from(0, 0, &contacts, &residual, &endpoints, 3);
        assert_eq!(
            from_a[2],
            Some(CgrRoute {
                contact_indices: vec![0, 1],
                earliest_arrival_sample: 5
            })
        );

        // Recomputing mid-window (now = 1) still fits the first
        // contact: departure max(0, 1) = 1 <= end 1.
        let from_a_late = search_routes_from(0, 1, &contacts, &residual, &endpoints, 3);
        assert_eq!(
            from_a_late[2],
            Some(CgrRoute {
                contact_indices: vec![0, 1],
                earliest_arrival_sample: 5
            })
        );

        // After the first contact fully passes (now = 2), a becomes
        // unroutable — b still reaches g over the future window.
        let expired = search_routes_from(0, 2, &contacts, &residual, &endpoints, 3);
        assert_eq!(expired[2], None, "expired first hop: unroutable");
        let from_b = search_routes_from(1, 2, &contacts, &residual, &endpoints, 3);
        assert_eq!(
            from_b[2],
            Some(CgrRoute {
                contact_indices: vec![1],
                earliest_arrival_sample: 5
            })
        );
    }

    /// Earliest arrival dominates hop count: a two-hop path arriving at
    /// 2 beats a direct contact whose window opens late.
    #[test]
    fn route_search_prefers_earliest_arrival_over_fewer_hops() {
        // e0: a->b, e1: b->g, e2: a->g (direct but late).
        let contacts = [
            contact(0, 0, 6, 700),
            contact(1, 0, 6, 700),
            contact(2, 5, 6, 200),
        ];
        let residual = [700, 700, 200];
        let endpoints = [(0, 1), (1, 2), (0, 2)];

        let from_a = search_routes_from(0, 0, &contacts, &residual, &endpoints, 3);
        assert_eq!(
            from_a[2],
            Some(CgrRoute {
                contact_indices: vec![0, 1],
                earliest_arrival_sample: 2
            })
        );
    }

    /// On an arrival tie the fewest hops win: a direct contact opening
    /// at 1 arrives at 2, exactly when the two-hop path would — the
    /// direct route is chosen.
    #[test]
    fn route_search_breaks_arrival_ties_by_fewest_hops() {
        let contacts = [
            contact(0, 0, 6, 700),
            contact(1, 0, 6, 700),
            contact(2, 1, 6, 600),
        ];
        let residual = [700, 700, 600];
        let endpoints = [(0, 1), (1, 2), (0, 2)];

        let from_a = search_routes_from(0, 0, &contacts, &residual, &endpoints, 3);
        assert_eq!(
            from_a[2],
            Some(CgrRoute {
                contact_indices: vec![2],
                earliest_arrival_sample: 2
            })
        );
    }

    /// On a full (arrival, hops) tie the lexicographically smallest
    /// edge_index sequence wins: two parallel edges with identical
    /// windows pick edge 0.
    #[test]
    fn route_search_breaks_full_ties_lexicographically_by_edge_sequence() {
        let contacts = [contact(0, 0, 6, 700), contact(1, 0, 6, 700)];
        let residual = [700, 700];
        let endpoints = [(0, 1), (0, 1)];

        let from_a = search_routes_from(0, 0, &contacts, &residual, &endpoints, 2);
        assert_eq!(
            from_a[1],
            Some(CgrRoute {
                contact_indices: vec![0],
                earliest_arrival_sample: 1
            })
        );
    }

    /// Exhausted (zero-residual) contacts drop out of the search: the
    /// line becomes unroutable from a while b -> g survives.
    #[test]
    fn route_search_excludes_exhausted_contacts() {
        let contacts = [contact(0, 0, 6, 700), contact(1, 0, 6, 700)];
        let residual = [0, 700];
        let endpoints = [(0, 1), (1, 2)];

        let from_a = search_routes_from(0, 0, &contacts, &residual, &endpoints, 3);
        assert_eq!(from_a[1], None, "exhausted first hop: unroutable");
        assert_eq!(from_a[2], None, "exhausted first hop: unroutable");
        let from_b = search_routes_from(1, 0, &contacts, &residual, &endpoints, 3);
        assert_eq!(
            from_b[2],
            Some(CgrRoute {
                contact_indices: vec![1],
                earliest_arrival_sample: 1
            })
        );
    }

    // -----------------------------------------------------------------
    // contact_covering — the bookkeeping helper
    // -----------------------------------------------------------------

    /// `contact_covering` maps `(edge, step)` to the one scheduled run
    /// covering it — endpoints inclusive, `None` between runs and on
    /// foreign edges.
    #[test]
    fn contact_covering_finds_the_unique_run() {
        let contacts = [
            contact(0, 0, 1, 200),
            contact(0, 4, 5, 200),
            contact(1, 2, 3, 200),
        ];
        assert_eq!(contact_covering(&contacts, 0, 0), Some(0));
        assert_eq!(contact_covering(&contacts, 0, 1), Some(0));
        assert_eq!(contact_covering(&contacts, 0, 2), None, "between runs");
        assert_eq!(contact_covering(&contacts, 0, 4), Some(1));
        assert_eq!(contact_covering(&contacts, 1, 2), Some(2));
        assert_eq!(contact_covering(&contacts, 1, 0), None);
        assert_eq!(contact_covering(&contacts, 2, 0), None, "foreign edge");
    }

    // -----------------------------------------------------------------
    // Policy behavior — prepare / step_assignments / observe_step
    // -----------------------------------------------------------------

    /// Line topology, everything open: a's bits go over e0, b's bits
    /// over e1, in ascending (node index, destination) order; the
    /// destination's own store gets no assignment.
    #[test]
    fn step_assignments_forward_along_the_route_table() {
        let topology = line_topology(8);
        let capacities = grid(2, 8, &[(0, 0, 6, 100), (1, 0, 6, 100)]);
        let contacts = [contact(0, 0, 6, 700), contact(1, 0, 6, 700)];
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");
        assert_eq!(policy.name(), "contact-graph-routing");

        assert_eq!(
            policy.route_summary(),
            vec![
                CgrRouteSummary {
                    node: node("a"),
                    destination: node("g"),
                    contact_edges: vec![0, 1],
                    earliest_arrival_sample: 2,
                },
                CgrRouteSummary {
                    node: node("b"),
                    destination: node("g"),
                    contact_edges: vec![1],
                    earliest_arrival_sample: 1,
                },
            ]
        );

        let step0 = policy
            .step_assignments(
                0,
                &snapshot(&[(0, "g", 100), (1, "g", 40), (2, "g", 500)]),
                &problem,
            )
            .expect("assignments should succeed");
        assert_eq!(
            step0,
            vec![assignment(0, "g", 100), assignment(1, "g", 40)],
            "ascending (node index, destination); the g self-store never forwards"
        );
    }

    /// The per-assignment clamp is `min(forwardable, contact residual,
    /// remaining step capacity)` — each bound pins in turn.
    #[test]
    fn step_assignments_clamp_to_residual_and_capacity() {
        let topology = line_topology(8);
        // e0 carries only 50 bits per step; its single contact only 60
        // in total.
        let capacities = grid(2, 8, &[(0, 0, 0, 50), (1, 0, 6, 100)]);
        let contacts = [contact(0, 0, 0, 60), contact(1, 0, 6, 700)];
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");

        // Capacity (50) is the binding bound of min(100, 60, 50).
        let step0 = policy
            .step_assignments(0, &snapshot(&[(0, "g", 100)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step0, vec![assignment(0, "g", 50)]);

        // Forwardable (30) is the binding bound of min(30, 60, 50).
        let mut fresh = ContactGraphRoutingPolicy::new();
        fresh.prepare(&problem).expect("prepare should succeed");
        let step0 = fresh
            .step_assignments(0, &snapshot(&[(0, "g", 30)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step0, vec![assignment(0, "g", 30)]);
    }

    /// Two destinations sharing one first contact within a step: the
    /// intra-step trackers keep the total within the contact residual
    /// and the edge step capacity — the march's live clamp stays a
    /// no-op on CGR assignments.
    #[test]
    fn step_assignments_share_contact_volume_within_a_step() {
        // b (0) -e0-> c (1) -e1-> g1 (2), -e2-> g2 (3).
        let sample_count = 8;
        let topology = NetworkTopology {
            nodes: vec![
                node_spec("b", NodeKind::Spacecraft, &["g1", "g2"]),
                node_spec("c", NodeKind::Spacecraft, &["g1", "g2"]),
                node_spec("g1", NodeKind::GroundStation, &["g1"]),
                node_spec("g2", NodeKind::GroundStation, &["g2"]),
            ],
            edges: vec![
                edge("b", "c", LinkDirection::Crosslink, sample_count),
                edge("c", "g1", LinkDirection::Downlink, sample_count),
                edge("c", "g2", LinkDirection::Downlink, sample_count),
            ],
            sample_count,
        };
        let capacities = grid(
            3,
            sample_count,
            &[(0, 0, 0, 100), (1, 0, 6, 100), (2, 0, 6, 100)],
        );
        let contacts = [
            contact(0, 0, 0, 100),
            contact(1, 0, 6, 700),
            contact(2, 0, 6, 700),
        ];
        let demands = [demand("b", "g1"), demand("b", "g2")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");

        // Both (b, g1) and (b, g2) route over contact 0 first: the
        // second assignment sees only the 20 bits the first left.
        let step0 = policy
            .step_assignments(0, &snapshot(&[(0, "g1", 80), (0, "g2", 80)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(
            step0,
            vec![assignment(0, "g1", 80), assignment(0, "g2", 20)]
        );
    }

    /// Volume exhaustion falls over: observing a transfer that drains
    /// contact 0 marks the table stale, and the next step re-routes
    /// over the surviving parallel contact.
    #[test]
    fn observe_step_exhaustion_falls_over_to_the_next_contact() {
        // a (0) with two parallel downlinks to g (1): e0 short and
        // small, e1 long and roomy.
        let sample_count = 8;
        let topology = NetworkTopology {
            nodes: vec![
                node_spec("a", NodeKind::Spacecraft, &["g"]),
                node_spec("g", NodeKind::GroundStation, &["g"]),
            ],
            edges: vec![
                edge("a", "g", LinkDirection::Downlink, sample_count),
                edge("a", "g", LinkDirection::Downlink, sample_count),
            ],
            sample_count,
        };
        let capacities = grid(2, sample_count, &[(0, 0, 0, 60), (1, 0, 6, 100)]);
        let contacts = [contact(0, 0, 0, 60), contact(1, 0, 6, 700)];
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");

        // The full (arrival, hops) tie breaks lexicographically to
        // edge 0.
        assert_eq!(
            policy.route_summary(),
            vec![CgrRouteSummary {
                node: node("a"),
                destination: node("g"),
                contact_edges: vec![0],
                earliest_arrival_sample: 1,
            }]
        );

        let step0 = policy
            .step_assignments(0, &snapshot(&[(0, "g", 100)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step0, vec![assignment(0, "g", 60)]);
        policy.observe_step(0, &step0);

        // Contact 0 exhausted: step 1 re-routes over edge 1 and moves
        // the remainder.
        let step1 = policy
            .step_assignments(1, &snapshot(&[(0, "g", 40)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step1, vec![assignment(1, "g", 40)]);
        assert_eq!(
            policy.route_summary(),
            vec![CgrRouteSummary {
                node: node("a"),
                destination: node("g"),
                contact_edges: vec![1],
                earliest_arrival_sample: 2,
            }]
        );
    }

    /// Expiry: once a contact's end_sample passes, the per-step
    /// recomputation drops it from the table — a future first contact
    /// means the bits wait (empty assignments), then move when its
    /// window opens.
    #[test]
    fn expiry_recomputes_and_bits_wait_for_the_next_window() {
        let topology = line_topology(8);
        let capacities = grid(2, 8, &[(0, 0, 1, 100), (1, 4, 5, 100)]);
        let contacts = [contact(0, 0, 1, 200), contact(1, 4, 5, 200)];
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");

        // b's bits wait while the downlink window is still closed
        // (steps 2 and 3: contact 1 not yet active).
        for step in [2, 3] {
            let idle = policy
                .step_assignments(step, &snapshot(&[(1, "g", 100)]), &problem)
                .expect("assignments should succeed");
            assert_eq!(idle, Vec::new(), "bits wait at step {step}");
        }
        // Contact 0 expired at step 2: the recomputed table dropped
        // the now-unroutable (a, g) pair — visible waiting, no route.
        assert_eq!(
            policy.route_summary(),
            vec![CgrRouteSummary {
                node: node("b"),
                destination: node("g"),
                contact_edges: vec![1],
                earliest_arrival_sample: 5,
            }]
        );

        // The window opens at 4: the waiting bits move.
        let step4 = policy
            .step_assignments(4, &snapshot(&[(1, "g", 100)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step4, vec![assignment(1, "g", 100)]);
    }

    /// The route table follows the marching `now`: an always-open
    /// relay chain wins at prepare time (arrival 2), but its arrival
    /// ages with every step while a not-yet-open direct window's does
    /// not — the per-step recomputation switches to the direct contact
    /// (bits wait for it, then ride it) instead of forwarding over the
    /// stale relay route forever.
    #[test]
    fn route_table_follows_the_marching_now_and_switches_to_a_direct_window() {
        let sample_count = 10;
        let topology = NetworkTopology {
            nodes: vec![
                node_spec("a", NodeKind::Spacecraft, &["g"]),
                node_spec("b", NodeKind::Spacecraft, &["g"]),
                node_spec("g", NodeKind::GroundStation, &["g"]),
            ],
            edges: vec![
                edge("a", "b", LinkDirection::Crosslink, sample_count),
                edge("b", "g", LinkDirection::Downlink, sample_count),
                edge("a", "g", LinkDirection::Downlink, sample_count),
            ],
            sample_count,
        };
        let capacities = grid(
            3,
            sample_count,
            &[(0, 0, 8, 100), (1, 0, 8, 100), (2, 4, 8, 100)],
        );
        let contacts = [
            contact(0, 0, 8, 900),
            contact(1, 0, 8, 900),
            contact(2, 4, 8, 500),
        ];
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");

        // Prepare time (now = 0): the relay chain arrives at 2, the
        // direct window not before 5 — the relay route wins.
        let route_for_a = |policy: &ContactGraphRoutingPolicy| {
            policy
                .route_summary()
                .into_iter()
                .find(|row| row.node == node("a"))
                .expect("the (a, g) route should exist")
        };
        assert_eq!(route_for_a(&policy).contact_edges, vec![0, 1]);
        assert_eq!(route_for_a(&policy).earliest_arrival_sample, 2);

        // Step 3: the aged relay arrival (3 + 2 = 5) ties the direct
        // window's (max(4, 3) + 1 = 5) and fewest hops wins — the
        // fresh table picks the direct contact, whose window has not
        // opened yet: the bits WAIT instead of riding the relay.
        let step3 = policy
            .step_assignments(3, &snapshot(&[(0, "g", 100)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step3, Vec::new(), "bits wait for the direct window");
        assert_eq!(route_for_a(&policy).contact_edges, vec![2]);
        assert_eq!(route_for_a(&policy).earliest_arrival_sample, 5);

        // Step 4: the window is open — the waiting bits ride it.
        let step4 = policy
            .step_assignments(4, &snapshot(&[(0, "g", 100)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step4, vec![assignment(2, "g", 100)]);
    }

    /// Buffer keys carrying a NON-ZERO initial fill are routable
    /// destinations even without a demand (the ONE
    /// `routable_destinations` rule): the fill bits still get a route.
    /// A zero-fill buffer key without any demand is provably inert and
    /// is pruned from the table (no bits addressed to it can ever
    /// exist).
    #[test]
    fn buffer_keys_route_without_demands() {
        let mut topology = line_topology(8);
        // a's g-keyed buffer carries a real initial fill: routable.
        topology.nodes[0].buffers.insert(
            node("g"),
            BufferSpec {
                capacity: BufferCapacity::FiniteBits(1_000_000),
                initial_fill_bits: 64,
            },
        );
        let capacities = grid(2, 8, &[(0, 0, 6, 100), (1, 0, 6, 100)]);
        let contacts = [contact(0, 0, 6, 700), contact(1, 0, 6, 700)];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &[],
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");

        let step0 = policy
            .step_assignments(0, &snapshot(&[(0, "g", 64)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step0, vec![assignment(0, "g", 64)]);

        // The zero-fill, demand-free variant prunes the destination:
        // no routes, the (hand-built) snapshot bits wait visibly.
        let inert = line_topology(8);
        let problem = RoutingProblem {
            topology: &inert,
            capacities: &capacities,
            contacts: &contacts,
            demands: &[],
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");
        assert_eq!(
            policy.route_summary(),
            Vec::new(),
            "a destination no bit can ever be addressed to is pruned"
        );
    }

    /// Unroutable pairs get NO assignments — the bits wait visibly and
    /// the route table simply lacks the pair.
    #[test]
    fn unroutable_pairs_wait_visibly() {
        // Only b -> g exists; a has no outgoing contact at all.
        let topology = line_topology(8);
        let capacities = grid(2, 8, &[(1, 0, 6, 100)]);
        let contacts = [contact(1, 0, 6, 700)];
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        policy.prepare(&problem).expect("prepare should succeed");

        assert_eq!(
            policy.route_summary(),
            vec![CgrRouteSummary {
                node: node("b"),
                destination: node("g"),
                contact_edges: vec![1],
                earliest_arrival_sample: 1,
            }],
            "the (a, g) pair is absent — unroutable"
        );
        let step0 = policy
            .step_assignments(0, &snapshot(&[(0, "g", 100)]), &problem)
            .expect("assignments should succeed");
        assert_eq!(step0, Vec::new(), "unroutable bits wait");
    }

    /// Deterministic replay: two policies driven through the identical
    /// prepare / step / observe sequence produce identical assignments
    /// and route tables (`==`).
    #[test]
    fn replay_is_bit_identical() {
        let topology = line_topology(8);
        let capacities = grid(2, 8, &[(0, 0, 1, 100), (1, 0, 6, 100)]);
        let contacts = [contact(0, 0, 1, 150), contact(1, 0, 6, 700)];
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };

        let run = || {
            let mut policy = ContactGraphRoutingPolicy::new();
            policy.prepare(&problem).expect("prepare should succeed");
            let mut trace = Vec::new();
            for step in 0..7 {
                let assignments = policy
                    .step_assignments(step, &snapshot(&[(0, "g", 90), (1, "g", 30)]), &problem)
                    .expect("assignments should succeed");
                policy.observe_step(step, &assignments);
                trace.push(assignments);
            }
            (trace, policy.route_summary())
        };
        assert_eq!(run(), run(), "replay must be bit-identical");
    }

    // -----------------------------------------------------------------
    // Rejections — loud, field-naming, never silent
    // -----------------------------------------------------------------

    /// `step_assignments` before `prepare` rejects loudly.
    #[test]
    fn step_assignments_before_prepare_rejects() {
        let topology = line_topology(8);
        let capacities = grid(2, 8, &[(0, 0, 6, 100), (1, 0, 6, 100)]);
        let contacts = [contact(0, 0, 6, 700)];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &[],
            step_s: 1.0,
        };
        let mut policy = ContactGraphRoutingPolicy::new();
        assert_eq!(policy.route_summary(), Vec::new(), "empty before prepare");
        expect_validation_error(
            policy.step_assignments(0, &snapshot(&[]), &problem),
            &["contact-graph-routing", "before prepare"],
        );
    }

    /// Every defensive `prepare` rejection names the offending field.
    #[test]
    fn prepare_rejections_name_the_field() {
        fn problem<'a>(
            topology: &'a NetworkTopology,
            capacities: &'a EdgeCapacityGrid,
            contacts: &'a [Contact],
            demands: &'a [TrafficDemand],
        ) -> RoutingProblem<'a> {
            RoutingProblem {
                topology,
                capacities,
                contacts,
                demands,
                step_s: 1.0,
            }
        }
        fn expect_prepare_rejects(problem: &RoutingProblem<'_>, needles: &[&str]) {
            expect_validation_error(ContactGraphRoutingPolicy::new().prepare(problem), needles);
        }

        let topology = line_topology(8);
        let capacities = grid(2, 8, &[(0, 0, 6, 100), (1, 0, 6, 100)]);
        let contacts = [contact(0, 0, 6, 700), contact(1, 0, 6, 700)];
        let demands = [demand("a", "g")];

        // Capacity grid shape: row count, then row length.
        let short_grid = grid(1, 8, &[(0, 0, 6, 100)]);
        expect_prepare_rejects(
            &problem(&topology, &short_grid, &contacts, &demands),
            &["capacities.bits", "2 edges", "1 rows"],
        );
        let ragged_grid = grid(2, 7, &[(0, 0, 6, 100)]);
        expect_prepare_rejects(
            &problem(&topology, &ragged_grid, &contacts, &demands),
            &["capacities.bits[0]", "sample_count 8"],
        );

        // Contact rules: edge range, run order, grid bound.
        let out_of_range = [contact(2, 0, 6, 700)];
        expect_prepare_rejects(
            &problem(&topology, &capacities, &out_of_range, &demands),
            &["contacts[0].edge_index 2", "2 topology edges"],
        );
        let inverted = [contact(0, 5, 2, 700)];
        expect_prepare_rejects(
            &problem(&topology, &capacities, &inverted, &demands),
            &["contacts[0].start_sample 5", "end_sample 2"],
        );
        let past_grid = [contact(0, 0, 8, 700)];
        expect_prepare_rejects(
            &problem(&topology, &capacities, &past_grid, &demands),
            &["contacts[0].end_sample 8", "sample_count 8"],
        );

        // Demand destination must be a registered node.
        let stranger = [demand("a", "mars")];
        expect_prepare_rejects(
            &problem(&topology, &capacities, &contacts, &stranger),
            &["demands[0].destination", "mars", "not a registered"],
        );

        // Overlapping same-edge contacts reject loudly (the disjoint
        // contact_plan-run invariant the residual-volume bookkeeping
        // depends on: only the lowest-index covering contact would
        // ever be debited, leaving phantom volume on the shadowed one).
        let overlapping = [contact(0, 0, 4, 500), contact(0, 3, 6, 400)];
        expect_prepare_rejects(
            &problem(&topology, &capacities, &overlapping, &demands),
            &[
                "contact-graph-routing",
                "contacts[1]",
                "overlaps contacts[0]",
                "edge 0",
                "disjoint",
            ],
        );
        // Disjoint runs on ONE edge (even touching back-to-back) and
        // same-sample runs on DIFFERENT edges stay accepted.
        let disjoint = [
            contact(0, 0, 2, 300),
            contact(0, 3, 6, 400),
            contact(1, 0, 6, 700),
        ];
        ContactGraphRoutingPolicy::new()
            .prepare(&problem(&topology, &capacities, &disjoint, &demands))
            .expect("disjoint same-edge runs are valid");
    }

    /// The structural work guard: a contact plan whose per-step
    /// route-search work would be an effective hang (the fluttering
    /// closure-gate shape — thousands of one-sample contacts) is
    /// rejected loudly at prepare, naming the fields — never silently
    /// degraded.
    #[test]
    fn prepare_rejects_route_search_work_above_the_guard() {
        let sample_count = 1_000;
        let topology = line_topology(sample_count);
        let capacities = grid(2, sample_count, &[]);
        // 4_000 one-sample contacts on edge 0: work = 1_000 samples x
        // 3 nodes x 4_000^2 = 4.8e13 >> the guard.
        let contacts: Vec<Contact> = (0..4_000).map(|_| contact(0, 0, 0, 1)).collect();
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        expect_validation_error(
            ContactGraphRoutingPolicy::new().prepare(&problem),
            &[
                "contact-graph-routing",
                "MAX_CGR_ROUTE_SEARCH_WORK",
                "sample_count 1000",
                "4000 contacts",
                "never silently degraded",
            ],
        );
    }

    /// The chain-length factor of the work guard: a shape whose raw
    /// `sample_count * nodes * contacts^2` product stays under the cap
    /// (100 x 3 x 1500^2 = 6.75e8 < 1e9) still trips it once the
    /// per-scan sequence-comparison cost is charged (x chain bound
    /// min(1500, 100) = 100 -> 6.75e10) — long chains are never
    /// silently under-budgeted.
    #[test]
    fn prepare_work_guard_charges_the_chain_length() {
        let sample_count = 100;
        let topology = line_topology(sample_count);
        let capacities = grid(2, sample_count, &[]);
        let contacts: Vec<Contact> = (0..1_500).map(|_| contact(0, 0, 0, 1)).collect();
        let demands = [demand("a", "g")];
        let problem = RoutingProblem {
            topology: &topology,
            capacities: &capacities,
            contacts: &contacts,
            demands: &demands,
            step_s: 1.0,
        };
        expect_validation_error(
            ContactGraphRoutingPolicy::new().prepare(&problem),
            &[
                "contact-graph-routing",
                "MAX_CGR_ROUTE_SEARCH_WORK",
                "1500 contacts",
                "chain bound 100",
            ],
        );
    }
}
