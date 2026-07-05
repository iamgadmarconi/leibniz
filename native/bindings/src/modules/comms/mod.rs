//! Comms compute entry points (C10 + N4): the five python-facing
//! functions over the landed C0-C9 core comms surface — link budget,
//! contacts, data-flow simulation, constellation scheduling, and the N4
//! `simulate_comms_network` store-and-forward network operation (JSON
//! spec in, JSON response out — the single frozen transport schema
//! shared with the CLI).

pub mod compute;
