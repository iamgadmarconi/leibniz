"""Comms analysis python surface (C10 + N4).

Curated exports live in ``leibniz.api`` (``CommsAnalyzer``); import spec
builders from the full module paths (``leibniz.api.comms.specs``,
``leibniz.api.comms.analyzer``) — the empty-on-purpose subpackage
convention of ``api/analysis`` and ``api/mission``.

N4 adds ``CommsAnalyzer.simulate_network`` (the multi-node
store-and-forward network simulation over the frozen
``simulate-comms-network`` transport schema) and the network spec
builders in ``leibniz.api.comms.specs``: ``NetworkNodeSpec``,
``NetworkBufferSpec``, ``NetworkEdgeSpec``, ``NetworkDemandSpec``,
``NetworkReceiverSpec``, ``NetworkContentionSpec``, and ``DuplexSpec``
(all lowering via ``to_payload()``).
"""
