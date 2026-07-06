"""Comms analysis python surface.

Curated exports live in ``leibniz.api`` (``CommsAnalyzer``); import spec
builders from the full module paths (``leibniz.api.comms.specs``,
``leibniz.api.comms.analyzer``) — the empty-on-purpose subpackage
convention of ``api/analysis`` and ``api/mission``.

Simulation execution is owned by ``Simulation.run()`` / ``run_simulation()``.
Comms consumes those trajectories as an analysis layer.
"""
