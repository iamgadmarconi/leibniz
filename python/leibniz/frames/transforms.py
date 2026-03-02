from __future__ import annotations

import numpy as np


def interpolate_ref_positions(
    ref_positions: list[list[float]], n_ref: int, n_traj: int
) -> np.ndarray:
    """Linearly interpolate reference body positions to match trajectory length."""
    ref_arr = np.array(ref_positions, dtype=np.float64)
    out = np.empty((n_traj, 3), dtype=np.float64)
    for i in range(n_traj):
        frac = i * (n_ref - 1) / max(n_traj - 1, 1)
        lo = min(int(frac), n_ref - 2)
        f = frac - lo
        out[i] = ref_arr[lo] * (1 - f) + ref_arr[lo + 1] * f
    return out.ravel()


def apply_frame(
    body_ephemeris: dict[str, list[list[float]]],
    trajectory_states: list[list[float]] | None,
    frame_type: str,
    reference_body: str,
    transform_frame_fn=None,
) -> dict:
    if transform_frame_fn is None:
        import leibniz._native_integrators as _native

        transform_frame_fn = _native.transform_frame

    ref_body = reference_body.lower()
    if frame_type == "sun_inertial":
        return {
            "body_ephemeris": body_ephemeris,
            "trajectory_states": trajectory_states,
        }

    if ref_body not in body_ephemeris:
        raise ValueError(f"reference body '{ref_body}' not in cached data")

    ref_positions = body_ephemeris[ref_body]
    n_points = len(ref_positions)
    ref_flat = np.array([c for p in ref_positions for c in p], dtype=np.float64)

    transformed_ephem: dict[str, list[list[float]]] = {}
    for name, positions in body_ephemeris.items():
        pos_flat = np.array([c for p in positions for c in p], dtype=np.float64)
        out_flat = transform_frame_fn(pos_flat, ref_flat, n_points, frame_type)
        out_arr = out_flat.reshape(-1, 3)
        transformed_ephem[name] = out_arr.tolist()

    transformed_states = None
    if trajectory_states is not None:
        n_traj = len(trajectory_states)
        if n_traj == n_points:
            traj_pos_flat = np.array(
                [s[i] for s in trajectory_states for i in range(3)], dtype=np.float64
            )
            out_pos = transform_frame_fn(traj_pos_flat, ref_flat, n_traj, frame_type)
            out_pos = out_pos.reshape(-1, 3)
            transformed_states = []
            for i, s in enumerate(trajectory_states):
                new_s = list(s)
                new_s[0] = float(out_pos[i, 0])
                new_s[1] = float(out_pos[i, 1])
                new_s[2] = float(out_pos[i, 2])
                transformed_states.append(new_s)
        else:
            ref_interp_flat = interpolate_ref_positions(ref_positions, n_points, n_traj)
            traj_pos_flat = np.array(
                [s[i] for s in trajectory_states for i in range(3)], dtype=np.float64
            )
            out_pos = transform_frame_fn(
                traj_pos_flat, ref_interp_flat, n_traj, frame_type
            )
            out_pos = out_pos.reshape(-1, 3)
            transformed_states = []
            for i, s in enumerate(trajectory_states):
                new_s = list(s)
                new_s[0] = float(out_pos[i, 0])
                new_s[1] = float(out_pos[i, 1])
                new_s[2] = float(out_pos[i, 2])
                transformed_states.append(new_s)

    return {
        "body_ephemeris": transformed_ephem,
        "trajectory_states": transformed_states,
    }
