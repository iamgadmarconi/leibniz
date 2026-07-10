# Target: Unified Frame Authority

Frame transformation has one execution authority. Basis generation remains a
separate Strategy seam because orientation algorithms vary by frame family,
but basis engines never become competing state-transform services.

Cross-references:

- [../current/environment.md](../current/environment.md) - current environment
  and frame contracts
- [trait-contracts.md](trait-contracts.md) - the narrowed `FrameEngine` trait
- [../current/analysis.md](../current/analysis.md) - resolved ground-track and
  terminator consumers

## 1. Authority Split

`FrameTransformService` owns any-to-any transformation. Its single and batch
methods compose origin translation, axes rotation, and rotation-rate effects
through the frame tree. Callers do not choose a second transform engine based
on request shape.

`FrameEngineRegistry` owns only sampled basis selection. Each registered
engine accepts one frame family and returns rows representing that frame's axes
in J2000. This preserves the useful Strategy pattern without duplicating
trajectory transformation, output types, interpolation policies, or error
handling.

The following legacy surfaces remain absent:

- `BatchFrameService` and `environment/frames/batch.rs`;
- `FrameService::execute` and `FrameResult`;
- `FrameEngine::transform`, `FrameTransformResult`, and
  `transform_frame_data`;
- request-owned `FrameVectorsRequest::compute`;
- single-sample `AccelReframeContext` and its wrapper.

## 2. Basis Strategies

The registry contains one basis strategy per supported family:

| Strategy | Frame family |
| --- | --- |
| `SunInertialEngine` | Sun-origin inertial |
| `BodyInertialEngine` | Body-origin inertial |
| `Cr3bpRotatingEngine` | System-barycenter synodic |
| `BodyOrbitalRotatingEngine` | Body-orbital rotating |
| `BodyFixedRotatingEngine` | Body-fixed |
| `LocalOrbitalEngine` | LVLH, RTN/RSW/QSW, VNB/TNW |

Time-dependent non-local bases delegate to the authoritative rotation
provider. Local-orbital bases consume explicit trajectory and reference
series. Missing or degenerate defining geometry is an error, never an identity
or fixed-axis replacement.

## 3. Exact Sample-Series Contract

Every nonempty frame position, state, basis, or reference series carries its
own explicit finite, strictly increasing epoch axis with exact cardinality.
Trajectory and reference state/epoch pairs are validated together. Sampling is
defined only on the closed source interval; it never index-resamples, clamps,
extrapolates, repeats a singleton at another epoch, synthesizes time, or
manufactures a zero reference.

Reference-body velocity is provider output. Finite differences are permitted
only for rotation geometry with at least two explicit aligned epochs. Local
orbital and synodic basis construction rejects missing, non-finite,
coincident, or collinear motion.

## 4. Retained Consumer Paths

- `FrameTransformService::{compute, compute_batch}` is the transformation
  authority.
- `compute_frame_vectors_from_context` is the frame-vector service function;
  `lvlh_basis` is the typed local-basis function.
- `batch_reframe_accel_diagnostics` is the trajectory-aware acceleration
  diagnostic path; constant reframing remains a separate pure rotation case.
- `CoverageService::ground_track` resolves and rotates states before
  `GroundTrackService::from_body_fixed` projects them.
- `TerminatorService::compute_from_context` resolves body-fixed body-to-Sun
  directions before the fallible geometry kernel.

## 5. Registry-Resolved CR3BP Mass Authority

The real-ephemeris CR3BP basis engine resolves exact primary and secondary
`BodyRegistryKey` values through the runtime registry. It derives the mass
ratio from registered finite positive gravitational parameters through the
same canonical mass-pair helper as `Cr3bpDynamicSystem`.

Acceptance requires:

- both identities exist and have finite positive gravitational parameters;
- the primary parameter is strictly greater than the secondary;
- their sum is finite and the secondary-to-total ratio lies in `(0, 0.5)`;
- failures occur before basis output; and
- no equal-mass or numeric fallback exists.

## Acceptance

- The production frame module exports no batch execution facade or
  `FrameResult`.
- `FrameEngine` contains `accepts` and `basis`, but no transform method.
- Production call sites use `FrameTransformService` for state transforms.
- The retained vector, basis, acceleration, ground-track, and terminator paths
  execute under focused regression tests.
- Undefined terminator direction geometry returns a typed error and no partial
  curve or subsolar output.
