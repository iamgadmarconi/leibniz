use std::f64::consts::{FRAC_PI_2, TAU};

use crate::{
    analysis::{
        budget::AnalysisBudget,
        coverage::{
            sample_series::CoverageSampleSeries,
            sensor::{FovGeometry, PointingMode, SensorSpec, ValidatedSensorSpec},
            types::{Footprint, FootprintSeries, GeodeticPoint, SwathStrip},
        },
    },
    environment::frames::LocalOrbitalBasis,
    math::numerics::math::{add3, cross3, dot3, mul_mat3_vec3, norm3, scale3, sub3, transpose3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Configuration for footprint boundary resolution.
#[derive(Debug, Clone, PartialEq)]
pub struct FootprintConfig {
    /// Number of boundary points for a circular FOV footprint.
    n_circular_boundary: usize,
    /// Number of interpolation points per edge for a rectangular FOV footprint.
    n_rect_edge: usize,
}

impl FootprintConfig {
    /// Construct a bounded footprint-resolution configuration.
    pub fn new(n_circular_boundary: usize, n_rect_edge: usize) -> LeibnizResult<Self> {
        let budget = AnalysisBudget::default();
        if n_circular_boundary < 3 {
            return Err(LeibnizError::validation(
                "circular footprint boundary requires at least 3 points",
            ));
        }
        budget.validate_footprint_boundary_count(
            "circular footprint boundary point count",
            n_circular_boundary,
        )?;
        let rectangular_boundary_points = n_rect_edge.checked_mul(4).ok_or_else(|| {
            LeibnizError::validation(
                "rectangular footprint boundary point-count arithmetic overflow",
            )
        })?;
        budget.validate_footprint_boundary_count(
            "rectangular footprint boundary point count",
            rectangular_boundary_points,
        )?;
        Ok(Self {
            n_circular_boundary,
            n_rect_edge,
        })
    }

    /// Construct the public `n_boundary` spelling used by transport adapters.
    pub fn from_boundary_points(n_boundary: usize) -> LeibnizResult<Self> {
        if n_boundary < 4 {
            return Err(LeibnizError::validation(
                "footprint n_boundary must be at least 4",
            ));
        }
        Self::new(n_boundary, n_boundary / 4)
    }

    pub const fn n_circular_boundary(&self) -> usize {
        self.n_circular_boundary
    }

    pub const fn n_rect_edge(&self) -> usize {
        self.n_rect_edge
    }

    /// Preflight the maximum retained vertices for a sampled footprint series.
    pub fn checked_series_vertices(
        &self,
        sample_count: usize,
        stride: usize,
    ) -> LeibnizResult<usize> {
        self.checked_series_vertices_with_budget(sample_count, stride, AnalysisBudget::default())
    }

    /// Preflight retained footprint vertices under an explicit checked
    /// resource budget.
    pub fn checked_series_vertices_with_budget(
        &self,
        sample_count: usize,
        stride: usize,
        budget: AnalysisBudget,
    ) -> LeibnizResult<usize> {
        budget.validate_sample_count(sample_count)?;
        if stride == 0 {
            return Err(LeibnizError::validation(
                "footprint stride must be greater than zero",
            ));
        }
        let output_rows = footprint_output_row_count(sample_count, stride)?;
        budget.checked_footprint_vertices(output_rows, self.max_boundary_points())
    }

    const fn max_boundary_points(&self) -> usize {
        let rectangular = self.n_rect_edge * 4;
        if self.n_circular_boundary > rectangular {
            self.n_circular_boundary
        } else {
            rectangular
        }
    }
}

impl Default for FootprintConfig {
    fn default() -> Self {
        Self::new(64, 16).expect("default footprint configuration is valid")
    }
}

fn footprint_output_row_count(sample_count: usize, stride: usize) -> LeibnizResult<usize> {
    let last = sample_count.saturating_sub(1);
    sample_count
        .div_ceil(stride)
        .checked_add(usize::from(!last.is_multiple_of(stride)))
        .ok_or_else(|| LeibnizError::validation("footprint output-row arithmetic overflow"))
}

fn require_body_radius(body_radius_km: f64) -> LeibnizResult<()> {
    if !body_radius_km.is_finite() || body_radius_km <= 0.0 {
        return Err(LeibnizError::validation(
            "body_radius_km must be finite and greater than zero",
        ));
    }
    Ok(())
}

/// Validated request for one aligned footprint-series evaluation.
#[derive(Debug)]
pub struct FootprintSeriesRequest<'a> {
    sensor: &'a ValidatedSensorSpec,
    samples: &'a CoverageSampleSeries,
    body_radius_km: f64,
    stride: usize,
    config: &'a FootprintConfig,
    output_capacity: usize,
}

impl<'a> FootprintSeriesRequest<'a> {
    /// Validate all scalar work controls before footprint allocation begins.
    pub fn new(
        sensor: &'a ValidatedSensorSpec,
        samples: &'a CoverageSampleSeries,
        body_radius_km: f64,
        stride: usize,
        config: &'a FootprintConfig,
    ) -> LeibnizResult<Self> {
        Self::new_with_budget(
            sensor,
            samples,
            body_radius_km,
            stride,
            config,
            AnalysisBudget::default(),
        )
    }

    /// Validate all scalar work controls under an explicit checked resource
    /// budget before footprint allocation begins.
    pub fn new_with_budget(
        sensor: &'a ValidatedSensorSpec,
        samples: &'a CoverageSampleSeries,
        body_radius_km: f64,
        stride: usize,
        config: &'a FootprintConfig,
        budget: AnalysisBudget,
    ) -> LeibnizResult<Self> {
        require_body_radius(body_radius_km)?;
        config.checked_series_vertices_with_budget(samples.len(), stride, budget)?;
        let output_capacity = footprint_output_row_count(samples.len(), stride)?;
        Ok(Self {
            sensor,
            samples,
            body_radius_km,
            stride,
            config,
            output_capacity,
        })
    }
}

// ---------------------------------------------------------------------------
// Pointing rotation
// ---------------------------------------------------------------------------

/// Compute the boresight direction in LVLH.
///
/// Nadir boresight is `[-1, 0, 0]` (opposite to R̂).
pub(crate) fn boresight_lvlh(pointing: PointingMode) -> [f64; 3] {
    pointing.sensor_to_lvlh().apply([-1.0, 0.0, 0.0])
}

// ---------------------------------------------------------------------------
// Geometric primitives
// ---------------------------------------------------------------------------

/// Intersect a ray with a sphere centered at the origin.
///
/// Returns the near-side intersection point, or `None` if the ray misses.
fn ray_sphere_intersect(origin: [f64; 3], dir: [f64; 3], radius: f64) -> Option<[f64; 3]> {
    let b = dot3(dir, origin);
    let c = dot3(origin, origin) - radius * radius;
    let discriminant = b * b - c;
    if discriminant < 0.0 {
        return None;
    }
    let t = -b - discriminant.sqrt();
    if t < 0.0 {
        // Satellite is inside the sphere — shouldn't happen in practice
        return None;
    }
    Some([
        origin[0] + t * dir[0],
        origin[1] + t * dir[1],
        origin[2] + t * dir[2],
    ])
}

/// Convert a Cartesian position on a sphere to geodetic lat/lon (spherical model).
fn cartesian_to_geodetic(pos: [f64; 3]) -> LeibnizResult<GeodeticPoint> {
    let r = norm3(pos);
    if !r.is_finite() || r < 1e-15 {
        return Err(LeibnizError::validation(
            "Cartesian surface point must be finite and have non-zero radius",
        ));
    }
    GeodeticPoint::new((pos[2] / r).clamp(-1.0, 1.0).asin(), pos[1].atan2(pos[0]))
}

/// Spherical linear interpolation between two unit vectors.
fn slerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    let dot = dot3(a, b).clamp(-1.0, 1.0);
    let theta = dot.acos();
    if theta.abs() < 1e-12 {
        return a;
    }
    let sin_theta = theta.sin();
    let wa = ((1.0 - t) * theta).sin() / sin_theta;
    let wb = (t * theta).sin() / sin_theta;
    [
        wa * a[0] + wb * b[0],
        wa * a[1] + wb * b[1],
        wa * a[2] + wb * b[2],
    ]
}

/// Solid angle of a spherical triangle given three unit vectors on the sphere.
///
/// Uses the Van Oosterom & Strackee formula:
/// `tan(Ω/2) = det([a, b, c]) / (1 + a·b + b·c + c·a)`
fn spherical_triangle_solid_angle(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let numerator = dot3(a, cross3(b, c)); // scalar triple product = det
    let denominator = 1.0 + dot3(a, b) + dot3(b, c) + dot3(c, a);
    2.0 * numerator.atan2(denominator).abs()
}

/// Area of a spherical polygon (given as unit vectors) via fan triangulation.
fn spherical_polygon_area(vertices: &[[f64; 3]], radius: f64) -> f64 {
    if vertices.len() < 3 {
        return 0.0;
    }
    let mut solid_angle = 0.0;
    for i in 1..vertices.len() - 1 {
        solid_angle += spherical_triangle_solid_angle(vertices[0], vertices[i], vertices[i + 1]);
    }
    radius * radius * solid_angle
}

// ---------------------------------------------------------------------------
// Circular FOV footprint
// ---------------------------------------------------------------------------

/// Compute the Earth central angle (angular footprint radius) for a circular FOV.
///
/// Uses the Wertz/Washburn formula from the satellite-ground geometry triangle.
/// Returns the angular radius in radians, clipped to the horizon if the FOV is wider.
pub fn circular_footprint_angular_radius(
    half_angle_rad: f64,
    altitude_km: f64,
    body_radius_km: f64,
) -> f64 {
    let r = body_radius_km + altitude_km;
    let ratio = half_angle_rad.sin() * r / body_radius_km;
    if ratio <= 1.0 {
        ratio.asin() - half_angle_rad
    } else {
        // Horizon-limited: clip to maximum visible cap
        FRAC_PI_2 - (body_radius_km / r).asin()
    }
}

/// Generate boundary points for a circular footprint on a sphere.
///
/// Returns `n_points` vertices on a spherical circle centered on `center_unit`
/// with angular radius `angular_radius_rad`.
fn circular_footprint_boundary(
    center_unit: [f64; 3],
    angular_radius_rad: f64,
    n_points: usize,
) -> LeibnizResult<Vec<GeodeticPoint>> {
    if n_points == 0 {
        return Ok(Vec::new());
    }

    // Find a perpendicular vector to center_unit
    let ref_axis = if center_unit[2].abs() > 0.95 {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let perp = cross3(center_unit, ref_axis);
    let perp_mag = norm3(perp);
    if perp_mag < 1e-15 {
        return Ok(vec![cartesian_to_geodetic(center_unit)?; n_points]);
    }
    let perp_hat = scale3(perp, 1.0 / perp_mag);

    // Rotate perp_hat around center_unit by angular_radius to get initial boundary point
    let (sin_r, cos_r) = angular_radius_rad.sin_cos();
    let initial = [
        center_unit[0] * cos_r + perp_hat[0] * sin_r,
        center_unit[1] * cos_r + perp_hat[1] * sin_r,
        center_unit[2] * cos_r + perp_hat[2] * sin_r,
    ];

    let mut boundary = Vec::with_capacity(n_points);
    for i in 0..n_points {
        let angle = TAU * i as f64 / n_points as f64;
        let (sin_a, cos_a) = angle.sin_cos();
        // Rodrigues rotation of `initial` around `center_unit` by `angle`
        let d = dot3(initial, center_unit);
        let c_cross = cross3(center_unit, initial);
        let pt = [
            initial[0] * cos_a + c_cross[0] * sin_a + center_unit[0] * d * (1.0 - cos_a),
            initial[1] * cos_a + c_cross[1] * sin_a + center_unit[1] * d * (1.0 - cos_a),
            initial[2] * cos_a + c_cross[2] * sin_a + center_unit[2] * d * (1.0 - cos_a),
        ];
        boundary.push(cartesian_to_geodetic(pt)?);
    }
    Ok(boundary)
}

// ---------------------------------------------------------------------------
// Rectangular FOV footprint
// ---------------------------------------------------------------------------

/// Compute the four corner ray directions for a rectangular FOV in LVLH.
///
/// Applies the sensor pointing rotation (identity for nadir, roll+pitch for off-nadir).
fn rectangular_corner_rays(sensor: &SensorSpec) -> [[f64; 3]; 4] {
    let (ct, at) = match sensor.fov {
        FovGeometry::Rectangular {
            cross_track_rad,
            along_track_rad,
        } => (cross_track_rad.tan(), along_track_rad.tan()),
        FovGeometry::Circular { .. } => (0.0, 0.0),
    };

    let sensor_to_lvlh = sensor.pointing.sensor_to_lvlh();
    let inv_norm = 1.0 / (1.0 + at * at + ct * ct).sqrt();

    // Corner directions in the body frame (nadir = -R̂ = [-1, 0, 0])
    let raw = [
        [-1.0, at, ct],
        [-1.0, at, -ct],
        [-1.0, -at, -ct],
        [-1.0, -at, ct],
    ];

    let mut corners = [[0.0; 3]; 4];
    for (i, r) in raw.iter().enumerate() {
        let scaled = [r[0] * inv_norm, r[1] * inv_norm, r[2] * inv_norm];
        corners[i] = sensor_to_lvlh.apply(scaled);
    }
    corners
}

/// Compute the boundary polygon for a rectangular FOV by interpolating edges.
///
/// Returns `None` if any edge ray misses the sphere.
fn rectangular_footprint_boundary(
    origin: [f64; 3],
    corners_lvlh: &[[f64; 3]; 4],
    rsw_t: [[f64; 3]; 3],
    body_radius: f64,
    n_edge: usize,
) -> LeibnizResult<Option<Vec<GeodeticPoint>>> {
    let n_edge = n_edge.max(1);
    let mut boundary = Vec::with_capacity(4 * n_edge);

    for edge in 0..4 {
        let next = (edge + 1) % 4;
        for k in 0..n_edge {
            let t = k as f64 / n_edge as f64;
            let dir_lvlh = slerp(corners_lvlh[edge], corners_lvlh[next], t);
            let dir_bf = mul_mat3_vec3(rsw_t, dir_lvlh);
            let Some(pt) = ray_sphere_intersect(origin, dir_bf, body_radius) else {
                return Ok(None);
            };
            boundary.push(cartesian_to_geodetic(pt)?);
        }
    }

    Ok(Some(boundary))
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Compute the instantaneous sensor footprint at a single timestep.
///
/// # Arguments
/// * `sensor` — sensor specification (FOV geometry + pointing)
/// * `sat_pos_bf` — satellite position in body-fixed ECEF (km)
/// * `sat_vel_bf` — satellite velocity in body-fixed frame (km/s), needed for LVLH orientation
/// * `body_radius_km` — reference body radius
/// * `epoch_s` — epoch of this snapshot (seconds from propagation t₀)
/// * `config` — boundary resolution configuration
///
/// Returns `None` if the sensor boresight does not intersect the body surface.
pub fn compute_footprint(
    sensor: &ValidatedSensorSpec,
    sat_pos_bf: [f64; 3],
    sat_vel_bf: [f64; 3],
    body_radius_km: f64,
    epoch_s: f64,
    config: &FootprintConfig,
) -> LeibnizResult<Option<Footprint>> {
    require_body_radius(body_radius_km)?;
    if !epoch_s.is_finite() {
        return Err(LeibnizError::validation("footprint epoch_s must be finite"));
    }
    let basis = LocalOrbitalBasis::rsw(sat_pos_bf, sat_vel_bf)?;
    let altitude = norm3(sat_pos_bf) - body_radius_km;

    // Compute boresight intersection (footprint center)
    let boresight = boresight_lvlh(sensor.pointing);
    let boresight_bf = basis.local_to_source(boresight);
    let Some(center_pos) = ray_sphere_intersect(sat_pos_bf, boresight_bf, body_radius_km) else {
        return Ok(None);
    };
    let center = cartesian_to_geodetic(center_pos)?;
    let center_unit = scale3(center_pos, 1.0 / body_radius_km);

    match sensor.fov {
        FovGeometry::Circular { half_angle_rad } => {
            let lambda =
                circular_footprint_angular_radius(half_angle_rad, altitude, body_radius_km);
            let boundary =
                circular_footprint_boundary(center_unit, lambda, config.n_circular_boundary)?;
            let area = TAU * body_radius_km * body_radius_km * (1.0 - lambda.cos());
            Ok(Some(Footprint {
                epoch_s,
                center,
                boundary,
                area_km2: area,
            }))
        }
        FovGeometry::Rectangular { .. } => {
            let corners = rectangular_corner_rays(sensor);
            let Some(boundary) = rectangular_footprint_boundary(
                sat_pos_bf,
                &corners,
                transpose3(basis.rows()),
                body_radius_km,
                config.n_rect_edge,
            )?
            else {
                return Ok(None);
            };
            // Compute area via solid angle of the boundary polygon
            let unit_verts: Vec<[f64; 3]> = boundary
                .iter()
                .map(|sp| {
                    let (slat, clat) = sp.lat_rad().sin_cos();
                    let (slon, clon) = sp.lon_rad().sin_cos();
                    [clat * clon, clat * slon, slat]
                })
                .collect();
            let area = spherical_polygon_area(&unit_verts, body_radius_km);
            Ok(Some(Footprint {
                epoch_s,
                center,
                boundary,
                area_km2: area,
            }))
        }
    }
}

/// Convert a `GeodeticPoint` (lat/lon radians) to body-fixed Cartesian on a sphere.
///
/// Convention: x = cos(lat)cos(lon), y = cos(lat)sin(lon), z = sin(lat).
fn surface_point_to_cartesian(sp: &GeodeticPoint, radius: f64) -> [f64; 3] {
    let (slat, clat) = sp.lat_rad().sin_cos();
    let (slon, clon) = sp.lon_rad().sin_cos();
    [radius * clat * clon, radius * clat * slon, radius * slat]
}

/// Rotate a body-fixed Cartesian point to ecliptic (inertial) orientation.
///
/// The result is an absolute ECLIPJ2000 point: the basis supplies orientation
/// and `body_center_ecl` supplies the translation to the ecliptic origin.
#[inline]
fn bf_to_ecliptic(bf: [f64; 3], basis: &[[f64; 3]; 3], body_center_ecl: [f64; 3]) -> [f64; 3] {
    add3(body_center_ecl, mul_mat3_vec3(transpose3(*basis), bf))
}

/// Compute one columnar footprint series from a validated request.
///
/// When the request's sample series includes its all-or-none ecliptic
/// projection inputs, `boundaries_ecl_km` contains one absolute ecliptic
/// boundary row for every emitted footprint row.
pub fn compute_footprint_series(
    request: &FootprintSeriesRequest<'_>,
) -> LeibnizResult<FootprintSeries> {
    let samples = request.samples;
    let n = samples.len();
    let last = n - 1;
    let cap = request.output_capacity;
    let has_ecl = samples.frame_basis().is_some();

    let mut series = FootprintSeries {
        epochs: Vec::with_capacity(cap),
        centers_lat_deg: Vec::with_capacity(cap),
        centers_lon_deg: Vec::with_capacity(cap),
        areas_km2: Vec::with_capacity(cap),
        boundaries_lat_deg: Vec::with_capacity(cap),
        boundaries_lon_deg: Vec::with_capacity(cap),
        boundaries_ecl_km: if has_ecl {
            Some(Vec::with_capacity(cap))
        } else {
            None
        },
        source_indices: Vec::with_capacity(cap),
    };

    for i in (0..n)
        .step_by(request.stride)
        .chain((!last.is_multiple_of(request.stride)).then_some(last))
    {
        let Some(fp) = compute_footprint(
            request.sensor,
            samples.positions_bf()[i],
            samples.velocities_bf()[i],
            request.body_radius_km,
            samples.times()[i],
            request.config,
        )?
        else {
            continue;
        };

        let ecliptic_boundary = samples.ecliptic_projection_at(i).map(|(basis, center)| {
            fp.boundary
                .iter()
                .map(|point| {
                    let bf = surface_point_to_cartesian(point, request.body_radius_km);
                    bf_to_ecliptic(bf, &basis, center)
                })
                .collect::<Vec<_>>()
        });

        series.epochs.push(fp.epoch_s);
        series
            .centers_lat_deg
            .push(fp.center.lat_rad().to_degrees());
        series
            .centers_lon_deg
            .push(fp.center.lon_rad().to_degrees());
        series.areas_km2.push(fp.area_km2);
        series.boundaries_lat_deg.push(
            fp.boundary
                .iter()
                .map(|p| p.lat_rad().to_degrees())
                .collect(),
        );
        series.boundaries_lon_deg.push(
            fp.boundary
                .iter()
                .map(|p| p.lon_rad().to_degrees())
                .collect(),
        );
        series.source_indices.push(i);

        if let (Some(column), Some(boundary)) =
            (series.boundaries_ecl_km.as_mut(), ecliptic_boundary)
        {
            column.push(boundary);
        }
    }

    series.validate_alignment()?;
    Ok(series)
}

/// Compute the sensor swath strip over a trajectory time series.
///
/// For each timestep, computes the footprint center and the cross-track edges.
/// Timesteps where the boresight misses the body surface are skipped.
pub fn compute_swath(
    sensor: &ValidatedSensorSpec,
    samples: &CoverageSampleSeries,
    body_radius_km: f64,
) -> LeibnizResult<SwathStrip> {
    compute_swath_with_budget(sensor, samples, body_radius_km, AnalysisBudget::default())
}

/// Compute the sensor swath strip under an explicit checked resource budget.
pub fn compute_swath_with_budget(
    sensor: &ValidatedSensorSpec,
    samples: &CoverageSampleSeries,
    body_radius_km: f64,
    budget: AnalysisBudget,
) -> LeibnizResult<SwathStrip> {
    require_body_radius(body_radius_km)?;
    let n = samples.len();
    budget.validate_sample_count(n)?;
    let mut strip = SwathStrip {
        epochs: Vec::with_capacity(n),
        center_lat: Vec::with_capacity(n),
        center_lon: Vec::with_capacity(n),
        left_lat: Vec::with_capacity(n),
        left_lon: Vec::with_capacity(n),
        right_lat: Vec::with_capacity(n),
        right_lon: Vec::with_capacity(n),
        swath_width_km: Vec::with_capacity(n),
    };

    for i in 0..n {
        let pos = samples.positions_bf()[i];
        let vel = samples.velocities_bf()[i];
        let basis = LocalOrbitalBasis::rsw(pos, vel)?;
        let altitude = norm3(pos) - body_radius_km;

        let boresight = boresight_lvlh(sensor.pointing);
        let boresight_bf = basis.local_to_source(boresight);
        let Some(center_pos) = ray_sphere_intersect(pos, boresight_bf, body_radius_km) else {
            continue;
        };
        let center = cartesian_to_geodetic(center_pos)?;

        // Compute cross-track edges
        let (left, right, width) = match sensor.fov {
            FovGeometry::Circular { half_angle_rad } => {
                let lambda =
                    circular_footprint_angular_radius(half_angle_rad, altitude, body_radius_km);
                let center_unit = scale3(center_pos, 1.0 / body_radius_km);
                // Cross-track direction = W-hat in body-fixed
                let w_hat_bf = basis.local_to_source([0.0, 0.0, 1.0]);
                let (sin_l, cos_l) = lambda.sin_cos();
                let left_pt = [
                    center_unit[0] * cos_l + w_hat_bf[0] * sin_l,
                    center_unit[1] * cos_l + w_hat_bf[1] * sin_l,
                    center_unit[2] * cos_l + w_hat_bf[2] * sin_l,
                ];
                let right_pt = [
                    center_unit[0] * cos_l - w_hat_bf[0] * sin_l,
                    center_unit[1] * cos_l - w_hat_bf[1] * sin_l,
                    center_unit[2] * cos_l - w_hat_bf[2] * sin_l,
                ];
                (
                    cartesian_to_geodetic(left_pt)?,
                    cartesian_to_geodetic(right_pt)?,
                    2.0 * body_radius_km * lambda,
                )
            }
            FovGeometry::Rectangular {
                cross_track_rad, ..
            } => {
                // Left/right are the cross-track edge midpoints
                let sensor_to_lvlh = sensor.pointing.sensor_to_lvlh();
                let left_dir = sensor_to_lvlh.apply({
                    let n = (1.0 + cross_track_rad.tan().powi(2)).sqrt();
                    [-1.0 / n, 0.0, cross_track_rad.tan() / n]
                });
                let right_dir = sensor_to_lvlh.apply({
                    let n = (1.0 + cross_track_rad.tan().powi(2)).sqrt();
                    [-1.0 / n, 0.0, -cross_track_rad.tan() / n]
                });
                let left_bf = basis.local_to_source(left_dir);
                let right_bf = basis.local_to_source(right_dir);
                match (
                    ray_sphere_intersect(pos, left_bf, body_radius_km),
                    ray_sphere_intersect(pos, right_bf, body_radius_km),
                ) {
                    (Some(lp), Some(rp)) => {
                        let dist = norm3(sub3(lp, rp));
                        (cartesian_to_geodetic(lp)?, cartesian_to_geodetic(rp)?, dist)
                    }
                    _ => continue,
                }
            }
        };

        strip.epochs.push(samples.times()[i]);
        strip.center_lat.push(center.lat_rad());
        strip.center_lon.push(center.lon_rad());
        strip.left_lat.push(left.lat_rad());
        strip.left_lon.push(left.lon_rad());
        strip.right_lat.push(right.lat_rad());
        strip.right_lon.push(right.lon_rad());
        strip.swath_width_km.push(width);
    }

    Ok(strip)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::budget::{
            MAX_ANALYSIS_SAMPLES, MAX_FOOTPRINT_BOUNDARY_POINTS, MAX_FOOTPRINT_VERTICES,
        },
        runtime::validation::Validatable,
    };

    const TOL: f64 = 1e-6;
    const EARTH_R: f64 = 6378.137;

    #[test]
    fn footprint_config_rejects_unbounded_boundary_counts() {
        FootprintConfig::from_boundary_points(MAX_FOOTPRINT_BOUNDARY_POINTS)
            .expect("exact footprint boundary limit should be accepted");
        for invalid in [0, 3, MAX_FOOTPRINT_BOUNDARY_POINTS + 1, usize::MAX] {
            let error = FootprintConfig::from_boundary_points(invalid)
                .expect_err("invalid or unbounded footprint boundary must fail")
                .to_string();
            assert!(
                error.contains("boundary"),
                "error '{error}' should name the boundary"
            );
        }
    }

    #[test]
    fn footprint_series_vertex_preflight_uses_the_explicit_sample_budget() {
        let config = FootprintConfig::default();
        let defaults = AnalysisBudget::default();
        let lower = AnalysisBudget::new(
            1,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        let lower_error = config
            .checked_series_vertices_with_budget(2, 2, lower)
            .expect_err("two samples must exceed an explicit one-sample budget");
        assert!(lower_error.to_string().contains("supported limit of 1"));

        let raised_limit = MAX_ANALYSIS_SAMPLES + 1;
        let raised = AnalysisBudget::new(
            raised_limit,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        config
            .checked_series_vertices_with_budget(raised_limit, raised_limit, raised)
            .expect("a raised sample budget must survive footprint-series preflight");
    }

    #[test]
    fn footprint_request_and_swath_apply_an_explicit_lower_budget() {
        let sensor = SensorSpec::circular("budgeted", 0.1).validate().unwrap();
        let positions = vec![[EARTH_R + 500.0, 0.0, 0.0]; 2];
        let velocities = vec![[0.0, 7.5, 0.0]; 2];
        let samples =
            CoverageSampleSeries::without_projection(positions, velocities, vec![0.0, 1.0])
                .unwrap();
        let config = FootprintConfig::default();
        let defaults = AnalysisBudget::default();
        let lower = AnalysisBudget::new(
            1,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();

        assert!(
            FootprintSeriesRequest::new_with_budget(&sensor, &samples, EARTH_R, 1, &config, lower,)
                .is_err()
        );
        assert!(compute_swath_with_budget(&sensor, &samples, EARTH_R, lower).is_err());
    }

    #[test]
    fn footprint_series_rejects_aggregate_vertices_before_geometry() {
        let config = FootprintConfig::from_boundary_points(MAX_FOOTPRINT_BOUNDARY_POINTS)
            .expect("exact boundary limit should build");
        let sample_count = MAX_FOOTPRINT_VERTICES / MAX_FOOTPRINT_BOUNDARY_POINTS + 1;
        let positions = vec![[EARTH_R + 500.0, 0.0, 0.0]; sample_count];
        let velocities = vec![[0.0, 7.5, 0.0]; sample_count];
        let times = (0..sample_count).map(|index| index as f64).collect();
        let samples = CoverageSampleSeries::without_projection(positions, velocities, times)
            .expect("test samples should be valid");
        let sensor = SensorSpec::circular("bounded", 0.1).validate().unwrap();

        let error = FootprintSeriesRequest::new(&sensor, &samples, EARTH_R, 1, &config)
            .expect_err("aggregate footprint vertices above the ceiling must fail preflight")
            .to_string();

        assert!(error.contains("vertex count"), "unexpected error: {error}");
    }

    #[test]
    fn footprint_apis_reject_invalid_radius_and_epoch() {
        let sensor = SensorSpec::circular("camera", 0.2).validate().unwrap();
        let position = [EARTH_R + 500.0, 0.0, 0.0];
        let velocity = [0.0, 7.5, 0.0];
        let config = FootprintConfig::from_boundary_points(32).unwrap();
        let samples =
            CoverageSampleSeries::without_projection(vec![position], vec![velocity], vec![0.0])
                .unwrap();

        for radius in [0.0, -EARTH_R, f64::NAN] {
            assert!(compute_footprint(&sensor, position, velocity, radius, 0.0, &config).is_err());
            assert!(compute_swath(&sensor, &samples, radius).is_err());
            assert!(FootprintSeriesRequest::new(&sensor, &samples, radius, 1, &config).is_err());
        }
        assert!(
            compute_footprint(&sensor, position, velocity, EARTH_R, f64::INFINITY, &config,)
                .is_err()
        );
    }

    // --- Geometric primitives ---

    #[test]
    fn ray_sphere_hit_nadir() {
        let origin = [EARTH_R + 500.0, 0.0, 0.0];
        let dir = [-1.0, 0.0, 0.0];
        let pt = ray_sphere_intersect(origin, dir, EARTH_R).unwrap();
        assert!((pt[0] - EARTH_R).abs() < TOL);
        assert!(pt[1].abs() < TOL);
        assert!(pt[2].abs() < TOL);
    }

    #[test]
    fn ray_sphere_miss_radially_outward() {
        let origin2 = [0.0, EARTH_R + 500.0, 0.0];
        let dir_up = [0.0, 1.0, 0.0];
        assert!(ray_sphere_intersect(origin2, dir_up, EARTH_R).is_none());
    }

    #[test]
    fn cartesian_to_geodetic_equator() {
        let sp = cartesian_to_geodetic([EARTH_R, 0.0, 0.0]).unwrap();
        assert!(sp.lat_rad().abs() < TOL);
        assert!(sp.lon_rad().abs() < TOL);
    }

    #[test]
    fn cartesian_to_geodetic_pole() {
        let sp = cartesian_to_geodetic([0.0, 0.0, EARTH_R]).unwrap();
        assert!((sp.lat_rad() - FRAC_PI_2).abs() < TOL);
    }

    #[test]
    fn slerp_midpoint() {
        let a = [1.0, 0.0, 0.0];
        let b = [0.0, 1.0, 0.0];
        let mid = slerp(a, b, 0.5);
        let expected = std::f64::consts::FRAC_1_SQRT_2;
        assert!((mid[0] - expected).abs() < TOL);
        assert!((mid[1] - expected).abs() < TOL);
        assert!(mid[2].abs() < TOL);
    }

    #[test]
    fn rsw_basis_equatorial_orbit() {
        // Satellite at [R+500, 0, 0] moving in +Y direction → equatorial orbit
        let pos = [EARTH_R + 500.0, 0.0, 0.0];
        let vel = [0.0, 7.5, 0.0];
        let basis = LocalOrbitalBasis::rsw(pos, vel).unwrap().rows();
        // R̂ should be along +X
        assert!((basis[0][0] - 1.0).abs() < TOL);
        // Ŝ should be along +Y
        assert!((basis[1][1] - 1.0).abs() < TOL);
        // Ŵ should be along +Z (angular momentum direction)
        assert!((basis[2][2] - 1.0).abs() < TOL);
    }

    // --- Circular footprint ---

    #[test]
    fn circular_angular_radius_known_geometry() {
        // 500 km altitude, 30° half-angle
        let alpha = 30.0_f64.to_radians();
        let lambda = circular_footprint_angular_radius(alpha, 500.0, EARTH_R);
        // Hand calculation: ratio = sin(30°) * 6878.137 / 6378.137 = 0.5 * 1.0784 = 0.5392
        // lambda = asin(0.5392) - 0.5236 = 0.5691 - 0.5236 = 0.0455 rad ≈ 2.6°
        assert!(lambda > 0.0);
        assert!(
            lambda < alpha,
            "footprint angular radius should be less than FOV half-angle"
        );
        assert!((lambda - 0.0455).abs() < 0.005, "lambda={lambda}");
    }

    #[test]
    fn circular_angular_radius_horizon_limited() {
        // Very wide FOV (80°) at low altitude — should be clipped to horizon
        let alpha = 80.0_f64.to_radians();
        let lambda = circular_footprint_angular_radius(alpha, 500.0, EARTH_R);
        let lambda_max = FRAC_PI_2 - (EARTH_R / (EARTH_R + 500.0)).asin();
        assert!(
            (lambda - lambda_max).abs() < TOL,
            "should be horizon-limited"
        );
    }

    #[test]
    fn circular_boundary_has_correct_count() {
        let center = [1.0, 0.0, 0.0];
        let boundary = circular_footprint_boundary(center, 0.05, 32).unwrap();
        assert_eq!(boundary.len(), 32);
    }

    #[test]
    fn circular_boundary_at_correct_angular_distance() {
        let center = [1.0, 0.0, 0.0];
        let lambda = 0.05; // ~2.9°
        let boundary = circular_footprint_boundary(center, lambda, 32).unwrap();
        for sp in &boundary {
            let (slat, clat) = sp.lat_rad().sin_cos();
            let (slon, clon) = sp.lon_rad().sin_cos();
            let pt = [clat * clon, clat * slon, slat];
            let ang_dist = dot3(center, pt).clamp(-1.0, 1.0).acos();
            assert!(
                (ang_dist - lambda).abs() < 1e-4,
                "boundary point angular distance {ang_dist} should be ~{lambda}"
            );
        }
    }

    #[test]
    fn circular_footprint_area_matches_cap_formula() {
        let sensor = SensorSpec::circular("cam", 30.0_f64.to_radians())
            .validate()
            .unwrap();
        let pos = [EARTH_R + 500.0, 0.0, 0.0];
        let vel = [0.0, 7.5, 0.0];
        let fp = compute_footprint(&sensor, pos, vel, EARTH_R, 0.0, &FootprintConfig::default())
            .expect("footprint evaluation should succeed")
            .expect("nadir sensor should intersect Earth");
        let lambda = circular_footprint_angular_radius(30.0_f64.to_radians(), 500.0, EARTH_R);
        let expected_area = TAU * EARTH_R * EARTH_R * (1.0 - lambda.cos());
        assert!(
            (fp.area_km2 - expected_area).abs() / expected_area < 1e-6,
            "area {} vs expected {}",
            fp.area_km2,
            expected_area
        );
    }

    // --- Rectangular footprint ---

    #[test]
    fn rectangular_corner_rays_are_unit_vectors() {
        let sensor = SensorSpec::rectangular("sar", 0.2, 0.4);
        let corners = rectangular_corner_rays(&sensor);
        for (i, c) in corners.iter().enumerate() {
            let mag = norm3(*c);
            assert!((mag - 1.0).abs() < 1e-10, "corner {i} not unit: mag={mag}");
        }
    }

    #[test]
    fn rectangular_nadir_footprint_symmetric() {
        let sensor = SensorSpec::rectangular("sar", 0.1, 0.2).validate().unwrap();
        let pos = [EARTH_R + 500.0, 0.0, 0.0];
        let vel = [0.0, 7.5, 0.0];
        let fp = compute_footprint(
            &sensor,
            pos,
            vel,
            EARTH_R,
            0.0,
            &FootprintConfig::from_boundary_points(32).unwrap(),
        )
        .expect("footprint evaluation should succeed")
        .expect("nadir sensor should intersect Earth");

        // Center should be near (0, 0) — sub-satellite point
        assert!(fp.center.lat_rad().abs() < 0.01);
        assert!(fp.center.lon_rad().abs() < 0.01);

        // Boundary should have 4 * 8 = 32 points
        assert_eq!(fp.boundary.len(), 32);
    }

    #[test]
    fn rectangular_off_nadir_shifts_center() {
        let sensor = SensorSpec::rectangular("sar", 0.1, 0.2)
            .with_pointing(PointingMode::OffNadir {
                roll_rad: 0.3,
                pitch_rad: 0.0,
            })
            .validate()
            .unwrap();
        let pos = [EARTH_R + 500.0, 0.0, 0.0];
        let vel = [0.0, 7.5, 0.0];
        let fp = compute_footprint(
            &sensor,
            pos,
            vel,
            EARTH_R,
            0.0,
            &FootprintConfig::from_boundary_points(32).unwrap(),
        )
        .expect("footprint evaluation should succeed")
        .expect("off-nadir sensor should intersect Earth");

        // With roll, center should be offset in cross-track (latitude for equatorial orbit)
        assert!(
            fp.center.lat_rad().abs() > 0.01,
            "off-nadir should shift center: lat={}",
            fp.center.lat_rad()
        );
    }

    #[test]
    fn footprint_series_optional_columns_are_all_or_none_and_row_aligned() {
        let sensor = SensorSpec::circular("camera", 0.2).validate().unwrap();
        let radius = EARTH_R + 500.0;
        let positions = vec![
            [radius, 0.0, 0.0],
            [radius * 0.99995, radius * 0.01, 0.0],
            [radius * 0.9998, radius * 0.02, 0.0],
        ];
        let velocities = vec![[0.0, 7.5, 0.0]; 3];
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let center = [100_000.0, -20_000.0, 5_000.0];
        let samples = CoverageSampleSeries::new(
            positions,
            velocities,
            vec![0.0, 10.0, 20.0],
            Some(vec![identity; 3]),
            Some(vec![center; 3]),
        )
        .unwrap();
        let config = FootprintConfig::from_boundary_points(32).unwrap();
        let request = FootprintSeriesRequest::new(&sensor, &samples, EARTH_R, 2, &config).unwrap();
        let series = compute_footprint_series(&request).unwrap();

        series.validate_alignment().unwrap();
        assert_eq!(series.epochs.len(), 2);
        assert_eq!(series.source_indices, vec![0, 2]);
        let ecliptic = series
            .boundaries_ecl_km
            .as_ref()
            .expect("projection inputs must enable the optional column");
        assert_eq!(ecliptic.len(), series.epochs.len());
        for (row, points) in ecliptic.iter().enumerate() {
            assert_eq!(points.len(), series.boundaries_lat_deg[row].len());
            assert!(
                points
                    .iter()
                    .all(|point| { (norm3(sub3(*point, center)) - EARTH_R).abs() <= 1.0e-6 })
            );
        }
    }

    // --- Swath strip ---

    #[test]
    fn swath_strip_lengths_match() {
        let sensor = SensorSpec::circular("cam", 0.3).validate().unwrap();
        let n = 10;
        let mut positions = Vec::with_capacity(n);
        let mut velocities = Vec::with_capacity(n);
        let mut times = Vec::with_capacity(n);
        for i in 0..n {
            let theta = 0.01 * i as f64;
            let r = EARTH_R + 500.0;
            positions.push([r * theta.cos(), r * theta.sin(), 0.0]);
            velocities.push([-7.5 * theta.sin(), 7.5 * theta.cos(), 0.0]);
            times.push(i as f64 * 10.0);
        }

        let samples =
            CoverageSampleSeries::without_projection(positions, velocities, times).unwrap();
        let strip = compute_swath(&sensor, &samples, EARTH_R).unwrap();
        assert_eq!(strip.epochs.len(), n);
        assert_eq!(strip.center_lat.len(), n);
        assert_eq!(strip.left_lat.len(), n);
        assert_eq!(strip.right_lat.len(), n);
        assert_eq!(strip.swath_width_km.len(), n);
    }

    #[test]
    fn swath_width_positive_for_circular() {
        let sensor = SensorSpec::circular("cam", 0.3).validate().unwrap();
        let pos = [EARTH_R + 500.0, 0.0, 0.0];
        let vel = [0.0, 7.5, 0.0];
        let samples =
            CoverageSampleSeries::without_projection(vec![pos], vec![vel], vec![0.0]).unwrap();
        let strip = compute_swath(&sensor, &samples, EARTH_R).unwrap();
        assert_eq!(strip.epochs.len(), 1);
        assert!(strip.swath_width_km[0] > 0.0);
    }

    // --- Spherical area ---

    #[test]
    fn spherical_triangle_octant_area() {
        // Octant of unit sphere: vertices at (1,0,0), (0,1,0), (0,0,1)
        // Solid angle = π/2
        let omega =
            spherical_triangle_solid_angle([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        assert!(
            (omega - FRAC_PI_2).abs() < 1e-10,
            "octant solid angle={omega}"
        );
    }

    #[test]
    fn spherical_polygon_area_quadrilateral() {
        // A small quadrilateral near the equator
        let d = 0.01; // ~0.57°
        let verts = [
            [1.0, d, d],   // NE
            [1.0, d, -d],  // SE
            [1.0, -d, -d], // SW
            [1.0, -d, d],  // NW
        ];
        // Normalize
        let unit_verts: Vec<[f64; 3]> = verts
            .iter()
            .map(|v| {
                let m = norm3(*v);
                scale3(*v, 1.0 / m)
            })
            .collect();
        let area = spherical_polygon_area(&unit_verts, 1.0);
        // For small angles, area ≈ (2d)² = 4d² ≈ 0.0004
        assert!(area > 0.0);
        assert!((area - 4.0 * d * d).abs() < 1e-4, "small quad area={area}");
    }

    // --- Pointing rotation ---

    #[test]
    fn nadir_boresight_is_minus_r_hat() {
        let b = boresight_lvlh(PointingMode::Nadir);
        assert!((b[0] - (-1.0)).abs() < TOL);
        assert!(b[1].abs() < TOL);
        assert!(b[2].abs() < TOL);
    }

    #[test]
    fn off_nadir_boresight_differs_from_nadir() {
        let b_nadir = boresight_lvlh(PointingMode::Nadir);
        let b_off = boresight_lvlh(PointingMode::OffNadir {
            roll_rad: 0.2,
            pitch_rad: 0.1,
        });
        let diff = norm3(sub3(b_nadir, b_off));
        assert!(diff > 0.01, "off-nadir boresight should differ from nadir");
    }
}
