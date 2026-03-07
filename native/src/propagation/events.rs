use crate::errors::{LeibnizError, LeibnizResult};
use crate::events::SurfaceEvent;
use crate::integrators::EventFn;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NativeEventDescriptor {
    pub id: &'static str,
    pub minimum_model_dim: usize,
    pub uses_component: bool,
}

const EVENT_DESCRIPTORS: [NativeEventDescriptor; 2] = [
    NativeEventDescriptor {
        id: "plane_crossing",
        minimum_model_dim: 1,
        uses_component: true,
    },
    NativeEventDescriptor {
        id: "sphere_crossing",
        minimum_model_dim: 3,
        uses_component: false,
    },
];

pub fn supported_native_event_ids() -> Vec<&'static str> {
    EVENT_DESCRIPTORS.iter().map(|descriptor| descriptor.id).collect()
}

pub fn event_descriptor(event_type: &str) -> Option<NativeEventDescriptor> {
    EVENT_DESCRIPTORS
        .iter()
        .copied()
        .find(|descriptor| descriptor.id == event_type)
}

pub fn validate_direction(direction: i32) -> LeibnizResult<()> {
    if !(-1..=1).contains(&direction) {
        return Err(LeibnizError::event_config(
            "direction must be -1, 0, or 1",
        ));
    }
    Ok(())
}

pub fn validate_event_tolerances(xtol: f64, gtol: f64) -> LeibnizResult<()> {
    if !xtol.is_finite() || xtol <= 0.0 {
        return Err(LeibnizError::event_config("xtol must be finite and > 0"));
    }
    if !gtol.is_finite() || gtol <= 0.0 {
        return Err(LeibnizError::event_config("gtol must be finite and > 0"));
    }
    Ok(())
}

#[derive(Debug, Clone)]
pub enum EventLocator {
    PlaneCrossing { component: usize, value: f64 },
    SphereCrossing { radius: f64 },
}

impl EventLocator {
    pub fn from_native(
        event_type: Option<&str>,
        event_component: usize,
        event_value: f64,
    ) -> LeibnizResult<Option<Self>> {
        match event_type {
            Some(other) => match event_descriptor(other) {
                Some(NativeEventDescriptor { id: "plane_crossing", .. }) => {
                    Ok(Some(Self::PlaneCrossing {
                        component: event_component,
                        value: event_value,
                    }))
                }
                Some(NativeEventDescriptor { id: "sphere_crossing", .. }) => {
                    Ok(Some(Self::SphereCrossing { radius: event_value }))
                }
                Some(_) => Err(LeibnizError::event_config(format!(
                    "unsupported event_type: '{other}'"
                ))),
                None => Err(LeibnizError::event_config(format!(
                    "unknown event_type: '{other}'"
                ))),
            },
            None => Ok(None),
        }
    }

    pub fn validate_for_dim(&self, model_dim: usize) -> LeibnizResult<()> {
        match self {
            Self::PlaneCrossing { component, .. } => {
                if *component >= model_dim {
                    return Err(LeibnizError::event_config(format!(
                        "plane_crossing event_component {} is out of range for model dimension {}",
                        component, model_dim
                    )));
                }
            }
            Self::SphereCrossing { .. } => {
                if model_dim < 3 {
                    return Err(LeibnizError::event_config(
                        "sphere_crossing requires a model dimension of at least 3",
                    ));
                }
            }
        }
        Ok(())
    }

    pub fn build_event_fn(&self, model_dim: usize) -> LeibnizResult<EventFn<'static>> {
        self.validate_for_dim(model_dim)?;
        Ok(self.build_event_fn_unchecked())
    }

    pub fn build_event_fn_unchecked(&self) -> EventFn<'static> {
        match self {
            Self::PlaneCrossing { component, value } => EventFn::Surface(SurfaceEvent::Plane {
                component: *component,
                value: *value,
                direction: None,
            }),
            Self::SphereCrossing { radius } => EventFn::Surface(SurfaceEvent::Sphere {
                radius: *radius,
                direction: None,
            }),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct EventOptions {
    pub direction: i32,
    pub terminal: bool,
    pub xtol: f64,
    pub gtol: f64,
}

impl Default for EventOptions {
    fn default() -> Self {
        Self {
            direction: 0,
            terminal: true,
            xtol: 1e-12,
            gtol: 1e-12,
        }
    }
}

impl EventOptions {
    pub fn validate(self) -> LeibnizResult<Self> {
        validate_direction(self.direction)?;
        validate_event_tolerances(self.xtol, self.gtol)?;
        Ok(self)
    }
}
