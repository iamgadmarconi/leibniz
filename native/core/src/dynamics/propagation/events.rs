use crate::{
    dynamics::{
        events::{CrossingDirection, SurfaceEvent},
        integrators::EventFn,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy)]
pub struct NativeEventDescriptor {
    pub kind: NativeEventKind,
    pub id: &'static str,
    pub minimum_model_dim: usize,
    pub uses_component: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum NativeEventKind {
    PlaneCrossing,
    SphereCrossing,
}

impl NativeEventKind {
    pub fn descriptor(self) -> &'static NativeEventDescriptor {
        descriptors()
            .iter()
            .find(|descriptor| descriptor.kind == self)
            .expect("BUG: native event descriptor must exist for every event kind")
    }

    pub fn supported_ids() -> Vec<&'static str> {
        descriptors()
            .iter()
            .map(|descriptor| descriptor.id)
            .collect()
    }

    pub fn parse(event_type: &str) -> Option<Self> {
        let normalized = event_type.trim().to_ascii_lowercase();
        descriptors()
            .iter()
            .find(|descriptor| descriptor.id == normalized)
            .map(|descriptor| descriptor.kind)
    }

    pub fn build_locator(self, event_component: usize, event_value: f64) -> EventLocator {
        match self {
            Self::PlaneCrossing => EventLocator::PlaneCrossing {
                component: event_component,
                value: event_value,
            },
            Self::SphereCrossing => EventLocator::SphereCrossing {
                radius: event_value,
            },
        }
    }
}

const NATIVE_EVENT_DESCRIPTORS: [NativeEventDescriptor; 2] = [
    NativeEventDescriptor {
        kind: NativeEventKind::PlaneCrossing,
        id: "plane_crossing",
        minimum_model_dim: 1,
        uses_component: true,
    },
    NativeEventDescriptor {
        kind: NativeEventKind::SphereCrossing,
        id: "sphere_crossing",
        minimum_model_dim: 3,
        uses_component: false,
    },
];

fn descriptors() -> &'static [NativeEventDescriptor] {
    &NATIVE_EVENT_DESCRIPTORS
}

pub fn supported_native_event_ids() -> Vec<&'static str> {
    NativeEventKind::supported_ids()
}

pub fn event_descriptor(event_type: &str) -> Option<NativeEventDescriptor> {
    NativeEventKind::parse(event_type).map(|kind| *kind.descriptor())
}

pub fn validate_direction(direction: i32) -> LeibnizResult<()> {
    CrossingDirection::try_from(direction).map(|_| ())
}

pub fn validate_event_tolerances(xtol: f64, gtol: f64) -> LeibnizResult<()> {
    if !xtol.is_finite() || xtol <= 0.0 {
        return Err(LeibnizError::config("xtol must be finite and > 0"));
    }
    if !gtol.is_finite() || gtol <= 0.0 {
        return Err(LeibnizError::config("gtol must be finite and > 0"));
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
            Some(other) => NativeEventKind::parse(other)
                .map(|kind| Some(kind.build_locator(event_component, event_value)))
                .ok_or_else(|| LeibnizError::config(format!("unknown event_type: '{other}'"))),
            None => Ok(None),
        }
    }

    pub fn validate_for_dim(&self, model_dim: usize) -> LeibnizResult<()> {
        let descriptor = self.kind().descriptor();
        if model_dim < descriptor.minimum_model_dim {
            return Err(LeibnizError::config(format!(
                "{} requires a model dimension of at least {}",
                descriptor.id, descriptor.minimum_model_dim
            )));
        }
        match self {
            Self::PlaneCrossing { component, value } => {
                if *component >= model_dim {
                    return Err(LeibnizError::config(format!(
                        "plane_crossing event_component {} is out of range for model dimension {}",
                        component, model_dim
                    )));
                }
                if !value.is_finite() {
                    return Err(LeibnizError::config(
                        "plane_crossing event_value must be finite",
                    ));
                }
            }
            Self::SphereCrossing { radius } => {
                if !radius.is_finite() || *radius <= 0.0 {
                    return Err(LeibnizError::config(
                        "sphere_crossing event_value must be finite and > 0",
                    ));
                }
            }
        }
        Ok(())
    }

    pub fn build_surface(&self, model_dim: usize) -> LeibnizResult<SurfaceEvent> {
        self.validate_for_dim(model_dim)?;
        match self {
            Self::PlaneCrossing { component, value } => {
                SurfaceEvent::plane(model_dim, *component, *value)
            }
            Self::SphereCrossing { radius } => SurfaceEvent::sphere(model_dim, *radius),
        }
    }

    pub fn build_event_fn(&self, model_dim: usize) -> LeibnizResult<EventFn<'static>> {
        self.build_surface(model_dim).map(EventFn::Surface)
    }

    pub fn kind(&self) -> NativeEventKind {
        match self {
            Self::PlaneCrossing { .. } => NativeEventKind::PlaneCrossing,
            Self::SphereCrossing { .. } => NativeEventKind::SphereCrossing,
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

    pub(crate) fn prepare(self) -> LeibnizResult<PreparedEventOptions> {
        self.validate()?;
        Ok(PreparedEventOptions {
            direction: CrossingDirection::try_from(self.direction)?,
            raw: self,
        })
    }
}

/// Event settings whose numeric direction and tolerances have crossed the
/// validation boundary exactly once.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PreparedEventOptions {
    raw: EventOptions,
    direction: CrossingDirection,
}

impl PreparedEventOptions {
    pub(crate) const fn raw(&self) -> &EventOptions {
        &self.raw
    }

    pub(crate) const fn direction(self) -> CrossingDirection {
        self.direction
    }

    pub(crate) const fn terminal(self) -> bool {
        self.raw.terminal
    }

    pub(crate) const fn xtol(self) -> f64 {
        self.raw.xtol
    }
}
