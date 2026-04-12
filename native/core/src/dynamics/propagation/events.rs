use crate::{
    runtime::errors::{LeibnizError, LeibnizResult},
    dynamics::events::SurfaceEvent,
    dynamics::integrators::EventFn,
};

#[derive(Debug, Clone, Copy)]
pub struct NativeEventDescriptor {
    pub kind: NativeEventKind,
    pub id: &'static str,
    pub minimum_model_dim: usize,
    pub uses_component: bool,
    pub build_locator: fn(usize, f64) -> EventLocator,
    pub build_event_fn: fn(&EventLocator) -> EventFn<'static>,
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
        (self.descriptor().build_locator)(event_component, event_value)
    }
}

const NATIVE_EVENT_DESCRIPTORS: [NativeEventDescriptor; 2] =
    [plane_crossing::descriptor(), sphere_crossing::descriptor()];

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
    if !(-1..=1).contains(&direction) {
        return Err(LeibnizError::event_config("direction must be -1, 0, or 1"));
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
            Some(other) => NativeEventKind::parse(other)
                .map(|kind| Some(kind.build_locator(event_component, event_value)))
                .ok_or_else(|| {
                    LeibnizError::event_config(format!("unknown event_type: '{other}'"))
                }),
            None => Ok(None),
        }
    }

    pub fn validate_for_dim(&self, model_dim: usize) -> LeibnizResult<()> {
        let descriptor = self.kind().descriptor();
        if model_dim < descriptor.minimum_model_dim {
            return Err(LeibnizError::event_config(format!(
                "{} requires a model dimension of at least {}",
                descriptor.id, descriptor.minimum_model_dim
            )));
        }
        if let Self::PlaneCrossing { component, .. } = self
            && *component >= model_dim
        {
            return Err(LeibnizError::event_config(format!(
                "plane_crossing event_component {} is out of range for model dimension {}",
                component, model_dim
            )));
        }
        Ok(())
    }

    pub fn build_event_fn(&self, model_dim: usize) -> LeibnizResult<EventFn<'static>> {
        self.validate_for_dim(model_dim)?;
        Ok(self.build_event_fn_unchecked())
    }

    pub fn build_event_fn_unchecked(&self) -> EventFn<'static> {
        (self.kind().descriptor().build_event_fn)(self)
    }

    pub fn kind(&self) -> NativeEventKind {
        match self {
            Self::PlaneCrossing { .. } => NativeEventKind::PlaneCrossing,
            Self::SphereCrossing { .. } => NativeEventKind::SphereCrossing,
        }
    }
}

mod plane_crossing {
    use super::{EventFn, EventLocator, NativeEventDescriptor, NativeEventKind, SurfaceEvent};

    pub(super) const fn descriptor() -> NativeEventDescriptor {
        NativeEventDescriptor {
            kind: NativeEventKind::PlaneCrossing,
            id: "plane_crossing",
            minimum_model_dim: 1,
            uses_component: true,
            build_locator,
            build_event_fn,
        }
    }

    fn build_locator(event_component: usize, event_value: f64) -> EventLocator {
        EventLocator::PlaneCrossing {
            component: event_component,
            value: event_value,
        }
    }

    fn build_event_fn(locator: &EventLocator) -> EventFn<'static> {
        let EventLocator::PlaneCrossing { component, value } = locator else {
            unreachable!("plane-crossing descriptor received non-plane locator")
        };
        EventFn::Surface(SurfaceEvent::Plane {
            component: *component,
            value: *value,
            direction: None,
        })
    }
}

mod sphere_crossing {
    use super::{EventFn, EventLocator, NativeEventDescriptor, NativeEventKind, SurfaceEvent};

    pub(super) const fn descriptor() -> NativeEventDescriptor {
        NativeEventDescriptor {
            kind: NativeEventKind::SphereCrossing,
            id: "sphere_crossing",
            minimum_model_dim: 3,
            uses_component: false,
            build_locator,
            build_event_fn,
        }
    }

    fn build_locator(_event_component: usize, event_value: f64) -> EventLocator {
        EventLocator::SphereCrossing {
            radius: event_value,
        }
    }

    fn build_event_fn(locator: &EventLocator) -> EventFn<'static> {
        let EventLocator::SphereCrossing { radius } = locator else {
            unreachable!("sphere-crossing descriptor received non-sphere locator")
        };
        EventFn::Surface(SurfaceEvent::Sphere {
            radius: *radius,
            direction: None,
        })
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
