use crate::errors::{LeibnizError, LeibnizResult};

#[derive(Debug, Clone, PartialEq)]
pub struct PhysicalProperties {
    pub mass_kg: f64,
    pub area_m2: f64,
    pub cd: f64,
    pub cr: f64,
}

impl PhysicalProperties {
    pub fn new(mass_kg: f64, area_m2: f64, cd: f64, cr: f64) -> LeibnizResult<Self> {
        let properties = Self {
            mass_kg,
            area_m2,
            cd,
            cr,
        };
        properties.validate()?;
        Ok(properties)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.mass_kg.is_finite() || self.mass_kg <= 0.0 {
            return Err(LeibnizError::validation(
                "spacecraft mass_kg must be a finite positive number",
            ));
        }
        if !self.area_m2.is_finite() || self.area_m2 < 0.0 {
            return Err(LeibnizError::validation(
                "spacecraft area_m2 must be a finite non-negative number",
            ));
        }
        if !self.cd.is_finite() || self.cd < 0.0 {
            return Err(LeibnizError::validation(
                "spacecraft cd must be a finite non-negative number",
            ));
        }
        if !self.cr.is_finite() || self.cr < 0.0 {
            return Err(LeibnizError::validation(
                "spacecraft cr must be a finite non-negative number",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PropulsionSpec {
    pub isp_s: f64,
    pub thrust_n: f64,
    pub fuel_mass_kg: f64,
}

impl PropulsionSpec {
    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.isp_s.is_finite() || self.isp_s < 0.0 {
            return Err(LeibnizError::validation(
                "propulsion isp_s must be a finite non-negative number",
            ));
        }
        if !self.thrust_n.is_finite() || self.thrust_n < 0.0 {
            return Err(LeibnizError::validation(
                "propulsion thrust_n must be a finite non-negative number",
            ));
        }
        if !self.fuel_mass_kg.is_finite() || self.fuel_mass_kg < 0.0 {
            return Err(LeibnizError::validation(
                "propulsion fuel_mass_kg must be a finite non-negative number",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PayloadSpec {
    pub name: String,
}

impl PayloadSpec {
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation("payload name must be non-empty"));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Spacecraft {
    pub physical: PhysicalProperties,
    pub propulsion: Option<PropulsionSpec>,
    pub payloads: Vec<PayloadSpec>,
}

impl Spacecraft {
    pub fn new(physical: PhysicalProperties) -> LeibnizResult<Self> {
        let spacecraft = Self {
            physical,
            propulsion: None,
            payloads: Vec::new(),
        };
        spacecraft.validate()?;
        Ok(spacecraft)
    }

    pub fn with_propulsion(mut self, propulsion: PropulsionSpec) -> Self {
        self.propulsion = Some(propulsion);
        self
    }

    pub fn with_payloads(mut self, payloads: Vec<PayloadSpec>) -> Self {
        self.payloads = payloads;
        self
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.physical.validate()?;
        if let Some(propulsion) = &self.propulsion {
            propulsion.validate()?;
        }
        for payload in &self.payloads {
            payload.validate()?;
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum TimeTag {
    EphemerisTime(f64),
    RelativeSeconds(f64),
    Nondimensional(f64),
}

impl TimeTag {
    fn validate(&self) -> LeibnizResult<()> {
        let value = match self {
            Self::EphemerisTime(value)
            | Self::RelativeSeconds(value)
            | Self::Nondimensional(value) => value,
        };
        if !value.is_finite() {
            return Err(LeibnizError::validation(
                "spacecraft state time must be finite",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameSemantics {
    PhysicalCartesian,
    RotatingNondimensional,
}

#[derive(Debug, Clone, PartialEq)]
pub struct FrameSpec {
    pub name: String,
    pub semantics: FrameSemantics,
}

impl FrameSpec {
    pub fn physical(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            semantics: FrameSemantics::PhysicalCartesian,
        }
    }

    pub fn rotating_nondimensional(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            semantics: FrameSemantics::RotatingNondimensional,
        }
    }

    fn validate(&self) -> LeibnizResult<()> {
        if self.name.trim().is_empty() {
            return Err(LeibnizError::validation(
                "spacecraft state frame name must be non-empty",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StateLayout {
    Translational6,
}

impl StateLayout {
    pub fn expected_dim(self) -> usize {
        match self {
            Self::Translational6 => 6,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct SpacecraftState {
    pub time: TimeTag,
    pub frame: FrameSpec,
    pub state_layout: StateLayout,
    pub position: [f64; 3],
    pub velocity: [f64; 3],
}

impl SpacecraftState {
    pub fn translational(
        time: TimeTag,
        frame: FrameSpec,
        position: [f64; 3],
        velocity: [f64; 3],
    ) -> LeibnizResult<Self> {
        let state = Self {
            time,
            frame,
            state_layout: StateLayout::Translational6,
            position,
            velocity,
        };
        state.validate()?;
        Ok(state)
    }

    pub fn from_state_vector(
        time: TimeTag,
        frame: FrameSpec,
        state_vector: Vec<f64>,
    ) -> LeibnizResult<Self> {
        if state_vector.len() != StateLayout::Translational6.expected_dim() {
            return Err(LeibnizError::validation(format!(
                "spacecraft state vector must have {} elements",
                StateLayout::Translational6.expected_dim()
            )));
        }
        Self::translational(
            time,
            frame,
            [state_vector[0], state_vector[1], state_vector[2]],
            [state_vector[3], state_vector[4], state_vector[5]],
        )
    }

    pub fn to_state_vector(&self) -> Vec<f64> {
        let mut state = Vec::with_capacity(self.state_layout.expected_dim());
        state.extend_from_slice(&self.position);
        state.extend_from_slice(&self.velocity);
        state
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.time.validate()?;
        self.frame.validate()?;
        for value in self.to_state_vector() {
            if !value.is_finite() {
                return Err(LeibnizError::validation(
                    "spacecraft state vector values must be finite",
                ));
            }
        }
        Ok(())
    }

    pub fn expected_dim(&self) -> usize {
        self.state_layout.expected_dim()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn physical_properties() -> PhysicalProperties {
        PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties should build")
    }

    #[test]
    fn propulsion_spec_validate_accepts_valid_values() {
        let spec = PropulsionSpec {
            isp_s: 300.0,
            thrust_n: 0.5,
            fuel_mass_kg: 10.0,
        };

        assert!(spec.validate().is_ok());
    }

    #[test]
    fn propulsion_spec_validate_rejects_invalid_values() {
        let spec = PropulsionSpec {
            isp_s: -1.0,
            thrust_n: 0.5,
            fuel_mass_kg: 10.0,
        };

        assert!(spec.validate().is_err());
    }

    #[test]
    fn payload_spec_validate_rejects_empty_name() {
        let spec = PayloadSpec {
            name: "   ".to_string(),
        };

        assert!(spec.validate().is_err());
    }

    #[test]
    fn spacecraft_new_defaults_to_no_subsystems() {
        let spacecraft = Spacecraft::new(physical_properties()).expect("spacecraft should build");

        assert!(spacecraft.propulsion.is_none());
        assert!(spacecraft.payloads.is_empty());
    }

    #[test]
    fn spacecraft_with_propulsion_carries_spec_through() {
        let propulsion = PropulsionSpec {
            isp_s: 320.0,
            thrust_n: 1.2,
            fuel_mass_kg: 25.0,
        };

        let spacecraft = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_propulsion(propulsion.clone());

        assert_eq!(spacecraft.propulsion, Some(propulsion));
    }

    #[test]
    fn spacecraft_validate_catches_invalid_subsystem_specs() {
        let spacecraft = Spacecraft::new(physical_properties())
            .expect("spacecraft should build")
            .with_payloads(vec![PayloadSpec {
                name: String::new(),
            }]);

        assert!(spacecraft.validate().is_err());
    }
}
