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
pub struct Spacecraft {
    pub physical: PhysicalProperties,
}

impl Spacecraft {
    pub fn new(physical: PhysicalProperties) -> LeibnizResult<Self> {
        physical.validate()?;
        Ok(Self { physical })
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.physical.validate()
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
