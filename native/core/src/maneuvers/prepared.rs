use super::{
    event_conditions::{PreparedEventCondition, PreparedFrameResolver},
    types::ImpulsiveBurnSpec,
};
use crate::dynamics::PreparedDynamics;

pub(crate) struct PreparedManeuverPlan {
    commands: Vec<PreparedManeuverCommand>,
}

impl PreparedManeuverPlan {
    pub(crate) fn new(commands: Vec<PreparedManeuverCommand>) -> Self {
        Self { commands }
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.commands.is_empty()
    }

    pub(crate) fn commands(&self) -> &[PreparedManeuverCommand] {
        &self.commands
    }
}

pub(crate) enum PreparedManeuverCommand {
    Impulsive(PreparedImpulsiveCommand),
    Finite(PreparedFiniteCommand),
}

impl PreparedManeuverCommand {
    pub(crate) fn command_index(&self) -> usize {
        match self {
            Self::Impulsive(command) => command.command_index,
            Self::Finite(command) => command.command_index,
        }
    }

    pub(crate) fn trigger(&self) -> &PreparedBurnTrigger {
        match self {
            Self::Impulsive(command) => &command.trigger,
            Self::Finite(command) => &command.trigger,
        }
    }
}

#[derive(Clone)]
pub(crate) enum PreparedBurnTrigger {
    Epoch(f64),
    Event(PreparedEventTrigger),
}

#[derive(Clone)]
pub(crate) struct PreparedEventTrigger {
    pub(crate) condition: PreparedEventCondition,
    pub(crate) occurrence: u32,
    pub(crate) window: Option<[f64; 2]>,
    pub(crate) offset: f64,
}

#[derive(Clone)]
pub(crate) enum PreparedFiniteBurnDuration {
    FixedSeconds(f64),
    UntilEvent(PreparedEventCondition),
    UntilDepletion,
}

pub(crate) struct PreparedImpulsiveCommand {
    pub(crate) command_index: usize,
    pub(crate) burn: ImpulsiveBurnSpec,
    pub(crate) trigger: PreparedBurnTrigger,
    pub(crate) frame_resolver: PreparedFrameResolver,
}

pub(crate) struct PreparedFiniteCommand {
    pub(crate) command_index: usize,
    pub(crate) trigger: PreparedBurnTrigger,
    pub(crate) duration: PreparedFiniteBurnDuration,
    pub(crate) dynamics: PreparedDynamics<'static>,
    pub(crate) dry_mass_kg: f64,
}
