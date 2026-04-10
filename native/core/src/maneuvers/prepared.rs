use super::types::{BurnTrigger, FiniteBurnDuration, ImpulsiveBurnSpec};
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

    pub(crate) fn as_impulsive(&self) -> Option<&PreparedImpulsiveCommand> {
        match self {
            Self::Impulsive(command) => Some(command),
            Self::Finite(_) => None,
        }
    }

    pub(crate) fn trigger(&self) -> &BurnTrigger {
        match self {
            Self::Impulsive(command) => &command.burn.trigger,
            Self::Finite(command) => &command.trigger,
        }
    }
}

pub(crate) struct PreparedImpulsiveCommand {
    pub(crate) command_index: usize,
    pub(crate) burn: ImpulsiveBurnSpec,
}

pub(crate) struct PreparedFiniteCommand {
    pub(crate) command_index: usize,
    pub(crate) trigger: BurnTrigger,
    pub(crate) duration: FiniteBurnDuration,
    pub(crate) dynamics: PreparedDynamics,
    pub(crate) dry_mass_kg: f64,
}
