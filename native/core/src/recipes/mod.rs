pub mod body;
pub mod composite;
pub mod element;
pub mod escape_capture;
pub mod registry;
pub mod transfer;
pub mod types;
pub mod wait;

pub use registry::RecipeRegistry;
pub use types::{Recipe, RecipeInfo, RecipeStep, StepKind};

#[cfg(test)]
mod tests {
    #[test]
    fn recipes_module_does_not_define_transfer_scan_helpers() {
        let source = include_str!("mod.rs");
        assert!(
            !source
                .lines()
                .any(|line| line.trim() == "mod transfer_scan;"),
            "transfer scan ownership should live under transfers, not recipes"
        );
    }
}
