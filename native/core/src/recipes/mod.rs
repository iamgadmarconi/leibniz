pub mod body;
pub mod composite;
pub mod element;
pub mod escape_capture;
pub mod registry;
pub mod transfer;
pub mod types;
pub mod wait;

pub(crate) use registry::RecipeRegistry;
pub use types::{RecipeInfo, RecipeStep, StepKind};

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

    #[test]
    fn public_recipes_surface_does_not_export_runtime_context_dependent_extension_points() {
        let source = include_str!("mod.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_surface.contains("pub use registry::RecipeRegistry;"),
            "recipe registry should stay internal while planning context remains internal"
        );
        assert!(
            !production_surface.contains("pub use types::{Recipe,"),
            "recipe trait should not remain on the public surface when it depends on prepared planning context"
        );
    }
}
