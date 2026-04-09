pub(crate) const MAX_PROVIDER_SAMPLE_POINTS: usize = 250_000;

#[cfg(test)]
mod tests {
    use super::MAX_PROVIDER_SAMPLE_POINTS;

    #[test]
    fn sample_limit_constant_is_stable() {
        assert_eq!(MAX_PROVIDER_SAMPLE_POINTS, 250_000);
    }
}
