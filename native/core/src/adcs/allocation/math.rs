//! Shared three-axis allocation linear algebra.

/// Build the symmetric Gramian `C C^T` for a set of three-dimensional columns.
pub(crate) fn gramian(columns: &[[f64; 3]]) -> [[f64; 3]; 3] {
    let mut matrix = [[0.0_f64; 3]; 3];
    for column in columns {
        for (row_index, row) in matrix.iter_mut().enumerate() {
            for (column_index, entry) in row.iter_mut().enumerate() {
                *entry += column[row_index] * column[column_index];
            }
        }
    }
    matrix
}

/// Return the determinant of a three-by-three symmetric matrix.
pub(crate) fn determinant(matrix: &[[f64; 3]; 3]) -> f64 {
    let (c00, c01, c02) = first_row_cofactors(matrix);
    matrix[0][0] * c00 + matrix[0][1] * c01 + matrix[0][2] * c02
}

/// Return a symmetric matrix determinant and its adjugate inverse.
///
/// Conditioning policy belongs to the caller. The inverse is meaningful only
/// after the caller has rejected a zero, non-finite, or undersized determinant.
pub(crate) fn determinant_and_inverse(matrix: &[[f64; 3]; 3]) -> (f64, [[f64; 3]; 3]) {
    let (c00, c01, c02) = first_row_cofactors(matrix);
    let det = matrix[0][0] * c00 + matrix[0][1] * c01 + matrix[0][2] * c02;
    let inv = 1.0 / det;
    let inverse = [
        [
            c00 * inv,
            (matrix[0][2] * matrix[2][1] - matrix[0][1] * matrix[2][2]) * inv,
            (matrix[0][1] * matrix[1][2] - matrix[0][2] * matrix[1][1]) * inv,
        ],
        [
            c01 * inv,
            (matrix[0][0] * matrix[2][2] - matrix[0][2] * matrix[2][0]) * inv,
            (matrix[0][2] * matrix[1][0] - matrix[0][0] * matrix[1][2]) * inv,
        ],
        [
            c02 * inv,
            (matrix[0][1] * matrix[2][0] - matrix[0][0] * matrix[2][1]) * inv,
            (matrix[0][0] * matrix[1][1] - matrix[0][1] * matrix[1][0]) * inv,
        ],
    ];
    (det, inverse)
}

/// Build a Gramian and return its determinant and adjugate inverse.
pub(crate) fn gramian_determinant_and_inverse(columns: &[[f64; 3]]) -> (f64, [[f64; 3]; 3]) {
    determinant_and_inverse(&gramian(columns))
}

/// Rows of the minimum-norm pseudoinverse `C^T (C C^T)^-1`.
pub(crate) fn pseudoinverse_rows(
    columns: &[[f64; 3]],
    gramian_inverse: &[[f64; 3]; 3],
) -> Vec<[f64; 3]> {
    columns
        .iter()
        .map(|column| {
            let mut row = [0.0_f64; 3];
            for (index, entry) in row.iter_mut().enumerate() {
                *entry = column[0] * gramian_inverse[0][index]
                    + column[1] * gramian_inverse[1][index]
                    + column[2] * gramian_inverse[2][index];
            }
            row
        })
        .collect()
}

fn first_row_cofactors(matrix: &[[f64; 3]; 3]) -> (f64, f64, f64) {
    (
        matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1],
        matrix[1][2] * matrix[2][0] - matrix[1][0] * matrix[2][2],
        matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orthogonal_columns_produce_identity_pseudoinverse() {
        let columns = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

        let (determinant, inverse) = gramian_determinant_and_inverse(&columns);
        let pseudoinverse = pseudoinverse_rows(&columns, &inverse);

        assert_eq!((determinant, pseudoinverse), (1.0, columns.to_vec()));
    }
}
