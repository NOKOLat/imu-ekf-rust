const MAX_SIZE: usize = 3;
const ZERO_EPSILON: f32 = 1e-7;

#[derive(Clone, Copy)]
pub struct Matrix {
    rows: usize,
    cols: usize,
    data: [[f32; MAX_SIZE]; MAX_SIZE],
    valid: bool,
}

impl Matrix {
    pub fn new(rows: usize, cols: usize) -> Self {
        assert!(rows <= MAX_SIZE, "matrix rows must be 3 or less");
        assert!(cols <= MAX_SIZE, "matrix columns must be 3 or less");

        Self {
            rows,
            cols,
            data: [[0.0; MAX_SIZE]; MAX_SIZE],
            valid: true,
        }
    }

    pub fn invalid(rows: usize, cols: usize) -> Self {
        let mut matrix = Self::new(rows, cols);
        matrix.valid = false;
        matrix
    }

    pub fn identity(size: usize) -> Self {
        let mut matrix = Self::new(size, size);
        for index in 0..size {
            matrix.data[index][index] = 1.0;
        }
        matrix
    }

    pub fn diagonal(rows: usize, cols: usize, value: f32) -> Self {
        let mut matrix = Self::new(rows, cols);
        let len = rows.min(cols);
        for index in 0..len {
            matrix.data[index][index] = value;
        }
        matrix
    }

    pub fn is_valid(&self) -> bool {
        self.valid
    }

    pub fn get(&self, row: usize, col: usize) -> f32 {
        assert!(row < self.rows, "matrix row index is out of bounds");
        assert!(col < self.cols, "matrix column index is out of bounds");
        self.data[row][col]
    }

    pub fn set(&mut self, row: usize, col: usize, value: f32) {
        assert!(row < self.rows, "matrix row index is out of bounds");
        assert!(col < self.cols, "matrix column index is out of bounds");
        self.data[row][col] = value;
    }

    pub fn transpose(&self) -> Self {
        let mut result = Self::new(self.cols, self.rows);
        result.valid = self.valid;
        for row in 0..self.rows {
            for col in 0..self.cols {
                result.data[col][row] = self.data[row][col];
            }
        }
        result
    }

    pub fn inverse(&self) -> Self {
        if !self.valid || self.rows != self.cols {
            return Self::invalid(self.rows, self.cols);
        }

        let n = self.rows;
        let mut left = self.data;
        let mut right = Self::identity(n).data;

        for pivot_index in 0..n {
            let mut pivot_row = pivot_index;
            let mut pivot_value = left[pivot_index][pivot_index].abs();

            for (row, row_values) in left.iter().enumerate().take(n).skip(pivot_index + 1) {
                let value = row_values[pivot_index].abs();
                if value > pivot_value {
                    pivot_value = value;
                    pivot_row = row;
                }
            }

            if pivot_value <= ZERO_EPSILON {
                return Self::invalid(n, n);
            }

            if pivot_row != pivot_index {
                left.swap(pivot_index, pivot_row);
                right.swap(pivot_index, pivot_row);
            }

            let pivot = left[pivot_index][pivot_index];
            for col in 0..n {
                left[pivot_index][col] /= pivot;
                right[pivot_index][col] /= pivot;
            }

            for row in 0..n {
                if row == pivot_index {
                    continue;
                }

                let factor = left[row][pivot_index];
                for col in 0..n {
                    left[row][col] -= factor * left[pivot_index][col];
                    right[row][col] -= factor * right[pivot_index][col];
                }
            }
        }

        Self {
            rows: n,
            cols: n,
            data: right,
            valid: true,
        }
    }

    pub fn add(&self, rhs: &Self) -> Self {
        if !self.valid || !rhs.valid || self.rows != rhs.rows || self.cols != rhs.cols {
            return Self::invalid(self.rows, self.cols);
        }

        let mut result = Self::new(self.rows, self.cols);
        for row in 0..self.rows {
            for col in 0..self.cols {
                result.data[row][col] = self.data[row][col] + rhs.data[row][col];
            }
        }
        result
    }

    pub fn sub(&self, rhs: &Self) -> Self {
        if !self.valid || !rhs.valid || self.rows != rhs.rows || self.cols != rhs.cols {
            return Self::invalid(self.rows, self.cols);
        }

        let mut result = Self::new(self.rows, self.cols);
        for row in 0..self.rows {
            for col in 0..self.cols {
                result.data[row][col] = self.data[row][col] - rhs.data[row][col];
            }
        }
        result
    }

    pub fn mul(&self, rhs: &Self) -> Self {
        if !self.valid || !rhs.valid || self.cols != rhs.rows {
            return Self::invalid(self.rows, rhs.cols);
        }

        let mut result = Self::new(self.rows, rhs.cols);
        for row in 0..self.rows {
            for col in 0..rhs.cols {
                let mut sum = 0.0;
                for index in 0..self.cols {
                    sum += self.data[row][index] * rhs.data[index][col];
                }
                result.data[row][col] = sum;
            }
        }
        result
    }
}
