use crate::config::{MEASUREMENT_LEN, STATE_LEN};
use crate::matrix::Matrix;

pub fn predict_state(current_state: &Matrix, input: &Matrix, sample_time_sec: f32) -> Matrix {
    let phi = current_state.get(0, 0);
    let theta = current_state.get(1, 0);
    let psi = current_state.get(2, 0);

    let p = input.get(0, 0);
    let q = input.get(1, 0);
    let r = input.get(2, 0);

    let cos_phi = phi.cos();
    let sin_phi = phi.sin();
    let cos_theta = theta.cos();
    let sin_theta = theta.sin();
    let tan_theta = sin_theta / cos_theta;
    let cos_theta_inv = if cos_theta.abs() < 1e-6 {
        1e6
    } else {
        1.0 / cos_theta
    };

    let phi_dot = p + q * sin_phi * tan_theta + r * cos_phi * tan_theta;
    let theta_dot = q * cos_phi - r * sin_phi;
    let psi_dot = q * sin_phi * cos_theta_inv + r * cos_phi * cos_theta_inv;

    let mut next_state = Matrix::new(STATE_LEN, 1);
    next_state.set(0, 0, phi + phi_dot * sample_time_sec);
    next_state.set(1, 0, theta + theta_dot * sample_time_sec);
    next_state.set(2, 0, psi + psi_dot * sample_time_sec);

    normalize_angles(&mut next_state);
    next_state
}

pub fn predict_measurement(state: &Matrix) -> Matrix {
    let phi = state.get(0, 0);
    let theta = state.get(1, 0);

    let cos_phi = phi.cos();
    let sin_phi = phi.sin();
    let cos_theta = theta.cos();
    let sin_theta = theta.sin();

    let mut measurement = Matrix::new(MEASUREMENT_LEN, 1);
    measurement.set(0, 0, -sin_theta);
    measurement.set(1, 0, sin_phi * cos_theta);
    measurement.set(2, 0, cos_phi * cos_theta);
    measurement
}

pub fn calc_state_jacobian(state: &Matrix, input: &Matrix, sample_time_sec: f32) -> Matrix {
    let phi = state.get(0, 0);
    let theta = state.get(1, 0);

    let q = input.get(1, 0);
    let r = input.get(2, 0);

    let cos_phi = phi.cos();
    let sin_phi = phi.sin();
    let cos_theta = theta.cos();
    let sin_theta = theta.sin();
    let tan_theta = sin_theta / cos_theta;
    let sec_theta = 1.0 / cos_theta;

    let mut jacobian = Matrix::new(STATE_LEN, STATE_LEN);
    jacobian.set(0, 0, 1.0);
    jacobian.set(
        0,
        1,
        (q * cos_phi - r * sin_phi) * tan_theta * sample_time_sec,
    );
    jacobian.set(0, 2, 0.0);

    jacobian.set(1, 0, -(q * sin_phi + r * cos_phi) * sample_time_sec);
    jacobian.set(1, 1, 1.0);
    jacobian.set(1, 2, 0.0);

    jacobian.set(
        2,
        0,
        (q * cos_phi - r * sin_phi) * sec_theta * sample_time_sec,
    );
    jacobian.set(
        2,
        1,
        (q * sin_phi + r * cos_phi) * sin_theta * sec_theta * sec_theta * sample_time_sec,
    );
    jacobian.set(2, 2, 1.0);

    jacobian
}

pub fn calc_measurement_jacobian(state: &Matrix) -> Matrix {
    let phi = state.get(0, 0);
    let theta = state.get(1, 0);

    let cos_phi = phi.cos();
    let sin_phi = phi.sin();
    let cos_theta = theta.cos();
    let sin_theta = theta.sin();

    let mut jacobian = Matrix::new(MEASUREMENT_LEN, STATE_LEN);
    jacobian.set(0, 0, 0.0);
    jacobian.set(0, 1, -cos_theta);
    jacobian.set(0, 2, 0.0);

    jacobian.set(1, 0, cos_phi * cos_theta);
    jacobian.set(1, 1, -sin_phi * sin_theta);
    jacobian.set(1, 2, 0.0);

    jacobian.set(2, 0, -sin_phi * cos_theta);
    jacobian.set(2, 1, -cos_phi * sin_theta);
    jacobian.set(2, 2, 0.0);

    jacobian
}

fn normalize_angles(state: &mut Matrix) {
    for index in 0..STATE_LEN {
        while state.get(index, 0) > std::f32::consts::PI {
            let value = state.get(index, 0) - 2.0 * std::f32::consts::PI;
            state.set(index, 0, value);
        }
        while state.get(index, 0) < -std::f32::consts::PI {
            let value = state.get(index, 0) + 2.0 * std::f32::consts::PI;
            state.set(index, 0, value);
        }
    }
}
