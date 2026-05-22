use crate::attitude_model::{
    calc_measurement_jacobian, calc_state_jacobian, predict_measurement, predict_state,
};
use crate::config::{MEASUREMENT_LEN, STATE_LEN};
use crate::matrix::Matrix;

pub struct Ekf {
    pub x_est: Matrix,
    sample_time_sec: f32,
    p: Matrix,
    f: Matrix,
    h: Matrix,
    y_est: Matrix,
    q: Matrix,
    r: Matrix,
    s: Matrix,
    gain: Matrix,
}

impl Ekf {
    pub fn new(x_init: Matrix, sample_time_sec: f32, p: Matrix, q: Matrix, r: Matrix) -> Self {
        Self {
            x_est: x_init,
            sample_time_sec,
            p,
            f: Matrix::new(STATE_LEN, STATE_LEN),
            h: Matrix::new(MEASUREMENT_LEN, STATE_LEN),
            y_est: Matrix::new(MEASUREMENT_LEN, 1),
            q,
            r,
            s: Matrix::new(MEASUREMENT_LEN, MEASUREMENT_LEN),
            gain: Matrix::new(STATE_LEN, MEASUREMENT_LEN),
        }
    }

    pub fn reset(&mut self, x_init: Matrix, sample_time_sec: f32, p: Matrix, q: Matrix, r: Matrix) {
        self.x_est = x_init;
        self.sample_time_sec = sample_time_sec;
        self.p = p;
        self.q = q;
        self.r = r;
    }

    pub fn update(&mut self, measurement: &Matrix, input: &Matrix) -> bool {
        self.f = calc_state_jacobian(&self.x_est, input, self.sample_time_sec);
        self.x_est = predict_state(&self.x_est, input, self.sample_time_sec);

        self.p = self.f.mul(&self.p).mul(&self.f.transpose()).add(&self.q);

        self.h = calc_measurement_jacobian(&self.x_est);
        self.s = self.h.mul(&self.p).mul(&self.h.transpose()).add(&self.r);

        self.gain = self.p.mul(&self.h.transpose()).mul(&self.s.inverse());
        if !self.gain.is_valid() {
            return false;
        }

        self.y_est = predict_measurement(&self.x_est);
        self.x_est = self
            .x_est
            .add(&self.gain.mul(&measurement.sub(&self.y_est)));

        self.p = Matrix::identity(STATE_LEN)
            .sub(&self.gain.mul(&self.h))
            .mul(&self.p);

        true
    }
}
