use crate::config::{INPUT_LEN, ImuEkfConfig, MEASUREMENT_LEN, STATE_LEN};
use crate::ekf::Ekf;
use crate::matrix::Matrix;

pub struct ImuEKF {
    config: ImuEkfConfig,
    state: Matrix,
    measurement: Matrix,
    input: Matrix,
    ekf_filter: Ekf,
    roll: f32,
    pitch: f32,
    yaw: f32,
}

impl ImuEKF {
    pub fn new() -> Self {
        Self::new_with_config(ImuEkfConfig::default())
    }

    pub fn new_with_config(config: ImuEkfConfig) -> Self {
        let state = Matrix::new(STATE_LEN, 1);
        let measurement = Matrix::new(MEASUREMENT_LEN, 1);
        let input = Matrix::new(INPUT_LEN, 1);
        let p_init = Matrix::diagonal(STATE_LEN, STATE_LEN, config.initial_estimate_covariance);
        let q = Matrix::diagonal(STATE_LEN, STATE_LEN, config.process_noise_covariance);
        let r = Matrix::diagonal(
            MEASUREMENT_LEN,
            MEASUREMENT_LEN,
            config.measurement_noise_covariance,
        );
        let ekf_filter = Ekf::new(state, config.sample_time_sec, p_init, q, r);

        Self {
            config,
            state,
            measurement,
            input,
            ekf_filter,
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        }
    }

    pub fn update(&mut self, accel: [f32; 3], gyro: [f32; 3]) -> bool {
        self.set_gyro_deg_s(gyro);

        if !self.set_normalized_accel(accel) {
            return false;
        }

        if !self.ekf_filter.update(&self.measurement, &self.input) {
            self.reset();
            return false;
        }

        self.save_estimated_angles();

        true
    }

    pub fn getdata(&self) -> [f32; 3] {
        [
            self.roll.to_degrees(),
            self.pitch.to_degrees(),
            self.yaw.to_degrees(),
        ]
    }

    fn set_gyro_deg_s(&mut self, gyro: [f32; 3]) {
        self.input.set(0, 0, gyro[0].to_radians());
        self.input.set(1, 0, gyro[1].to_radians());
        self.input.set(2, 0, gyro[2].to_radians());
    }

    fn set_normalized_accel(&mut self, accel: [f32; 3]) -> bool {
        let accel_norm = (accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]).sqrt();

        if accel_norm < 1e-6 {
            return false;
        }

        self.measurement.set(0, 0, accel[0] / accel_norm);
        self.measurement.set(1, 0, accel[1] / accel_norm);
        self.measurement.set(2, 0, accel[2] / accel_norm);

        true
    }

    fn save_estimated_angles(&mut self) {
        self.state = self.ekf_filter.x_est;
        self.roll = self.state.get(0, 0);
        self.pitch = self.state.get(1, 0);
        self.yaw = self.state.get(2, 0);
    }

    fn reset(&mut self) {
        self.state = Matrix::new(STATE_LEN, 1);
        let p_init = Matrix::diagonal(
            STATE_LEN,
            STATE_LEN,
            self.config.initial_estimate_covariance,
        );
        let q = Matrix::diagonal(STATE_LEN, STATE_LEN, self.config.process_noise_covariance);
        let r = Matrix::diagonal(
            MEASUREMENT_LEN,
            MEASUREMENT_LEN,
            self.config.measurement_noise_covariance,
        );
        self.ekf_filter
            .reset(self.state, self.config.sample_time_sec, p_init, q, r);
        self.roll = 0.0;
        self.pitch = 0.0;
        self.yaw = 0.0;
    }
}

impl Default for ImuEKF {
    fn default() -> Self {
        Self::new()
    }
}
