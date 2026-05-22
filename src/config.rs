pub const STATE_LEN: usize = 3;
pub const MEASUREMENT_LEN: usize = 3;
pub const INPUT_LEN: usize = 3;

pub const SAMPLE_TIME_SEC: f32 = 1.0 / 256.0;

pub const INITIAL_ESTIMATE_COVARIANCE: f32 = 10.0;
pub const PROCESS_NOISE_COVARIANCE: f32 = 1e-4;
pub const MEASUREMENT_NOISE_COVARIANCE: f32 = 0.01;

#[derive(Clone, Copy, Debug)]
pub struct ImuEkfConfig {
    pub sample_time_sec: f32,
    pub initial_estimate_covariance: f32,
    pub process_noise_covariance: f32,
    pub measurement_noise_covariance: f32,
}

impl Default for ImuEkfConfig {
    fn default() -> Self {
        Self {
            sample_time_sec: SAMPLE_TIME_SEC,
            initial_estimate_covariance: INITIAL_ESTIMATE_COVARIANCE,
            process_noise_covariance: PROCESS_NOISE_COVARIANCE,
            measurement_noise_covariance: MEASUREMENT_NOISE_COVARIANCE,
        }
    }
}
