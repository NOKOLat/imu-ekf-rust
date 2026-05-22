use std::fs::File;
use std::io::Write;
use std::path::PathBuf;

use imu_ekf::{ImuEKF, ImuEkfConfig};

const STANDARD_GRAVITY: f32 = 9.80665;

fn assert_near(actual: f32, expected: f32) {
    assert!(
        (actual - expected).abs() < 1e-5,
        "actual {actual}, expected {expected}"
    );
}

#[test]
fn new_initializes_angles_to_zero() {
    let imu_ekf = ImuEKF::new();

    assert_eq!(imu_ekf.getdata(), [0.0, 0.0, 0.0]);
}

#[test]
fn update_keeps_level_attitude_for_static_gravity() {
    let mut imu_ekf = ImuEKF::new();

    assert!(imu_ekf.update([0.0, 0.0, STANDARD_GRAVITY], [0.0, 0.0, 0.0]));

    let data = imu_ekf.getdata();
    assert_near(data[0], 0.0);
    assert_near(data[1], 0.0);
    assert_near(data[2], 0.0);
}

#[test]
fn update_rejects_zero_accel_vector() {
    let mut imu_ekf = ImuEKF::new();

    assert!(!imu_ekf.update([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]));
    assert_eq!(imu_ekf.getdata(), [0.0, 0.0, 0.0]);
}

#[test]
fn update_runs_with_synthetic_imu_data() -> std::io::Result<()> {
    let config = ImuEkfConfig {
        sample_time_sec: 1.0 / 256.0,
        ..ImuEkfConfig::default()
    };
    let mut imu_ekf = ImuEKF::new_with_config(config);
    let mut min_attitude = [f32::INFINITY; 3];
    let mut max_attitude = [f32::NEG_INFINITY; 3];
    let output_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("imu_ekf_api_results.csv");
    let mut csv = File::create(output_path)?;

    writeln!(
        csv,
        "sample_index,time_sec,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z,roll_deg,pitch_deg,yaw_deg"
    )?;

    for sample_index in 0..1024 {
        let time = sample_index as f32 * config.sample_time_sec;
        let gyro = [
            12.0 * (time * 2.0).sin(),
            8.0 * (time * 1.5).cos(),
            3.0 * (time * 0.5).sin(),
        ];
        let accel = [0.15 * time.sin(), 0.10 * time.cos(), STANDARD_GRAVITY];

        assert!(
            imu_ekf.update(accel, gyro),
            "update failed at sample {sample_index}"
        );
        let attitude = imu_ekf.getdata();
        assert!(attitude.iter().all(|value| value.is_finite()));

        writeln!(
            csv,
            "{sample_index},{time},{},{},{},{},{},{},{},{},{}",
            accel[0],
            accel[1],
            accel[2],
            gyro[0],
            gyro[1],
            gyro[2],
            attitude[0],
            attitude[1],
            attitude[2]
        )?;

        for index in 0..3 {
            min_attitude[index] = min_attitude[index].min(attitude[index]);
            max_attitude[index] = max_attitude[index].max(attitude[index]);
        }
    }

    let attitude = imu_ekf.getdata();
    assert!(attitude[0].abs() <= 180.0);
    assert!(attitude[1].abs() <= 180.0);
    assert!(attitude[2].abs() <= 180.0);

    let roll_range = max_attitude[0] - min_attitude[0];
    let pitch_range = max_attitude[1] - min_attitude[1];
    assert!(
        roll_range > 1.0 || pitch_range > 1.0,
        "roll and pitch changed less than 1 degree: roll {roll_range} deg, pitch {pitch_range} deg"
    );

    Ok(())
}
