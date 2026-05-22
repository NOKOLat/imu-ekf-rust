use imu_ekf::ImuEKF;

fn main() {
    let mut imu_ekf = ImuEKF::new();

    imu_ekf.update([0.0, 0.0, 9.80665], [0.0, 0.0, 0.0]);

    let result = imu_ekf.getdata();
    println!(
        "roll {} deg pitch {} deg yaw {} deg",
        result[0], result[1], result[2]
    );
}
