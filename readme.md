## IMU_EKF

[外部の方](https://github.com/pronenewbits)
が作成した、IMUを用いたEKFの実装をRustに移植したものです。

マイコンやros2等で使いやすいように、わかりやすいメソッドを提供しています。

## サンプルコード

```rust
use imu_ekf::ImuEKF;

fn main() {
    let mut imu_ekf = ImuEKF::new();

    loop {
        // TODO: センサーから加速度と角速度を取得する処理をここに書いてください。
        // 例:
        // let ax_m_s2 = ...;
        // let ay_m_s2 = ...;
        // let az_m_s2 = ...;
        // let gx_deg_s = ...;
        // let gy_deg_s = ...;
        // let gz_deg_s = ...;

        // 加速度: [x, y, z] の順で指定します。
        // 単位は m/s^2 を想定しています。
        // 内部では正規化して使うため、全軸で同じ単位であれば g 単位でも利用できます。
        let accel = [0.0, 0.0, 9.80665];

        // ジャイロ: [x, y, z] の順で指定します。
        // 単位は deg/s です。
        let gyro = [0.0, 0.0, 0.0];

        if imu_ekf.update(accel, gyro) {
            // 戻り値は [roll, pitch, yaw] の順です。
            // 単位は deg です。
            let attitude = imu_ekf.getdata();
            println!(
                "roll: {} deg, pitch: {} deg, yaw: {} deg",
                attitude[0], attitude[1], attitude[2]
            );
        }
    }
}
```

## 設定

デフォルトではサンプリング周期を `1.0 / 256.0` 秒として動作します。
サンプリング周波数やノイズ共分散を変えたい場合は、`ImuEkfConfig` を指定して初期化します。

```rust
use imu_ekf::{ImuEKF, ImuEkfConfig};

fn main() {
    let config = ImuEkfConfig {
        // 例: 100 Hz の IMU を使う場合
        sample_time_sec: 1.0 / 100.0,

        // 初期推定誤差共分散
        initial_estimate_covariance: 10.0,

        // プロセスノイズ共分散
        process_noise_covariance: 1e-4,

        // 観測ノイズ共分散
        measurement_noise_covariance: 0.01,
    };

    let mut imu_ekf = ImuEKF::new_with_config(config);

    // 以降は ImuEKF::new() で作った場合と同じように update() を呼びます。
    let accel = [0.0, 0.0, 9.80665];
    let gyro = [0.0, 0.0, 0.0];
    imu_ekf.update(accel, gyro);
}
```

設定値を一部だけ変更したい場合は、`Default` を使うと便利です。

```rust
use imu_ekf::{ImuEKF, ImuEkfConfig};

let config = ImuEkfConfig {
    sample_time_sec: 1.0 / 400.0,
    ..ImuEkfConfig::default()
};

let imu_ekf = ImuEKF::new_with_config(config);
```

## クレジット

### プログラムについて

[元のライブラリ](https://github.com/pronenewbits/Embedded_EKF_Library)
と同様に`CC0-1.0`ライセンスで公開しています。

### テストデータについて

適当なsin波を加速度と角速度のセンサーデータとして生成し、EKFの出力が正しいかを確認するテストコードを用意しています。