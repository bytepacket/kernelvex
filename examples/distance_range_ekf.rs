use core::time::Duration;
use kernelvex::{
    DistanceSensorReader, Encoder, FieldBounds, MotionNoise, OmniWheel, Pose, PoseCovariance,
    QAngle, QLength, RangeSensorMount, RangeUpdateConfig, RangeUpdateOutcome, TrackingRig,
    TrackingWheel, TrackingWheelOrientation,
};
use std::time::Instant;
use vexide::prelude::*;
use vexide::smart::distance::DistanceSensor;
use vexide::smart::imu::InertialSensor;
use vexide::smart::rotation::RotationSensor;
use vexide_async::time::sleep;

#[vexide::main(banner(enabled = true))]
async fn main(peripherals: Peripherals) {
    // Example wiring: IMU on 1, distance sensor on 2, tracking encoders on 3 and 4.
    // Change these ports, wheel offsets, and dimensions to match your robot.
    let mut imu = InertialSensor::new(peripherals.port_1);
    if let Err(error) = imu.calibrate().await {
        println!("IMU calibration failed: {error:?}");
        return;
    }

    let distance_sensor = DistanceSensorReader::new(DistanceSensor::new(peripherals.port_2));
    let forward_wheel = TrackingWheel::new(
        Encoder::Smart(RotationSensor::new(peripherals.port_3, Direction::Forward)),
        OmniWheel::Omni275,
        TrackingWheelOrientation::Vertical(QLength::from_meters(0.0)),
        Some(1.0),
    );
    let lateral_wheel = TrackingWheel::new(
        Encoder::Smart(RotationSensor::new(peripherals.port_4, Direction::Forward)),
        OmniWheel::Omni275,
        TrackingWheelOrientation::Horizontal(QLength::from_meters(0.0)),
        Some(1.0),
    );

    let rig = match TrackingRig::try_new(
        Pose::from((1.0, 1.0, 0.0)),
        [lateral_wheel],
        [forward_wheel],
        Some(imu),
    ) {
        Ok(rig) => rig,
        Err(error) => {
            println!("Tracking rig initialization failed: {error:?}");
            return;
        }
    };

    // These are illustrative values only; calibrate both covariance and noise
    // from your robot's encoder and sensor measurements before relying on them.
    let initial_covariance = PoseCovariance::diagonal(0.01, 0.01, 0.02)
        .expect("example covariance values must be non-negative");
    let motion_noise =
        MotionNoise::new(0.0001, 0.0001, 0.0002).expect("example noise must be non-negative");
    rig.configure_prediction(initial_covariance, motion_noise);

    let field = FieldBounds::new(
        QLength::from_meters(0.0),
        QLength::from_meters(3.6),
        QLength::from_meters(0.0),
        QLength::from_meters(3.6),
    )
    .expect("example field bounds must have positive dimensions");
    let sensor_mount = RangeSensorMount::new(
        QLength::from_meters(0.12),
        QLength::from_meters(0.0),
        QAngle::from_radians(0.0),
    )
    .expect("example sensor mount must be finite");
    let update_config = RangeUpdateConfig::new(
        Duration::from_millis(100),
        0.6,
        QLength::from_meters(0.15),
        0.0025,
        9.0,
    )
    .expect("example range-update settings must be valid");

    loop {
        match distance_sensor.read() {
            Ok(Some(observation)) => {
                match rig.apply_range_observation(
                    &observation,
                    sensor_mount,
                    field,
                    Instant::now(),
                    update_config,
                ) {
                    Ok(RangeUpdateOutcome::Accepted { diagnostics, .. }) => {
                        println!(
                            "range update accepted: wall={:?}, residual={:.3}m, pose={:?}",
                            diagnostics.prediction.wall,
                            diagnostics.innovation.as_meters(),
                            rig.pose(),
                        );
                    }
                    Ok(RangeUpdateOutcome::Rejected { diagnostics }) => {
                        println!(
                            "range update rejected by NIS gate: wall={:?}, NIS={:.2}",
                            diagnostics.prediction.wall, diagnostics.normalized_innovation_squared,
                        );
                    }
                    Err(error) => println!("range observation not applied: {error:?}"),
                }
            }
            Ok(None) => {}
            Err(error) => println!("distance sensor read failed: {error:?}"),
        }

        sleep(Duration::from_millis(40)).await;
    }
}
