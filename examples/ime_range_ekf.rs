use core::time::Duration;
use kernelvex::{
    BodyMotion, DifferentialDrive, DistanceSensorReader, ExpoDrive, FieldBounds, MotionNoise,
    MotorGroup, OmniWheel, Pose, PoseCovariance, PoseEstimate, QAngle, QLength, RangeSensorMount,
    RangeUpdateConfig, RangeUpdateOutcome, Tank,
};
use std::time::Instant;
use vexide::prelude::*;
use vexide::smart::distance::DistanceSensor;
use vexide_async::time::sleep;

#[vexide::main(banner(enabled = true))]
async fn main(peripherals: Peripherals) {
    // Example wiring: forward/left/right distance sensors on 1/2/3 and six
    // drive motors on 6, 9-12, and 19. Set motor directions so positive
    // encoder travel means forward on both sides.
    let left_motors = MotorGroup::new([
        Motor::new(peripherals.port_11, Gearset::Blue, Direction::Reverse),
        Motor::new(peripherals.port_6, Gearset::Blue, Direction::Reverse),
        Motor::new(peripherals.port_12, Gearset::Blue, Direction::Reverse),
    ]);
    let right_motors = MotorGroup::new([
        Motor::new(peripherals.port_19, Gearset::Blue, Direction::Forward),
        Motor::new(peripherals.port_10, Gearset::Blue, Direction::Forward),
        Motor::new(peripherals.port_9, Gearset::Blue, Direction::Forward),
    ]);
    let mut drive = DifferentialDrive::new(
        left_motors,
        right_motors,
        ExpoDrive::new(1.5, 1.0, None),
        OmniWheel::Omni325,
        QLength::from_meters(0.35),
        1.0,
    );
    let front_sensor = DistanceSensorReader::new(DistanceSensor::new(peripherals.port_1));
    let left_sensor = DistanceSensorReader::new(DistanceSensor::new(peripherals.port_2));
    let right_sensor = DistanceSensorReader::new(DistanceSensor::new(peripherals.port_3));
    let controller = peripherals.primary_controller;

    // Start from a measured field pose. These covariance/noise values are
    // illustrative only; calibrate them for the robot before relying on them.
    let mut estimate = PoseEstimate::new(
        Pose::from((1.0, 1.0, 0.0)),
        PoseCovariance::diagonal(0.01, 0.01, 0.02)
            .expect("example covariance values must be non-negative"),
    );
    let motion_noise =
        MotionNoise::new(0.0001, 0.0001, 0.0002).expect("example noise must be non-negative");
    let mut previous = match drive.motion_snapshot().await {
        Ok(snapshot) => snapshot,
        Err(error) => {
            println!("Initial IME read failed: {error:?}");
            return;
        }
    };

    let field = FieldBounds::new(
        QLength::from_meters(0.0),
        QLength::from_meters(3.6),
        QLength::from_meters(0.0),
        QLength::from_meters(3.6),
    )
    .expect("example field bounds must have positive dimensions");
    // Convention: robot-local +X is forward and +Y is left. The offsets are
    // placeholders; measure each sensor's actual center from the robot origin.
    let front_mount = RangeSensorMount::new(
        QLength::from_meters(0.12),
        QLength::from_meters(0.0),
        QAngle::from_radians(0.0),
    )
    .expect("example front sensor mount must be finite");
    let left_mount = RangeSensorMount::new(
        QLength::from_meters(0.0),
        QLength::from_meters(0.12),
        QAngle::from_degrees(90.0),
    )
    .expect("example left sensor mount must be finite");
    let right_mount = RangeSensorMount::new(
        QLength::from_meters(0.0),
        QLength::from_meters(-0.12),
        QAngle::from_degrees(-90.0),
    )
    .expect("example right sensor mount must be finite");
    let update_config = RangeUpdateConfig::new(
        Duration::from_millis(100),
        0.6,
        QLength::from_meters(0.15),
        0.0025,
        9.0,
    )
    .expect("example range-update settings must be valid");

    loop {
        let state = match controller.state() {
            Ok(state) => state,
            Err(error) => {
                println!("Controller read failed: {error:?}");
                if let Err(stop_error) = drive.drive_tank(0.0, 0.0).await {
                    println!("Could not stop drivetrain: {stop_error:?}");
                }
                sleep(Duration::from_millis(40)).await;
                continue;
            }
        };
        if let Err(error) = drive
            .drive_tank(state.left_stick.y(), state.right_stick.y())
            .await
        {
            println!("Drive command failed: {error:?}");
        }

        match drive.motion_snapshot().await {
            Ok(current) => {
                match current.delta_since(previous) {
                    Ok(delta) => match delta.heading_change(drive.width()) {
                        Ok(heading_change) => {
                            let motion = BodyMotion::new(
                                delta.forward_travel(),
                                QLength::from_meters(0.0),
                                heading_change,
                            );
                            match motion.and_then(|motion| estimate.predict(motion, motion_noise)) {
                                Ok(predicted) => estimate = predicted,
                                Err(error) => println!("IME odometry prediction failed: {error:?}"),
                            }
                        }
                        Err(error) => println!("IME heading estimate failed: {error:?}"),
                    },
                    Err(error) => println!("IME snapshot interval invalid: {error:?}"),
                }
                previous = current;
            }
            Err(error) => println!("IME read failed: {error:?}"),
        }

        for (name, sensor, mount) in [
            ("front", &front_sensor, front_mount),
            ("left", &left_sensor, left_mount),
            ("right", &right_sensor, right_mount),
        ] {
            match sensor.read() {
                Ok(Some(observation)) => {
                    match observation.update_estimate(
                        estimate,
                        mount,
                        field,
                        Instant::now(),
                        update_config,
                    ) {
                        Ok(RangeUpdateOutcome::Accepted {
                            estimate: corrected,
                            diagnostics,
                        }) => {
                            estimate = corrected;
                            println!(
                                "{name} range accepted: wall={:?}, residual={:.3}m, pose={:?}",
                                diagnostics.prediction.wall,
                                diagnostics.innovation.as_meters(),
                                estimate.pose(),
                            );
                        }
                        Ok(RangeUpdateOutcome::Rejected { diagnostics }) => {
                            println!(
                                "{name} range rejected by NIS gate: wall={:?}, NIS={:.2}",
                                diagnostics.prediction.wall,
                                diagnostics.normalized_innovation_squared,
                            );
                        }
                        Err(error) => {
                            println!("{name} range observation not applied: {error:?}")
                        }
                    }
                }
                Ok(None) => {}
                Err(error) => println!("{name} distance sensor read failed: {error:?}"),
            }
        }

        sleep(Duration::from_millis(40)).await;
    }
}
