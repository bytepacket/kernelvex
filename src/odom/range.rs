//! Distance-sensor readings and known-field wall geometry.
//!
//! The ray model predicts the first rectangular field boundary visible from a
//! mounted sensor. It does not associate arbitrary objects with field walls;
//! [`RangeObservation::update_estimate`] gates freshness, confidence, wall
//! association, and normalized innovation before applying a correction.

use crate::odom::estimate::{
    EstimatorError, PoseEstimate, ScalarUpdateDiagnostics, ScalarUpdateOutcome,
};
use crate::odom::pose::Pose;
use crate::util::si::{QAngle, QLength};
use crate::Vec2;
use nalgebra::Vector3;
use std::time::{Duration, Instant};
use vexide::smart::distance::{DistanceObjectError, DistanceSensor};

const V5_DISTANCE_MIN_MM: f64 = 20.0;
const V5_DISTANCE_MAX_MM: f64 = 2000.0;
const RAY_EPSILON: f64 = 1e-9;

/// A validated reading from a VEX V5 Distance Sensor.
#[derive(Debug, Clone, Copy)]
pub struct RangeObservation {
    distance: QLength,
    confidence: f64,
    read_at: Instant,
}

impl RangeObservation {
    /// Validates and creates an observation from the VEX API's millimeter value.
    ///
    /// A missing object is represented by `None` from `DistanceSensor::object`
    /// and should not be converted into a zero-distance observation.
    pub fn from_millimeters(
        distance_mm: f64,
        confidence: f64,
        read_at: Instant,
    ) -> Result<Self, RangeObservationError> {
        if !distance_mm.is_finite()
            || !(V5_DISTANCE_MIN_MM..=V5_DISTANCE_MAX_MM).contains(&distance_mm)
        {
            return Err(RangeObservationError::OutOfRange);
        }
        if !confidence.is_finite() || !(0.0..=1.0).contains(&confidence) {
            return Err(RangeObservationError::InvalidConfidence);
        }

        Ok(Self {
            distance: QLength::from_meters(distance_mm / 1000.0),
            confidence,
            read_at,
        })
    }

    /// Returns measured range from the sensor face.
    pub const fn distance(&self) -> QLength {
        self.distance
    }

    /// Returns Vexide's confidence value in the range `[0, 1]`.
    pub const fn confidence(&self) -> f64 {
        self.confidence
    }

    /// Returns when Vexide's latest sensor value was read by this program.
    ///
    /// Vexide does not expose the sensor's hardware sample timestamp, so this
    /// is not proof that the underlying measurement itself is new.
    pub const fn read_at(&self) -> Instant {
        self.read_at
    }

    /// Returns whether this program read the observation within `max_age`.
    ///
    /// This checks the age of the software read time, not the age of the
    /// Distance Sensor's internal sample.
    pub fn is_fresh_at(&self, now: Instant, max_age: Duration) -> bool {
        now.checked_duration_since(self.read_at)
            .is_some_and(|age| age <= max_age)
    }

    /// Returns measured minus predicted wall range.
    pub fn residual_to(&self, prediction: WallRangePrediction) -> QLength {
        self.distance - prediction.distance
    }

    /// Checks the range against a caller-selected wall-association tolerance.
    pub fn matches_wall(&self, prediction: WallRangePrediction, tolerance: QLength) -> bool {
        let tolerance_m = tolerance.as_meters();
        tolerance_m.is_finite()
            && tolerance_m >= 0.0
            && self.residual_to(prediction).as_meters().abs() <= tolerance_m
    }

    /// Applies a gated scalar EKF correction using the predicted rectangular-field wall.
    ///
    /// The observation must be fresh, meet the configured confidence threshold,
    /// and agree with the predicted wall range within the association tolerance.
    /// Configure measurement variance from sensor calibration; it is expressed
    /// in square meters.
    pub fn update_estimate(
        &self,
        estimate: PoseEstimate,
        mount: RangeSensorMount,
        field: FieldBounds,
        now: Instant,
        config: RangeUpdateConfig,
    ) -> Result<RangeUpdateOutcome, RangeUpdateError> {
        if !self.is_fresh_at(now, config.max_age) {
            return Err(RangeUpdateError::StaleObservation);
        }
        if self.confidence < config.minimum_confidence {
            return Err(RangeUpdateError::LowConfidence);
        }

        let prediction = predict_wall_range(estimate.pose(), mount, field)
            .ok_or(RangeUpdateError::NoWallPrediction)?;
        if prediction.next_wall_distance.is_some_and(|next_distance| {
            (next_distance - prediction.distance).as_meters()
                <= config.association_tolerance.as_meters()
        }) {
            return Err(RangeUpdateError::AmbiguousWallAssociation);
        }
        if !self.matches_wall(prediction, config.association_tolerance) {
            return Err(RangeUpdateError::WallMismatch);
        }

        let outcome = estimate
            .update_scalar(
                self.distance.as_meters(),
                prediction.distance.as_meters(),
                prediction.jacobian,
                config.measurement_variance,
                config.max_normalized_innovation_squared,
            )
            .map_err(RangeUpdateError::Estimator)?;

        Ok(match outcome {
            ScalarUpdateOutcome::Accepted {
                estimate,
                diagnostics,
            } => RangeUpdateOutcome::Accepted {
                estimate,
                diagnostics: RangeUpdateDiagnostics::new(prediction, diagnostics),
            },
            ScalarUpdateOutcome::Rejected { diagnostics } => RangeUpdateOutcome::Rejected {
                diagnostics: RangeUpdateDiagnostics::new(prediction, diagnostics),
            },
        })
    }
}

/// Quality, association, and noise thresholds for applying a range observation.
///
/// The association tolerance bounds both the range residual and the separation
/// required between the nearest and next candidate wall.
#[derive(Debug, Clone, Copy)]
pub struct RangeUpdateConfig {
    max_age: Duration,
    minimum_confidence: f64,
    association_tolerance: QLength,
    measurement_variance: f64,
    max_normalized_innovation_squared: f64,
}

impl RangeUpdateConfig {
    /// Creates a range-update configuration using caller-calibrated measurement noise.
    pub fn new(
        max_age: Duration,
        minimum_confidence: f64,
        association_tolerance: QLength,
        measurement_variance: f64,
        max_normalized_innovation_squared: f64,
    ) -> Result<Self, RangeUpdateError> {
        if !minimum_confidence.is_finite() || !(0.0..=1.0).contains(&minimum_confidence) {
            return Err(RangeUpdateError::InvalidConfidenceThreshold);
        }
        if !association_tolerance.as_meters().is_finite() || association_tolerance.as_meters() < 0.0
        {
            return Err(RangeUpdateError::InvalidAssociationTolerance);
        }
        if !measurement_variance.is_finite() || measurement_variance <= 0.0 {
            return Err(RangeUpdateError::Estimator(
                EstimatorError::InvalidMeasurementVariance,
            ));
        }
        if !max_normalized_innovation_squared.is_finite()
            || max_normalized_innovation_squared <= 0.0
        {
            return Err(RangeUpdateError::Estimator(
                EstimatorError::InvalidInnovationGate,
            ));
        }

        Ok(Self {
            max_age,
            minimum_confidence,
            association_tolerance,
            measurement_variance,
            max_normalized_innovation_squared,
        })
    }
}

/// A quality gate or estimator failure while applying a range observation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangeUpdateError {
    /// The configured minimum confidence is outside `[0, 1]`.
    InvalidConfidenceThreshold,
    /// The configured association tolerance is negative or non-finite.
    InvalidAssociationTolerance,
    /// The observation is older than the configured maximum age.
    StaleObservation,
    /// The observation confidence is below the configured threshold.
    LowConfidence,
    /// No rectangular field wall is predicted along the sensor ray.
    NoWallPrediction,
    /// The tracking rig has no covariance estimate to correct.
    CovarianceUnavailable,
    /// Two candidate walls are too close in range to associate unambiguously.
    AmbiguousWallAssociation,
    /// The measured range is inconsistent with the predicted wall.
    WallMismatch,
    /// The scalar update rejected its numeric inputs or covariance.
    Estimator(EstimatorError),
}

/// Innovation diagnostics for a range observation update.
#[derive(Debug, Clone, Copy)]
pub struct RangeUpdateDiagnostics {
    /// The wall associated with the measurement and its predicted range.
    pub prediction: WallRangePrediction,
    /// Measured minus predicted range, in meters.
    pub innovation: QLength,
    /// Innovation variance, in square meters.
    pub innovation_variance: f64,
    /// Squared normalized innovation used by the statistical gate.
    pub normalized_innovation_squared: f64,
}

impl RangeUpdateDiagnostics {
    fn new(prediction: WallRangePrediction, diagnostics: ScalarUpdateDiagnostics) -> Self {
        Self {
            prediction,
            innovation: QLength::from_meters(diagnostics.innovation),
            innovation_variance: diagnostics.innovation_variance,
            normalized_innovation_squared: diagnostics.normalized_innovation_squared,
        }
    }
}

/// Result of applying a freshness-, confidence-, association-, and NIS-gated range update.
#[derive(Debug, Clone, Copy)]
pub enum RangeUpdateOutcome {
    /// The observation passed all gates and corrected the pose estimate.
    Accepted {
        estimate: PoseEstimate,
        diagnostics: RangeUpdateDiagnostics,
    },
    /// The wall association passed, but the normalized innovation exceeded its gate.
    Rejected { diagnostics: RangeUpdateDiagnostics },
}

/// A range observation is outside sensor limits or contains invalid confidence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangeObservationError {
    /// VEX V5 Distance Sensor readings are specified from 20 mm through 2000 mm.
    OutOfRange,
    /// Confidence must be a finite value between zero and one.
    InvalidConfidence,
}

/// Thin Vexide adapter that timestamps and validates distance readings.
pub struct DistanceSensorReader {
    sensor: DistanceSensor,
}

impl DistanceSensorReader {
    /// Wraps an already configured Vexide Distance Sensor.
    pub const fn new(sensor: DistanceSensor) -> Self {
        Self { sensor }
    }

    /// Reads the latest object, returning `Ok(None)` when no object is detected.
    ///
    /// VEX readings update around every 33 ms and Vexide exposes no hardware
    /// sample timestamp; polling more quickly does not imply a new measurement.
    pub fn read(&self) -> Result<Option<RangeObservation>, DistanceReadError> {
        let Some(object) = self.sensor.object().map_err(DistanceReadError::Sensor)? else {
            return Ok(None);
        };

        let sampled_at = Instant::now();
        RangeObservation::from_millimeters(
            object.distance as f64,
            object.confidence as f64,
            sampled_at,
        )
        .map(Some)
        .map_err(DistanceReadError::InvalidObservation)
    }
}

/// Error while obtaining or validating a Vexide distance reading.
#[derive(Debug)]
pub enum DistanceReadError {
    /// Vexide could not read the sensor.
    Sensor(DistanceObjectError),
    /// The sensor returned values outside the documented measurement domain.
    InvalidObservation(RangeObservationError),
}

/// Sensor translation and yaw relative to the robot center.
#[derive(Debug, Clone, Copy)]
pub struct RangeSensorMount {
    offset_x: QLength,
    offset_y: QLength,
    yaw: QAngle,
}

impl RangeSensorMount {
    /// Creates a sensor mount from robot-center offsets and sensor-facing yaw.
    pub fn new(
        offset_x: QLength,
        offset_y: QLength,
        yaw: QAngle,
    ) -> Result<Self, RangeGeometryError> {
        if !offset_x.as_meters().is_finite()
            || !offset_y.as_meters().is_finite()
            || !yaw.as_radians().is_finite()
        {
            return Err(RangeGeometryError::NonFiniteGeometry);
        }

        Ok(Self {
            offset_x,
            offset_y,
            yaw,
        })
    }
}

/// Axis-aligned field boundaries in the same coordinate frame as [`Pose`].
#[derive(Debug, Clone, Copy)]
pub struct FieldBounds {
    min_x: QLength,
    max_x: QLength,
    min_y: QLength,
    max_y: QLength,
}

impl FieldBounds {
    /// Creates rectangular field bounds, requiring positive finite dimensions.
    pub fn new(
        min_x: QLength,
        max_x: QLength,
        min_y: QLength,
        max_y: QLength,
    ) -> Result<Self, RangeGeometryError> {
        let (min_x_m, max_x_m, min_y_m, max_y_m) = (
            min_x.as_meters(),
            max_x.as_meters(),
            min_y.as_meters(),
            max_y.as_meters(),
        );
        if [min_x_m, max_x_m, min_y_m, max_y_m]
            .iter()
            .any(|value| !value.is_finite())
        {
            return Err(RangeGeometryError::NonFiniteGeometry);
        }
        if min_x_m >= max_x_m || min_y_m >= max_y_m {
            return Err(RangeGeometryError::InvalidFieldBounds);
        }

        Ok(Self {
            min_x,
            max_x,
            min_y,
            max_y,
        })
    }
}

/// A field boundary intersected by the sensor ray.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FieldWall {
    /// Minimum X boundary.
    MinX,
    /// Maximum X boundary.
    MaxX,
    /// Minimum Y boundary.
    MinY,
    /// Maximum Y boundary.
    MaxY,
}

/// Predicted distance from the sensor face to the first field-wall intersection.
#[derive(Debug, Clone, Copy)]
pub struct WallRangePrediction {
    /// First wall hit by the ray.
    pub wall: FieldWall,
    /// Predicted range from the sensor face.
    pub distance: QLength,
    /// Range to the next candidate wall along the ray, if one is in bounds.
    pub next_wall_distance: Option<QLength>,
    /// Derivative of predicted range with respect to `(x, y, heading)`.
    pub jacobian: Vector3<f64>,
}

/// Invalid field or sensor-mount geometry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangeGeometryError {
    /// Geometry contains a non-finite value.
    NonFiniteGeometry,
    /// Field bounds must have positive width and height.
    InvalidFieldBounds,
}

/// Predicts the nearest rectangular field wall hit by the sensor's central ray.
///
/// The returned range is measured from the sensor face, not the robot center.
/// `None` means the sensor origin is outside the field or the ray does not hit
/// a boundary in its forward direction.
pub fn predict_wall_range(
    pose: Pose,
    mount: RangeSensorMount,
    field: FieldBounds,
) -> Option<WallRangePrediction> {
    let position = pose.position();
    let heading = pose.heading().as_radians();
    let sensor_heading = heading + mount.yaw.as_radians();
    let (sin_heading, cos_heading) = sensor_heading.sin_cos();
    let (sin_robot, cos_robot) = heading.sin_cos();
    let origin = Vec2::new(
        position.x + cos_robot * mount.offset_x.as_meters()
            - sin_robot * mount.offset_y.as_meters(),
        position.y
            + sin_robot * mount.offset_x.as_meters()
            + cos_robot * mount.offset_y.as_meters(),
    );
    let origin_x_heading =
        -sin_robot * mount.offset_x.as_meters() - cos_robot * mount.offset_y.as_meters();
    let origin_y_heading =
        cos_robot * mount.offset_x.as_meters() - sin_robot * mount.offset_y.as_meters();
    let min_x = field.min_x.as_meters();
    let max_x = field.max_x.as_meters();
    let min_y = field.min_y.as_meters();
    let max_y = field.max_y.as_meters();

    if origin.x < min_x || origin.x > max_x || origin.y < min_y || origin.y > max_y {
        return None;
    }

    let mut closest: Option<WallRangePrediction> = None;
    let mut next_wall_distance: Option<f64> = None;
    let mut consider =
        |wall: FieldWall, distance: f64, intersection: f64, lower: f64, upper: f64| {
            if distance > RAY_EPSILON
                && intersection >= lower - RAY_EPSILON
                && intersection <= upper + RAY_EPSILON
            {
                let candidate = WallRangePrediction {
                    wall,
                    distance: QLength::from_meters(distance),
                    next_wall_distance: None,
                    jacobian: match wall {
                        FieldWall::MinX | FieldWall::MaxX => Vector3::new(
                            -1.0 / cos_heading,
                            0.0,
                            -origin_x_heading / cos_heading + distance * sin_heading / cos_heading,
                        ),
                        FieldWall::MinY | FieldWall::MaxY => Vector3::new(
                            0.0,
                            -1.0 / sin_heading,
                            -origin_y_heading / sin_heading - distance * cos_heading / sin_heading,
                        ),
                    },
                };
                if closest
                    .as_ref()
                    .is_none_or(|prediction| distance < prediction.distance.as_meters())
                {
                    next_wall_distance = closest.map(|prediction| prediction.distance.as_meters());
                    closest = Some(candidate);
                } else if next_wall_distance.is_none_or(|next| distance < next) {
                    next_wall_distance = Some(distance);
                }
            }
        };

    if cos_heading.abs() > RAY_EPSILON {
        let distance = (min_x - origin.x) / cos_heading;
        consider(
            FieldWall::MinX,
            distance,
            origin.y + distance * sin_heading,
            min_y,
            max_y,
        );
        let distance = (max_x - origin.x) / cos_heading;
        consider(
            FieldWall::MaxX,
            distance,
            origin.y + distance * sin_heading,
            min_y,
            max_y,
        );
    }
    if sin_heading.abs() > RAY_EPSILON {
        let distance = (min_y - origin.y) / sin_heading;
        consider(
            FieldWall::MinY,
            distance,
            origin.x + distance * cos_heading,
            min_x,
            max_x,
        );
        let distance = (max_y - origin.y) / sin_heading;
        consider(
            FieldWall::MaxY,
            distance,
            origin.x + distance * cos_heading,
            min_x,
            max_x,
        );
    }

    let mut prediction = closest?;
    prediction.next_wall_distance = next_wall_distance.map(QLength::from_meters);
    Some(prediction)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::odom::estimate::PoseCovariance;

    fn field() -> FieldBounds {
        FieldBounds::new(
            QLength::from_meters(0.0),
            QLength::from_meters(4.0),
            QLength::from_meters(0.0),
            QLength::from_meters(3.0),
        )
        .unwrap()
    }

    #[test]
    fn predicts_forward_wall_range_with_sensor_offset() {
        let pose = Pose::new(Vec2::new(1.0, 1.0), QAngle::from_radians(0.0));
        let mount = RangeSensorMount::new(
            QLength::from_meters(0.1),
            QLength::from_meters(0.0),
            QAngle::from_radians(0.0),
        )
        .unwrap();

        let prediction = predict_wall_range(pose, mount, field()).unwrap();

        assert_eq!(prediction.wall, FieldWall::MaxX);
        assert!((prediction.distance.as_meters() - 2.9).abs() < 1e-12);
    }

    #[test]
    fn predicts_nearest_wall_in_sensor_direction() {
        let pose = Pose::new(Vec2::new(2.0, 1.0), QAngle::from_radians(0.0));
        let mount = RangeSensorMount::new(
            QLength::from_meters(0.0),
            QLength::from_meters(0.0),
            QAngle::from_radians(core::f64::consts::FRAC_PI_2),
        )
        .unwrap();

        let prediction = predict_wall_range(pose, mount, field()).unwrap();

        assert_eq!(prediction.wall, FieldWall::MaxY);
        assert!((prediction.distance.as_meters() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn wall_range_jacobian_matches_finite_differences() {
        let mount = RangeSensorMount::new(
            QLength::from_meters(0.1),
            QLength::from_meters(0.2),
            QAngle::from_radians(0.1),
        )
        .unwrap();
        let epsilon = 1e-6;
        for (heading, expected_wall) in [(0.3, FieldWall::MaxX), (1.2, FieldWall::MaxY)] {
            let pose = Pose::new(Vec2::new(1.0, 1.0), QAngle::from_radians(heading));
            let prediction = predict_wall_range(pose, mount, field()).unwrap();
            assert_eq!(prediction.wall, expected_wall);
            let shifted_poses = [
                Pose::new(Vec2::new(1.0 + epsilon, 1.0), QAngle::from_radians(heading)),
                Pose::new(Vec2::new(1.0, 1.0 + epsilon), QAngle::from_radians(heading)),
                Pose::new(Vec2::new(1.0, 1.0), QAngle::from_radians(heading + epsilon)),
            ];
            let finite_difference = |shifted_pose| {
                (predict_wall_range(shifted_pose, mount, field())
                    .unwrap()
                    .distance
                    .as_meters()
                    - prediction.distance.as_meters())
                    / epsilon
            };

            for (index, shifted_pose) in shifted_poses.into_iter().enumerate() {
                assert!(
                    (finite_difference(shifted_pose) - prediction.jacobian[index]).abs() < 1e-5
                );
            }
        }
    }

    #[test]
    fn range_update_corrects_estimate_only_after_quality_and_association_gates() {
        let now = Instant::now();
        let estimate = PoseEstimate::new(
            Pose::new(Vec2::new(1.0, 1.0), QAngle::from_radians(0.0)),
            PoseCovariance::diagonal(0.1, 0.1, 0.01).unwrap(),
        );
        let mount = RangeSensorMount::new(
            QLength::from_meters(0.0),
            QLength::from_meters(0.0),
            QAngle::from_radians(0.0),
        )
        .unwrap();
        let field = FieldBounds::new(
            QLength::from_meters(0.0),
            QLength::from_meters(2.5),
            QLength::from_meters(0.0),
            QLength::from_meters(3.0),
        )
        .unwrap();
        let config = RangeUpdateConfig::new(
            Duration::from_millis(100),
            0.5,
            QLength::from_meters(0.1),
            0.0025,
            9.0,
        )
        .unwrap();
        let observation = RangeObservation::from_millimeters(1480.0, 0.9, now).unwrap();
        let outcome = observation
            .update_estimate(estimate, mount, field, now, config)
            .unwrap();

        let RangeUpdateOutcome::Accepted {
            estimate: corrected,
            diagnostics,
        } = outcome
        else {
            panic!("expected range observation to pass the statistical gate");
        };
        assert_eq!(diagnostics.prediction.wall, FieldWall::MaxX);
        assert!(corrected.pose().position().x > estimate.pose().position().x);
        assert!(corrected.covariance().matrix()[(0, 0)] < estimate.covariance().matrix()[(0, 0)]);

        let low_confidence = RangeObservation::from_millimeters(1480.0, 0.2, now).unwrap();
        assert_eq!(
            low_confidence
                .update_estimate(estimate, mount, field, now, config)
                .unwrap_err(),
            RangeUpdateError::LowConfidence
        );
        assert_eq!(
            observation
                .update_estimate(
                    estimate,
                    mount,
                    field,
                    now + Duration::from_millis(101),
                    config,
                )
                .unwrap_err(),
            RangeUpdateError::StaleObservation
        );
    }

    #[test]
    fn range_update_rejects_ambiguous_corner_wall_association() {
        let now = Instant::now();
        let estimate = PoseEstimate::new(
            Pose::new(
                Vec2::new(1.0, 1.0),
                QAngle::from_radians(core::f64::consts::FRAC_PI_4),
            ),
            PoseCovariance::diagonal(0.1, 0.1, 0.01).unwrap(),
        );
        let mount = RangeSensorMount::new(
            QLength::from_meters(0.0),
            QLength::from_meters(0.0),
            QAngle::from_radians(0.0),
        )
        .unwrap();
        let square = FieldBounds::new(
            QLength::from_meters(0.0),
            QLength::from_meters(3.0),
            QLength::from_meters(0.0),
            QLength::from_meters(3.0),
        )
        .unwrap();
        let observation = RangeObservation::from_millimeters(2000.0, 0.9, now).unwrap();
        let config = RangeUpdateConfig::new(
            Duration::from_millis(100),
            0.5,
            QLength::from_meters(0.02),
            0.0025,
            9.0,
        )
        .unwrap();

        assert_eq!(
            observation
                .update_estimate(estimate, mount, square, now, config)
                .unwrap_err(),
            RangeUpdateError::AmbiguousWallAssociation
        );
    }

    #[test]
    fn rejects_invalid_and_missing_measurements_without_zero_fallback() {
        let now = Instant::now();
        assert_eq!(
            RangeObservation::from_millimeters(0.0, 1.0, now).unwrap_err(),
            RangeObservationError::OutOfRange
        );
        assert_eq!(
            RangeObservation::from_millimeters(100.0, f64::NAN, now).unwrap_err(),
            RangeObservationError::InvalidConfidence
        );
        assert!(RangeObservation::from_millimeters(100.0, 0.8, now).is_ok());
    }

    #[test]
    fn identifies_stale_and_inconsistent_wall_observations() {
        let sampled_at = Instant::now();
        let observation = RangeObservation::from_millimeters(1000.0, 0.9, sampled_at).unwrap();
        let prediction = WallRangePrediction {
            wall: FieldWall::MaxX,
            distance: QLength::from_meters(1.005),
            next_wall_distance: None,
            jacobian: Vector3::new(-1.0, 0.0, 0.0),
        };

        assert!(observation.is_fresh_at(sampled_at, Duration::from_millis(40)));
        assert!(observation.matches_wall(prediction, QLength::from_meters(0.01)));
        assert!(!observation.matches_wall(prediction, QLength::from_meters(0.0)));
        assert!(!observation.is_fresh_at(
            sampled_at + Duration::from_millis(50),
            Duration::from_millis(40)
        ));
    }

    #[test]
    fn rejects_invalid_field_geometry() {
        let invalid = FieldBounds::new(
            QLength::from_meters(1.0),
            QLength::from_meters(1.0),
            QLength::from_meters(0.0),
            QLength::from_meters(2.0),
        );

        assert_eq!(invalid.unwrap_err(), RangeGeometryError::InvalidFieldBounds);
    }
}
