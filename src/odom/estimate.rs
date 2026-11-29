//! Pose and covariance prediction primitives for estimator implementations.
//!
//! This module provides deterministic differential-motion prediction and
//! scalar measurement updates for sensor-specific measurement models.

use crate::Vec2;
use crate::odom::pose::Pose;
use crate::util::si::{QAngle, QLength};
use nalgebra::{Matrix3, Vector3};

/// A robot-local motion increment over one odometry interval.
#[derive(Debug, Clone, Copy)]
pub struct BodyMotion {
    forward: QLength,
    lateral: QLength,
    heading_change: QAngle,
}

impl BodyMotion {
    /// Returns a zero motion increment.
    pub fn zero() -> Self {
        Self {
            forward: QLength::default(),
            lateral: QLength::default(),
            heading_change: QAngle::default(),
        }
    }

    /// Creates a local-frame motion increment.
    pub fn new(
        forward: QLength,
        lateral: QLength,
        heading_change: QAngle,
    ) -> Result<Self, EstimatorError> {
        if !forward.as_meters().is_finite()
            || !lateral.as_meters().is_finite()
            || !heading_change.as_radians().is_finite()
        {
            return Err(EstimatorError::NonFiniteInput);
        }

        Ok(Self {
            forward,
            lateral,
            heading_change,
        })
    }

    /// Returns forward travel in the robot-local frame.
    pub const fn forward(&self) -> QLength {
        self.forward
    }

    /// Returns lateral travel in the robot-local frame.
    pub const fn lateral(&self) -> QLength {
        self.lateral
    }

    /// Returns the heading change during this increment.
    pub const fn heading_change(&self) -> QAngle {
        self.heading_change
    }
}

/// Per-step process-noise variances for local forward, lateral, and heading motion.
///
/// Variances use square meters for translation and square radians for heading.
/// Values should be measured or tuned for the robot; no guessed defaults are used.
#[derive(Debug, Clone, Copy)]
pub struct MotionNoise {
    forward_variance: f64,
    lateral_variance: f64,
    heading_variance: f64,
}

impl MotionNoise {
    /// Creates per-step motion variances.
    pub fn new(
        forward_variance: f64,
        lateral_variance: f64,
        heading_variance: f64,
    ) -> Result<Self, EstimatorError> {
        let variances = [forward_variance, lateral_variance, heading_variance];
        if variances.iter().any(|value| !value.is_finite()) {
            return Err(EstimatorError::NonFiniteInput);
        }
        if variances.iter().any(|value| *value < 0.0) {
            return Err(EstimatorError::NegativeVariance);
        }

        Ok(Self {
            forward_variance,
            lateral_variance,
            heading_variance,
        })
    }
}

/// Covariance of a planar pose `(x, y, heading)`.
#[derive(Debug, Clone, Copy)]
pub struct PoseCovariance {
    matrix: Matrix3<f64>,
}

impl PoseCovariance {
    /// Returns a zero covariance matrix.
    pub fn zero() -> Self {
        Self {
            matrix: Matrix3::zeros(),
        }
    }

    /// Creates a diagonal covariance from variances in meters squared and radians squared.
    pub fn diagonal(
        x_variance: f64,
        y_variance: f64,
        heading_variance: f64,
    ) -> Result<Self, EstimatorError> {
        let variances = [x_variance, y_variance, heading_variance];
        if variances.iter().any(|value| !value.is_finite()) {
            return Err(EstimatorError::NonFiniteInput);
        }
        if variances.iter().any(|value| *value < 0.0) {
            return Err(EstimatorError::NegativeVariance);
        }

        Ok(Self {
            matrix: Matrix3::from_diagonal(&Vector3::new(x_variance, y_variance, heading_variance)),
        })
    }

    /// Returns the covariance matrix in `(x, y, heading)` order.
    pub const fn matrix(&self) -> &Matrix3<f64> {
        &self.matrix
    }
}

/// A pose estimate paired with its covariance.
#[derive(Debug, Clone, Copy)]
pub struct PoseEstimate {
    pose: Pose,
    covariance: PoseCovariance,
}

impl PoseEstimate {
    /// Creates an estimate from a pose and its covariance.
    pub const fn new(pose: Pose, covariance: PoseCovariance) -> Self {
        Self { pose, covariance }
    }

    /// Returns the estimated pose.
    pub const fn pose(&self) -> Pose {
        self.pose
    }

    /// Returns the pose covariance.
    pub const fn covariance(&self) -> PoseCovariance {
        self.covariance
    }

    /// Predicts pose and covariance from one robot-local motion increment.
    ///
    /// This performs only the odometry prediction; range or other sensor
    /// corrections are deliberately left to a separate measurement update.
    pub fn predict(self, motion: BodyMotion, noise: MotionNoise) -> Result<Self, EstimatorError> {
        let position = self.pose.position();
        let heading = self.pose.heading().as_radians();
        if !position.x.is_finite() || !position.y.is_finite() || !heading.is_finite() {
            return Err(EstimatorError::NonFiniteInput);
        }
        let delta_heading = motion.heading_change.as_radians();
        let average_heading = heading + delta_heading * 0.5;
        let (sin_heading, cos_heading) = average_heading.sin_cos();
        let forward = motion.forward.as_meters();
        let lateral = motion.lateral.as_meters();

        let dx = cos_heading * forward - sin_heading * lateral;
        let dy = sin_heading * forward + cos_heading * lateral;
        let heading_jacobian_x = -sin_heading * forward - cos_heading * lateral;
        let heading_jacobian_y = cos_heading * forward - sin_heading * lateral;

        let state_jacobian = Matrix3::new(
            1.0,
            0.0,
            heading_jacobian_x,
            0.0,
            1.0,
            heading_jacobian_y,
            0.0,
            0.0,
            1.0,
        );
        let motion_jacobian = Matrix3::new(
            cos_heading,
            -sin_heading,
            heading_jacobian_x * 0.5,
            sin_heading,
            cos_heading,
            heading_jacobian_y * 0.5,
            0.0,
            0.0,
            1.0,
        );
        let motion_covariance = Matrix3::from_diagonal(&Vector3::new(
            noise.forward_variance,
            noise.lateral_variance,
            noise.heading_variance,
        ));
        let covariance = state_jacobian * self.covariance.matrix * state_jacobian.transpose()
            + motion_jacobian * motion_covariance * motion_jacobian.transpose();

        if covariance.iter().any(|value| !value.is_finite()) {
            return Err(EstimatorError::NonFiniteInput);
        }

        Ok(Self {
            pose: Pose::new(
                Vec2::new(position.x + dx, position.y + dy),
                QAngle::from_radians(heading + delta_heading),
            ),
            covariance: PoseCovariance { matrix: covariance },
        })
    }

    /// Applies a scalar EKF measurement update with a caller-provided linearization.
    ///
    /// `measurement_variance` is in the square of the measurement's units.
    /// `max_normalized_innovation_squared` is the outlier gate (NIS). A gated
    /// measurement is reported as rejected without changing the estimate.
    pub fn update_scalar(
        self,
        measurement: f64,
        predicted_measurement: f64,
        jacobian: Vector3<f64>,
        measurement_variance: f64,
        max_normalized_innovation_squared: f64,
    ) -> Result<ScalarUpdateOutcome, EstimatorError> {
        let pose = self.pose.position();
        let heading = self.pose.heading().as_radians();
        if !measurement.is_finite()
            || !predicted_measurement.is_finite()
            || jacobian.iter().any(|value| !value.is_finite())
            || !measurement_variance.is_finite()
            || !max_normalized_innovation_squared.is_finite()
            || !pose.x.is_finite()
            || !pose.y.is_finite()
            || !heading.is_finite()
        {
            return Err(EstimatorError::NonFiniteInput);
        }
        if measurement_variance <= 0.0 {
            return Err(EstimatorError::InvalidMeasurementVariance);
        }
        if max_normalized_innovation_squared <= 0.0 {
            return Err(EstimatorError::InvalidInnovationGate);
        }

        let covariance = self.covariance.matrix;
        if covariance.iter().any(|value| !value.is_finite()) {
            return Err(EstimatorError::NonFiniteInput);
        }

        let innovation = measurement - predicted_measurement;
        let covariance_jacobian = covariance * jacobian;
        let innovation_variance = jacobian.dot(&covariance_jacobian) + measurement_variance;
        if !innovation_variance.is_finite() {
            return Err(EstimatorError::NonFiniteInput);
        }
        if innovation_variance <= 0.0 {
            return Err(EstimatorError::NonPositiveInnovationVariance);
        }

        let normalized_innovation_squared = innovation * innovation / innovation_variance;
        if !normalized_innovation_squared.is_finite() {
            return Err(EstimatorError::NonFiniteInput);
        }
        let diagnostics = ScalarUpdateDiagnostics {
            innovation,
            innovation_variance,
            normalized_innovation_squared,
        };
        if normalized_innovation_squared > max_normalized_innovation_squared {
            return Ok(ScalarUpdateOutcome::Rejected { diagnostics });
        }

        let gain = covariance_jacobian / innovation_variance;
        let corrected_state = Vector3::new(pose.x, pose.y, heading) + gain * innovation;
        let identity = Matrix3::identity();
        let correction = identity - gain * jacobian.transpose();
        let corrected_covariance = correction * covariance * correction.transpose()
            + gain * measurement_variance * gain.transpose();
        let corrected_covariance = (corrected_covariance + corrected_covariance.transpose()) * 0.5;

        if corrected_state.iter().any(|value| !value.is_finite())
            || corrected_covariance.iter().any(|value| !value.is_finite())
        {
            return Err(EstimatorError::NonFiniteInput);
        }

        Ok(ScalarUpdateOutcome::Accepted {
            estimate: Self {
                pose: Pose::new(
                    Vec2::new(corrected_state[0], corrected_state[1]),
                    QAngle::from_radians(corrected_state[2]),
                ),
                covariance: PoseCovariance {
                    matrix: corrected_covariance,
                },
            },
            diagnostics,
        })
    }
}

/// Innovation diagnostics from a scalar EKF measurement update.
#[derive(Debug, Clone, Copy)]
pub struct ScalarUpdateDiagnostics {
    /// Measured minus predicted value, in measurement units.
    pub innovation: f64,
    /// Innovation variance, in squared measurement units.
    pub innovation_variance: f64,
    /// Squared normalized innovation used by the outlier gate.
    pub normalized_innovation_squared: f64,
}

/// Result of a gated scalar EKF measurement update.
#[derive(Debug, Clone, Copy)]
pub enum ScalarUpdateOutcome {
    /// The measurement passed the gate and corrected the estimate.
    Accepted {
        estimate: PoseEstimate,
        diagnostics: ScalarUpdateDiagnostics,
    },
    /// The measurement exceeded the configured normalized-innovation gate.
    Rejected {
        diagnostics: ScalarUpdateDiagnostics,
    },
}

/// Invalid input to the pose prediction primitives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EstimatorError {
    /// A motion or covariance value was not finite.
    NonFiniteInput,
    /// A covariance or process-noise variance was negative.
    NegativeVariance,
    /// Scalar measurement variance must be finite and greater than zero.
    InvalidMeasurementVariance,
    /// The normalized-innovation gate must be finite and greater than zero.
    InvalidInnovationGate,
    /// The scalar measurement's computed innovation variance was not positive.
    NonPositiveInnovationVariance,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predicts_local_forward_motion_in_field_frame() {
        let covariance = PoseCovariance::zero();
        let estimate = PoseEstimate::new(Pose::default(), covariance);
        let motion = BodyMotion::new(
            QLength::from_meters(1.0),
            QLength::from_meters(0.0),
            QAngle::from_radians(0.0),
        )
        .unwrap();
        let noise = MotionNoise::new(0.0, 0.0, 0.0).unwrap();

        let predicted = estimate.predict(motion, noise).unwrap();

        assert!((predicted.pose().position().x - 1.0).abs() < 1e-12);
        assert!(predicted.pose().position().y.abs() < 1e-12);
    }

    #[test]
    fn heading_uncertainty_increases_position_uncertainty_during_motion() {
        let covariance = PoseCovariance::diagonal(0.0, 0.0, 0.01).unwrap();
        let estimate = PoseEstimate::new(Pose::default(), covariance);
        let motion = BodyMotion::new(
            QLength::from_meters(1.0),
            QLength::from_meters(0.0),
            QAngle::from_radians(0.0),
        )
        .unwrap();
        let noise = MotionNoise::new(0.0, 0.0, 0.0).unwrap();

        let predicted = estimate.predict(motion, noise).unwrap();

        assert!(predicted.covariance().matrix()[(1, 1)] > 0.0);
    }

    #[test]
    fn rejects_negative_process_variance() {
        assert_eq!(
            MotionNoise::new(-1.0, 0.0, 0.0).unwrap_err(),
            EstimatorError::NegativeVariance
        );
    }

    #[test]
    fn scalar_update_corrects_state_and_reduces_uncertainty() {
        let estimate = PoseEstimate::new(
            Pose::default(),
            PoseCovariance::diagonal(1.0, 0.5, 0.25).unwrap(),
        );
        let outcome = estimate
            .update_scalar(0.5, 0.0, Vector3::new(1.0, 0.0, 0.0), 0.25, 25.0)
            .unwrap();

        let ScalarUpdateOutcome::Accepted {
            estimate,
            diagnostics,
        } = outcome
        else {
            core::panic!("expected measurement to pass the NIS gate");
        };

        assert!((estimate.pose().position().x - 0.4).abs() < 1e-12);
        assert!((estimate.covariance().matrix()[(0, 0)] - 0.2).abs() < 1e-12);
        assert!((diagnostics.normalized_innovation_squared - 0.2).abs() < 1e-12);
    }

    #[test]
    fn scalar_update_gates_outliers_without_changing_the_estimate() {
        let estimate = PoseEstimate::new(
            Pose::default(),
            PoseCovariance::diagonal(1.0, 1.0, 1.0).unwrap(),
        );
        let outcome = estimate
            .update_scalar(5.0, 0.0, Vector3::new(1.0, 0.0, 0.0), 0.25, 4.0)
            .unwrap();

        let ScalarUpdateOutcome::Rejected { diagnostics } = outcome else {
            core::panic!("expected outlier to be rejected");
        };
        assert!(diagnostics.normalized_innovation_squared > 4.0);
        assert_eq!(estimate.pose().position().x, 0.0);
        assert_eq!(estimate.covariance().matrix()[(0, 0)], 1.0);
    }

    #[test]
    fn scalar_update_corrects_correlated_state_components() {
        let estimate = PoseEstimate::new(
            Pose::default(),
            PoseCovariance::diagonal(1.0, 2.0, 4.0).unwrap(),
        );
        let outcome = estimate
            .update_scalar(1.0, 0.0, Vector3::new(1.0, 2.0, -0.5), 0.5, 25.0)
            .unwrap();
        let ScalarUpdateOutcome::Accepted { estimate, .. } = outcome else {
            core::panic!("expected measurement to pass the NIS gate");
        };
        let position = estimate.pose().position();

        assert!((position.x - 1.0 / 10.5).abs() < 1e-12);
        assert!((position.y - 4.0 / 10.5).abs() < 1e-12);
        assert!((estimate.pose().heading().as_radians() + 2.0 / 10.5).abs() < 1e-12);
        assert!((estimate.covariance().matrix()[(0, 1)] + 4.0 / 10.5).abs() < 1e-12);
    }
}
