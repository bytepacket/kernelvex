//! Distance-parameterized paths and PATH.JERRYIO v0.1 import.
//!
//! A [`Path`] stores sampled geometry and a desired linear speed at each sample.
//! Samples are indexed by cumulative arc length rather than time, so the same
//! path can be followed at different speeds or time-parameterized separately.
//!
//! PATH.JERRYIO's `path.jerryio v0.1` text export contains one or more sections
//! beginning with `#PATH-POINTS-START <name>`. Each following row contains
//! `x,y,speed[,heading]`; the editor metadata after `#PATH.JERRYIO-DATA` is
//! ignored. Positions are exported in centimeters in the VEX GPS coordinate
//! system. The speed column's unit is not encoded in the text, so import callers
//! must provide its conversion factor to meters per second. Consecutive
//! duplicate positions are collapsed, keeping the later sample's speed/heading.

use crate::odom::pose::Pose;
use crate::util::si::{QAngle, QLength, Vec2};

/// One point sampled along a path.
#[derive(Debug, Clone, Copy)]
pub struct PathPoint {
    /// Desired robot pose at this point.
    pub pose: Pose,
    /// Desired linear speed in meters per second.
    pub linear_velocity: f64,
    distance: QLength,
}

impl PathPoint {
    /// Creates a path sample. Its cumulative distance is assigned by [`Path`].
    #[inline]
    pub const fn new(pose: Pose, linear_velocity: f64) -> Self {
        Self {
            pose,
            linear_velocity,
            distance: QLength::from_meters(0.0),
        }
    }

    /// Returns this point's cumulative distance from the start of its path.
    #[inline]
    pub const fn distance(&self) -> QLength {
        self.distance
    }
}

/// A sampled geometric path, parameterized by distance from its start.
#[derive(Debug, Clone)]
pub struct Path {
    name: String,
    points: Vec<PathPoint>,
    total_length: QLength,
}

/// Invalid path data or PATH.JERRYIO export content.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PathError {
    /// A path needs at least two samples.
    TooFewPoints,
    /// A coordinate, heading, velocity, or distance was not finite.
    NonFinitePoint,
    /// The path contains consecutive samples at the same position.
    DuplicatePoint,
    /// The path name is empty.
    EmptyName,
    /// A named path section contains no point rows.
    EmptyPath,
    /// The supplied speed conversion factor must be finite and positive.
    InvalidSpeedScale,
    /// The text does not contain a PATH.JERRYIO point section.
    MissingPathSection,
    /// A PATH.JERRYIO point row or section header is malformed.
    MalformedPathFile(usize),
}

impl Path {
    /// Creates a path named `"Path"` from points in traversal order.
    pub fn try_from_points(points: Vec<PathPoint>) -> Result<Self, PathError> {
        Self::try_from_named_points("Path", points)
    }

    /// Creates a named path from points in traversal order.
    ///
    /// Cumulative distances are calculated from the sample positions.
    pub fn try_from_named_points(
        name: impl Into<String>,
        mut points: Vec<PathPoint>,
    ) -> Result<Self, PathError> {
        let name = name.into();
        if name.trim().is_empty() {
            return Err(PathError::EmptyName);
        }
        if points.len() < 2 {
            return Err(PathError::TooFewPoints);
        }

        let mut total_length = 0.0;
        for index in 0..points.len() {
            let position = points[index].pose.position();
            if !position.x.is_finite()
                || !position.y.is_finite()
                || !points[index].pose.heading().as_radians().is_finite()
                || !points[index].linear_velocity.is_finite()
            {
                return Err(PathError::NonFinitePoint);
            }

            if index > 0 {
                let previous = points[index - 1].pose.position();
                let dx = position.x - previous.x;
                let dy = position.y - previous.y;
                let segment_length = libm::sqrt(dx * dx + dy * dy);
                if !segment_length.is_finite() {
                    return Err(PathError::NonFinitePoint);
                }
                if segment_length <= f64::EPSILON {
                    return Err(PathError::DuplicatePoint);
                }
                total_length += segment_length;
                if !total_length.is_finite() {
                    return Err(PathError::NonFinitePoint);
                }
            }
            points[index].distance = QLength::from_meters(total_length);
        }

        Ok(Self {
            name,
            points,
            total_length: QLength::from_meters(total_length),
        })
    }

    /// Imports PATH.JERRYIO `path.jerryio v0.1` text exports.
    ///
    /// The export can contain multiple named paths. Coordinates are interpreted
    /// as centimeters in the VEX GPS field coordinate system. `speed_to_meters_per_second`
    /// converts one unit of the file's speed column to meters per second, since
    /// that unit is not included in the exported text.
    ///
    /// Explicit PATH.JERRYIO headings (degrees clockwise from north) are
    /// converted to Kernelvex headings (radians counterclockwise from +X).
    /// Samples without an explicit heading use the local path tangent.
    pub fn import_path_jerryio_v0_1(
        contents: &str,
        speed_to_meters_per_second: f64,
    ) -> Result<Vec<Self>, PathError> {
        if !speed_to_meters_per_second.is_finite() || speed_to_meters_per_second <= 0.0 {
            return Err(PathError::InvalidSpeedScale);
        }

        let mut paths = Vec::new();
        let mut current_name: Option<String> = None;
        let mut raw_points = Vec::new();

        let finish_path = |name: String,
                           raw_points: &mut Vec<RawPathPoint>,
                           paths: &mut Vec<Path>|
         -> Result<(), PathError> {
            if raw_points.is_empty() {
                return Err(PathError::EmptyPath);
            }
            let mut distinct_points: Vec<RawPathPoint> = Vec::with_capacity(raw_points.len());
            for point in raw_points.iter().copied() {
                if let Some(previous) = distinct_points.last_mut()
                    && previous.x_cm == point.x_cm
                    && previous.y_cm == point.y_cm
                {
                    *previous = point;
                } else {
                    distinct_points.push(point);
                }
            }
            if distinct_points.len() < 2 {
                return Err(PathError::TooFewPoints);
            }

            let mut points = Vec::with_capacity(distinct_points.len());
            for index in 0..distinct_points.len() {
                let raw = distinct_points[index];
                let heading = match raw.heading_degrees {
                    Some(heading) => QAngle::from_degrees(90.0 - heading),
                    None => inferred_heading(&distinct_points, index),
                };
                points.push(PathPoint::new(
                    Pose::new(Vec2::new(raw.x_cm * 0.01, raw.y_cm * 0.01), heading),
                    raw.speed * speed_to_meters_per_second,
                ));
            }

            paths.push(Self::try_from_named_points(name, points)?);
            raw_points.clear();
            Ok(())
        };

        for (index, line) in contents.lines().enumerate() {
            let line_number = index + 1;
            let line = line.trim();
            if line.is_empty() {
                continue;
            }
            if line.starts_with("#PATH.JERRYIO-DATA") {
                break;
            }
            if let Some(name) = line.strip_prefix("#PATH-POINTS-START ") {
                if let Some(previous_name) = current_name.take() {
                    finish_path(previous_name, &mut raw_points, &mut paths)?;
                }
                let name = name.trim();
                if name.is_empty() {
                    return Err(PathError::MalformedPathFile(line_number));
                }
                current_name = Some(name.to_owned());
                continue;
            }
            if line.starts_with('#') {
                return Err(PathError::MalformedPathFile(line_number));
            }
            if current_name.is_none() {
                return Err(PathError::MalformedPathFile(line_number));
            }

            let fields: Vec<_> = line.split(',').map(str::trim).collect();
            if !(3..=4).contains(&fields.len()) {
                return Err(PathError::MalformedPathFile(line_number));
            }
            let parse_number = |field: &str| {
                field
                    .parse::<f64>()
                    .ok()
                    .filter(|value| value.is_finite())
                    .ok_or(PathError::MalformedPathFile(line_number))
            };
            raw_points.push(RawPathPoint {
                x_cm: parse_number(fields[0])?,
                y_cm: parse_number(fields[1])?,
                speed: parse_number(fields[2])?,
                heading_degrees: fields.get(3).map(|field| parse_number(field)).transpose()?,
            });
        }

        if let Some(name) = current_name {
            finish_path(name, &mut raw_points, &mut paths)?;
        }
        if paths.is_empty() {
            return Err(PathError::MissingPathSection);
        }
        Ok(paths)
    }

    /// Returns the path name.
    #[inline]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Returns the sampled path points.
    #[inline]
    pub fn points(&self) -> &[PathPoint] {
        &self.points
    }

    /// Returns the path's total length.
    #[inline]
    pub const fn total_length(&self) -> QLength {
        self.total_length
    }

    /// Samples the path at a distance from its start, clamping to its endpoints.
    pub fn sample(&self, distance: QLength) -> Option<PathPoint> {
        let distance_m = distance.as_meters();
        if !distance_m.is_finite() {
            return None;
        }
        let first = *self.points.first()?;
        let last = *self.points.last()?;
        if distance_m <= 0.0 {
            return Some(first);
        }
        if distance_m >= self.total_length.as_meters() {
            return Some(last);
        }

        let upper_index = self
            .points
            .partition_point(|point| point.distance.as_meters() < distance_m);
        let a = self.points[upper_index - 1];
        let b = self.points[upper_index];
        let distance_a = a.distance.as_meters();
        let distance_b = b.distance.as_meters();
        let t = (distance_m - distance_a) / (distance_b - distance_a);
        let a_position = a.pose.position();
        let b_position = b.pose.position();
        let heading = interpolate_angle(a.pose.heading(), b.pose.heading(), t);

        Some(PathPoint {
            pose: Pose::new(
                Vec2::new(
                    lerp(a_position.x, b_position.x, t),
                    lerp(a_position.y, b_position.y, t),
                ),
                heading,
            ),
            linear_velocity: lerp(a.linear_velocity, b.linear_velocity, t),
            distance: QLength::from_meters(distance_m),
        })
    }
}

#[derive(Clone, Copy)]
struct RawPathPoint {
    x_cm: f64,
    y_cm: f64,
    speed: f64,
    heading_degrees: Option<f64>,
}

fn inferred_heading(points: &[RawPathPoint], index: usize) -> QAngle {
    let current = points[index];
    let (from, to) = if index == 0 {
        (current, points[index + 1])
    } else if index + 1 == points.len() {
        (points[index - 1], current)
    } else {
        (points[index - 1], points[index + 1])
    };
    QAngle::from_radians(libm::atan2(to.y_cm - from.y_cm, to.x_cm - from.x_cm))
}

fn interpolate_angle(a: QAngle, b: QAngle, t: f64) -> QAngle {
    a + (b - a).remainder(QAngle::TAU) * t
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}
