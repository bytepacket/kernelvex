use kernelvex::motion::path::{Path, PathError, PathPoint};
use kernelvex::odom::pose::Pose;
use kernelvex::util::si::{QAngle, QLength, Vec2};

#[test]
fn path_computes_cumulative_distance_and_samples_by_distance() {
    let path = Path::try_from_points(vec![
        PathPoint::new(
            Pose::new(Vec2::new(0.0, 0.0), QAngle::from_degrees(0.0)),
            0.0,
        ),
        PathPoint::new(
            Pose::new(Vec2::new(1.0, 0.0), QAngle::from_degrees(0.0)),
            1.0,
        ),
        PathPoint::new(
            Pose::new(Vec2::new(1.0, 1.0), QAngle::from_degrees(90.0)),
            0.5,
        ),
    ])
    .unwrap();

    assert!((path.total_length().as_meters() - 2.0).abs() < 1e-9);
    assert!((path.points()[1].distance().as_meters() - 1.0).abs() < 1e-9);
    let sample = path.sample(QLength::from_meters(1.5)).unwrap();
    let position = sample.pose.position();
    assert!((position.x - 1.0).abs() < 1e-9);
    assert!((position.y - 0.5).abs() < 1e-9);
    assert!((sample.linear_velocity - 0.75).abs() < 1e-9);
}

#[test]
fn path_imports_path_jerryio_points_and_ignores_editor_metadata() {
    let contents = "\
#PATH-POINTS-START First route
0,0,100
100,0,80,90
#PATH-POINTS-START Second route
100,0,80
100,100,60
#PATH.JERRYIO-DATA {\"ignored\":true}";
    let paths = Path::import_path_jerryio_v0_1(contents, 0.01).unwrap();

    assert_eq!(paths.len(), 2);
    assert_eq!(paths[0].name(), "First route");
    assert!((paths[0].total_length().as_meters() - 1.0).abs() < 1e-9);
    assert!((paths[0].points()[0].linear_velocity - 1.0).abs() < 1e-9);
    assert!(
        (paths[0].points()[1].pose.heading().as_degrees()).abs() < 1e-9,
        "PATH.JERRYIO north-zero, clockwise heading 90° maps to Kernelvex +X heading 0°"
    );
    assert_eq!(paths[1].name(), "Second route");
    assert!((paths[1].points()[1].pose.heading().as_degrees() - 90.0).abs() < 1e-9);
}

#[test]
fn path_import_rejects_bad_rows_and_empty_paths() {
    assert_eq!(
        Path::import_path_jerryio_v0_1("#PATH-POINTS-START route\n0,0,1\n", 1.0).unwrap_err(),
        PathError::TooFewPoints
    );
    assert!(matches!(
        Path::import_path_jerryio_v0_1("#PATH-POINTS-START route\nbad,row\n", 1.0),
        Err(PathError::MalformedPathFile(2))
    ));
    assert_eq!(
        Path::import_path_jerryio_v0_1("#PATH-POINTS-START route\n", 1.0).unwrap_err(),
        PathError::EmptyPath
    );
    assert_eq!(
        Path::import_path_jerryio_v0_1("#PATH-POINTS-START route\n0,0,1\n1,0,1", 0.0).unwrap_err(),
        PathError::InvalidSpeedScale
    );
}

#[test]
fn path_import_collapses_duplicate_terminal_samples_and_keeps_final_speed() {
    let contents = "\
#PATH-POINTS-START Route
0,0,120
100,0,120,0
100,0,0,0
#PATH.JERRYIO-DATA {}";
    let paths = Path::import_path_jerryio_v0_1(contents, 0.01).unwrap();
    let path = &paths[0];

    assert_eq!(path.points().len(), 2);
    assert!((path.total_length().as_meters() - 1.0).abs() < 1e-9);
    assert_eq!(path.points()[1].linear_velocity, 0.0);
}

#[test]
fn path_rejects_non_finite_and_duplicate_points() {
    let non_finite = PathPoint::new(
        Pose::new(Vec2::new(f64::NAN, 0.0), QAngle::from_degrees(0.0)),
        0.0,
    );
    assert_eq!(
        Path::try_from_points(vec![non_finite, PathPoint::new(Pose::identity(), 0.0)]).unwrap_err(),
        PathError::NonFinitePoint
    );

    let point = PathPoint::new(Pose::identity(), 0.0);
    assert_eq!(
        Path::try_from_points(vec![point, point]).unwrap_err(),
        PathError::DuplicatePoint
    );
}
