use quadcopter_core::navigation::{GotoConfig, GotoController, GotoMode, PoseSample, WaypointGoal};
use std::f64::consts::{FRAC_PI_4, PI};

fn pose(yaw: f64, sample_id: u64, received_at_sec: f64) -> PoseSample {
    PoseSample {
        x: 0.0,
        y: 0.0,
        yaw,
        sample_id,
        received_at_sec,
    }
}

#[test]
fn waypoint_modes_match_angle_and_position_boundaries() {
    let config = GotoConfig::default();
    let mut ctl = GotoController::default();
    let goal = WaypointGoal {
        x: 2.0,
        y: 0.0,
        yaw: None,
    };
    for sign in [-1.0, 1.0] {
        let edge = ctl.update(&goal, pose(sign * FRAC_PI_4, 1, 0.0), &config);
        assert_eq!(edge.mode, GotoMode::Drive);
        assert!((edge.vx - 0.4 * FRAC_PI_4.cos()).abs() < 1e-9);
        let outside = ctl.update(&goal, pose(sign * (FRAC_PI_4 + 1e-6), 1, 0.0), &config);
        assert_eq!(outside.mode, GotoMode::Align);
        assert_eq!(outside.vx, 0.0);
    }

    let mut goal = WaypointGoal {
        x: 0.4,
        y: 0.0,
        yaw: Some(0.5),
    };
    let arrived = ctl.update(&goal, pose(0.0, 1, 0.0), &config);
    assert_eq!(arrived.mode, GotoMode::Arrived);
    assert_eq!((arrived.vx, arrived.wz), (0.0, 0.0));
    goal.yaw = Some(0.500_001);
    let turn = ctl.update(&goal, pose(0.0, 1, 0.0), &config);
    assert_eq!(turn.mode, GotoMode::FinalYaw);
    assert_eq!(turn.vx, 0.0);
    assert!(turn.wz > 0.0);
}

#[test]
fn yaw_derivative_holds_on_reuse_and_resets_on_bad_data() {
    let config = GotoConfig::default();
    let goal = WaypointGoal {
        x: 2.0,
        y: 0.0,
        yaw: None,
    };
    let mut ctl = GotoController::default();
    ctl.update(&goal, pose(-0.4, 1, 0.0), &config);
    let second = ctl.update(&goal, pose(-0.3, 2, 0.1), &config);
    let held = ctl.update(&goal, pose(-0.3, 2, 0.15), &config);
    assert!((second.estimated_yaw_rate.unwrap() - 0.5).abs() < 1e-9);
    assert!((second.d_term + 0.06).abs() < 1e-9);
    assert_eq!(held.estimated_yaw_rate, second.estimated_yaw_rate);
    let third = ctl.update(&goal, pose(-0.2, 3, 0.2), &config);
    assert!((third.estimated_yaw_rate.unwrap() - 0.75).abs() < 1e-9);
    let stale = ctl.update(&goal, pose(-0.3, 4, 0.6), &config);
    assert_eq!(stale.estimated_yaw_rate, None);
    let invalid = ctl.update(&goal, pose(f64::NAN, 5, 0.7), &config);
    assert_eq!(invalid.mode, GotoMode::Invalid);
    assert_eq!((invalid.vx, invalid.wz), (0.0, 0.0));
    let after_reset = ctl.update(&goal, pose(-0.3, 6, 0.8), &config);
    assert_eq!(after_reset.estimated_yaw_rate, None);

    ctl.reset();
    ctl.update(&goal, pose(PI - 0.01, 1, 0.0), &config);
    let wrapped = ctl.update(&goal, pose(-PI + 0.01, 2, 0.1), &config);
    assert!((wrapped.estimated_yaw_rate.unwrap() - 0.1).abs() < 1e-9);
}
