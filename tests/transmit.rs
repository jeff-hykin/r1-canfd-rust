//! Byte-exact checks of every command encoder against the frames other senders put on the bus in the capture.
//!
//! Every command ID carries one constant payload for the whole 20 s. Where the vendor's inputs can be rebuilt from
//! first principles (chassis: zero twist; grippers: opening 0 / 100 with the vendor gains) the whole send path runs
//! from those inputs. Where they cannot (arm and torso targets came from the WIM RT node), each value is rebuilt as
//! the middle of the bin that produced its raw count, and the encoder must reproduce the bytes from it.

use std::collections::BTreeMap;

use r1_canfd::arm::Side;
use r1_canfd::candump;
use r1_canfd::encode::{encode_arm, encode_torso, ArmJointTarget, TorsoJointTarget};
use r1_canfd::frame::Frame;

const CAPTURE: &str = include_str!("fixtures/can0_20s_20261125T203928Z.log");

fn frames() -> Vec<Frame> {
    candump::parse_str(CAPTURE).unwrap().into_iter().map(|line| line.frame).collect()
}

/// Every distinct payload per ID with its count.
fn payloads(id: u32) -> BTreeMap<Vec<u8>, usize> {
    let mut seen = BTreeMap::new();
    for frame in frames().into_iter().filter(|frame| frame.id == id) {
        *seen.entry(frame.data).or_insert(0) += 1;
    }
    seen
}

/// The one payload an ID carried for the whole capture.
fn constant_payload(id: u32) -> Vec<u8> {
    let seen = payloads(id);
    assert_eq!(seen.len(), 1, "0x{id:03x} is not constant: {seen:?}");
    seen.into_keys().next().unwrap()
}

/// The middle of the truncation bin of `raw` counts: values in it truncate toward zero back to `raw`.
fn mid_bin(raw: i32, scale: f32) -> f32 {
    (raw as f32 + 0.5 * (raw.signum() as f32)) / scale
}

fn sign_magnitude(raw: u16) -> i32 {
    let magnitude = i32::from(raw & 0x7FF);
    if raw & 0x800 != 0 {
        -magnitude
    } else {
        magnitude
    }
}

#[test]
fn arm_commands_reencode_byte_for_byte() {
    for (id, side) in [(0x050, Side::Left), (0x060, Side::Right)] {
        let captured = constant_payload(id);
        let joints: [ArmJointTarget; 7] = std::array::from_fn(|joint| {
            let b = &captured[8 * joint..8 * joint + 8];
            let position = i32::from(i16::from_be_bytes([b[0], b[1]]));
            let velocity = sign_magnitude((u16::from(b[2]) << 4) | u16::from(b[3] >> 4));
            let kp = (u16::from(b[3] & 0xF) << 8) | u16::from(b[4]);
            let kd = (u16::from(b[5]) << 4) | u16::from(b[6] >> 4);
            let torque = sign_magnitude((u16::from(b[6] & 0xF) << 8) | u16::from(b[7]));
            ArmJointTarget {
                position_rad: mid_bin(position, 4777.0),
                velocity_rad_s: mid_bin(velocity, 250.0),
                kp: f32::from(kp) + 0.5,
                kd: f32::from(kd) + 0.5,
                torque_nm: mid_bin(torque, 20.0),
            }
        });
        // the hold pattern PROTOCOL.md describes: kp 2, kd 25, v 0.4 rad/s on every joint
        assert!(joints.iter().all(|joint| joint.kp == 2.5 && joint.kd == 25.5), "{joints:?}");
        let frame = encode_arm(side, &joints);
        assert_eq!(frame.id, id);
        assert_eq!(frame.data, captured, "0x{id:03x}");
    }
}

#[test]
fn torso_command_reencodes_byte_for_byte() {
    let captured = constant_payload(0x041);
    let joints: [TorsoJointTarget; 4] = std::array::from_fn(|joint| {
        let word = |offset: usize| i32::from(i16::from_be_bytes([captured[offset], captured[offset + 1]]));
        TorsoJointTarget {
            position_rad: mid_bin(word(4 * joint), 10000.0),
            velocity_rad_s: mid_bin(word(4 * joint + 2), 3000.0),
        }
    });
    assert_eq!(encode_torso(&joints).data, captured);
}

/// Replay the capture's feedback through every commander with the inputs the vendor stack had: chassis parked with
/// zero twist under the gatekeeper, left gripper commanded closed (0), right open (100). Ticks follow the vendor
/// loops on the capture's own clock: chassis every 20 ms, grippers every 2 ms.
#[test]
fn whole_send_path_reproduces_the_captured_chassis_and_gripper_frames() {
    use r1_canfd::commander::{ChassisAuthority, Commanders};
    use r1_canfd::swerve::Twist;

    let chassis = constant_payload(0x031);
    let left = constant_payload(0x051);
    let right = constant_payload(0x061);
    let mut commanders = Commanders::new(ChassisAuthority::Gatekeeper, false);
    commanders.chassis.set_twist(Twist::default());
    commanders.left_gripper.set(0.0);
    commanders.right_gripper.set(100.0);
    let (mut next_chassis_ns, mut next_gripper_ns) = (0u64, 0u64);
    let mut sent = Vec::new();
    for frame in frames() {
        commanders.on_frame(&frame);
        if frame.timestamp_ns >= next_gripper_ns {
            commanders.tick_grippers(&mut sent);
            next_gripper_ns = frame.timestamp_ns + 2_000_000;
        }
        if frame.timestamp_ns >= next_chassis_ns {
            commanders.tick_chassis(&mut sent);
            next_chassis_ns = frame.timestamp_ns + 20_000_000;
        }
    }
    let count = |id: u32| sent.iter().filter(|frame| frame.id == id).count();
    println!("sent 0x031 {} 0x051 {} 0x061 {}", count(0x031), count(0x051), count(0x061));
    assert!(
        count(0x031) > 900 && count(0x051) > 5000 && count(0x061) > 5000,
        "{} {} {}",
        count(0x031),
        count(0x051),
        count(0x061)
    );
    // Right side: joining a running rgc (no startup replayed), the first feedback settles the force baseline, as a
    // long-running rgc's has. The capture's jaw sits at 102 mm, above target + 0.5, so rgc's "closing" test holds and
    // only a converged baseline keeps detectGrasping off: POSITION gains throughout, like the capture.
    let right_sent: Vec<_> = sent.iter().filter(|frame| frame.id == 0x061).collect();
    let reached = right_sent.iter().position(|frame| frame.data == right).expect("right reaches the captured payload");
    assert!(reached < 300, "OTG reaches the open angle within 0.6 s: {reached}");
    assert!(right_sent[reached..].iter().all(|frame| frame.data == right), "and holds it with POSITION gains");
    for frame in &sent {
        match frame.id {
            0x031 => assert_eq!(frame.data, chassis),
            0x051 => assert_eq!(frame.data, left),
            _ => {}
        }
    }
}

/// Shadow beside a running vendor (no startup, no dimos target yet): each gripper joins at the vendor's own command
/// on the bus (left held closed, right open in this capture) and sends exactly the captured bytes from its first frame.
#[test]
fn joining_grippers_hold_the_vendors_command() {
    use r1_canfd::commander::{ChassisAuthority, Commanders};

    let (left, right) = (constant_payload(0x051), constant_payload(0x061));
    let mut commanders = Commanders::new(ChassisAuthority::Gatekeeper, false);
    let mut next_gripper_ns = 0u64;
    let mut sent = Vec::new();
    for frame in frames() {
        commanders.on_frame(&frame);
        if frame.timestamp_ns >= next_gripper_ns {
            commanders.tick_grippers(&mut sent);
            next_gripper_ns = frame.timestamp_ns + 2_000_000;
        }
    }
    let count = |id: u32| sent.iter().filter(|frame| frame.id == id).count();
    assert!(count(0x051) > 5000 && count(0x061) > 5000, "{} {}", count(0x051), count(0x061));
    for frame in &sent {
        assert_eq!(&frame.data, if frame.id == 0x051 { &left } else { &right }, "0x{:03x}", frame.id);
    }
}

/// 1 s of the 2026-11-26 shadow run's can0 (0x030 / 0x031 / 0x051 / 0x058 / 0x061 / 0x068), robot
/// `~/.dimos/rust_stack/runs/20261126-174331_shadow/can0.log`: parked with the wheels near +-pi (0x030 steer 3.117,
/// -3.119, 3.096) and HDAS's 0x031 holding +-pi; the right gripper closed in FORCE mode (0x061 kp = kd = 0, t 2.0).
const SHADOW: &str = include_str!("fixtures/shadow_can0_1s_20261126T174331.log");

fn shadow_frames() -> Vec<Frame> {
    candump::parse_str(SHADOW).unwrap().into_iter().map(|line| line.frame).collect()
}

fn shadow_constant_payload(id: u32) -> Vec<u8> {
    let seen: std::collections::BTreeSet<_> =
        shadow_frames().into_iter().filter(|frame| frame.id == id).map(|frame| frame.data).collect();
    assert_eq!(seen.len(), 1, "0x{id:03x} is not constant: {seen:?}");
    seen.into_iter().next().unwrap()
}

/// Replay the shadow window through every commander, chassis every 20 ms and grippers every 2 ms on its own clock.
fn replay_shadow(run_startup: bool) -> Vec<r1_canfd::encode::OutgoingFrame> {
    use r1_canfd::commander::{ChassisAuthority, Commanders};

    let mut commanders = Commanders::new(ChassisAuthority::Gatekeeper, run_startup);
    let (mut next_chassis_ns, mut next_gripper_ns) = (0u64, 0u64);
    let mut sent = Vec::new();
    for frame in shadow_frames() {
        commanders.on_frame(&frame);
        if frame.timestamp_ns >= next_gripper_ns {
            commanders.tick_grippers(&mut sent);
            next_gripper_ns = frame.timestamp_ns + 2_000_000;
        }
        if frame.timestamp_ns >= next_chassis_ns {
            commanders.tick_chassis(&mut sent);
            next_chassis_ns = frame.timestamp_ns + 20_000_000;
        }
    }
    sent
}

/// Joining HDAS's chassis_control_node parked at +-pi: ours continues from its 0x031 (the IK's steer memory) and
/// sends its exact bytes, 0C45 F3BB 0C45 in the angle fields, instead of steering to 0.
#[test]
fn joining_chassis_holds_the_vendors_parked_steer() {
    let vendor = shadow_constant_payload(0x031);
    assert_eq!(&vendor[6..12], &[0x0C, 0x45, 0xF3, 0xBB, 0x0C, 0x45]);
    let sent: Vec<_> = replay_shadow(false).into_iter().filter(|frame| frame.id == 0x031).collect();
    assert!(sent.len() >= 48, "{}", sent.len());
    assert!(sent.iter().all(|frame| frame.data == vendor));
}

/// With no vendor to join, the steer memory starts at the first 0x030: the parked wheels near +-pi give the same
/// bytes as the vendor that had been running.
#[test]
fn cold_chassis_seeds_its_steer_from_feedback() {
    let vendor = shadow_constant_payload(0x031);
    let sent: Vec<_> = replay_shadow(true).into_iter().filter(|frame| frame.id == 0x031).collect();
    assert!(sent.len() >= 48, "{}", sent.len());
    assert!(sent.iter().all(|frame| frame.data == vendor));
}

/// Joining with the right gripper in FORCE mode (closed on its grasp) and the left in POSITION: each side keeps the
/// vendor's own mode and bytes from its first frame.
#[test]
fn joining_grippers_keep_the_vendors_mode() {
    let (left, right) = (shadow_constant_payload(0x051), shadow_constant_payload(0x061));
    assert_eq!(right, [0, 0, 0, 0, 0, 0, 0, 0, 0x04, 0xB0]);
    let sent = replay_shadow(false);
    let count = |id: u32| sent.iter().filter(|frame| frame.id == id).count();
    assert!(count(0x051) > 400 && count(0x061) > 400, "{} {}", count(0x051), count(0x061));
    for frame in sent.iter().filter(|frame| frame.id != 0x031) {
        assert_eq!(&frame.data, if frame.id == 0x051 { &left } else { &right }, "0x{:03x}", frame.id);
    }
}

/// 0x023 is HDAS's fan level from the Orin's thermal_zone0; the robot read 47.9 C during the investigation.
#[test]
fn fan_frame_matches_the_capture() {
    use r1_canfd::commander::FanCommander;
    assert_eq!(FanCommander.tick(47_900).data, constant_payload(0x023));
}
