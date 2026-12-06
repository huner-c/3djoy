mod hid_switch;
mod imu;
mod scene;

use std::process;

use bevy::prelude::*;
use bevy::window::{PresentMode, WindowTheme};

use crate::hid_switch::{DEFAULT_PID, DEFAULT_VID, HidConfig, spawn_hid_thread};
use crate::scene::{
    ImuStateResource, SPACE_BG_COLOR, ViewState, draw_holographic_gizmos, handle_keyboard_input,
    setup_scene, update_gamepad_pose_and_hud,
};

enum CliAction {
    Run(HidConfig),
    Help,
}

fn parse_hex_u16(raw: &str) -> Result<u16, String> {
    let trimmed = raw
        .trim()
        .strip_prefix("0x")
        .or_else(|| raw.trim().strip_prefix("0X"))
        .unwrap_or(raw.trim());

    u16::from_str_radix(trimmed, 16)
        .map_err(|_| format!("Invalid hex value: '{raw}' (example: 0x057E or 057E)"))
}

fn parse_positive_f32(raw: &str, flag: &str) -> Result<f32, String> {
    let val: f32 = raw
        .trim()
        .parse()
        .map_err(|_| format!("Invalid numeric value for {flag}: '{raw}' (example: 1.0)"))?;
    if !val.is_finite() || val <= 0.0 {
        return Err(format!("{flag} must be a finite number greater than 0: '{raw}'"));
    }
    Ok(val)
}

fn parse_cli_args<I>(args: I) -> Result<CliAction, String>
where
    I: IntoIterator<Item = String>,
{
    let mut config = HidConfig::default();
    let mut iter = args.into_iter();
    let _exe = iter.next();

    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "-h" | "--help" => return Ok(CliAction::Help),
            "--debug" => config.debug = true,
            "--vid" => {
                let val = iter
                    .next()
                    .ok_or_else(|| "--vid requires a hex value".to_string())?;
                config.vid = parse_hex_u16(&val)?;
            }
            "--pid" => {
                let val = iter
                    .next()
                    .ok_or_else(|| "--pid requires a hex value".to_string())?;
                config.pid = parse_hex_u16(&val)?;
            }
            "--gyro-scale" => {
                let val = iter
                    .next()
                    .ok_or_else(|| "--gyro-scale requires a numeric value".to_string())?;
                config.gyro_scale = parse_positive_f32(&val, "--gyro-scale")?;
            }
            _ if arg.starts_with("--vid=") => {
                let val = &arg["--vid=".len()..];
                config.vid = parse_hex_u16(val)?;
            }
            _ if arg.starts_with("--pid=") => {
                let val = &arg["--pid=".len()..];
                config.pid = parse_hex_u16(val)?;
            }
            _ if arg.starts_with("--gyro-scale=") => {
                let val = &arg["--gyro-scale=".len()..];
                config.gyro_scale = parse_positive_f32(val, "--gyro-scale")?;
            }
            other => {
                return Err(format!(
                    "Unknown argument: '{other}'. Run with --help for usage."
                ));
            }
        }
    }

    Ok(CliAction::Run(config))
}

fn print_help() {
    println!(
        "joy3d — Futuristic 3D Switch Pro Gyro Visualizer\n\n\
         USAGE:\n  \
           joy3d [OPTIONS]\n\n\
         OPTIONS:\n  \
           --vid <hex>          Target USB Vendor ID (default: 0x{DEFAULT_VID:04X})\n  \
           --pid <hex>          Target USB Product ID (default: 0x{DEFAULT_PID:04X})\n  \
           --gyro-scale <f32>   Gyroscope sensitivity multiplier (default: 1.0)\n  \
           --debug              Print HID packet rate and angle diagnostics once per second\n  \
           -h, --help           Show this help message\n\n\
         SHORTCUTS:\n  \
           Space / R            Recenter current pose as neutral forward\n  \
           C                    Start ~1s stationary gyro bias calibration\n  \
           M                    Flip view 180 degrees (mirror)"
    );
}

fn main() {
    let config = match parse_cli_args(std::env::args()) {
        Ok(CliAction::Help) => {
            print_help();
            return;
        }
        Ok(CliAction::Run(cfg)) => cfg,
        Err(err) => {
            eprintln!("Error: {err}");
            process::exit(2);
        }
    };

    let (shared_state, hid_thread) = spawn_hid_thread(config);

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "3D Gyro Visualizer — Switch Pro".into(),
                resolution: (1280, 720).into(),
                present_mode: PresentMode::AutoNoVsync,
                window_theme: Some(WindowTheme::Dark),
                ..default()
            }),
            ..default()
        }))
        .insert_resource(ClearColor(SPACE_BG_COLOR))
        .insert_resource(ImuStateResource(shared_state.clone()))
        .init_resource::<ViewState>()
        .add_systems(Startup, setup_scene)
        .add_systems(
            Update,
            (
                handle_keyboard_input,
                update_gamepad_pose_and_hud,
                draw_holographic_gizmos,
            ),
        )
        .run();

    shared_state.request_shutdown();
    let _ = hid_thread.join();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_vid_and_pid_formats() {
        let action = parse_cli_args([
            "joy3d".to_string(),
            "--vid".to_string(),
            "0x057e".to_string(),
            "--pid=2009".to_string(),
        ])
        .expect("should parse valid args");

        match action {
            CliAction::Run(cfg) => {
                assert_eq!(cfg.vid, 0x057E);
                assert_eq!(cfg.pid, 0x2009);
                assert!((cfg.gyro_scale - 1.0).abs() < 1e-6);
                assert!(!cfg.debug);
            }
            CliAction::Help => panic!("expected Run"),
        }
    }

    #[test]
    fn parses_gyro_scale_and_debug_flags() {
        let action = parse_cli_args([
            "joy3d".to_string(),
            "--gyro-scale".to_string(),
            "0.5".to_string(),
            "--debug".to_string(),
        ])
        .expect("should parse gyro-scale and debug");

        match action {
            CliAction::Run(cfg) => {
                assert!((cfg.gyro_scale - 0.5).abs() < 1e-6);
                assert!(cfg.debug);
            }
            CliAction::Help => panic!("expected Run"),
        }

        assert!(
            parse_cli_args(["joy3d".to_string(), "--gyro-scale=0".to_string()]).is_err()
        );
    }
}
