use std::f32::consts::FRAC_PI_2;
use std::sync::Arc;

use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use bevy::text::FontSource;

use crate::hid_switch::{ConnectionStatus, SharedImuState};
use crate::imu::apply_recenter_and_flip;

/// Space navy-black background `#050814`.
pub const SPACE_BG_COLOR: Color = Color::srgb(0.0196, 0.0314, 0.0784);

#[derive(Resource)]
pub struct ImuStateResource(pub Arc<SharedImuState>);

#[derive(Resource, Default)]
pub struct ViewState {
    pub recenter_offset: Quat,
    pub flipped: bool,
    pub last_calibration_gen: u64,
    pub initialized_connected: bool,
}

#[derive(Component)]
pub struct GamepadRoot;

#[derive(Component)]
pub struct StatusText;

#[derive(Component)]
pub struct StatusDot;

#[derive(Component)]
pub struct HintText;

#[derive(Resource)]
pub struct LightbarMaterialHandle(pub Handle<StandardMaterial>);

/// Loads a Turkish-capable Windows system font into Bevy assets when available,
/// falling back cleanly to Bevy's built-in font.
fn load_hud_font(fonts: &mut Assets<Font>) -> FontSource {
    let candidates = [
        r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arial.ttf",
    ];
    for path in candidates {
        if let Ok(bytes) = std::fs::read(path) {
            let font = Font::from_bytes(bytes);
            return FontSource::from(fonts.add(font));
        }
    }
    FontSource::default()
}

pub fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut fonts: ResMut<Assets<Font>>,
) {
    let hud_font = load_hud_font(&mut fonts);

    // HDR Camera with subtle natural Bloom and ACES-like TonyMcMapface tonemapping
    commands.spawn((
        Camera3d::default(),
        Camera {
            clear_color: ClearColorConfig::Custom(SPACE_BG_COLOR),
            ..default()
        },
        Tonemapping::TonyMcMapface,
        Bloom {
            intensity: 0.24,
            low_frequency_boost: 0.55,
            ..Bloom::NATURAL
        },
        Transform::from_xyz(0.0, 2.15, 4.35).looking_at(Vec3::new(0.0, 0.02, 0.0), Vec3::Y),
    ));

    // Dramatic dark-space lighting with cyan & electric-purple rim lights
    commands.insert_resource(GlobalAmbientLight {
        color: Color::srgb(0.20, 0.28, 0.48),
        brightness: 140.0,
        ..default()
    });

    commands.spawn((
        DirectionalLight {
            color: Color::srgb(0.84, 0.92, 1.0),
            illuminance: 3200.0,
            shadow_maps_enabled: false,
            ..default()
        },
        Transform::from_xyz(1.8, 4.5, 3.2).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    // Left-rear neon cyan rim light (#00F0FF)
    commands.spawn((
        PointLight {
            color: Color::srgb(0.0, 0.94, 1.0),
            intensity: 240_000.0,
            range: 14.0,
            shadow_maps_enabled: false,
            ..default()
        },
        Transform::from_xyz(-2.8, 1.8, -2.5),
    ));

    // Right-rear electric purple rim light (#A855F7)
    commands.spawn((
        PointLight {
            color: Color::srgb(0.66, 0.33, 0.97),
            intensity: 220_000.0,
            range: 14.0,
            shadow_maps_enabled: false,
            ..default()
        },
        Transform::from_xyz(2.8, 1.5, -2.4),
    ));

    // Subtle cool under-fill light
    commands.spawn((
        PointLight {
            color: Color::srgb(0.25, 0.55, 0.95),
            intensity: 45_000.0,
            range: 10.0,
            shadow_maps_enabled: false,
            ..default()
        },
        Transform::from_xyz(0.0, -1.6, 0.9),
    ));

    let lightbar_mat = spawn_futuristic_gamepad(&mut commands, &mut meshes, &mut materials);
    commands.insert_resource(LightbarMaterialHandle(lightbar_mat));

    setup_hud(&mut commands, hud_font);
}

fn spawn_futuristic_gamepad(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) -> Handle<StandardMaterial> {
    let chassis_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.085, 0.105, 0.15),
        metallic: 0.80,
        perceptual_roughness: 0.34,
        ..default()
    });
    let grip_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.045, 0.055, 0.085),
        metallic: 0.45,
        perceptual_roughness: 0.55,
        ..default()
    });
    let trim_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.16, 0.20, 0.28),
        metallic: 0.90,
        perceptual_roughness: 0.22,
        ..default()
    });
    let button_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.055, 0.065, 0.095),
        metallic: 0.32,
        perceptual_roughness: 0.18,
        ..default()
    });
    let cyan_glow_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.0, 0.94, 1.0),
        emissive: LinearRgba::new(0.0, 3.6, 5.2, 1.0),
        perceptual_roughness: 0.2,
        ..default()
    });
    let purple_glow_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.66, 0.33, 0.97),
        emissive: LinearRgba::new(3.0, 0.65, 5.4, 1.0),
        perceptual_roughness: 0.2,
        ..default()
    });
    let lightbar_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.0, 0.94, 1.0),
        emissive: LinearRgba::new(0.0, 3.8, 5.5, 1.0),
        perceptual_roughness: 0.15,
        ..default()
    });

    // Shared primitive meshes
    let core_mesh = meshes.add(Cuboid::new(1.28, 0.28, 0.86));
    let faceplate_mesh = meshes.add(Cuboid::new(1.02, 0.05, 0.72));
    let wing_mesh = meshes.add(Cylinder::new(0.41, 0.28));
    let grip_mesh = meshes.add(Capsule3d::new(0.165, 0.50));
    let grip_ring_mesh = meshes.add(Torus::new(0.145, 0.014));
    let side_strip_mesh = meshes.add(Cuboid::new(0.025, 0.032, 0.42));

    let lightbar_mesh = meshes.add(Cuboid::new(0.76, 0.045, 0.036));
    let front_wing_trim_mesh = meshes.add(Cuboid::new(0.18, 0.026, 0.026));
    let bumper_mesh = meshes.add(Cuboid::new(0.36, 0.065, 0.14));
    let trigger_mesh = meshes.add(Cuboid::new(0.28, 0.12, 0.18));
    let trigger_accent_mesh = meshes.add(Cuboid::new(0.24, 0.018, 0.025));

    let stick_well_mesh = meshes.add(Cylinder::new(0.15, 0.03));
    let stick_ring_mesh = meshes.add(Torus::new(0.152, 0.013));
    let stick_shaft_mesh = meshes.add(Cylinder::new(0.042, 0.12));
    let stick_cap_mesh = meshes.add(Cylinder::new(0.125, 0.04));
    let stick_cap_ring_mesh = meshes.add(Torus::new(0.105, 0.009));

    let dpad_base_mesh = meshes.add(Cylinder::new(0.15, 0.024));
    let dpad_bar_h = meshes.add(Cuboid::new(0.23, 0.044, 0.072));
    let dpad_bar_v = meshes.add(Cuboid::new(0.072, 0.044, 0.23));
    let dpad_center_dot = meshes.add(Cylinder::new(0.024, 0.050));

    let face_btn_mesh = meshes.add(Cylinder::new(0.052, 0.042));
    let face_btn_ring = meshes.add(Torus::new(0.055, 0.008));

    let small_btn_mesh = meshes.add(Cylinder::new(0.032, 0.034));
    let home_btn_mesh = meshes.add(Cylinder::new(0.044, 0.034));
    let home_ring_mesh = meshes.add(Torus::new(0.052, 0.010));
    let center_bar_mesh = meshes.add(Cuboid::new(0.24, 0.022, 0.042));
    let seam_line_mesh = meshes.add(Cuboid::new(0.022, 0.016, 0.30));

    let root = commands
        .spawn((GamepadRoot, Transform::IDENTITY, Visibility::Visible))
        .id();

    commands.entity(root).with_children(|parent| {
        // Main metallic chassis & top bezel
        parent.spawn((
            Mesh3d(core_mesh),
            MeshMaterial3d(chassis_mat.clone()),
            Transform::from_xyz(0.0, 0.0, -0.04),
        ));
        parent.spawn((
            Mesh3d(faceplate_mesh),
            MeshMaterial3d(trim_mat.clone()),
            Transform::from_xyz(0.0, 0.145, -0.03),
        ));

        // Left & right cylindrical shoulder wings
        for side in [-1.0_f32, 1.0_f32] {
            parent.spawn((
                Mesh3d(wing_mesh.clone()),
                MeshMaterial3d(chassis_mat.clone()),
                Transform::from_xyz(side * 0.66, 0.0, -0.04),
            ));

            // Ergonomic angled grip pointing backward (+Z), down (-Y), and outward (±X)
            let grip_rot = Quat::from_rotation_y(side * 0.30) * Quat::from_rotation_x(1.94);
            let grip_pos = Vec3::new(side * 0.85, -0.14, 0.43);
            parent.spawn((
                Mesh3d(grip_mesh.clone()),
                MeshMaterial3d(grip_mat.clone()),
                Transform::from_translation(grip_pos).with_rotation(grip_rot),
            ));

            // Glowing collar ring around upper grip
            parent.spawn((
                Mesh3d(grip_ring_mesh.clone()),
                MeshMaterial3d(if side < 0.0 {
                    cyan_glow_mat.clone()
                } else {
                    purple_glow_mat.clone()
                }),
                Transform::from_translation(Vec3::new(side * 0.77, -0.05, 0.22))
                    .with_rotation(grip_rot * Quat::from_rotation_x(FRAC_PI_2)),
            ));

            // Side emissive accent inlay along outer wing
            parent.spawn((
                Mesh3d(side_strip_mesh.clone()),
                MeshMaterial3d(cyan_glow_mat.clone()),
                Transform::from_xyz(side * 1.05, 0.03, -0.02)
                    .with_rotation(Quat::from_rotation_y(side * 0.18)),
            ));

            // Shoulder bumper (L / R)
            parent.spawn((
                Mesh3d(bumper_mesh.clone()),
                MeshMaterial3d(trim_mat.clone()),
                Transform::from_xyz(side * 0.62, 0.105, -0.45)
                    .with_rotation(Quat::from_rotation_y(-side * 0.18)),
            ));

            // Analog trigger (ZL / ZR) + purple edge glow
            let trig_rot = Quat::from_rotation_y(-side * 0.16) * Quat::from_rotation_x(-0.36);
            parent.spawn((
                Mesh3d(trigger_mesh.clone()),
                MeshMaterial3d(grip_mat.clone()),
                Transform::from_xyz(side * 0.62, -0.03, -0.49).with_rotation(trig_rot),
            ));
            parent.spawn((
                Mesh3d(trigger_accent_mesh.clone()),
                MeshMaterial3d(purple_glow_mat.clone()),
                Transform::from_xyz(side * 0.62, -0.06, -0.57).with_rotation(trig_rot),
            ));

            // Flanking purple front trims beside lightbar
            parent.spawn((
                Mesh3d(front_wing_trim_mesh.clone()),
                MeshMaterial3d(purple_glow_mat.clone()),
                Transform::from_xyz(side * 0.50, 0.03, -0.48),
            ));

            // Futuristic seam grooves on top faceplate
            parent.spawn((
                Mesh3d(seam_line_mesh.clone()),
                MeshMaterial3d(cyan_glow_mat.clone()),
                Transform::from_xyz(side * 0.34, 0.172, -0.25)
                    .with_rotation(Quat::from_rotation_y(side * 0.32)),
            ));
        }

        // Front lightbar (-Z edge)
        parent.spawn((
            Mesh3d(lightbar_mesh),
            MeshMaterial3d(lightbar_mat.clone()),
            Transform::from_xyz(0.0, 0.03, -0.485),
        ));

        // Center holographic crest & Home / +/- cluster
        parent.spawn((
            Mesh3d(center_bar_mesh),
            MeshMaterial3d(cyan_glow_mat.clone()),
            Transform::from_xyz(0.0, 0.174, -0.24),
        ));
        for side in [-1.0_f32, 1.0_f32] {
            parent.spawn((
                Mesh3d(small_btn_mesh.clone()),
                MeshMaterial3d(button_mat.clone()),
                Transform::from_xyz(side * 0.21, 0.176, -0.16),
            ));
        }
        parent.spawn((
            Mesh3d(home_btn_mesh),
            MeshMaterial3d(button_mat.clone()),
            Transform::from_xyz(0.12, 0.176, 0.04),
        ));
        parent.spawn((
            Mesh3d(home_ring_mesh),
            MeshMaterial3d(purple_glow_mat.clone()),
            Transform::from_xyz(0.12, 0.174, 0.04),
        ));

        // Asymmetric Analog Sticks (Switch Pro: Left upper-left, Right lower-right)
        let stick_specs = [
            (Vec3::new(-0.63, 0.17, -0.14), cyan_glow_mat.clone()),
            (Vec3::new(0.35, 0.17, 0.16), purple_glow_mat.clone()),
        ];
        for (pos, ring_mat) in stick_specs {
            parent.spawn((
                Mesh3d(stick_well_mesh.clone()),
                MeshMaterial3d(grip_mat.clone()),
                Transform::from_translation(pos),
            ));
            parent.spawn((
                Mesh3d(stick_ring_mesh.clone()),
                MeshMaterial3d(ring_mat.clone()),
                Transform::from_translation(pos + Vec3::Y * 0.012),
            ));
            parent.spawn((
                Mesh3d(stick_shaft_mesh.clone()),
                MeshMaterial3d(trim_mat.clone()),
                Transform::from_translation(pos + Vec3::Y * 0.075),
            ));
            parent.spawn((
                Mesh3d(stick_cap_mesh.clone()),
                MeshMaterial3d(grip_mat.clone()),
                Transform::from_translation(pos + Vec3::Y * 0.14),
            ));
            parent.spawn((
                Mesh3d(stick_cap_ring_mesh.clone()),
                MeshMaterial3d(ring_mat),
                Transform::from_translation(pos + Vec3::Y * 0.16),
            ));
        }

        // D-Pad (lower-left)
        let dpad_center = Vec3::new(-0.35, 0.172, 0.16);
        parent.spawn((
            Mesh3d(dpad_base_mesh),
            MeshMaterial3d(grip_mat.clone()),
            Transform::from_translation(dpad_center),
        ));
        parent.spawn((
            Mesh3d(dpad_bar_h),
            MeshMaterial3d(button_mat.clone()),
            Transform::from_translation(dpad_center + Vec3::Y * 0.025),
        ));
        parent.spawn((
            Mesh3d(dpad_bar_v),
            MeshMaterial3d(button_mat.clone()),
            Transform::from_translation(dpad_center + Vec3::Y * 0.025),
        ));
        parent.spawn((
            Mesh3d(dpad_center_dot),
            MeshMaterial3d(cyan_glow_mat.clone()),
            Transform::from_translation(dpad_center + Vec3::Y * 0.028),
        ));

        // ABXY Face Buttons (upper-right diamond)
        let abxy_center = Vec3::new(0.63, 0.175, -0.14);
        let abxy_offsets = [
            (Vec3::new(0.0, 0.0, -0.125), purple_glow_mat.clone()), // X (top)
            (Vec3::new(0.125, 0.0, 0.0), cyan_glow_mat.clone()),    // A (right)
            (Vec3::new(0.0, 0.0, 0.125), cyan_glow_mat.clone()),    // B (bottom)
            (Vec3::new(-0.125, 0.0, 0.0), purple_glow_mat.clone()), // Y (left)
        ];
        for (offset, ring_mat) in abxy_offsets {
            let btn_pos = abxy_center + offset;
            parent.spawn((
                Mesh3d(face_btn_mesh.clone()),
                MeshMaterial3d(button_mat.clone()),
                Transform::from_translation(btn_pos + Vec3::Y * 0.018),
            ));
            parent.spawn((
                Mesh3d(face_btn_ring.clone()),
                MeshMaterial3d(ring_mat),
                Transform::from_translation(btn_pos + Vec3::Y * 0.005),
            ));
        }
    });

    lightbar_mat
}

fn setup_hud(commands: &mut Commands, hud_font: FontSource) {
    // Top-left minimalist status pill
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                top: px(18),
                left: px(20),
                padding: UiRect::axes(px(14), px(9)),
                column_gap: px(10),
                align_items: AlignItems::Center,
                border: UiRect::all(px(1)),
                border_radius: BorderRadius::all(px(8)),
                ..default()
            },
            BackgroundColor(Color::srgba(0.03, 0.05, 0.12, 0.74)),
            BorderColor::all(Color::srgba(0.0, 0.94, 1.0, 0.25)),
        ))
        .with_children(|parent| {
            parent.spawn((
                StatusDot,
                Node {
                    width: px(9),
                    height: px(9),
                    border_radius: BorderRadius::MAX,
                    ..default()
                },
                BackgroundColor(Color::srgb(0.66, 0.33, 0.97)),
            ));
            parent.spawn((
                StatusText,
                Text::new("Switch modunda kol bekleniyor..."),
                TextFont {
                    font: hud_font.clone(),
                    font_size: FontSize::Px(15.0),
                    ..default()
                },
                TextColor(Color::srgb(0.86, 0.93, 1.0)),
            ));
        });

    // Bottom-left keyboard shortcuts hint
    commands.spawn((
        HintText,
        Text::new("[Space] Sıfırla  •  [C] Kalibre Et  •  [M] Yön Çevir"),
        TextFont {
            font: hud_font,
            font_size: FontSize::Px(13.5),
            ..default()
        },
        TextColor(Color::srgba(0.62, 0.76, 0.92, 0.78)),
        Node {
            position_type: PositionType::Absolute,
            bottom: px(18),
            left: px(22),
            ..default()
        },
    ));
}

pub fn handle_keyboard_input(
    keys: Res<ButtonInput<KeyCode>>,
    imu_state: Res<ImuStateResource>,
    mut view: ResMut<ViewState>,
    mut hint_text: Single<&mut Text, With<HintText>>,
) {
    if keys.just_pressed(KeyCode::Space) || keys.just_pressed(KeyCode::KeyR) {
        let snap = imu_state.0.snapshot();
        view.recenter_offset = snap.orientation;
    }

    if keys.just_pressed(KeyCode::KeyC) {
        imu_state.0.request_recalibration();
    }

    if keys.just_pressed(KeyCode::KeyM) {
        view.flipped = !view.flipped;
        hint_text.0 = if view.flipped {
            "[Space] Sıfırla  •  [C] Kalibre Et  •  [M] Yön Çevir (Ters)".to_string()
        } else {
            "[Space] Sıfırla  •  [C] Kalibre Et  •  [M] Yön Çevir".to_string()
        };
    }
}

pub fn update_gamepad_pose_and_hud(
    time: Res<Time>,
    imu_state: Res<ImuStateResource>,
    mut view: ResMut<ViewState>,
    mut gamepad: Single<&mut Transform, With<GamepadRoot>>,
    mut status_text: Single<&mut Text, With<StatusText>>,
    mut status_dot: Single<&mut BackgroundColor, With<StatusDot>>,
    lightbar: Res<LightbarMaterialHandle>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let dt = time.delta_secs();
    let elapsed = time.elapsed_secs();
    let snap = imu_state.0.snapshot();

    // Auto-recenter whenever a fresh calibration finishes or on first connection
    if snap.calibration_generation != view.last_calibration_gen {
        view.last_calibration_gen = snap.calibration_generation;
        view.recenter_offset = snap.orientation;
    }

    let lightbar_emissive = match snap.status {
        ConnectionStatus::Disconnected => {
            view.initialized_connected = false;

            // Calm floating idle animation while waiting for a controller
            let bob_y = (elapsed * 1.4).sin() * 0.08;
            let idle_rot = Quat::from_euler(
                EulerRot::YXZ,
                (elapsed * 0.45).sin() * 0.35,
                0.24 + (elapsed * 0.7).cos() * 0.08,
                (elapsed * 0.55).sin() * 0.10,
            );

            let pos_alpha = 1.0 - (-4.0 * dt).exp();
            let rot_alpha = 1.0 - (-4.0 * dt).exp();
            gamepad.translation = gamepad.translation.lerp(Vec3::new(0.0, bob_y, 0.0), pos_alpha);
            gamepad.rotation = gamepad.rotation.slerp(idle_rot, rot_alpha);

            status_text.0 = "Switch modunda kol bekleniyor...".to_string();
            status_dot.0 = Color::srgb(0.66, 0.33, 0.97);
            let pulse = 0.55 + 0.45 * (elapsed * 1.8).sin();
            LinearRgba::new(1.4 * pulse, 0.4 * pulse, 2.8 * pulse, 1.0)
        }
        ConnectionStatus::Calibrating { progress } => {
            if !view.initialized_connected {
                view.recenter_offset = snap.orientation;
                view.initialized_connected = true;
            }

            let target = apply_recenter_and_flip(snap.orientation, view.recenter_offset, view.flipped);
            let alpha = 1.0 - (-28.0 * dt).exp();
            gamepad.translation = gamepad.translation.lerp(Vec3::ZERO, 1.0 - (-8.0 * dt).exp());
            gamepad.rotation = gamepad.rotation.slerp(target, alpha);

            let pct = (progress * 100.0).round() as u32;
            status_text.0 = format!("Kalibre ediliyor... ({pct}%)");
            status_dot.0 = Color::srgb(1.0, 0.72, 0.16);
            let pulse = 0.65 + 0.35 * (elapsed * 6.0).sin();
            LinearRgba::new(4.2 * pulse, 2.4 * pulse, 0.3, 1.0)
        }
        ConnectionStatus::Connected => {
            if !view.initialized_connected {
                view.recenter_offset = snap.orientation;
                view.initialized_connected = true;
            }

            let target = apply_recenter_and_flip(snap.orientation, view.recenter_offset, view.flipped);
            let alpha = 1.0 - (-36.0 * dt).exp();
            gamepad.translation = gamepad.translation.lerp(Vec3::ZERO, 1.0 - (-10.0 * dt).exp());
            gamepad.rotation = gamepad.rotation.slerp(target, alpha);

            status_text.0 = match &snap.device_name {
                Some(name) => format!("Bağlı  •  {name}"),
                None => "Bağlı".to_string(),
            };
            status_dot.0 = Color::srgb(0.0, 0.94, 1.0);
            LinearRgba::new(0.0, 3.8, 5.5, 1.0)
        }
    };

    if let Some(mut mat) = materials.get_mut(&lightbar.0) {
        mat.emissive = lightbar_emissive;
    }
}

pub fn draw_holographic_gizmos(
    mut gizmos: Gizmos,
    gamepad: Single<&Transform, With<GamepadRoot>>,
) {
    let floor_y = -1.25;
    let floor_rot = Quat::from_rotation_x(FRAC_PI_2);

    // Subtle holographic floor grid
    gizmos.grid(
        Isometry3d::new(Vec3::new(0.0, floor_y, 0.0), floor_rot),
        UVec2::new(16, 16),
        Vec2::splat(0.52),
        Color::srgba(0.0, 0.78, 1.0, 0.12),
    );

    // Concentric floor reference rings
    gizmos
        .circle(
            Isometry3d::new(Vec3::new(0.0, floor_y + 0.005, 0.0), floor_rot),
            1.45,
            Color::srgba(0.0, 0.94, 1.0, 0.24),
        )
        .resolution(64);
    gizmos
        .circle(
            Isometry3d::new(Vec3::new(0.0, floor_y + 0.005, 0.0), floor_rot),
            2.35,
            Color::srgba(0.66, 0.33, 0.97, 0.16),
        )
        .resolution(72);

    // World-space outer attitude ring around origin + forward/cardinal ticks
    gizmos
        .circle(
            Isometry3d::new(Vec3::ZERO, floor_rot),
            1.92,
            Color::srgba(0.0, 0.94, 1.0, 0.14),
        )
        .resolution(72);

    for (dir, color) in [
        (Vec3::NEG_Z, Color::srgba(0.0, 0.94, 1.0, 0.55)),
        (Vec3::Z, Color::srgba(0.66, 0.33, 0.97, 0.30)),
        (Vec3::X, Color::srgba(0.66, 0.33, 0.97, 0.28)),
        (Vec3::NEG_X, Color::srgba(0.66, 0.33, 0.97, 0.28)),
    ] {
        gizmos.line(dir * 1.84, dir * 2.02, color);
    }

    // Minimalist rotating local holographic ring and axis indicators synced to gamepad
    let center = gamepad.translation;
    let rot = gamepad.rotation;

    gizmos
        .circle(
            Isometry3d::new(center, rot * floor_rot),
            1.46,
            Color::srgba(0.0, 0.94, 1.0, 0.28),
        )
        .resolution(64);

    // Forward (-Z), Up (+Y), Right (+X) sleek local indicator rays
    let forward = rot * Vec3::NEG_Z;
    let up = rot * Vec3::Y;
    let right = rot * Vec3::X;

    gizmos.line(
        center + forward * 0.62,
        center + forward * 1.62,
        Color::srgba(0.0, 0.94, 1.0, 0.72),
    );
    gizmos.line(
        center + up * 0.32,
        center + up * 1.10,
        Color::srgba(0.55, 0.85, 1.0, 0.55),
    );
    gizmos.line(
        center + right * 1.12,
        center + right * 1.56,
        Color::srgba(0.66, 0.33, 0.97, 0.60),
    );
    gizmos.line(
        center - right * 1.12,
        center - right * 1.56,
        Color::srgba(0.0, 0.94, 1.0, 0.42),
    );

    // Tiny vertical drop line from gamepad center to floor hologram
    gizmos.line(
        center - Vec3::Y * 0.32,
        Vec3::new(center.x, floor_y, center.z),
        Color::srgba(0.0, 0.94, 1.0, 0.14),
    );
}
