// ---------------------------------------------------------------------------
// config.yaml loading (only the scalar keys this script needs)
// ---------------------------------------------------------------------------

use crate::costmap_2d;
use crate::segmentation;
use crate::transform::Transform;
use nalgebra::{UnitQuaternion, Vector3};

/// Finds a `<key>: <value>` line anywhere in the file and returns the value
/// with any trailing `# comment` stripped. Good enough for config.yaml's flat
/// key layout; this is not a general YAML parser.
/// also like if "pcap_path" is empty, default to online LiDAR, if that exist
/// if "pcap_path" contains a valid path, default to the offline LiDAR
fn find_scalar(text: &str, key: &str) -> Option<String> {
    let prefix = format!("{key}:");
    for line in text.lines() {
        let trimmed = line.trim_start();
        if let Some(rest) = trimmed.strip_prefix(&prefix) {
            let value = rest.split('#').next().unwrap_or("").trim();
            if !value.is_empty() {
                return Some(value.to_string());
            }
        }
    }
    None
}

fn scalar_or<T: std::str::FromStr>(text: &str, key: &str, default: T) -> T {
    find_scalar(text, key)
        .and_then(|v| v.parse::<T>().ok())
        .unwrap_or(default)
}

#[derive(Clone, Debug)]
pub struct DriverConfig {
    pub host_address: String,
    pub lidar_type: String,
    pub msop_port: u16,
    pub difop_port: u16,
    pub user_layer_bytes: u16,
    pub tail_layer_bytes: u16,
    pub min_distance: f32,
    pub max_distance: f32,
    pub use_lidar_clock: bool,
    pub dense_points: bool,
    pub ts_first_point: bool,
    pub start_angle: f32,
    pub end_angle: f32,
    pub wait_for_difop: bool,
    pub frame_id: String,
    pub mirror_y: bool,
    /// Roll + pitch of the LiDAR relative to the ground (see `level_rotation`).
    /// The decoder applies it to every point, so everything downstream (height
    /// filter, ground segmentation, clustering, costmap) sees z as true up.
    pub level: UnitQuaternion<f32>,

    // Offline playback: when `pcap_path` is set, MSOP/DIFOP packets are read
    // from that capture instead of live UDP sockets. `pcap_rate` scales
    // playback speed relative to the capture's own timestamps (1.0 =
    // realtime, 2.0 = 2x speed, etc); `pcap_repeat` loops the file forever.
    pub pcap_path: Option<String>,
    pub pcap_rate: f32,
    pub pcap_repeat: bool,
}

impl DriverConfig {
    pub fn parse(text: &str) -> Self {
        Self {
            host_address: find_scalar(text, "host_address").unwrap_or_else(|| "0.0.0.0".into()),
            lidar_type: find_scalar(text, "lidar_type").unwrap_or_else(|| "RSHELIOS".into()),
            msop_port: scalar_or(text, "msop_port", 6699u16),
            difop_port: scalar_or(text, "difop_port", 7788u16),
            user_layer_bytes: scalar_or(text, "user_layer_bytes", 0u16),
            tail_layer_bytes: scalar_or(text, "tail_layer_bytes", 0u16),
            min_distance: scalar_or(text, "min_distance", 0.0f32),
            max_distance: scalar_or(text, "max_distance", 0.0f32),
            use_lidar_clock: scalar_or(text, "use_lidar_clock", false),
            dense_points: scalar_or(text, "dense_points", false),
            ts_first_point: scalar_or(text, "ts_first_point", false),
            start_angle: scalar_or(text, "start_angle", 0.0f32),
            end_angle: scalar_or(text, "end_angle", 360.0f32),
            wait_for_difop: true,
            frame_id: find_scalar(text, "ros_frame_id").unwrap_or_else(|| "rslidar".into()),
            mirror_y: scalar_or(text, "mirror_y", false),
            level: level_rotation(text),
            pcap_path: find_scalar(text, "pcap_path"),
            pcap_rate: scalar_or(text, "pcap_rate", 1.0f32),
            pcap_repeat: scalar_or(text, "pcap_repeat", false),
        }
    }
}

/// Reads the `costmap:` block of config.yaml (nav2 costmap.yaml key names);
/// anything missing keeps CostmapParams::default().
pub fn parse_costmap_params(text: &str) -> costmap_2d::CostmapParams {
    let d = costmap_2d::CostmapParams::default();
    costmap_2d::CostmapParams {
        width: scalar_or(text, "width", d.width),
        height: scalar_or(text, "height", d.height),
        resolution: scalar_or(text, "resolution", d.resolution),
        origin_x: scalar_or(text, "origin_x", d.origin_x),
        origin_y: scalar_or(text, "origin_y", d.origin_y),
        robot_radius: scalar_or(text, "robot_radius", d.robot_radius),
        track_unknown_space: scalar_or(text, "track_unknown_space", d.track_unknown_space),
        clear_mode: scalar_or(text, "clear_mode", d.clear_mode),
        global_width: scalar_or(text, "global_width", d.global_width),
        global_height: scalar_or(text, "global_height", d.global_height),
        global_origin_x: scalar_or(text, "global_origin_x", d.global_origin_x),
        global_origin_y: scalar_or(text, "global_origin_y", d.global_origin_y),
        sensor_x: scalar_or(text, "sensor_x", d.sensor_x),
        sensor_y: scalar_or(text, "sensor_y", d.sensor_y),
        sensor_z: scalar_or(text, "sensor_z", d.sensor_z),
        min_obstacle_height: scalar_or(text, "min_obstacle_height", d.min_obstacle_height),
        max_obstacle_height: scalar_or(text, "max_obstacle_height", d.max_obstacle_height),
        obstacle_max_range: scalar_or(text, "obstacle_max_range", d.obstacle_max_range),
        obstacle_min_range: scalar_or(text, "obstacle_min_range", d.obstacle_min_range),
        raytrace_max_range: scalar_or(text, "raytrace_max_range", d.raytrace_max_range),
        raytrace_min_range: scalar_or(text, "raytrace_min_range", d.raytrace_min_range),
        clearing_az_res_deg: scalar_or(text, "clearing_az_res_deg", d.clearing_az_res_deg),
        inflation_radius: scalar_or(text, "inflation_radius", d.inflation_radius),
        cost_scaling_factor: scalar_or(text, "cost_scaling_factor", d.cost_scaling_factor),
    }
}
/// Segmentation params with the driver's ground filter taken from config.yaml.
/// The filter runs on raw sensor-frame z, so the above-ground
/// min_obstacle_height is shifted down by the mount height (sensor_z).
pub fn parse_seg_params(text: &str) -> segmentation::SegParams {
    let d = segmentation::SegParams::default();
    let costmap = parse_costmap_params(text);
    segmentation::SegParams {
        height_filter_enabled: scalar_or(text, "height_filter_enabled", d.height_filter_enabled),
        min_height: costmap.min_obstacle_height - costmap.sensor_z,
        ..d
    }
}

/// Rotation from the LiDAR frame to the "levelled" LiDAR frame: same origin
/// and heading, but z along true up. Only the mount's roll and pitch, since the
/// robot frame is assumed parallel to the ground; yaw and translation are left
/// to the world transform. p_level = level * p_lidar.
pub fn level_rotation(text: &str) -> UnitQuaternion<f32> {
    let deg = |key: &str| scalar_or(text, key, 0.0f32).to_radians();
    UnitQuaternion::from_euler_angles(deg("lidar_roll_deg"), deg("lidar_pitch_deg"), 0.0)
}

pub const POSE_KEY_LIDAR_WORLD: &str = "cev/sensors/pose_world";
pub const POSE_KEY_ROBOT_WORLD: &str = "cev/localization/pose";

/// The `pose:` block of config.yaml: which zenoh key to take poses from, and
/// the LiDAR mount (lidar -> robot/rear axle) used when that key carries the
/// robot's pose rather than the LiDAR's.
#[derive(Clone, Debug)]
pub struct PoseConfig {
    pub pose_key: String,
    pub robot_from_lidar: Transform,
}

impl PoseConfig {
    pub fn parse(text: &str) -> Self {
        let deg = |key: &str| scalar_or(text, key, 0.0f32).to_radians();
        Self {
            pose_key: find_scalar(text, "pose_key").unwrap_or_else(|| POSE_KEY_LIDAR_WORLD.into()),
            robot_from_lidar: Transform {
                translation: Vector3::new(
                    scalar_or(text, "lidar_x", 0.0f32),
                    scalar_or(text, "lidar_y", 0.0f32),
                    scalar_or(text, "lidar_z", 0.0f32),
                ),
                rotation: UnitQuaternion::from_euler_angles(
                    deg("lidar_roll_deg"),
                    deg("lidar_pitch_deg"),
                    deg("lidar_yaw_deg"),
                ),
            },
        }
    }
}
