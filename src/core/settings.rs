pub const WINDOW_SIZE: i32 = 1000;
pub const FPS: u64 = 60;
pub const WINDOW_TITLE: &str = "Smart-Road | Grit:lab";

pub const SECTOR_WIDTH: f32 = WINDOW_SIZE as f32 / 12.0;

// Close call distance: vehicles within this distance are considered in a "close call"
// Made slightly larger to catch more realistic close calls
pub const CLOSE_CALL_DISTANCE: f32 = SECTOR_WIDTH * 1.2;
// Collision distance: vehicles within this distance are considered colliding
pub const COLLISION_DISTANCE: f32 = SECTOR_WIDTH * 0.8;
pub const SCAN_DISTANCE: f32 = SECTOR_WIDTH * 3.0;
pub const ACCELERATION_DISTANCE: f32 = SCAN_DISTANCE / 2.0;

pub const SPEED_LIMIT: f32 = 2.0;
pub const MAX_VELOCITY: f32 = (SECTOR_WIDTH * SPEED_LIMIT) / FPS as f32;

pub const CRUISE_SPEED: f32 = SPEED_LIMIT * 0.35;
pub const MARGIN: f32 = 4.0;
pub const RANDOM_INTERVAL: u64 = WINDOW_SIZE as u64 / SPEED_LIMIT as u64;

// Queue spacing: minimum distance to maintain between vehicles in the same lane when queuing
pub const QUEUE_SPACING: f32 = SECTOR_WIDTH * 1.0;

// Pedestrian settings
pub const PEDESTRIAN_SPEED: f32 = MAX_VELOCITY * 0.4; // Pedestrians walk slower than vehicles
pub const PEDESTRIAN_QUEUE_SPACING: f32 = SECTOR_WIDTH * 0.3; // Spacing between pedestrians in queue
pub const PEDESTRIAN_SIZE: f32 = SECTOR_WIDTH * 0.25; // Visual size of pedestrian
pub const PEDESTRIAN_SPAWN_INTERVAL: u64 = RANDOM_INTERVAL * 3; // Spawn less frequently than vehicles

