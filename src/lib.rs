// Core configuration and constants
pub mod core {
    pub mod settings;
    pub mod types;
}

// Simulation engine - all traffic logic
pub mod simulation {
    pub mod vehicle;
    pub mod road_network;
    pub mod pathfinding;
    pub mod collision_detector;
    pub mod metrics;
    pub mod simulation_manager;
    pub mod close_call_tracker;
    pub mod pedestrian;
    pub mod crosswalk;
    pub mod pedestrian_manager;
}

// Graphics and rendering
pub mod graphics {
    pub mod renderer;
    pub mod asset_manager;
    pub mod ui;
}

// Input handling
pub mod input {
    pub mod controller;
}

// Main application
pub mod application {
    pub mod app_state;
}
