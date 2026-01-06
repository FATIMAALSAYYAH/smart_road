use std::collections::HashMap;
use crate::core::settings::FPS;
use crate::simulation::close_call_tracker::{CloseCallSeverity, IntersectionZone};

#[derive(PartialEq, Debug)]
pub struct Metrics {
    max_vehicles: usize,
    max_velocity: f32,
    min_velocity: f32,
    max_time: f32,
    min_time: f32,
    close_calls: u32,
    collisions: u32,
    // Enhanced close call tracking
    close_calls_by_severity: HashMap<CloseCallSeverity, u32>,
    close_calls_by_zone: HashMap<IntersectionZone, u32>,
    total_close_call_duration: f32,
    min_close_call_distance: f32,
}

impl Metrics {
    pub fn new() -> Metrics {
        Metrics {
            max_vehicles: 0,
            max_velocity: 0.0,
            min_velocity: 0.0,
            max_time: 0.0,
            min_time: 0.0,
            close_calls: 0,
            collisions: 0,
            close_calls_by_severity: HashMap::new(),
            close_calls_by_zone: HashMap::new(),
            total_close_call_duration: 0.0,
            min_close_call_distance: f32::MAX,
        }
    }

    pub fn update_max_vehicles(&mut self, count: usize) {
        if count > self.max_vehicles {
            self.max_vehicles = count;
        }
    }

    pub fn record_velocity(&mut self, velocity: f32) {
        self.update_min_velocity(velocity);
        self.update_max_velocity(velocity);
    }

    pub fn update_max_velocity(&mut self, velocity: f32) {
        if velocity > self.max_velocity {
            self.max_velocity = velocity;
        }
    }

    pub fn update_min_velocity(&mut self, velocity: f32) {
        if self.min_velocity == 0.0 {
            self.min_velocity = velocity;
        }
        if velocity < self.min_velocity {
            self.min_velocity = velocity;
        }
    }

    pub fn record_time(&mut self, time: f32) {
        self.update_min_time(time);
        self.update_max_time(time);
    }

    pub fn update_max_time(&mut self, time: f32) {
        if time > self.max_time {
            self.max_time = time;
        }
    }

    pub fn update_min_time(&mut self, time: f32) {
        if self.min_time == 0.0 {
            self.min_time = time;
        }
        if time < self.min_time {
            self.min_time = time;
        }
    }

    pub fn increment_close_calls(&mut self) {
        self.close_calls += 1;
    }

    /// Record a close call event with severity and zone information
    pub fn record_close_call_event(&mut self, severity: CloseCallSeverity, zone: IntersectionZone, distance: f32, duration: f32) {
        self.close_calls += 1;
        *self.close_calls_by_severity.entry(severity).or_insert(0) += 1;
        *self.close_calls_by_zone.entry(zone).or_insert(0) += 1;
        self.total_close_call_duration += duration;
        self.min_close_call_distance = self.min_close_call_distance.min(distance);
    }

    pub fn get_close_calls_by_severity(&self) -> &HashMap<CloseCallSeverity, u32> {
        &self.close_calls_by_severity
    }

    pub fn get_close_calls_by_zone(&self) -> &HashMap<IntersectionZone, u32> {
        &self.close_calls_by_zone
    }

    pub fn get_average_close_call_duration(&self) -> f32 {
        if self.close_calls > 0 {
            self.total_close_call_duration / self.close_calls as f32
        } else {
            0.0
        }
    }

    pub fn get_min_close_call_distance(&self) -> f32 {
        if self.min_close_call_distance == f32::MAX {
            0.0
        } else {
            self.min_close_call_distance
        }
    }

    pub fn increment_collisions(&mut self) {
        self.collisions += 1;
    }

    pub fn get_max_vehicles(&self) -> usize {
        self.max_vehicles
    }

    pub fn get_max_velocity(&self) -> f32 {
        self.max_velocity
    }

    pub fn get_min_velocity(&self) -> f32 {
        self.min_velocity
    }

    pub fn get_max_time(&self) -> f32 {
        self.max_time
    }

    pub fn get_min_time(&self) -> f32 {
        self.min_time
    }

    pub fn get_close_calls(&self) -> u32 {
        // Return raw count since we're now tracking distinct events, not frames
        self.close_calls
    }

    /// Get close calls normalized by simulation time (for display purposes)
    pub fn get_close_calls_normalized(&self) -> u32 {
        (self.close_calls / 2) / FPS as u32
    }

    pub fn get_collisions(&self) -> u32 {
        (self.collisions / 2) / FPS as u32
    }
}

impl Default for Metrics {
    fn default() -> Self {
        Self::new()
    }
}

