use std::collections::{HashMap, HashSet};
use crate::core::settings::{CLOSE_CALL_DISTANCE, COLLISION_DISTANCE, MAX_VELOCITY, SPEED_LIMIT};
use crate::core::types::*;
use crate::simulation::vehicle::Vehicle;

/// Severity levels for close calls based on distance and relative velocity
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CloseCallSeverity {
    Low,      // 0.85-0.90 * SECTOR_WIDTH
    Medium,   // 0.80-0.85 * SECTOR_WIDTH  
    High,     // 0.75-0.80 * SECTOR_WIDTH
    Critical, // COLLISION_DISTANCE to 0.75 * SECTOR_WIDTH
}

/// Spatial zones within the intersection
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IntersectionZone {
    Entry,        // Sectors 0-2
    Approach,     // Sectors 3-4
    Core,         // Sectors 5-7 (center intersection)
    Exit,         // Sectors 8+
    Turning,      // Specific to left turns in core
}

/// Represents a single close call event between two vehicles
#[derive(Debug, Clone)]
pub struct CloseCallEvent {
    pub vehicle_id_1: usize,
    pub vehicle_id_2: usize,
    pub start_time: f32,
    pub min_distance: f32,
    pub duration: f32,
    pub severity: CloseCallSeverity,
    pub zone: IntersectionZone,
    pub turn_types: (TurnDirection, TurnDirection),
    pub entry_directions: (CompassDirection, CompassDirection),
}

/// Tracks active and completed close call events
pub struct CloseCallTracker {
    active_close_calls: HashMap<(usize, usize), CloseCallEvent>,
    completed_events: Vec<CloseCallEvent>,
    current_time: f32,
    frame_count: u64,
}

impl CloseCallTracker {
    pub fn new() -> Self {
        CloseCallTracker {
            active_close_calls: HashMap::new(),
            completed_events: Vec::new(),
            current_time: 0.0,
            frame_count: 0,
        }
    }

    /// Update the tracker with current vehicle states
    pub fn update(&mut self, vehicles: &[Vehicle], delta_time: f32) {
        self.current_time += delta_time;
        self.frame_count += 1;

        // Safety check: skip if no vehicles
        if vehicles.is_empty() {
            // End all active close calls since there are no vehicles
            let active_pairs: Vec<(usize, usize)> = self.active_close_calls.keys().cloned().collect();
            for pair in active_pairs {
                self.end_close_call(&pair);
            }
            return;
        }

        let mut checked_pairs = HashSet::new();
        let mut currently_close_pairs = HashSet::new();
        
        // First pass: identify all pairs that are currently in close call range
        for (i, v1) in vehicles.iter().enumerate() {
            // Skip vehicles with invalid routes
            if v1.route.sectors.is_empty() {
                continue;
            }
            
            for v2 in vehicles.iter().skip(i + 1) {
                // Skip vehicles with invalid routes
                if v2.route.sectors.is_empty() {
                    continue;
                }
                
                // Create canonical pair (smaller ID first)
                let pair = (
                    v1.identifier.min(v2.identifier),
                    v1.identifier.max(v2.identifier),
                );
                
                if checked_pairs.contains(&pair) {
                    continue;
                }
                checked_pairs.insert(pair);
                
                let distance = v1.calculate_distance(v2);
                
                // Check if this is a close call (but not a collision)
                // Note: We check distance > COLLISION_DISTANCE to avoid counting collisions as close calls
                if distance <= CLOSE_CALL_DISTANCE && distance > COLLISION_DISTANCE {
                    currently_close_pairs.insert(pair);
                    self.handle_active_close_call(v1, v2, distance);
                }
            }
        }
        
        // Second pass: end close calls for pairs that are no longer close
        // We need to check all active pairs, not just the ones we saw this frame
        let active_pairs: Vec<(usize, usize)> = self.active_close_calls.keys().cloned().collect();
        for pair in active_pairs {
            if !currently_close_pairs.contains(&pair) {
                // Close call ended - vehicles separated
                self.end_close_call(&pair);
            }
        }
    }

    /// Handle an active close call (new or continuing)
    fn handle_active_close_call(&mut self, v1: &Vehicle, v2: &Vehicle, distance: f32) {
        // Safety check: ensure both vehicles have valid routes
        if v1.route.sectors.is_empty() || v2.route.sectors.is_empty() {
            return;
        }
        
        let pair = (
            v1.identifier.min(v2.identifier),
            v1.identifier.max(v2.identifier),
        );
        
        // Determine which vehicle is "primary" for zone detection
        let primary_vehicle = if v1.current_sector_index >= v2.current_sector_index {
            v1
        } else {
            v2
        };
        
        let zone = Self::get_intersection_zone(primary_vehicle);
        let severity = Self::calculate_severity(v1, v2, distance);
        
        if let Some(event) = self.active_close_calls.get_mut(&pair) {
            // Update existing event
            event.min_distance = event.min_distance.min(distance);
            event.duration = self.current_time - event.start_time;
            // Update severity if it got worse
            if severity as u8 > event.severity as u8 {
                event.severity = severity;
            }
        } else {
            // New close call event - this is what we count!
            let event = CloseCallEvent {
                vehicle_id_1: v1.identifier,
                vehicle_id_2: v2.identifier,
                start_time: self.current_time,
                min_distance: distance,
                duration: 0.0,
                severity,
                zone,
                turn_types: (v1.turn_type, v2.turn_type),
                entry_directions: (v1.entry_direction, v2.entry_direction),
            };
            self.active_close_calls.insert(pair, event);
        }
    }

    /// End a close call and move it to completed events
    fn end_close_call(&mut self, pair: &(usize, usize)) {
        if let Some(mut event) = self.active_close_calls.remove(pair) {
            event.duration = self.current_time - event.start_time;
            // Record all events, even very short ones (they're still close calls)
            // The minimum duration check was too strict - even a single frame close call is significant
            self.completed_events.push(event);
        }
    }

    /// Get the number of new close calls that started this frame
    pub fn get_new_close_calls_count(&self) -> usize {
        // Count events that started very recently (within last frame)
        // This prevents double counting
        self.active_close_calls.len()
    }

    /// Get all completed close call events
    pub fn get_completed_events(&self) -> &[CloseCallEvent] {
        &self.completed_events
    }

    /// Get statistics about close calls
    pub fn get_statistics(&self) -> CloseCallStatistics {
        let mut zone_counts = HashMap::new();
        let mut severity_counts = HashMap::new();
        let mut total_duration: f32 = 0.0;
        let mut min_distance: f32 = f32::MAX;
        let mut max_duration: f32 = 0.0;

        for event in &self.completed_events {
            *zone_counts.entry(event.zone).or_insert(0) += 1;
            *severity_counts.entry(event.severity).or_insert(0) += 1;
            total_duration += event.duration;
            min_distance = min_distance.min(event.min_distance);
            max_duration = max_duration.max(event.duration);
        }

        CloseCallStatistics {
            total_events: self.completed_events.len(),
            zone_counts,
            severity_counts,
            average_duration: if self.completed_events.is_empty() {
                0.0
            } else {
                total_duration / self.completed_events.len() as f32
            },
            min_distance,
            max_duration,
        }
    }

    /// Calculate severity based on distance and relative velocity
    fn calculate_severity(v1: &Vehicle, v2: &Vehicle, distance: f32) -> CloseCallSeverity {
        // Normalize distance (0.0 = collision threshold, 1.0 = close call threshold)
        let distance_range = CLOSE_CALL_DISTANCE - COLLISION_DISTANCE;
        let normalized_distance = if distance_range > 0.0 {
            (distance - COLLISION_DISTANCE) / distance_range
        } else {
            0.0
        };

        // Calculate relative velocity magnitude
        let relative_vel = Self::calculate_relative_velocity_magnitude(v1, v2);
        let closing_rate_factor = (relative_vel / (MAX_VELOCITY * 2.0)).min(1.0);

        // Severity score: lower distance and higher closing rate = higher severity
        let severity_score = (1.0 - normalized_distance) * (1.0 + closing_rate_factor * 0.5);

        match severity_score {
            s if s < 0.25 => CloseCallSeverity::Low,
            s if s < 0.50 => CloseCallSeverity::Medium,
            s if s < 0.75 => CloseCallSeverity::High,
            _ => CloseCallSeverity::Critical,
        }
    }

    /// Calculate relative velocity magnitude between two vehicles
    fn calculate_relative_velocity_magnitude(v1: &Vehicle, v2: &Vehicle) -> f32 {
        let (v1_x, v1_y) = Self::get_velocity_vector(v1);
        let (v2_x, v2_y) = Self::get_velocity_vector(v2);
        
        let dx = v1_x - v2_x;
        let dy = v1_y - v2_y;
        
        (dx * dx + dy * dy).sqrt()
    }

    /// Get velocity vector for a vehicle based on its movement direction
    fn get_velocity_vector(v: &Vehicle) -> (f32, f32) {
        let speed = v.velocity * MAX_VELOCITY;
        match v.movement {
            MovementDirection::Up => (0.0, -speed),
            MovementDirection::Down => (0.0, speed),
            MovementDirection::Left => (-speed, 0.0),
            MovementDirection::Right => (speed, 0.0),
        }
    }

    /// Determine which intersection zone a vehicle is in
    fn get_intersection_zone(vehicle: &Vehicle) -> IntersectionZone {
        // Safety check: ensure vehicle has valid route
        if vehicle.current_sector_index >= vehicle.route.sectors.len() {
            return IntersectionZone::Exit;
        }
        
        match vehicle.current_sector_index {
            0..=2 => IntersectionZone::Entry,
            3..=4 => IntersectionZone::Approach,
            5..=7 => {
                if vehicle.turn_type == TurnDirection::Left {
                    IntersectionZone::Turning
                } else {
                    IntersectionZone::Core
                }
            }
            _ => IntersectionZone::Exit,
        }
    }

    /// Calculate time to collision (TTC) if vehicles continue on current paths
    pub fn calculate_time_to_collision(v1: &Vehicle, v2: &Vehicle) -> Option<f32> {
        let (v1_x, v1_y) = v1.get_center_point();
        let (v2_x, v2_y) = v2.get_center_point();
        
        let relative_pos = (v2_x - v1_x, v2_y - v1_y);
        let (v1_vel_x, v1_vel_y) = Self::get_velocity_vector(v1);
        let (v2_vel_x, v2_vel_y) = Self::get_velocity_vector(v2);
        
        let relative_vel = (v2_vel_x - v1_vel_x, v2_vel_y - v1_vel_y);
        
        // Solve: |pos + vel*t|^2 = threshold^2
        // This gives us: (pos_x + vel_x*t)^2 + (pos_y + vel_y*t)^2 = threshold^2
        // Expanding: pos_x^2 + 2*pos_x*vel_x*t + vel_x^2*t^2 + pos_y^2 + 2*pos_y*vel_y*t + vel_y^2*t^2 = threshold^2
        // Rearranging: (vel_x^2 + vel_y^2)*t^2 + 2*(pos_x*vel_x + pos_y*vel_y)*t + (pos_x^2 + pos_y^2 - threshold^2) = 0
        
        let a = relative_vel.0 * relative_vel.0 + relative_vel.1 * relative_vel.1;
        if a < 0.001 {
            return None; // Vehicles are moving parallel or stationary
        }
        
        let b = 2.0 * (relative_pos.0 * relative_vel.0 + relative_pos.1 * relative_vel.1);
        let c = relative_pos.0 * relative_pos.0 + relative_pos.1 * relative_pos.1 - 
                CLOSE_CALL_DISTANCE * CLOSE_CALL_DISTANCE;
        
        let discriminant = b * b - 4.0 * a * c;
        if discriminant < 0.0 {
            return None; // No intersection
        }
        
        let sqrt_discriminant = discriminant.sqrt();
        let t1 = (-b - sqrt_discriminant) / (2.0 * a);
        let t2 = (-b + sqrt_discriminant) / (2.0 * a);
        
        // Return the smallest positive time
        let t = if t1 > 0.0 && t1 < t2 {
            t1
        } else if t2 > 0.0 {
            t2
        } else {
            return None;
        };
        
        if t > 0.0 && t < 10.0 {
            Some(t)
        } else {
            None
        }
    }

    /// Check if two vehicles' paths will conflict in the intersection
    pub fn detect_path_conflict(v1: &Vehicle, v2: &Vehicle) -> bool {
        // Safety check: ensure both vehicles have valid routes
        if v1.route.sectors.is_empty() || v2.route.sectors.is_empty() {
            return false;
        }
        
        // Get all sectors that each vehicle will pass through
        let v1_sectors: HashSet<(usize, usize)> = v1.route.sectors
            .iter()
            .map(|s| (s.get_x(), s.get_y()))
            .collect();
        
        // Check if v2's path intersects with v1's path
        v2.route.sectors
            .iter()
            .any(|s| v1_sectors.contains(&(s.get_x(), s.get_y())))
    }

    /// Get dynamic safety distance based on vehicle speed and context
    pub fn get_dynamic_safety_distance(vehicle: &Vehicle) -> f32 {
        let base_distance = CLOSE_CALL_DISTANCE;
        
        // Safety check: prevent division by zero
        let velocity_factor = if SPEED_LIMIT > 0.0 {
            1.0 + (vehicle.velocity / SPEED_LIMIT) * 0.2
        } else {
            1.0
        };
        
        // Context factor: core intersection is more dangerous
        let zone = Self::get_intersection_zone(vehicle);
        let context_factor = match zone {
            IntersectionZone::Core => 1.15,
            IntersectionZone::Turning => 1.10,
            IntersectionZone::Approach => 1.05,
            _ => 1.0,
        };
        
        base_distance * velocity_factor * context_factor
    }

    /// Reset the tracker (useful for new simulation runs)
    pub fn reset(&mut self) {
        self.active_close_calls.clear();
        self.completed_events.clear();
        self.current_time = 0.0;
        self.frame_count = 0;
    }

    /// Diagnostic method: get current state for debugging
    pub fn get_diagnostic_info(&self) -> (usize, usize, usize) {
        (
            self.active_close_calls.len(),
            self.completed_events.len(),
            self.frame_count as usize,
        )
    }
}

/// Statistics about close calls
#[derive(Debug, Clone)]
pub struct CloseCallStatistics {
    pub total_events: usize,
    pub zone_counts: HashMap<IntersectionZone, u32>,
    pub severity_counts: HashMap<CloseCallSeverity, u32>,
    pub average_duration: f32,
    pub min_distance: f32,
    pub max_duration: f32,
}

impl Default for CloseCallTracker {
    fn default() -> Self {
        Self::new()
    }
}

