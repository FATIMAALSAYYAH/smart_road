use rand::Rng;
use std::collections::HashSet;

use crate::core::types::*;
use crate::core::settings::FPS;
use crate::simulation::vehicle::Vehicle;
use crate::simulation::road_network::RoadSegment;
use crate::simulation::collision_detector::CollisionDetector;
use crate::simulation::metrics::Metrics;
use crate::simulation::close_call_tracker::CloseCallTracker;
use crate::simulation::pedestrian_manager::PedestrianManager;

pub struct SimulationManager {
    pub road_segments: [RoadSegment; 4],
    pub metrics: Metrics,
    pub total_vehicles_spawned: usize,
    close_call_tracker: CloseCallTracker,
    pub pedestrian_manager: PedestrianManager,
}

impl SimulationManager {
    pub fn new() -> SimulationManager {
        SimulationManager {
            road_segments: [
                RoadSegment::create(CompassDirection::North),
                RoadSegment::create(CompassDirection::East),
                RoadSegment::create(CompassDirection::South),
                RoadSegment::create(CompassDirection::West),
            ],
            metrics: Metrics::default(),
            total_vehicles_spawned: 0,
            close_call_tracker: CloseCallTracker::new(),
            pedestrian_manager: PedestrianManager::new(),
        }
    }

    pub fn update_simulation(&mut self) {
        // Compute which vehicles are allowed to enter the intersection this frame.
        // This prevents the "everyone rushes in" behavior when keys are spammed.
        self.update_intersection_permissions();

        let all_vehicles = self.collect_all_vehicles();

        // Update close call tracker with all vehicles
        let delta_time = 1.0 / FPS as f32;
        self.close_call_tracker.update(&all_vehicles, delta_time);

        // Process newly completed close call events and record them in metrics
        // Track how many we've already processed to avoid double counting
        let completed_events = self.close_call_tracker.get_completed_events();
        let processed_count = self.metrics.get_close_calls() as usize;
        for event in completed_events.iter().skip(processed_count) {
            self.metrics.record_close_call_event(
                event.severity,
                event.zone,
                event.min_distance,
                event.duration,
            );
        }

        // Update pedestrians
        self.pedestrian_manager.update(&all_vehicles);

        self.road_segments.iter_mut().for_each(|road| {
            road.cleanup_completed_vehicles(&mut self.metrics);

            road.lanes.iter_mut().for_each(|lane| {
                lane.iter_mut().for_each(|vehicle| {
                    if CollisionDetector::detect_collision(vehicle, &all_vehicles) {
                        self.metrics.increment_collisions();
                    }
                    // Note: Close calls are now handled by the tracker above

                    if CollisionDetector::detect_deadlock(&all_vehicles, vehicle) {
                        vehicle.stop_vehicle();
                        return;
                    }
                    self.metrics.record_velocity(vehicle.velocity);
                    vehicle.update_movement(&all_vehicles);
                });
            });
        });
    }

    /// Smart intersection strategy:
    /// - Vehicles may only enter the intersection core when granted access.
    /// - Vehicles already inside the intersection remain permitted.
    /// - Among vehicles waiting at the stop line, we grant access in FIFO order
    ///   (lower `identifier` first), while allowing multiple vehicles if their
    ///   intersection paths do not conflict.
    fn update_intersection_permissions(&mut self) {
        // Build a set of vehicles currently inside the intersection.
        let mut allowed_ids: HashSet<usize> = HashSet::new();
        let mut reserved_cells: HashSet<(usize, usize)> = HashSet::new();

        // Helper: intersection core occupancy based on the 12x12 path grid.
        let is_intersection = |x: usize, y: usize| (3..=8).contains(&x) && (3..=8).contains(&y);

        // 1) Vehicles currently in the intersection keep the permit.
        for road in &self.road_segments {
            for lane in &road.lanes {
                for v in lane {
                    let s = v.get_sector(0);
                    if is_intersection(s.get_x(), s.get_y()) {
                        allowed_ids.insert(v.identifier);
                        for sec in &v.route.sectors {
                            if is_intersection(sec.get_x(), sec.get_y()) {
                                reserved_cells.insert((sec.get_x(), sec.get_y()));
                            }
                        }
                    }
                }
            }
        }

        // 2) Candidates are the head vehicles of each lane that are about to enter.
        let mut candidates: Vec<(usize, usize, usize)> = Vec::new();
        // (identifier, road_index, lane_index)
        for (road_i, road) in self.road_segments.iter().enumerate() {
            for (lane_i, lane) in road.lanes.iter().enumerate() {
                if let Some(head) = lane.first() {
                    // only consider vehicles not already permitted
                    if allowed_ids.contains(&head.identifier) {
                        continue;
                    }
                    // about to enter: next sector is in the intersection
                    if head.current_sector_index + 1 < head.route.sectors.len() {
                        let next = head.get_sector(1);
                        if is_intersection(next.get_x(), next.get_y()) {
                            candidates.push((head.identifier, road_i, lane_i));
                        }
                    }
                }
            }
        }
        candidates.sort_by_key(|(id, _, _)| *id);

        // 3) Admit candidates if their planned intersection cells don't overlap.
        for (id, road_i, lane_i) in candidates {
            // Safe to unwrap; indices are from existing vectors.
            let vehicle = &self.road_segments[road_i].lanes[lane_i][0];
            let mut conflicts = false;
            for sec in &vehicle.route.sectors {
                if is_intersection(sec.get_x(), sec.get_y()) {
                    if reserved_cells.contains(&(sec.get_x(), sec.get_y())) {
                        conflicts = true;
                        break;
                    }
                }
            }
            if conflicts {
                continue;
            }

            allowed_ids.insert(id);
            for sec in &vehicle.route.sectors {
                if is_intersection(sec.get_x(), sec.get_y()) {
                    reserved_cells.insert((sec.get_x(), sec.get_y()));
                }
            }
        }

        // 4) Apply permit flags.
        for road in self.road_segments.iter_mut() {
            for lane in road.lanes.iter_mut() {
                for v in lane.iter_mut() {
                    v.can_enter_intersection = allowed_ids.contains(&v.identifier);
                }
            }
        }
    }

    pub fn spawn_vehicle(&mut self, direction: CompassDirection) {
        if self.collect_all_vehicles().iter().filter(|v| v.velocity == 0.0).count() >= 8 {
            return;
        }

        let road_index = match direction {
            CompassDirection::North => 0,
            CompassDirection::East => 1,
            CompassDirection::South => 2,
            CompassDirection::West => 3,
        };

        if let Some(turn_type) = self.road_segments[road_index].find_available_lane() {
            let vehicle = Vehicle::create(direction, turn_type, self.total_vehicles_spawned);
            self.road_segments[road_index].add_vehicle(vehicle);
            self.total_vehicles_spawned += 1;
        }
    }

    pub fn spawn_random_vehicle(&mut self) {
        match rand::thread_rng().gen_range(0..4) {
            0 => self.spawn_vehicle(CompassDirection::North),
            1 => self.spawn_vehicle(CompassDirection::East),
            2 => self.spawn_vehicle(CompassDirection::South),
            _ => self.spawn_vehicle(CompassDirection::West),
        }
    }

    pub fn collect_all_vehicles(&self) -> Vec<Vehicle> {
        let mut vehicles = Vec::new();
        for road in self.road_segments.iter() {
            // Iterate through all 3 lanes
            for lane in &road.lanes {
                // Take first 5 vehicles from each lane to support better queuing
                // This allows vehicles to see multiple vehicles ahead in the same lane
                // and maintain proper queue spacing even with longer queues
                for vehicle in lane.iter().take(5) {
                    // Include all vehicles in the intersection area (sectors 0-11)
                    // This ensures we catch close calls at entry and exit points too
                    if vehicle.current_sector_index < 12 {
                        vehicles.push(vehicle.clone());
                    }
                }
            }
        }
        vehicles
    }

    pub fn get_all_vehicles_for_rendering(&self) -> Vec<Vehicle> {
        let mut vehicles = Vec::new();
        for road in &self.road_segments {
            for lane in &road.lanes {
                for vehicle in lane.iter() {
                    vehicles.push(vehicle.clone());
                }
            }
        }
        vehicles
    }

    /// Get detailed close call statistics
    pub fn get_close_call_statistics(&self) -> crate::simulation::close_call_tracker::CloseCallStatistics {
        self.close_call_tracker.get_statistics()
    }

    /// Get the close call tracker (for advanced analysis)
    pub fn get_close_call_tracker(&self) -> &CloseCallTracker {
        &self.close_call_tracker
    }

    /// Spawn a random pedestrian at a random crosswalk
    pub fn spawn_random_pedestrian(&mut self) {
        self.pedestrian_manager.spawn_random_pedestrian();
    }

    /// Spawn a pedestrian at a specific crosswalk (0=North, 1=East, 2=South, 3=West)
    pub fn spawn_pedestrian_at_crosswalk(&mut self, crosswalk_id: usize) {
        self.pedestrian_manager.spawn_pedestrian_at_crosswalk(crosswalk_id);
    }

    /// Reset the simulation to initial state
    pub fn reset(&mut self) {
        eprintln!("[DEBUG] Reset called - starting reset process");

        // Clear all vehicles from all lanes
        eprintln!("[DEBUG] Clearing vehicles from lanes");
        for road in self.road_segments.iter_mut() {
            road.lanes[0].clear();
            road.lanes[1].clear();
            road.lanes[2].clear();
        }
        eprintln!("[DEBUG] Vehicles cleared");

        // Reset metrics
        eprintln!("[DEBUG] Resetting metrics");
        self.metrics = Metrics::default();

        // Reset vehicle counter
        eprintln!("[DEBUG] Resetting vehicle counter");
        self.total_vehicles_spawned = 0;

        // Reset close call tracker
        eprintln!("[DEBUG] Resetting close call tracker");
        self.close_call_tracker.reset();

        // Reset pedestrians
        eprintln!("[DEBUG] Resetting pedestrians");
        self.pedestrian_manager.reset();

        eprintln!("[DEBUG] Reset complete");
    }
}

impl Default for SimulationManager {
    fn default() -> Self {
        Self::new()
    }
}

