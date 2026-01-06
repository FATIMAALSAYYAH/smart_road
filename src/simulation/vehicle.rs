use rand::Rng;
use std::time::SystemTime;

use crate::core::settings::*;
use crate::core::types::*;
use crate::simulation::pathfinding::{Path, Sector};
use crate::simulation::metrics::Metrics;

#[derive(Clone, Debug)]
pub struct Vehicle {
    pub position_x: f32,
    pub position_y: f32,
    pub current_sector_index: usize,
    pub movement: MovementDirection,
    pub velocity: f32,
    pub turn_type: TurnDirection,
    pub route: Path,
    pub entry_direction: CompassDirection,
    pub identifier: usize,
    spawn_time: SystemTime,
    pub model_type: VehicleModel,
    /// Set by the smart intersection manager each frame.
    /// When `false`, this vehicle must not enter the intersection core.
    pub can_enter_intersection: bool,
}

impl PartialEq for Vehicle {
    fn eq(&self, other: &Self) -> bool {
        self.identifier == other.identifier
    }
}

impl Vehicle {
    pub fn create(
        entry_direction: CompassDirection,
        turn_type: TurnDirection,
        identifier: usize,
    ) -> Vehicle {
        let route = Path::create(&entry_direction, &turn_type);
        let (x, y) = calculate_entry_position(&route.sectors[0], &entry_direction);
        Vehicle {
            position_x: x,
            position_y: y,
            current_sector_index: 0,
            movement: match &entry_direction {
                CompassDirection::North => MovementDirection::Down,
                CompassDirection::East => MovementDirection::Left,
                CompassDirection::South => MovementDirection::Up,
                CompassDirection::West => MovementDirection::Right,
            },
            velocity: 1.0,
            identifier,
            turn_type,
            route,
            entry_direction,
            spawn_time: SystemTime::now(),
            model_type: match rand::thread_rng().gen_range(0..5) {
                0 => VehicleModel::Viper,
                1 => VehicleModel::Audi,
                _ => VehicleModel::Standard,
            },
            can_enter_intersection: true,
        }
    }

    pub fn update_movement(&mut self, all_vehicles: &[Vehicle]) {
        // Safety check: ensure vehicle has valid route
        if self.route.sectors.is_empty() {
            return;
        }

        // Handle vehicle queuing: maintain proper spacing behind vehicles in the same lane
        self.queue_behind_vehicle(all_vehicles);

        // If the intersection manager didn't grant access yet and our next sector
        // is inside the intersection, start slowing down early ("creep" behavior)
        // so we don't aggressively rush the stop line.
        if !self.can_enter_intersection && self.next_sector_is_intersection() {
            if self.velocity > CRUISE_SPEED {
                self.velocity = CRUISE_SPEED;
            }
        }

        // If we're stopped at the intersection but now have permission, resume movement
        if self.can_enter_intersection && self.next_sector_is_intersection() && self.velocity < 0.1 {
            // Check if there's no vehicle directly ahead blocking us
            let vehicle_ahead_blocking = self.is_vehicle_directly_ahead(all_vehicles);
            if !vehicle_ahead_blocking {
                // Resume movement gradually
                self.velocity = CRUISE_SPEED * 0.5;
            }
        }

        self.advance_along_path(all_vehicles);

        // Safety check before accessing sector
        if self.current_sector_index < self.route.sectors.len() {
            self.movement = self.get_sector(0).movement;
        }

        self.update_position(all_vehicles);

        if self.turn_type == TurnDirection::Right {
            self.apply_acceleration(SCAN_DISTANCE);
            return;
        }

        if self.current_sector_index < 2 {
            // Early sectors: still apply forward scanning to allow acceleration
            self.scan_forward(all_vehicles);
            return;
        }

        if self.turn_type == TurnDirection::Straight && (3..=7).contains(&self.current_sector_index) {
            self.check_sector_ahead(all_vehicles);
        }

        if self.current_sector_index == 3 && self.get_sector_position() > CLOSE_CALL_DISTANCE {
            self.check_passing_scenario(all_vehicles);
        }

        if self.turn_type == TurnDirection::Left && (5..=7).contains(&self.current_sector_index) {
            self.scan_center_intersection(all_vehicles);
        }

        if self.current_sector_index >= 8 {
            self.scan_forward(all_vehicles);
            return;
        }

        self.align_to_sector();
        self.perform_ray_cast(all_vehicles);
        self.scan_forward(all_vehicles);
    }

    pub fn apply_acceleration(&mut self, distance: f32) {
        let factor = if distance >= SCAN_DISTANCE {
            1.0
        } else {
            distance / SCAN_DISTANCE
        };
        let velocity_increase = (SPEED_LIMIT - self.velocity) / FPS as f32 * factor;
        if self.velocity < SPEED_LIMIT {
            self.velocity += velocity_increase;
        }
    }

    pub fn apply_braking(&mut self, distance: f32) {
        let velocity_reduction = self.velocity - distance / SCAN_DISTANCE;
        if velocity_reduction < 0.0 {
            return;
        }
        self.velocity -= velocity_reduction;
        if self.velocity < 0.3 {
            self.stop_vehicle();
        }
    }

    pub fn stop_vehicle(&mut self) {
        self.velocity = 0.0;
    }

    fn update_position(&mut self, vehicles: &[Vehicle]) {
        let factor = match vehicles
            .iter()
            .filter(|v| self.identifier != v.identifier && self.calculate_distance(v) < ACCELERATION_DISTANCE)
            .count()
        {
            0 => 1.05,
            1 => 1.00,
            _ => 0.90,
        };
        match self.movement {
            MovementDirection::Up => self.position_y -= self.velocity * MAX_VELOCITY * factor,
            MovementDirection::Right => self.position_x += self.velocity * MAX_VELOCITY * factor,
            MovementDirection::Down => self.position_y += self.velocity * MAX_VELOCITY * factor,
            MovementDirection::Left => self.position_x -= self.velocity * MAX_VELOCITY * factor,
        }
    }

    pub fn get_sector_position(&self) -> f32 {
        // Safety check: ensure we have a valid sector
        if self.current_sector_index >= self.route.sectors.len() || self.route.sectors.is_empty() {
            return 0.0;
        }
        
        let sector = self.get_sector(0);
        match self.movement {
            MovementDirection::Up => {
                SECTOR_WIDTH - (self.position_y - sector.get_y() as f32 * SECTOR_WIDTH)
            }
            MovementDirection::Right => {
                SECTOR_WIDTH - (sector.get_x() as f32 * SECTOR_WIDTH - self.position_x)
            }
            MovementDirection::Down => {
                SECTOR_WIDTH - (sector.get_y() as f32 * SECTOR_WIDTH - self.position_y)
            }
            MovementDirection::Left => {
                SECTOR_WIDTH - (self.position_x - sector.get_x() as f32 * SECTOR_WIDTH)
            }
        }
    }

    fn advance_along_path(&mut self, vehicles: &[Vehicle]) {
        // Safety check: ensure we have enough sectors
        if self.current_sector_index + 2 > self.route.sectors.len() || self.route.sectors.is_empty() {
            return;
        }
        
        // Safety check before accessing sectors
        let next_sector = if self.current_sector_index + 1 < self.route.sectors.len() {
            self.get_sector(1)
        } else {
            return; // Can't advance, already at end
        };
        
        let vehicle_ahead = vehicles.iter().any(|v| {
            if v.route.sectors.is_empty() || v.current_sector_index >= v.route.sectors.len() {
                false
            } else {
                v.get_sector(0) == next_sector
            }
        });

        let current = if self.current_sector_index < self.route.sectors.len() {
            &self.route.sectors[self.current_sector_index]
        } else {
            return; // Invalid state
        };
        let should_advance = match self.movement {
            MovementDirection::Up => {
                self.position_y - self.velocity * MAX_VELOCITY <= current.get_y() as f32 * SECTOR_WIDTH
            }
            MovementDirection::Right => {
                self.position_x + self.velocity * MAX_VELOCITY >= current.get_x() as f32 * SECTOR_WIDTH
            }
            MovementDirection::Down => {
                self.position_y + self.velocity * MAX_VELOCITY >= current.get_y() as f32 * SECTOR_WIDTH
            }
            MovementDirection::Left => {
                self.position_x - self.velocity * MAX_VELOCITY <= current.get_x() as f32 * SECTOR_WIDTH
            }
        };

        if should_advance {
            if vehicle_ahead {
                self.stop_vehicle();
                return;
            }

            // Smart-intersection rule: if the next sector is inside the intersection core and
            // we were not granted access this frame, do not enter. We stop at the stop line.
            if self.next_sector_is_intersection() && !self.can_enter_intersection {
                self.stop_vehicle();
                return;
            }

            self.current_sector_index += 1;
        }
    }

    pub fn align_to_sector(&mut self) {
        // Safety check: prevent index out of bounds
        if self.current_sector_index == 0 || self.route.sectors.is_empty() {
            return;
        }
        
        let previous_index = self.current_sector_index - 1;
        if previous_index >= self.route.sectors.len() {
            return;
        }
        
        let previous_sector = &self.route.sectors[previous_index];
        let current_sector = self.get_sector(0);

        if current_sector.get_x() != previous_sector.get_x() {
            self.position_y = SECTOR_WIDTH * current_sector.get_y() as f32;
        }

        if current_sector.get_y() != previous_sector.get_y() {
            self.position_x = SECTOR_WIDTH * current_sector.get_x() as f32;
        }
    }

    pub fn get_sector(&self, offset: usize) -> Sector {
        // Safety check: prevent index out of bounds panic
        let index = self.current_sector_index + offset;
        if index >= self.route.sectors.len() || self.route.sectors.is_empty() {
            // Return the last sector if we're out of bounds
            // This can happen when a vehicle has completed its route
            // If route is empty (shouldn't happen but safety first), create a default sector
            return self.route.sectors.last().cloned()
                .unwrap_or_else(|| Sector::create(0, 0, MovementDirection::Up));
        }
        self.route.sectors[index].clone()
    }

    pub fn get_bounding_box(&self) -> BoundingBox {
        BoundingBox {
            top: self.position_y,
            right: self.position_x + SECTOR_WIDTH,
            bottom: self.position_y + SECTOR_WIDTH,
            left: self.position_x,
        }
    }

    pub fn record_travel_time(&self, metrics: &mut Metrics) {
        let duration = SystemTime::now().duration_since(self.spawn_time).unwrap();
        metrics.record_time(duration.as_secs_f32());
    }

    pub fn has_completed_route(&self) -> bool {
        match self.movement {
            MovementDirection::Up => self.get_bounding_box().bottom <= 0.0,
            MovementDirection::Right => self.get_bounding_box().left >= WINDOW_SIZE as f32,
            MovementDirection::Down => self.get_bounding_box().top >= WINDOW_SIZE as f32,
            MovementDirection::Left => self.get_bounding_box().right <= 0.0,
        }
    }

    pub fn get_center_point(&self) -> (f32, f32) {
        let bounds = self.get_bounding_box();
        (
            bounds.left + ((bounds.right - bounds.left) / 2.0),
            bounds.top + ((bounds.bottom - bounds.top) / 2.0),
        )
    }

    pub fn calculate_distance(&self, other: &Vehicle) -> f32 {
        let (x, y) = self.get_center_point();
        let (x2, y2) = other.get_center_point();
        let (dx, dy) = ((x - x2).abs(), (y - y2).abs());
        (dx * dx + dy * dy).sqrt()
    }

    pub fn scan_forward(&mut self, vehicles: &[Vehicle]) {
        let scan_x = self.get_bounding_box().left + MARGIN..=self.get_bounding_box().right - MARGIN;
        let scan_y = self.get_bounding_box().top + MARGIN..=self.get_bounding_box().bottom - MARGIN;

        let mut distance = WINDOW_SIZE as f32;
        for vehicle in vehicles.iter().filter(|v| v.identifier != self.identifier) {
            if self.calculate_distance(vehicle) > distance {
                continue;
            }

            let (x, y) = vehicle.get_center_point();
            let (self_x, self_y) = self.get_center_point();
            match self.movement {
                MovementDirection::Up => {
                    if y < self_y && scan_x.contains(&x) {
                        distance = self.calculate_distance(vehicle);
                    }
                }
                MovementDirection::Down => {
                    if y > self_y && scan_x.contains(&x) {
                        distance = self.calculate_distance(vehicle);
                    }
                }
                MovementDirection::Right => {
                    if x > self_x && scan_y.contains(&y) {
                        distance = self.calculate_distance(vehicle);
                    }
                }
                MovementDirection::Left => {
                    if x < self_x && scan_y.contains(&y) {
                        distance = self.calculate_distance(vehicle);
                    }
                }
            }
        }
        if distance > ACCELERATION_DISTANCE {
            self.apply_acceleration(distance);
        } else {
            self.apply_braking(distance);
        }
    }

    pub fn perform_ray_cast(&mut self, vehicles: &[Vehicle]) {
        let mut distance = SCAN_DISTANCE;
        for vehicle in vehicles.iter().filter(|v| {
            self.has_longer_distance_to_exit(v)
                && self.calculate_distance(v) < SCAN_DISTANCE
                && self.paths_intersect(v)
        }) {
            if self.calculate_distance(vehicle) > distance {
                continue;
            }

            let (x, y) = self.get_center_point();
            let (x2, y2) = vehicle.get_center_point();

            match self.movement {
                MovementDirection::Up => {
                    if y > y2 {
                        distance = self.calculate_distance(vehicle);
                    }
                }
                MovementDirection::Down => {
                    if y < y2 {
                        distance = self.calculate_distance(vehicle);
                    }
                }
                MovementDirection::Right => {
                    if x < x2 {
                        distance = self.calculate_distance(vehicle);
                    }
                }
                MovementDirection::Left => {
                    if x > x2 {
                        distance = self.calculate_distance(vehicle);
                    }
                }
            }
        }

        if distance < SCAN_DISTANCE {
            self.apply_braking(distance);
        }
    }

    pub fn check_passing_scenario(&mut self, vehicles: &[Vehicle]) {
        let index_range = if self.turn_type == TurnDirection::Straight {
            6..=8
        } else {
            5..=7
        };
        if vehicles.iter().any(|v| {
            v.identifier != self.identifier
                && v.turn_type == TurnDirection::Straight
                && self.entry_direction != v.entry_direction
                && self.calculate_distance(v) < SCAN_DISTANCE
                && index_range.contains(&v.current_sector_index)
        }) {
            self.stop_vehicle();
        }
    }

    pub fn check_sector_ahead(&mut self, vehicles: &[Vehicle]) {
        // Safety check: ensure we can access next sector
        if self.current_sector_index + 1 >= self.route.sectors.len() || self.route.sectors.is_empty() {
            return;
        }
        
        let next_sector = self.get_sector(1);
        if let Some(vehicle) = vehicles
            .iter()
            .find(|v| {
                v.identifier != self.identifier 
                    && v.current_sector_index < v.route.sectors.len()
                    && !v.route.sectors.is_empty()
                    && next_sector.eq(&v.get_sector(0))
            })
        {
            self.apply_braking(self.calculate_distance(vehicle));
        }
    }

    pub fn scan_center_intersection(&mut self, vehicles: &[Vehicle]) {
        if vehicles
            .iter()
            .any(|v| {
                self.identifier < v.identifier
                    && (5..=7).contains(&v.current_sector_index)
                    && v.turn_type == TurnDirection::Left
            }) {
            self.velocity = CRUISE_SPEED;
        }
    }

    fn paths_intersect(&self, other: &Vehicle) -> bool {
        // Safety check: ensure both vehicles have valid routes and sectors
        if self.route.sectors.is_empty() || other.route.sectors.is_empty() {
            return false;
        }
        
        let end_index = (self.current_sector_index + 2).min(self.route.sectors.len() - 1);
        if self.current_sector_index > end_index {
            return false;
        }
        
        for sector in &self.route.sectors[self.current_sector_index..=end_index] {
            // Safety check for other vehicle's sectors
            if other.current_sector_index + 1 < other.route.sectors.len() {
                if sector.eq(&other.get_sector(1)) {
                    return true;
                }
            }
            if other.current_sector_index < other.route.sectors.len() {
                if sector.eq(&other.get_sector(0)) && other.get_sector_position() < SECTOR_WIDTH / 2.0 {
                    return true;
                }
            }
        }
        false
    }

    fn has_longer_distance_to_exit(&self, other: &Vehicle) -> bool {
        self.route.sectors.len() as f32 * SECTOR_WIDTH
            - (self.current_sector_index as f32 * SECTOR_WIDTH + self.get_sector_position())
            > other.route.sectors.len() as f32 * SECTOR_WIDTH
                - (other.current_sector_index as f32 * SECTOR_WIDTH + other.get_sector_position())
    }

    /// Check if another vehicle is in the same lane (same entry direction and turn type)
    fn is_same_lane(&self, other: &Vehicle) -> bool {
        self.entry_direction == other.entry_direction && self.turn_type == other.turn_type
    }

    /// Check if another vehicle is ahead of this vehicle based on movement direction
    fn is_vehicle_ahead(&self, other: &Vehicle) -> bool {
        let (self_x, self_y) = self.get_center_point();
        let (other_x, other_y) = other.get_center_point();

        match self.movement {
            MovementDirection::Up => other_y < self_y,
            MovementDirection::Down => other_y > self_y,
            MovementDirection::Left => other_x < self_x,
            MovementDirection::Right => other_x > self_x,
        }
    }

    /// Check if there's a vehicle directly ahead in the next sector
    fn is_vehicle_directly_ahead(&self, vehicles: &[Vehicle]) -> bool {
        // Safety check: ensure we can access next sector
        if self.current_sector_index + 1 >= self.route.sectors.len() || self.route.sectors.is_empty() {
            return false;
        }

        let next_sector = self.get_sector(1);
        vehicles.iter().any(|v| {
            if v.identifier == self.identifier || v.route.sectors.is_empty() || v.current_sector_index >= v.route.sectors.len() {
                false
            } else {
                v.get_sector(0) == next_sector
            }
        })
    }

    /// Find the closest vehicle ahead in the same lane
    fn find_vehicle_ahead_in_lane<'a>(&self, vehicles: &'a [Vehicle]) -> Option<&'a Vehicle> {
        vehicles
            .iter()
            .filter(|v| {
                v.identifier != self.identifier
                    && self.is_same_lane(v)
                    && self.is_vehicle_ahead(v)
            })
            .min_by(|a, b| {
                let dist_a = self.calculate_distance(a);
                let dist_b = self.calculate_distance(b);
                dist_a.partial_cmp(&dist_b).unwrap_or(std::cmp::Ordering::Equal)
            })
    }

    /// Handle queuing behavior: maintain proper spacing behind vehicle ahead in same lane
    fn queue_behind_vehicle(&mut self, vehicles: &[Vehicle]) {
        if let Some(vehicle_ahead) = self.find_vehicle_ahead_in_lane(vehicles) {
            let distance = self.calculate_distance(vehicle_ahead);

            // If the vehicle ahead is stopped or very slow, we need to stop too
            if vehicle_ahead.velocity < 0.1 {
                // Vehicle ahead is stopped - maintain queue spacing
                if distance < QUEUE_SPACING * 1.2 {
                    // Stop if we're within queue spacing
                    if distance < QUEUE_SPACING * 0.6 {
                        self.stop_vehicle();
                    } else {
                        // Gradual braking as we approach the stopped vehicle
                        let brake_factor = (distance - QUEUE_SPACING * 0.6) / (QUEUE_SPACING * 0.6);
                        self.velocity *= brake_factor.max(0.1);
                        if self.velocity < 0.2 {
                            self.stop_vehicle();
                        }
                    }
                }
            } else {
                // Vehicle ahead is moving - match its speed and maintain spacing
                if distance < QUEUE_SPACING {
                    // Too close - brake harder
                    if distance < QUEUE_SPACING * 0.5 {
                        self.stop_vehicle();
                    } else {
                        // Gradual braking based on distance
                        let brake_factor = distance / QUEUE_SPACING;
                        self.velocity *= brake_factor;
                        if self.velocity < 0.3 {
                            self.stop_vehicle();
                        }
                    }
                } else if distance < QUEUE_SPACING * 2.0 {
                    // Approaching - match the speed of vehicle ahead
                    let target_velocity = vehicle_ahead.velocity.min(CRUISE_SPEED * (distance / (QUEUE_SPACING * 2.0)));
                    if self.velocity > target_velocity {
                        self.velocity = target_velocity.max(0.3);
                    }
                }
            }
        }
    }
}

impl Vehicle {
    fn next_sector_is_intersection(&self) -> bool {
        if self.current_sector_index + 1 >= self.route.sectors.len() {
            return false;
        }
        is_intersection_sector(&self.get_sector(1))
    }
}

fn is_intersection_sector(sector: &Sector) -> bool {
    // The provided paths use a 12x12 grid. The intersection core occupies the center.
    // Path turning points confirm the intersection spans x/y in [3..=8].
    let x = sector.get_x();
    let y = sector.get_y();
    (3..=8).contains(&x) && (3..=8).contains(&y)
}

fn calculate_entry_position(sector: &Sector, direction: &CompassDirection) -> (f32, f32) {
    match direction {
        CompassDirection::West => (
            SECTOR_WIDTH * sector.get_x() as f32 - SECTOR_WIDTH,
            SECTOR_WIDTH * sector.get_y() as f32,
        ),
        CompassDirection::East => (
            SECTOR_WIDTH * sector.get_x() as f32 + SECTOR_WIDTH,
            SECTOR_WIDTH * sector.get_y() as f32,
        ),
        CompassDirection::North => (
            SECTOR_WIDTH * sector.get_x() as f32,
            SECTOR_WIDTH * sector.get_y() as f32 - SECTOR_WIDTH,
        ),
        CompassDirection::South => (
            SECTOR_WIDTH * sector.get_x() as f32,
            SECTOR_WIDTH * sector.get_y() as f32 + SECTOR_WIDTH,
        ),
    }
}

