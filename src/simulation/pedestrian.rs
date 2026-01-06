use crate::core::settings::*;
use crate::core::types::*;
use crate::simulation::vehicle::Vehicle;
use crate::simulation::crosswalk::Crosswalk;

/// Represents the state of a pedestrian in the simulation
#[derive(Debug, Clone, PartialEq)]
pub enum PedestrianState {
    /// Waiting in queue at crosswalk
    Queuing,
    /// Currently crossing the street
    Crossing,
    /// Completed crossing and exiting
    Completed,
}

/// Represents a pedestrian entity in the simulation
#[derive(Debug, Clone)]
pub struct Pedestrian {
    pub position_x: f32,
    pub position_y: f32,
    pub state: PedestrianState,
    pub crosswalk_id: usize,
    pub identifier: usize,
    pub queue_position: usize,
    /// Direction the pedestrian is moving while crossing
    pub movement_direction: MovementDirection,
    /// Target position to reach when crossing
    target_x: f32,
    target_y: f32,
    /// Walking speed (slower than vehicles)
    velocity: f32,
    /// Time spent waiting (for metrics)
    wait_time: f32,
}

impl Pedestrian {
    /// Create a new pedestrian at a crosswalk
    pub fn new(crosswalk_id: usize, identifier: usize, queue_position: usize) -> Self {
        let crosswalk = Crosswalk::get_by_id(crosswalk_id);
        let (x, y) = crosswalk.get_queue_position(queue_position);
        
        Pedestrian {
            position_x: x,
            position_y: y,
            state: PedestrianState::Queuing,
            crosswalk_id,
            identifier,
            queue_position,
            movement_direction: crosswalk.crossing_direction,
            target_x: crosswalk.target_x,
            target_y: crosswalk.target_y,
            velocity: PEDESTRIAN_SPEED,
            wait_time: 0.0,
        }
    }

    /// Update pedestrian position and state
    pub fn update(&mut self, vehicles: &[Vehicle], all_pedestrians: &[Pedestrian]) {
        match self.state {
            PedestrianState::Queuing => {
                self.wait_time += 1.0 / FPS as f32;
                
                // Check if we're at the front of the queue
                if self.queue_position == 0 {
                    // Check if it's safe to cross
                    if self.is_safe_to_cross(vehicles, all_pedestrians) {
                        self.state = PedestrianState::Crossing;
                    }
                } else {
                    // Move up in queue if space available
                    self.update_queue_position(all_pedestrians);
                }
            }
            PedestrianState::Crossing => {
                self.move_towards_target();
                
                // Check if reached target
                if self.has_reached_target() {
                    self.state = PedestrianState::Completed;
                }
            }
            PedestrianState::Completed => {
                // Pedestrian will be removed by the manager
            }
        }
    }

    /// Check if it's safe to start crossing
    fn is_safe_to_cross(&self, vehicles: &[Vehicle], all_pedestrians: &[Pedestrian]) -> bool {
        let crosswalk = Crosswalk::get_by_id(self.crosswalk_id);
        
        // Check if another pedestrian is already crossing at this crosswalk
        let someone_crossing = all_pedestrians.iter().any(|p| {
            p.crosswalk_id == self.crosswalk_id && p.state == PedestrianState::Crossing
        });
        
        if someone_crossing {
            return false;
        }
        
        // Check for vehicles in the crossing zone
        for vehicle in vehicles {
            if crosswalk.is_vehicle_in_crossing_zone(vehicle) {
                // Vehicle is too close
                return false;
            }
        }
        
        true
    }

    /// Move pedestrian towards target position
    fn move_towards_target(&mut self) {
        match self.movement_direction {
            MovementDirection::Up => self.position_y -= self.velocity,
            MovementDirection::Down => self.position_y += self.velocity,
            MovementDirection::Left => self.position_x -= self.velocity,
            MovementDirection::Right => self.position_x += self.velocity,
        }
    }

    /// Check if pedestrian has reached target position
    fn has_reached_target(&self) -> bool {
        let distance = ((self.position_x - self.target_x).powi(2) 
                      + (self.position_y - self.target_y).powi(2)).sqrt();
        distance < PEDESTRIAN_SPEED * 2.0
    }

    /// Update position in queue
    fn update_queue_position(&mut self, all_pedestrians: &[Pedestrian]) {
        // Count how many pedestrians are ahead in queue at same crosswalk
        let ahead_count = all_pedestrians.iter()
            .filter(|p| {
                p.crosswalk_id == self.crosswalk_id 
                && p.identifier != self.identifier
                && p.queue_position < self.queue_position
                && p.state == PedestrianState::Queuing
            })
            .count();
        
        if ahead_count < self.queue_position {
            self.queue_position = ahead_count;
            let crosswalk = Crosswalk::get_by_id(self.crosswalk_id);
            let (x, y) = crosswalk.get_queue_position(self.queue_position);
            self.position_x = x;
            self.position_y = y;
        }
    }
}

