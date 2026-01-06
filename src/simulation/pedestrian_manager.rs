use rand::Rng;
use crate::simulation::pedestrian::{Pedestrian, PedestrianState};
use crate::simulation::crosswalk::Crosswalk;
use crate::simulation::vehicle::Vehicle;

/// Manages all pedestrians in the simulation
pub struct PedestrianManager {
    pedestrians: Vec<Pedestrian>,
    next_pedestrian_id: usize,
    crosswalks: Vec<Crosswalk>,
}

impl PedestrianManager {
    /// Create a new pedestrian manager
    pub fn new() -> Self {
        PedestrianManager {
            pedestrians: Vec::new(),
            next_pedestrian_id: 0,
            crosswalks: Crosswalk::get_all(),
        }
    }

    /// Spawn a pedestrian at a random crosswalk
    pub fn spawn_random_pedestrian(&mut self) {
        let mut rng = rand::thread_rng();
        let crosswalk_id = rng.gen_range(0..self.crosswalks.len());
        self.spawn_pedestrian_at_crosswalk(crosswalk_id);
    }

    /// Spawn a pedestrian at a specific crosswalk
    pub fn spawn_pedestrian_at_crosswalk(&mut self, crosswalk_id: usize) {
        // Count how many pedestrians are already queuing at this crosswalk
        let queue_position = self.pedestrians.iter()
            .filter(|p| p.crosswalk_id == crosswalk_id && p.state == PedestrianState::Queuing)
            .count();
        
        // Limit queue size to prevent overcrowding
        if queue_position >= 5 {
            return;
        }

        let pedestrian = Pedestrian::new(crosswalk_id, self.next_pedestrian_id, queue_position);
        self.pedestrians.push(pedestrian);
        self.next_pedestrian_id += 1;
    }

    /// Update all pedestrians
    pub fn update(&mut self, vehicles: &[Vehicle]) {
        // Clone pedestrians for reference during updates
        let all_pedestrians = self.pedestrians.clone();
        
        // Update each pedestrian
        for pedestrian in &mut self.pedestrians {
            pedestrian.update(vehicles, &all_pedestrians);
        }

        // Remove completed pedestrians
        self.pedestrians.retain(|p| p.state != PedestrianState::Completed);
    }

    /// Get all pedestrians for rendering
    pub fn get_all_pedestrians(&self) -> &[Pedestrian] {
        &self.pedestrians
    }

    /// Get crosswalks for rendering
    pub fn get_crosswalks(&self) -> &[Crosswalk] {
        &self.crosswalks
    }

    /// Check if any pedestrian is crossing at a specific location
    /// This is used by vehicles to detect pedestrians
    pub fn is_pedestrian_crossing_at(&self, x: f32, y: f32, radius: f32) -> bool {
        self.pedestrians.iter().any(|p| {
            if p.state != PedestrianState::Crossing {
                return false;
            }
            
            let distance = ((p.position_x - x).powi(2) + (p.position_y - y).powi(2)).sqrt();
            distance < radius
        })
    }

    /// Get pedestrians in a specific area (for vehicle detection)
    pub fn get_pedestrians_in_area(&self, x: f32, y: f32, width: f32, height: f32) -> Vec<&Pedestrian> {
        self.pedestrians.iter()
            .filter(|p| {
                p.state == PedestrianState::Crossing
                && p.position_x >= x
                && p.position_x <= x + width
                && p.position_y >= y
                && p.position_y <= y + height
            })
            .collect()
    }

    /// Reset all pedestrians (for simulation reset)
    pub fn reset(&mut self) {
        self.pedestrians.clear();
        self.next_pedestrian_id = 0;
    }

    /// Get total number of pedestrians spawned
    pub fn get_total_spawned(&self) -> usize {
        self.next_pedestrian_id
    }

    /// Get current number of pedestrians
    pub fn get_current_count(&self) -> usize {
        self.pedestrians.len()
    }

    /// Get number of pedestrians waiting in queues
    pub fn get_queuing_count(&self) -> usize {
        self.pedestrians.iter()
            .filter(|p| p.state == PedestrianState::Queuing)
            .count()
    }

    /// Get number of pedestrians currently crossing
    pub fn get_crossing_count(&self) -> usize {
        self.pedestrians.iter()
            .filter(|p| p.state == PedestrianState::Crossing)
            .count()
    }
}

impl Default for PedestrianManager {
    fn default() -> Self {
        Self::new()
    }
}

