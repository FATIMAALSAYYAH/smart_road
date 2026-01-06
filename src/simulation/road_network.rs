use rand::prelude::IteratorRandom;

use crate::simulation::vehicle::Vehicle;
use crate::simulation::metrics::Metrics;
use crate::core::types::*;

#[derive(PartialEq, Debug, Clone)]
pub struct RoadSegment {
    direction: CompassDirection,
    pub lanes: [Vec<Vehicle>; 3],
}

impl RoadSegment {
    pub fn create(direction: CompassDirection) -> RoadSegment {
        RoadSegment {
            direction,
            lanes: [Vec::new(), Vec::new(), Vec::new()],
        }
    }

    pub fn add_vehicle(&mut self, vehicle: Vehicle) {
        match vehicle.turn_type {
            TurnDirection::Left => self.lanes[0].push(vehicle.clone()),
            TurnDirection::Straight => self.lanes[1].push(vehicle.clone()),
            TurnDirection::Right => self.lanes[2].push(vehicle.clone()),
        }
    }

    pub fn find_available_lane(&self) -> Option<TurnDirection> {
        let available_lanes = self.check_lane_availability();
        let mut possible_paths = Vec::new();

        for (index, available) in available_lanes.into_iter().enumerate() {
            match index {
                0 => {
                    if available {
                        possible_paths.push(TurnDirection::Left);
                    }
                }
                1 => {
                    if available {
                        possible_paths.push(TurnDirection::Straight);
                    }
                }
                _ => {
                    if available {
                        possible_paths.push(TurnDirection::Right);
                    }
                }
            }
        }

        possible_paths.into_iter().choose(&mut rand::thread_rng())
    }

    fn check_lane_availability(&self) -> [bool; 3] {
        let mut availability = [false, false, false];

        // Check left lane (index 0)
        if self.lanes[0].is_empty() {
            availability[0] = true;
        } else {
            if let Some(last_vehicle) = self.lanes[0].iter().next_back() {
                // Allow spawning if the last vehicle has moved forward enough
                // This enables vehicle queuing - multiple vehicles can be in the same lane
                if last_vehicle.current_sector_index > 1 {
                    availability[0] = true;
                }
            }
        }

        // Check straight lane (index 1)
        if self.lanes[1].is_empty() {
            availability[1] = true;
        } else {
            if let Some(last_vehicle) = self.lanes[1].iter().next_back() {
                if last_vehicle.current_sector_index > 1 {
                    availability[1] = true;
                }
            }
        }

        // Check right lane (index 2)
        if self.lanes[2].is_empty() {
            availability[2] = true;
        } else {
            if let Some(last_vehicle) = self.lanes[2].iter().next_back() {
                if last_vehicle.current_sector_index > 1 {
                    availability[2] = true;
                }
            }
        }

        availability
    }

    pub fn cleanup_completed_vehicles(&mut self, metrics: &mut Metrics) {
        self.lanes.iter().for_each(|lane| {
            lane.iter()
                .filter(|vehicle| vehicle.has_completed_route())
                .for_each(|vehicle| vehicle.record_travel_time(metrics))
        });

        self.lanes[0].retain(|vehicle| !vehicle.has_completed_route());
        self.lanes[1].retain(|vehicle| !vehicle.has_completed_route());
        self.lanes[2].retain(|vehicle| !vehicle.has_completed_route());
    }
}

