use crate::core::settings::{CLOSE_CALL_DISTANCE, COLLISION_DISTANCE, MARGIN, SECTOR_WIDTH};
use crate::core::types::*;
use crate::simulation::vehicle::Vehicle;
use crate::simulation::close_call_tracker::CloseCallTracker;

pub struct CollisionDetector;

impl CollisionDetector {
    /// Legacy method - kept for backward compatibility
    /// Note: This may cause double counting. Use CloseCallTracker instead.
    pub fn detect_close_call(vehicle: &Vehicle, other_vehicles: &[Vehicle]) -> bool {
        other_vehicles
            .iter()
            .any(|v| v.identifier != vehicle.identifier && vehicle.calculate_distance(v) <= CLOSE_CALL_DISTANCE)
    }

    /// Enhanced close call detection with path conflict awareness
    pub fn detect_close_call_with_path_check(vehicle: &Vehicle, other: &Vehicle) -> bool {
        let distance = vehicle.calculate_distance(other);
        if distance <= CLOSE_CALL_DISTANCE && distance > COLLISION_DISTANCE {
            // Only count if paths actually conflict
            CloseCallTracker::detect_path_conflict(vehicle, other)
        } else {
            false
        }
    }

    pub fn detect_collision(vehicle: &Vehicle, other_vehicles: &[Vehicle]) -> bool {
        other_vehicles
            .iter()
            .any(|v| v.identifier != vehicle.identifier && vehicle.calculate_distance(v) <= COLLISION_DISTANCE)
    }

    pub fn detect_deadlock(other_vehicles: &[Vehicle], vehicle: &mut Vehicle) -> bool {
        if vehicle.turn_type != TurnDirection::Left {
            return false;
        }

        let center_sectors = [(5, 5), (5, 6), (6, 5), (6, 6)];
        let vehicles_in_center: Vec<&Vehicle> = other_vehicles
            .iter()
            .filter(|v| {
                center_sectors.contains(&(v.get_sector(0).get_x(), v.get_sector(0).get_y()))
            })
            .collect();

        if vehicle.current_sector_index == 3 && vehicle.get_sector_position() > SECTOR_WIDTH - MARGIN {
            return vehicles_in_center.len() >= 2;
        }

        if vehicle.current_sector_index == 4 && vehicle.get_sector_position() > SECTOR_WIDTH - MARGIN {
            let north_count = vehicles_in_center
                .iter()
                .filter(|v| v.entry_direction == CompassDirection::North)
                .count();
            let east_count = vehicles_in_center
                .iter()
                .filter(|v| v.entry_direction == CompassDirection::East)
                .count();
            let south_count = vehicles_in_center
                .iter()
                .filter(|v| v.entry_direction == CompassDirection::South)
                .count();
            let west_count = vehicles_in_center
                .iter()
                .filter(|v| v.entry_direction == CompassDirection::West)
                .count();

            match vehicle.entry_direction {
                CompassDirection::West => {
                    if north_count >= 2 || east_count >= 2 || south_count >= 2 {
                        return false;
                    }
                }
                CompassDirection::South => {
                    if north_count >= 2 || east_count >= 2 || west_count >= 2 {
                        return false;
                    }
                }
                CompassDirection::North => {
                    if west_count >= 2 || east_count >= 2 || south_count >= 2 {
                        return false;
                    }
                }
                CompassDirection::East => {
                    if north_count >= 2 || west_count >= 2 || south_count >= 2 {
                        return false;
                    }
                }
            }
            return vehicles_in_center.len() >= 3;
        }
        false
    }
}

