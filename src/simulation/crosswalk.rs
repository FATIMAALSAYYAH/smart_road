use crate::core::settings::*;
use crate::core::types::*;
use crate::simulation::vehicle::Vehicle;

/// Represents a crosswalk location around the intersection
#[derive(Debug, Clone)]
pub struct Crosswalk {
    pub id: usize,
    /// Starting position for pedestrians waiting to cross
    pub start_x: f32,
    pub start_y: f32,
    /// Target position after crossing
    pub target_x: f32,
    pub target_y: f32,
    /// Direction pedestrians cross
    pub crossing_direction: MovementDirection,
    /// Which side of the intersection (North, South, East, West)
    pub side: CompassDirection,
    /// Zone where vehicles should check for pedestrians
    crossing_zone: BoundingBox,
}

impl Crosswalk {
    /// Create a new crosswalk
    pub fn new(
        id: usize,
        start_x: f32,
        start_y: f32,
        target_x: f32,
        target_y: f32,
        crossing_direction: MovementDirection,
        side: CompassDirection,
    ) -> Self {
        let crossing_zone = Self::calculate_crossing_zone(
            start_x, start_y, target_x, target_y, &crossing_direction
        );
        
        Crosswalk {
            id,
            start_x,
            start_y,
            target_x,
            target_y,
            crossing_direction,
            side,
            crossing_zone,
        }
    }

    /// Get all crosswalks around the intersection
    pub fn get_all() -> Vec<Crosswalk> {
        vec![
            // North side - crossing from west to east
            Crosswalk::new(
                0,
                SECTOR_WIDTH * 3.0,
                SECTOR_WIDTH * 2.5,
                SECTOR_WIDTH * 8.0,
                SECTOR_WIDTH * 2.5,
                MovementDirection::Right,
                CompassDirection::North,
            ),
            // East side - crossing from north to south
            Crosswalk::new(
                1,
                SECTOR_WIDTH * 9.5,
                SECTOR_WIDTH * 3.0,
                SECTOR_WIDTH * 9.5,
                SECTOR_WIDTH * 8.0,
                MovementDirection::Down,
                CompassDirection::East,
            ),
            // South side - crossing from east to west
            Crosswalk::new(
                2,
                SECTOR_WIDTH * 8.0,
                SECTOR_WIDTH * 9.5,
                SECTOR_WIDTH * 3.0,
                SECTOR_WIDTH * 9.5,
                MovementDirection::Left,
                CompassDirection::South,
            ),
            // West side - crossing from south to north
            Crosswalk::new(
                3,
                SECTOR_WIDTH * 2.5,
                SECTOR_WIDTH * 8.0,
                SECTOR_WIDTH * 2.5,
                SECTOR_WIDTH * 3.0,
                MovementDirection::Up,
                CompassDirection::West,
            ),
        ]
    }

    /// Get a crosswalk by ID
    pub fn get_by_id(id: usize) -> Crosswalk {
        Self::get_all()[id].clone()
    }

    /// Calculate the position for a pedestrian in the queue
    pub fn get_queue_position(&self, queue_index: usize) -> (f32, f32) {
        let offset = queue_index as f32 * PEDESTRIAN_QUEUE_SPACING;
        
        match self.crossing_direction {
            MovementDirection::Right | MovementDirection::Left => {
                // Queue forms vertically
                (self.start_x, self.start_y + offset)
            }
            MovementDirection::Up | MovementDirection::Down => {
                // Queue forms horizontally
                (self.start_x + offset, self.start_y)
            }
        }
    }

    /// Check if a vehicle is in the crossing zone
    pub fn is_vehicle_in_crossing_zone(&self, vehicle: &Vehicle) -> bool {
        vehicle.position_x >= self.crossing_zone.left
            && vehicle.position_x <= self.crossing_zone.right
            && vehicle.position_y >= self.crossing_zone.top
            && vehicle.position_y <= self.crossing_zone.bottom
    }

    /// Calculate the bounding box for the crossing zone
    fn calculate_crossing_zone(
        start_x: f32,
        start_y: f32,
        target_x: f32,
        target_y: f32,
        direction: &MovementDirection,
    ) -> BoundingBox {
        let buffer = SECTOR_WIDTH * 2.0; // Safety buffer for vehicle detection
        
        match direction {
            MovementDirection::Right => BoundingBox {
                left: start_x - buffer,
                right: target_x + buffer,
                top: start_y - SECTOR_WIDTH,
                bottom: start_y + SECTOR_WIDTH,
            },
            MovementDirection::Left => BoundingBox {
                left: target_x - buffer,
                right: start_x + buffer,
                top: start_y - SECTOR_WIDTH,
                bottom: start_y + SECTOR_WIDTH,
            },
            MovementDirection::Down => BoundingBox {
                left: start_x - SECTOR_WIDTH,
                right: start_x + SECTOR_WIDTH,
                top: start_y - buffer,
                bottom: target_y + buffer,
            },
            MovementDirection::Up => BoundingBox {
                left: start_x - SECTOR_WIDTH,
                right: start_x + SECTOR_WIDTH,
                top: target_y - buffer,
                bottom: start_y + buffer,
            },
        }
    }
}

