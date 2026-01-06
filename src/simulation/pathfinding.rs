use crate::core::types::*;

#[derive(Eq, Clone, Debug)]
pub struct Sector {
    x: usize,
    y: usize,
    pub movement: MovementDirection,
}

impl PartialEq for Sector {
    fn eq(&self, other: &Self) -> bool {
        self.y == other.y && self.x == other.x
    }
}

impl Sector {
    pub fn create(x: usize, y: usize, movement: MovementDirection) -> Sector {
        Sector { x, y, movement }
    }

    pub fn get_x(&self) -> usize {
        self.x
    }

    pub fn get_y(&self) -> usize {
        self.y
    }
}

#[derive(Eq, PartialEq, Clone, Debug)]
pub struct Path {
    pub sectors: Vec<Sector>,
}

impl Path {
    pub fn create(entry_direction: &CompassDirection, turn_type: &TurnDirection) -> Path {
        Path {
            sectors: match turn_type {
                TurnDirection::Left => generate_left_turn_path(entry_direction),
                TurnDirection::Straight => generate_straight_path(entry_direction),
                TurnDirection::Right => generate_right_turn_path(entry_direction),
            },
        }
    }
}

fn generate_left_turn_path(direction: &CompassDirection) -> Vec<Sector> {
    match direction {
        CompassDirection::North => build_path(vec![
            Sector::create(5, 0, MovementDirection::Down),
            Sector::create(5, 6, MovementDirection::Right),
            Sector::create(11, 6, MovementDirection::Right),
        ]),
        CompassDirection::East => build_path(vec![
            Sector::create(11, 5, MovementDirection::Left),
            Sector::create(5, 5, MovementDirection::Down),
            Sector::create(5, 11, MovementDirection::Down),
        ]),
        CompassDirection::South => build_path(vec![
            Sector::create(6, 11, MovementDirection::Up),
            Sector::create(6, 5, MovementDirection::Left),
            Sector::create(0, 5, MovementDirection::Left),
        ]),
        CompassDirection::West => build_path(vec![
            Sector::create(0, 6, MovementDirection::Right),
            Sector::create(6, 6, MovementDirection::Up),
            Sector::create(6, 0, MovementDirection::Up),
        ]),
    }
}

fn generate_straight_path(direction: &CompassDirection) -> Vec<Sector> {
    match direction {
        CompassDirection::North => build_path(vec![
            Sector::create(4, 0, MovementDirection::Down),
            Sector::create(4, 5, MovementDirection::Down),
            Sector::create(4, 11, MovementDirection::Down),
        ]),
        CompassDirection::East => build_path(vec![
            Sector::create(11, 4, MovementDirection::Left),
            Sector::create(5, 4, MovementDirection::Left),
            Sector::create(0, 4, MovementDirection::Left),
        ]),
        CompassDirection::South => build_path(vec![
            Sector::create(7, 11, MovementDirection::Up),
            Sector::create(7, 5, MovementDirection::Up),
            Sector::create(7, 0, MovementDirection::Up),
        ]),
        CompassDirection::West => build_path(vec![
            Sector::create(0, 7, MovementDirection::Right),
            Sector::create(5, 7, MovementDirection::Right),
            Sector::create(11, 7, MovementDirection::Right),
        ]),
    }
}

fn generate_right_turn_path(direction: &CompassDirection) -> Vec<Sector> {
    match direction {
        CompassDirection::North => build_path(vec![
            Sector::create(3, 0, MovementDirection::Down),
            Sector::create(3, 3, MovementDirection::Left),
            Sector::create(0, 3, MovementDirection::Left),
        ]),
        CompassDirection::East => build_path(vec![
            Sector::create(11, 3, MovementDirection::Left),
            Sector::create(8, 3, MovementDirection::Up),
            Sector::create(8, 0, MovementDirection::Up),
        ]),
        CompassDirection::South => build_path(vec![
            Sector::create(8, 11, MovementDirection::Up),
            Sector::create(8, 8, MovementDirection::Right),
            Sector::create(11, 8, MovementDirection::Right),
        ]),
        CompassDirection::West => build_path(vec![
            Sector::create(0, 8, MovementDirection::Right),
            Sector::create(3, 8, MovementDirection::Down),
            Sector::create(3, 11, MovementDirection::Down),
        ]),
    }
}

fn build_path(key_sectors: Vec<Sector>) -> Vec<Sector> {
    let mut full_path = vec![key_sectors[0].clone()];
    let mut x: usize = key_sectors[0].x;
    let mut y: usize = key_sectors[0].y;
    
    while x != key_sectors[1].x || y != key_sectors[1].y {
        if x < key_sectors[1].x {
            x += 1;
        }
        if x > key_sectors[1].x {
            x -= 1;
        }
        if y < key_sectors[1].y {
            y += 1;
        }
        if y > key_sectors[1].y {
            y -= 1;
        }
        full_path.push(Sector::create(x, y, key_sectors[0].clone().movement));
    }
    
    while x != key_sectors[2].x || y != key_sectors[2].y {
        if x < key_sectors[2].x {
            x += 1;
        }
        if x > key_sectors[2].x {
            x -= 1;
        }
        if y < key_sectors[2].y {
            y += 1;
        }
        if y > key_sectors[2].y {
            y -= 1;
        }
        full_path.push(Sector::create(x, y, key_sectors[1].clone().movement));
    }
    
    full_path
}

