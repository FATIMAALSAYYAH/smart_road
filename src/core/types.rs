#[derive(Debug, Clone, Eq, PartialEq, Copy)]
pub enum CompassDirection {
    North,
    East,
    South,
    West,
}

#[derive(Eq, PartialEq, Clone, Debug, Copy)]
pub enum TurnDirection {
    Left,
    Straight,
    Right,
}

#[derive(Debug, Clone, PartialEq, Eq, Copy)]
pub enum MovementDirection {
    Up,
    Right,
    Down,
    Left,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VehicleModel {
    Standard,
    Audi,
    Viper,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BoundingBox {
    pub top: f32,
    pub right: f32,
    pub left: f32,
    pub bottom: f32,
}

