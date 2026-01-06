use crate::core::settings::{SECTOR_WIDTH, PEDESTRIAN_SIZE};
use crate::core::types::*;
use crate::simulation::vehicle::Vehicle;
use crate::simulation::pedestrian::{Pedestrian, PedestrianState};
use crate::graphics::asset_manager::AssetManager;
use sdl2::rect::Rect;
use sdl2::render::Canvas;
use sdl2::video::Window;
use sdl2::pixels::Color;

pub struct Renderer;

impl Renderer {
    pub fn render_background(canvas: &mut Canvas<Window>, assets: &AssetManager) {
        canvas
            .copy(&assets.background, None, None)
            .expect("Failed to draw background texture");
    }

    pub fn render_vehicle(
        canvas: &mut Canvas<Window>,
        vehicle: &Vehicle,
        assets: &AssetManager,
    ) {
        let texture = match vehicle.model_type {
            VehicleModel::Standard => &assets.vehicle_textures[0],
            VehicleModel::Audi => &assets.vehicle_textures[1],
            VehicleModel::Viper => &assets.vehicle_textures[2],
        };

        let rotation: f32 = match vehicle.movement {
            MovementDirection::Up => 0.0,
            MovementDirection::Left => -90.0,
            MovementDirection::Down => -180.0,
            MovementDirection::Right => -270.0,
        };

        let scaled_size = SECTOR_WIDTH * 0.9;
        let center_x = vehicle.position_x + (SECTOR_WIDTH - scaled_size) / 2.0;
        let center_y = vehicle.position_y + (SECTOR_WIDTH - scaled_size) / 2.0;

        let dest_rect = Rect::new(
            center_x as i32,
            center_y as i32,
            scaled_size as u32,
            scaled_size as u32,
        );

        canvas
            .copy_ex(
                texture,
                None,
                Some(dest_rect),
                rotation as f64,
                None,
                false,
                false,
            )
            .expect("Failed to draw vehicle texture");
    }

    pub fn render_pedestrian(canvas: &mut Canvas<Window>, pedestrian: &Pedestrian) {
        // Choose color based on state
        let color = match pedestrian.state {
            PedestrianState::Queuing => Color::RGB(100, 150, 255), // Blue when waiting
            PedestrianState::Crossing => Color::RGB(255, 200, 100), // Orange when crossing
            PedestrianState::Completed => Color::RGB(100, 255, 100), // Green when done
        };

        // Draw pedestrian as a circle
        let center_x = pedestrian.position_x as i32;
        let center_y = pedestrian.position_y as i32;
        let radius = (PEDESTRIAN_SIZE / 2.0) as i32;

        // Draw filled circle (using rectangles to approximate)
        canvas.set_draw_color(color);
        for dy in -radius..=radius {
            for dx in -radius..=radius {
                if dx * dx + dy * dy <= radius * radius {
                    let _ = canvas.draw_point((center_x + dx, center_y + dy));
                }
            }
        }

        // Draw outline
        canvas.set_draw_color(Color::RGB(0, 0, 0));
        for angle in 0..360 {
            let rad = (angle as f32).to_radians();
            let x = center_x + (radius as f32 * rad.cos()) as i32;
            let y = center_y + (radius as f32 * rad.sin()) as i32;
            let _ = canvas.draw_point((x, y));
        }
    }
}

