use crate::core::types::CompassDirection;
use crate::application::app_state::AppState;
use sdl2::event::Event;
use sdl2::keyboard::Keycode;

pub struct InputController;

impl InputController {
    /// Handle a single SDL2 event. Returns `true` if the application should quit.
    pub fn handle_event(state: &mut AppState, event: &Event) -> bool {
        match event {
            Event::Quit { .. } => return true,
            Event::KeyDown {
                keycode: Some(keycode),
                repeat,
                ..
            } if !repeat => {
                match keycode {
                    Keycode::Escape => {
                        if !state.showing_statistics {
                            state.showing_statistics = true;
                        } else {
                            return true;
                        }
                    }
                    Keycode::Up => {
                        state.simulation.spawn_vehicle(CompassDirection::South);
                        state.random_spawn_enabled = false;
                    }
                    Keycode::Down => {
                        state.simulation.spawn_vehicle(CompassDirection::North);
                        state.random_spawn_enabled = false;
                    }
                    Keycode::Right => {
                        state.simulation.spawn_vehicle(CompassDirection::West);
                        state.random_spawn_enabled = false;
                    }
                    Keycode::Left => {
                        state.simulation.spawn_vehicle(CompassDirection::East);
                        state.random_spawn_enabled = false;
                    }
                    Keycode::Return => {
                        if state.showing_statistics {
                            state.showing_statistics = false;
                        }
                    }
                    Keycode::R => {
                        // Signal reset - actual reset will happen in main loop
                        // This prevents race conditions by ensuring reset happens
                        // at a safe point in the frame cycle
                        state.reset_triggered = true;
                        state.random_spawn_enabled = true;
                        state.showing_statistics = false;
                    }
                    // Pedestrian spawning controls (W, A, S, D) - DISABLED
                    // Uncomment the lines below to re-enable pedestrian spawning via keyboard
                    // Keycode::W => {
                    //     // Spawn pedestrian at North crosswalk
                    //     state.simulation.spawn_pedestrian_at_crosswalk(0);
                    // }
                    // Keycode::D => {
                    //     // Spawn pedestrian at East crosswalk
                    //     state.simulation.spawn_pedestrian_at_crosswalk(1);
                    // }
                    // Keycode::S => {
                    //     // Spawn pedestrian at South crosswalk
                    //     state.simulation.spawn_pedestrian_at_crosswalk(2);
                    // }
                    // Keycode::A => {
                    //     // Spawn pedestrian at West crosswalk
                    //     state.simulation.spawn_pedestrian_at_crosswalk(3);
                    // }
                    _ => {}
                }
            }
            _ => {}
        }
        false
    }
}

