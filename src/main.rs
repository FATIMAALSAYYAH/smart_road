use std::thread;
use std::time::{Duration, Instant};

use sdl2::image::InitFlag;
use sdl2::pixels::Color;

use smart_road::application::app_state::AppState;
use smart_road::core::settings::{FPS, RANDOM_INTERVAL, PEDESTRIAN_SPAWN_INTERVAL, WINDOW_SIZE, WINDOW_TITLE};
use smart_road::graphics::asset_manager::AssetManager;
use smart_road::graphics::renderer::Renderer;
use smart_road::graphics::ui::UI;
use smart_road::input::controller::InputController;

fn main() -> Result<(), String> {
    let sdl_context = sdl2::init()?;
    let video_subsystem = sdl_context.video()?;
    let _image_context = sdl2::image::init(InitFlag::PNG)?;

    let window = video_subsystem
        .window(WINDOW_TITLE, WINDOW_SIZE as u32, WINDOW_SIZE as u32)
        .position_centered()
        .build()
        .map_err(|e| e.to_string())?;

    let mut canvas = window
        .into_canvas()
        .accelerated()
        .present_vsync()
        .build()
        .map_err(|e| e.to_string())?;

    let texture_creator = canvas.texture_creator();
    let assets = AssetManager::load_all(&texture_creator)?;
    let mut app_state = AppState::new();
    let mut event_pump = sdl_context.event_pump()?;

    let frame_duration = Duration::from_micros(1_000_000 / FPS);
    let mut last_frame_time = Instant::now();
    let mut random_spawn_timer = Instant::now();
    let random_spawn_interval = Duration::from_millis(RANDOM_INTERVAL);
    let mut _pedestrian_spawn_timer = Instant::now();
    let _pedestrian_spawn_interval = Duration::from_millis(PEDESTRIAN_SPAWN_INTERVAL);

    'running: loop {
        for event in event_pump.poll_iter() {
            if InputController::handle_event(&mut app_state, &event) {
                break 'running;
            }
        }

        // Check if reset was just triggered - do this AFTER event handling
        // This ensures reset completes before any rendering or updates
        let reset_triggered = app_state.reset_triggered;
        if reset_triggered {
            eprintln!("[DEBUG] Reset triggered - performing reset");

            // Perform the actual reset here, at a safe point in the frame cycle
            app_state.simulation.reset();

            // Reset timers when simulation is reset
            random_spawn_timer = Instant::now();
            _pedestrian_spawn_timer = Instant::now();
            app_state.reset_triggered = false;

            // Skip this frame's update to let reset complete cleanly
            // This prevents crashes in WSL where timing can be sensitive
            eprintln!("[DEBUG] Rendering background for reset frame");
            canvas.set_draw_color(Color::RGB(0, 0, 0));
            canvas.clear();
            Renderer::render_background(&mut canvas, &assets);
            canvas.present();
            eprintln!("[DEBUG] Reset frame complete, continuing to next frame");

            let elapsed = last_frame_time.elapsed();
            if elapsed < frame_duration {
                thread::sleep(frame_duration - elapsed);
            }
            last_frame_time = Instant::now();
            continue;
        }

        canvas.set_draw_color(Color::RGB(0, 0, 0));
        canvas.clear();

        if !app_state.showing_statistics {
            Renderer::render_background(&mut canvas, &assets);

            if app_state.random_spawn_enabled
                && random_spawn_timer.elapsed() > random_spawn_interval
            {
                app_state.simulation.spawn_random_vehicle();
                random_spawn_timer = Instant::now();
            }

            // Spawn pedestrians randomly - DISABLED to remove dots from road
            // Uncomment the lines below to re-enable pedestrian spawning
            // if app_state.random_spawn_enabled
            //     && pedestrian_spawn_timer.elapsed() > pedestrian_spawn_interval
            // {
            //     app_state.simulation.spawn_random_pedestrian();
            //     pedestrian_spawn_timer = Instant::now();
            // }

            app_state.simulation.update_simulation();

            for vehicle in app_state.simulation.get_all_vehicles_for_rendering() {
                Renderer::render_vehicle(&mut canvas, &vehicle, &assets);
            }

            // Render pedestrians - DISABLED to remove dots from road
            // Uncomment the lines below to re-enable pedestrian visualization
            // for pedestrian in app_state.simulation.pedestrian_manager.get_all_pedestrians() {
            //     Renderer::render_pedestrian(&mut canvas, pedestrian);
            // }
        } else {
            app_state
                .simulation
                .metrics
                .update_max_vehicles(app_state.simulation.total_vehicles_spawned);
            UI::render_statistics(&mut canvas, &app_state.simulation.metrics);
        }

        canvas.present();

        let elapsed = last_frame_time.elapsed();
        if elapsed < frame_duration {
            thread::sleep(frame_duration - elapsed);
        }
        last_frame_time = Instant::now();
    }

    Ok(())
}
