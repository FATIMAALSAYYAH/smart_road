use crate::core::settings::{SECTOR_WIDTH, WINDOW_SIZE};
use crate::simulation::metrics::Metrics;
use crate::simulation::close_call_tracker::{CloseCallSeverity, IntersectionZone};
use sdl2::gfx::primitives::DrawRenderer;
use sdl2::pixels::Color;
use sdl2::rect::Rect;
use sdl2::render::Canvas;
use sdl2::video::Window;

const TEXT_X_POS: i16 = (WINDOW_SIZE / 2 - 100) as i16;
const LINE_HEIGHT: i16 = 20;
const START_Y: i16 = (WINDOW_SIZE / 2 - 100) as i16;

pub struct UI;

impl UI {
    pub fn render_statistics(canvas: &mut Canvas<Window>, metrics: &Metrics) {
        canvas.set_draw_color(Color::RGBA(0, 0, 0, 220));
        let _ = canvas.fill_rect(Rect::new(0, 0, WINDOW_SIZE as u32, WINDOW_SIZE as u32));

        let mut current_y = START_Y;
        let mut lines = vec![
            "Final Statistics:".to_string(),
            format!("Max Vehicles: {} cars", metrics.get_max_vehicles()),
            format!(
                "Max Velocity: {} px/s",
                round_to_tenth(metrics.get_max_velocity() * SECTOR_WIDTH)
            ),
            format!(
                "Min Velocity: {} px/s",
                round_to_tenth(metrics.get_min_velocity() * SECTOR_WIDTH)
            ),
            format!("Max Time: {} s", round_to_tenth(metrics.get_max_time())),
            format!("Min Time: {} s", round_to_tenth(metrics.get_min_time())),
            format!("Close Calls: {}", metrics.get_close_calls()),
            format!("Collisions: {}", metrics.get_collisions()),
        ];

        // Add enhanced close call statistics
        let severity_counts = metrics.get_close_calls_by_severity();
        if !severity_counts.is_empty() {
            lines.push("".to_string()); // Blank line
            lines.push("Close Calls by Severity:".to_string());
            for (severity, count) in severity_counts.iter() {
                let severity_name = match severity {
                    CloseCallSeverity::Low => "Low",
                    CloseCallSeverity::Medium => "Medium",
                    CloseCallSeverity::High => "High",
                    CloseCallSeverity::Critical => "Critical",
                };
                lines.push(format!("  {}: {}", severity_name, count));
            }
        }

        let zone_counts = metrics.get_close_calls_by_zone();
        if !zone_counts.is_empty() {
            lines.push("".to_string()); // Blank line
            lines.push("Close Calls by Zone:".to_string());
            for (zone, count) in zone_counts.iter() {
                let zone_name = match zone {
                    IntersectionZone::Entry => "Entry",
                    IntersectionZone::Approach => "Approach",
                    IntersectionZone::Core => "Core",
                    IntersectionZone::Exit => "Exit",
                    IntersectionZone::Turning => "Turning",
                };
                lines.push(format!("  {}: {}", zone_name, count));
            }
        }

        let avg_duration = metrics.get_average_close_call_duration();
        let min_distance = metrics.get_min_close_call_distance();
        if avg_duration > 0.0 || min_distance < f32::MAX {
            lines.push("".to_string()); // Blank line
            if avg_duration > 0.0 {
                lines.push(format!("Avg Close Call Duration: {} s", round_to_tenth(avg_duration)));
            }
            if min_distance < f32::MAX {
                lines.push(format!("Min Close Call Distance: {} px", round_to_tenth(min_distance)));
            }
        }

        for line in lines.iter() {
            let _ = canvas.string(
                TEXT_X_POS,
                current_y,
                line,
                Color::RGBA(255, 255, 255, 255),
            );
            current_y += LINE_HEIGHT;
        }
    }
}

fn round_to_tenth(num: f32) -> f32 {
    (num * 10.0).round() / 10.0
}

