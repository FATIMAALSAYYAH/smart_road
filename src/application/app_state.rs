use crate::simulation::simulation_manager::SimulationManager;

pub struct AppState {
    pub simulation: SimulationManager,
    pub showing_statistics: bool,
    pub random_spawn_enabled: bool,
    pub reset_triggered: bool,
}

impl AppState {
    pub fn new() -> AppState {
        AppState {
            simulation: SimulationManager::new(),
            showing_statistics: false,
            random_spawn_enabled: false,
            reset_triggered: false,
        }
    }
}

impl Default for AppState {
    fn default() -> Self {
        Self::new()
    }
}

