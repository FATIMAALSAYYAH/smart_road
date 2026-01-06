use sdl2::image::LoadTexture;
use sdl2::render::{Texture, TextureCreator};
use sdl2::video::WindowContext;

const CAR_SPRITE_PATHS: [&str; 3] = [
    "assets/cars/Car_Sprite_Sheet_crop.png",
    "assets/cars/Audi_Sprite_Sheet_crop.png",
    "assets/cars/Viper_Sprite_Sheet_crop.png",
];

pub struct AssetManager<'a> {
    pub background: Texture<'a>,
    pub vehicle_textures: Vec<Texture<'a>>,
}

impl<'a> AssetManager<'a> {
    pub fn load_all(texture_creator: &'a TextureCreator<WindowContext>) -> Result<Self, String> {
        let mut vehicle_textures = Vec::new();
        for sprite_path in CAR_SPRITE_PATHS {
            vehicle_textures.push(texture_creator.load_texture(sprite_path)?);
        }
        Ok(Self {
            background: texture_creator.load_texture("assets/intersection.png")?,
            vehicle_textures,
        })
    }
}

