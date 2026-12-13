//! The stickman's flat black material.
//!
//! A stickman is a silhouette: solid black, unlit, no shading. That is the whole look, and it is
//! also why it cannot be a `StandardMaterial` with a black base colour — PBR would still put a
//! specular highlight on it and give the limbs a plastic sheen.
//!
//! # The material swap
//!
//! glTF hands every mesh a `StandardMaterial`, so the swap happens after the scene loads. It
//! replaces **every** material on the rig rather than one matched by name. Matching by name is what
//! the original did — on `"Body"` — and this very model has a second slot that Blender left called
//! `"Material"`, so one shin kept its lit grey PBR material and rendered as a white leg on a black
//! silhouette. A stickman has no part that is meant to be lit, so there is nothing for a name match
//! to protect.

use bevy::asset::embedded_asset;
use bevy::gltf::GltfMaterialName;
use bevy::prelude::*;
use bevy::render::render_resource::AsBindGroup;
use bevy::shader::ShaderRef;
use bevy::world_serialization::WorldInstanceReady;

#[derive(Asset, TypePath, AsBindGroup, Debug, Clone)]
pub struct StickmanMaterial {
    /// The one colour the whole figure is drawn in. Black unless a rig asks otherwise with
    /// [`StickmanColor`].
    #[uniform(0)]
    pub color: LinearRgba,
}

impl Default for StickmanMaterial {
    fn default() -> Self {
        Self {
            color: LinearRgba::BLACK,
        }
    }
}

impl Material for StickmanMaterial {
    fn fragment_shader() -> ShaderRef {
        // Embedded rather than loaded from the game's `assets/`. `AssetServer` resolves against
        // the *application's* asset root and Bevy has no crate-asset mechanism, so a path here
        // would make every consumer copy the shader into their own assets folder and keep it in
        // sync. The mesh and the glTF still have to be copied — see the crate docs — but a shader
        // nobody is meant to edit does not.
        "embedded://bevy_stickman/shaders/stickman.wesl".into()
    }

    fn alpha_mode(&self) -> AlphaMode {
        AlphaMode::Opaque
    }
}

/// Marks a rig whose body meshes should get [`StickmanMaterial`].
#[derive(Component, Clone, Copy, Debug, Default)]
pub struct Stickman;

/// Draw this rig in a colour of its own instead of the shared black. Change it at any time.
///
/// A silhouette is still a silhouette in red: flat and unlit, one colour head to toe. What it buys
/// is telling two sides apart, which black cannot.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct StickmanColor(pub Color);

/// The material a coloured rig was given, so a change of colour can find it.
#[derive(Component, Clone, Debug)]
struct OwnMaterial(Handle<StickmanMaterial>);

#[derive(Resource)]
struct StickmanMaterialHandle(Handle<StickmanMaterial>);

pub struct StickmanMaterialPlugin;

impl Plugin for StickmanMaterialPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "src/", "shaders/stickman.wesl");
        app.add_plugins(MaterialPlugin::<StickmanMaterial>::default())
            .add_observer(swap_materials)
            .add_systems(Update, recolor);
    }

    fn finish(&self, app: &mut App) {
        // In `finish` because `Assets<StickmanMaterial>` only exists once `MaterialPlugin` has
        // built, and plugin build order is not something a consumer should have to know.
        let handle = app
            .world_mut()
            .resource_mut::<Assets<StickmanMaterial>>()
            .add(StickmanMaterial::default());
        app.insert_resource(StickmanMaterialHandle(handle));
    }
}

fn swap_materials(
    ready: On<WorldInstanceReady>,
    mut commands: Commands,
    stickmen: Query<Option<&StickmanColor>, With<Stickman>>,
    children: Query<&Children>,
    material_names: Query<&GltfMaterialName>,
    handle: Res<StickmanMaterialHandle>,
    mut materials: ResMut<Assets<StickmanMaterial>>,
) {
    let Ok(color) = stickmen.get(ready.entity) else {
        return;
    };
    let handle = match color {
        Some(color) => {
            let own = materials.add(StickmanMaterial {
                color: color.0.into(),
            });
            commands
                .entity(ready.entity)
                .insert(OwnMaterial(own.clone()));
            own
        }
        None => handle.0.clone(),
    };
    for descendant in children.iter_descendants(ready.entity) {
        // Presence of a glTF material name is the test for "this is a mesh from the model", which
        // is what stops this stripping a material off something else parented to the rig.
        if material_names.get(descendant).is_err() {
            continue;
        }
        commands
            .entity(descendant)
            .remove::<MeshMaterial3d<StandardMaterial>>()
            .insert(MeshMaterial3d(handle.clone()));
    }
}

/// Follow a rig's [`StickmanColor`] after its scene has loaded.
fn recolor(
    rigs: Query<(&StickmanColor, &OwnMaterial), Changed<StickmanColor>>,
    mut materials: ResMut<Assets<StickmanMaterial>>,
) {
    for (color, own) in &rigs {
        if let Some(mut material) = materials.get_mut(&own.0) {
            material.color = color.0.into();
        }
    }
}
