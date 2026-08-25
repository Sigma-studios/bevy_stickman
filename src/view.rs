//! Keeping a rig out of its own first-person camera.
//!
//! A player in an FPS should see their own hands and legs but not the inside of their own head, and
//! the usual way to arrange that is a render layer: the body goes on a layer the first-person camera
//! is not told to draw, and every other camera — a third-person view, a spectator, a remote player's
//! screen — draws it as normal.
//!
//! # Why this needs a plugin at all
//!
//! Putting [`RenderLayers`] on the rig root does nothing. The meshes are not the rig root; they are
//! entities a glTF scene spawns underneath it some frames later, and `RenderLayers` is read per
//! entity rather than inherited. The component that *does* reach them is [`Propagate<RenderLayers>`],
//! and that only works if something registered the propagation systems for this component type —
//! which is what [`StickmanViewPlugin`] does, and which is silent when forgotten. The body simply
//! keeps rendering to every camera, and the first thing a player notices is the inside of their own
//! torso filling the screen.

use bevy::app::HierarchyPropagatePlugin;
#[cfg(doc)]
use bevy::app::Propagate;
use bevy::camera::visibility::RenderLayers;
use bevy::prelude::*;

/// Registers propagation of [`RenderLayers`] down into spawned scenes.
///
/// Then put [`Propagate`] on the rig root, not `RenderLayers`:
///
/// ```ignore
/// commands.spawn((
///     Stickman,
///     Humanoid::default(),
///     WorldAssetRoot(assets.load("stickman.glb#Scene0")),
///     Propagate(RenderLayers::layer(OWN_BODY)),
/// ));
/// ```
///
/// and leave `OWN_BODY` out of the first-person camera's own `RenderLayers`.
pub struct StickmanViewPlugin;

impl Plugin for StickmanViewPlugin {
    fn build(&self, app: &mut App) {
        // Checked rather than added blindly: a game that already propagates render layers for its
        // own reasons has this plugin, and `add_plugins` panics on a duplicate.
        if !app.is_plugin_added::<HierarchyPropagatePlugin<RenderLayers>>() {
            app.add_plugins(HierarchyPropagatePlugin::<RenderLayers>::new(PostUpdate));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::app::Propagate;

    /// A game that already propagates render layers for its own reasons can still add this.
    ///
    /// `add_plugins` panics on a duplicate, so without the check inside the plugin this is not a
    /// warning or a no-op — it takes the consumer's app down at startup.
    #[test]
    fn it_composes_with_a_game_that_already_propagates_layers() {
        let mut app = App::new();
        app.add_plugins(HierarchyPropagatePlugin::<RenderLayers>::new(PostUpdate));
        app.add_plugins(StickmanViewPlugin);
    }

    /// The layer reaches entities the scene spawns later, which is the whole point.
    #[test]
    fn the_layer_reaches_a_child_added_afterwards() {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, StickmanViewPlugin));

        let root = app
            .world_mut()
            .spawn(Propagate(RenderLayers::layer(1)))
            .id();
        app.update();

        // As a glTF scene does: children appear well after the root was spawned.
        let mesh = app.world_mut().spawn(ChildOf(root)).id();
        app.update();

        assert_eq!(
            app.world().entity(mesh).get::<RenderLayers>(),
            Some(&RenderLayers::layer(1)),
            "a mesh spawned into the rig was left on the default layer",
        );
    }
}
