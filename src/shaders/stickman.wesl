// A stickman is a silhouette: one flat colour, unlit. No lighting terms at all, on purpose — see
// `material.rs` for why this is not a `StandardMaterial`.
//
// WESL rather than WGSL since Bevy 0.20: a plain `.wgsl` is handed to the GPU as written, so the
// material's bind group comes from the `constants` module instead of a `#{…}` shader def.
@group(constants::MATERIAL_BIND_GROUP) @binding(0) var<uniform> color: vec4<f32>;

@fragment
fn fragment() -> @location(0) vec4<f32> {
    return color;
}
