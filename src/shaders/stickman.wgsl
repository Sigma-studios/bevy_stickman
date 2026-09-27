// A stickman is a silhouette: one flat colour, unlit. No lighting terms at all, on purpose — see
// `material.rs` for why this is not a `StandardMaterial`.
@group(#{MATERIAL_BIND_GROUP}) @binding(0) var<uniform> color: vec4<f32>;

@fragment
fn fragment() -> @location(0) vec4<f32> {
    return color;
}
