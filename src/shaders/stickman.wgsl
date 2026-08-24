// A stickman is a silhouette: flat black, unlit. No lighting terms at all, on purpose — see
// `material.rs` for why this is not a black `StandardMaterial`.
@fragment
fn fragment() -> @location(0) vec4<f32> {
    return vec4<f32>(0.0, 0.0, 0.0, 1.0);
}
