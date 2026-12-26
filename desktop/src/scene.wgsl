struct VertexOutput {
    @builtin(position) position: vec4f,
    @location(0) color: vec3f,
    @location(1) grid_xy: vec2f,
    @location(2) @interpolate(flat) ground: f32,
}

@vertex
fn vertex(
    @location(0) position: vec4f,
    @location(1) color: vec3f,
    @location(2) grid_xy: vec2f,
    @location(3) ground: f32,
) -> VertexOutput {
    return VertexOutput(position, color, grid_xy, ground);
}

fn grid_line(xy: vec2f, world_per_pixel: vec2f, spacing: f32) -> f32 {
    let distance = abs(fract(xy / spacing + 0.5) - 0.5) * spacing / world_per_pixel;
    let coverage = 1.0 - smoothstep(vec2f(0.25), vec2f(1.15), distance);
    return max(coverage.x, coverage.y);
}

@fragment
fn fragment(input: VertexOutput) -> @location(0) vec4f {
    let footprint = max(fwidth(input.grid_xy), vec2f(0.000001));
    if input.ground < 0.5 {
        return vec4f(input.color, 1.0);
    }
    let xy = input.grid_xy;
    let level = log2(max(footprint.x, footprint.y) * 28.0) / log2(10.0);
    let spacing = pow(10.0, floor(level));
    let fade = smoothstep(0.0, 0.8, fract(level));
    let fine = grid_line(xy, footprint, spacing);
    let medium = grid_line(xy, footprint, spacing * 10.0);
    let coarse = grid_line(xy, footprint, spacing * 100.0);
    let grid = mix(max(fine * 0.45, medium), max(medium * 0.45, coarse), fade);
    let axes = 1.0 - smoothstep(vec2f(0.35), vec2f(1.6), abs(xy) / footprint);
    let surface = vec3f(0.018, 0.030, 0.044) + grid * vec3f(0.042, 0.057, 0.071);
    let east_axis = mix(surface, vec3f(0.24, 0.090, 0.065), axes.y * 0.78);
    return vec4f(mix(east_axis, vec3f(0.057, 0.22, 0.15), axes.x * 0.78), 1.0);
}
