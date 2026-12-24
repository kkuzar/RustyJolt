// The diffuse light and the checkerboard of legacy/Assets/Shaders/WGPU/TrianglePixelShader.wgsl, without shadow and highlight

struct Frame
{
	ViewProjection : mat4x4f,
	CameraPos : vec4f,
};

@group(0) @binding(0) var<uniform> c : Frame;

struct Vertex
{
	@builtin(position) Position : vec4f,
	@location(0) Pos : vec3f, // Relative to the camera
	@location(1) Color : vec4f,
};

@vertex
fn vertex(@location(0) pos : vec3f, @location(1) color : vec4f) -> Vertex
{
	return Vertex(c.ViewProjection * vec4f(pos, 1.0), pos, color);
}

@fragment
fn fragment(input : Vertex) -> @location(0) vec4f
{
	// The normal of the triangle, to the side of the camera
	let dx = dpdx(input.Pos);
	let dy = dpdy(input.Pos);
	var normal = normalize(cross(dx, dy));
	if (dot(input.Pos, normal) > 0.0)
	{
		normal = -normal;
	}
	let diffuse = clamp(dot(normal, normalize(vec3f(2.0, 4.0, 1.0))), 0.0, 1.0);

	// Alpha = 0 means a checkerboard of 1 m. Fade it out when it tiles too often.
	var darken_factor = 1.0;
	if (input.Color.a == 0.0)
	{
		let less_half = fract((input.Pos + c.CameraPos.xyz).xz / 2.0) < vec2f(0.5);
		darken_factor = select(1.0, 0.5, less_half.x != less_half.y);
		let texel_distance = sqrt(dot(dx, dx) + dot(dy, dy)) / 2.0;
		darken_factor = mix(darken_factor, 0.75, clamp(5.0 * texel_distance - 1.5, 0.0, 1.0));
	}
	return vec4f((0.3 + 0.7 * diffuse) * darken_factor * input.Color.rgb, 1.0);
}
