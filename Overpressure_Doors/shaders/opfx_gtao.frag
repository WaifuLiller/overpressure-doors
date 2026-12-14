#version 140
// OPFX GTAO (ground-truth ambient occlusion), a drop-in for the game's data/shaders/ssao.frag: same inputs (linear
// depth, the rotation noise texture and the same uniforms), same output (1 = lit, darker = occluded), so the game's
// SSAO pass, its quality setting and its bilateral blur (ssao_blur.frag) carry on as before.
//
// Instead of 8 random points in a hemisphere tested against the depth, each pixel looks along OPFX_GTAO_SLICES
// directions on screen, finds the highest horizon on either side (OPFX_GTAO_STEPS depth taps each way, inside the
// AO radius), and integrates the cosine-weighted sky it leaves open against the surface normal (Jimenez et al. 2016,
// "Practical Real-Time Strategies for Accurate Indirect Occlusion"). Corners and contact get a soft, correctly shaped
// darkening; flat open floor gets none (the old one greyed flat floors and haloed round objects).
//
// Tunables:
#define OPFX_GTAO_SLICES   3       // directions per pixel (the noise turns them per pixel; the blur averages them)
#define OPFX_GTAO_STEPS    6       // depth taps on each side of each direction
#define OPFX_GTAO_RADIUS   0.0     // metres; 0 = the game's own radius (its SSAO sample kernel's reach)
#define OPFX_GTAO_POWER    1.25    // > 1 deepens the occlusion
#define OPFX_GTAO_FALLOFF  0.6     // the last part of the radius over which far occluders fade out (0..1)
#define OPFX_GTAO_THICK    0.35    // m: what sticks up more than this above the horizon line counts as thin (a pole, a leg)

uniform sampler2D		inTex0; // linear depth
uniform sampler2D		inTex1; // random rotation
in highp vec2			pxTexCoord1;
out highp float			outFragColor;

#define NSAMPLES 8
uniform vec2			projectionParams; // projection[0][0] * 0.5, projection[1][1] * 0.5
uniform vec2			rotationTexScale;
uniform vec2			depthTexPixelSize;
uniform float			zFar;
uniform float			zFarInv;
uniform float			zNearInv;
uniform vec2			viewportRightTop;
uniform float			strength;
uniform float			depthRange;
uniform float			bias;
uniform vec3			samples[NSAMPLES];

const float PI = 3.14159265;
const float HALF_PI = 1.57079633;

vec3 unproject(float z, vec2 st)
{
	st = st * 2.0 - 1.0;
	vec2 pnear = st * viewportRightTop;
	float pz = z * zFar;
	return vec3(pz * (pnear.x * zNearInv), pz * (pnear.y * zNearInv), -pz);
}
vec3 viewPos(vec2 st) { return unproject(texture(inTex0, st).r, st); }

// the normal from the depth, from whichever neighbour on each axis is nearer in depth (no fringe at depth edges)
vec3 normalAt(vec3 o)
{
	vec2 dx = vec2(depthTexPixelSize.x, 0.0), dy = vec2(0.0, depthTexPixelSize.y);
	vec3 r = viewPos(pxTexCoord1 + dx), l = viewPos(pxTexCoord1 - dx);
	vec3 u = viewPos(pxTexCoord1 + dy), d = viewPos(pxTexCoord1 - dy);
	vec3 ex = abs(r.z - o.z) < abs(o.z - l.z) ? r - o : o - l;
	vec3 ey = abs(u.z - o.z) < abs(o.z - d.z) ? u - o : o - d;
	vec3 n = normalize(cross(ex, ey));
	return dot(n, -o) < 0.0 ? -n : n;
}

float fastAcos(float x)
{
	float a = abs(x);
	float r = (-0.156583 * a + HALF_PI) * sqrt(max(0.0, 1.0 - a));
	return x >= 0.0 ? r : PI - r;
}

void main (void)
{
	float depth = texture(inTex0, pxTexCoord1).r;
	if (depth >= 0.999) { outFragColor = 1.0; return; }
	vec3 o = viewPos(pxTexCoord1);
	vec3 V = normalize(-o);
	vec3 N = normalAt(o);

	// the radius: the game's own (its kernel is pre-scaled by it), else ours
	float R = OPFX_GTAO_RADIUS;
	if (R <= 0.0) { for (int i = 0; i < NSAMPLES; ++i) R = max(R, length(samples[i])); }
	R = max(R, 0.05);
	float rUV = R * projectionParams.x / max(-o.z, 0.01);           // the radius on screen, in texture units
	rUV = min(rUV, 0.12);                                             // don't march across half the screen close up
	if (rUV < depthTexPixelSize.x * 1.5) { outFragColor = 1.0; return; }

	vec2 noise = texture(inTex1, pxTexCoord1 * rotationTexScale).xy;  // [-1, 1]
	float phi0 = atan(noise.y, noise.x);
	float jitter = fract(noise.x * 0.371 + noise.y * 0.613 + 0.5);
	float falloffMul = 1.0 / max(R * R * OPFX_GTAO_FALLOFF, 1e-4), falloffAdd = 1.0 / OPFX_GTAO_FALLOFF;

	float vis = 0.0;
	for (int s = 0; s < OPFX_GTAO_SLICES; ++s)
	{
		float phi = phi0 + float(s) * (PI / float(OPFX_GTAO_SLICES));
		vec2 dir = vec2(cos(phi), sin(phi));
		// the slice: the plane through the view direction and this screen direction
		vec3 dirV = vec3(dir, 0.0);
		vec3 ortho = dirV - V * dot(dirV, V);
		vec3 axis = normalize(cross(dirV, V));
		vec3 projN = N - axis * dot(N, axis);
		float projLen = length(projN);
		if (projLen < 1e-4) continue;
		float cosN = clamp(dot(projN, V) / projLen, -1.0, 1.0);
		float n = (dot(projN, ortho) < 0.0 ? -1.0 : 1.0) * fastAcos(cosN);

		// the highest horizon on each side (as a cosine to V; -1 = none)
		float hc0 = -1.0, hc1 = -1.0;
		for (int j = 0; j < OPFX_GTAO_STEPS; ++j)
		{
			float t = (float(j) + jitter) / float(OPFX_GTAO_STEPS);
			t = t * t;                                                  // denser near the pixel
			vec2 off = dir * (rUV * t + depthTexPixelSize.x);
			vec3 d0 = viewPos(pxTexCoord1 - off) - o, d1 = viewPos(pxTexCoord1 + off) - o;
			float l0 = dot(d0, d0), l1 = dot(d1, d1);
			float c0 = dot(d0, V) * inversesqrt(max(l0, 1e-8)), c1 = dot(d1, V) * inversesqrt(max(l1, 1e-8));
			float w0 = clamp(falloffAdd - l0 * falloffMul, 0.0, 1.0), w1 = clamp(falloffAdd - l1 * falloffMul, 0.0, 1.0);
			// thin things: a tap far in front of the horizon line raises it less
			w0 *= clamp(1.0 - (dot(d0, V) - OPFX_GTAO_THICK) / R, 0.0, 1.0) * 0.5 + 0.5;
			w1 *= clamp(1.0 - (dot(d1, V) - OPFX_GTAO_THICK) / R, 0.0, 1.0) * 0.5 + 0.5;
			hc0 = max(hc0, mix(-1.0, c0, w0));
			hc1 = max(hc1, mix(-1.0, c1, w1));
		}
		float h0 = -fastAcos(hc0), h1 = fastAcos(hc1);
		h0 = n + max(h0 - n, -HALF_PI);
		h1 = n + min(h1 - n, HALF_PI);
		float sinN = sin(n);
		float a0 = -cos(2.0 * h0 - n) + cosN + 2.0 * h0 * sinN;
		float a1 = -cos(2.0 * h1 - n) + cosN + 2.0 * h1 * sinN;
		vis += projLen * 0.25 * (a0 + a1);
	}
	vis = clamp(vis / float(OPFX_GTAO_SLICES), 0.0, 1.0);
	vis = pow(vis, OPFX_GTAO_POWER);

	// the game's strength setting scales how dark it gets, as before
	outFragColor = clamp(1.0 - strength * (1.0 - vis), 0.0, 1.0);
}
