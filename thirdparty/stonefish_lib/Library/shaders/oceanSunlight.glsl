/*
    This file is a part of Stonefish.

    Stonefish is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    Stonefish is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

/*
    Underwater sunlight model used when caustics are enabled.

    1. Caustics: the maps computed from the simulated waves (see oceanCaustics.vert/frag)
       are projected along the refracted sun direction. Each map belongs to one wave band and
       one receiver depth. The modulation at an arbitrary depth is interpolated between
       the receiver planes and the modulations of the different bands are multiplied, which
       is exact to the first order in the perturbation of the light field.
    2. Scattering of the direct sunlight: on its way down the beam is progressively scattered
       by the water. Only the unscattered (ballistic) part keeps its direction, so only this part
       is shadowed and modulated by caustics. The scattered part is distributed as diffuse light.
       Total energy is preserved, which keeps the brightness of the scene unchanged
       on average, while shadows and caustics fade out with depth.
*/

#version 330

uniform sampler2DArray texCaustics;
uniform bool causticsEnabled;
uniform float causticsIntensity;
uniform vec3 causticsTileSizes;  // Sizes of the wave tiles used to compute caustics [m]
uniform mat4 causticsDepths;     // Depths of the receiver planes (column = band, row = plane) [m]
uniform vec3 bWater;             // Scattering coefficient of water [1/m]

const int CAUSTICS_BANDS = 2;
const int CAUSTICS_PLANES = 4;
const float sunAngularRadiusWater = 0.0035; // Angular radius of the sun disc seen from underwater [rad]
const float causticsMinLod = 0.5;           // Maps are rendered with 2x supersampling (the B-spline filter hides the rest of the rasterisation)
const float causticsMaxLod = 5.0;           // Last mipmap level of the maps (must match CAUSTICS_MAX_LOD)
const float causticsMaxValue = 25.0;        // Limits the peak concentration of light

// Cubic B-spline filtering, evaluated with 4 bilinear fetches (GPU Gems 2, ch. 20).
// Close to the camera a texel of the maps covers many pixels and bilinear filtering
// turns the thin caustic lines into staircases, while the B-spline keeps them smooth.
float CausticsPlane(int band, int plane, vec2 uv, float lod)
{
    float layer = float(band * CAUSTICS_PLANES + plane);
    vec2 size = vec2(textureSize(texCaustics, int(lod)).xy);
    vec2 coord = uv * size - 0.5;
    vec2 i = floor(coord);
    vec2 f = coord - i;
    vec2 f2 = f * f;
    vec2 f3 = f2 * f;
    vec2 w0 = (1.0 - 3.0 * f + 3.0 * f2 - f3)/6.0;
    vec2 w1 = (4.0 - 6.0 * f2 + 3.0 * f3)/6.0;
    vec2 w2 = (1.0 + 3.0 * f + 3.0 * f2 - 3.0 * f3)/6.0;
    vec2 w3 = f3/6.0;
    vec2 g0 = w0 + w1;
    vec2 g1 = w2 + w3;
    vec2 h0 = (i - 0.5 + w1/g0)/size; // i - 1 + w1/g0 + 0.5 (texel centre)
    vec2 h1 = (i + 1.5 + w3/g1)/size; // i + 1 + w3/g1 + 0.5
    return g0.y * (g0.x * textureLod(texCaustics, vec3(h0.x, h0.y, layer), lod).r
                 + g1.x * textureLod(texCaustics, vec3(h1.x, h0.y, layer), lod).r)
         + g1.y * (g0.x * textureLod(texCaustics, vec3(h0.x, h1.y, layer), lod).r
                 + g1.x * textureLod(texCaustics, vec3(h1.x, h1.y, layer), lod).r);
}

// Light modulation produced by one wave band at a given depth
float CausticsBand(int band, vec2 q, vec2 dqdx, vec2 dqdy, float depth, float blur, float texSize)
{
    float tile = causticsTileSizes[band];
    vec2 uv = q/tile;

    // Level of detail: footprint of the pixel, blur due to the size of the sun disc, supersampling
    vec2 dx = dqdx/tile * texSize;
    vec2 dy = dqdy/tile * texSize;
    float lodPixel = 0.5 * log2(max(max(dot(dx, dx), dot(dy, dy)), 1e-8));
    float lodSun = log2(max(2.0 * blur/tile * texSize, 1e-8));
    float lod = max(max(lodPixel, lodSun), causticsMinLod);
    float fade = smoothstep(causticsMaxLod - 1.0, causticsMaxLod, lod); // Pattern too fine to be resolved -> average (1)
    if(fade >= 1.0)
        return 1.0;

    float I;
    vec4 D = causticsDepths[band];
    if(depth <= D.x) // Before focusing the contrast grows linearly with depth
        I = 1.0 + (CausticsPlane(band, 0, uv, lod) - 1.0) * depth/D.x;
    else if(depth >= D.w) // Far behind the focus the pattern does not change much, it just loses contrast
        I = 1.0 + (CausticsPlane(band, CAUSTICS_PLANES-1, uv, lod) - 1.0) * sqrt(D.w/depth);
    else
    {
        int i = depth < D.y ? 0 : (depth < D.z ? 1 : 2);
        float t = log(depth/D[i])/log(D[i+1]/D[i]);
        I = mix(CausticsPlane(band, i, uv, lod), CausticsPlane(band, i+1, uv, lod), t);
    }
    return mix(I, 1.0, fade);
}

/*
    Computes the modulation of the direct sunlight due to caustics (1 = no modulation).
    Has to be called in uniform control flow (uses derivatives).
    \param P position of the fragment
    \param depth depth of the fragment below the water surface
    \param S direction of the sunlight refracted into the water
*/
float Caustics(vec3 P, float depth, vec3 S)
{
    float d = max(depth, 0.0);
    vec2 q = P.xy - S.xy/max(S.z, 1e-3) * d; // Point of the receiver plane coordinates lit by the same rays
    vec2 dqdx = dFdx(q);
    vec2 dqdy = dFdy(q);

    if(!causticsEnabled || S.z <= 0.0 || d <= 0.0)
        return 1.0;

    float texSize = float(textureSize(texCaustics, 0).x);
    float blur = sunAngularRadiusWater * d/S.z;
    float I = 1.0;
    for(int b = 0; b < CAUSTICS_BANDS; ++b)
        I *= max(CausticsBand(b, q, dqdx, dqdy, d, blur, texSize), 0.0);
    I = min(I, causticsMaxValue);
    return max(1.0 + causticsIntensity * (I - 1.0), 0.0);
}

/*
    Combines the direct and the scattered sunlight reaching a fragment underwater.
    The attenuation of the sunlight along its path has to be applied by the caller.
    \param direct shaded direct sunlight (including shadows)
    \param albedo albedo of the surface
    \param N normal of the surface
    \param S direction of the sunlight refracted into the water
    \param depth depth of the fragment below the water surface
    \param caustics modulation computed with Caustics()
    \param sunIlluminanceH sun illuminance on a horizontal surface, just above water
*/
vec3 UnderwaterSunlight(vec3 direct, vec3 albedo, vec3 N, vec3 S, float depth, float caustics, vec3 sunIlluminanceH)
{
    vec3 ballistic = exp(-bWater * max(depth, 0.0)/max(S.z, 1e-3));
    float wrap = 0.5 + 0.5 * dot(N, -S); // Scattered light still arrives mostly from above
    return direct * ballistic * caustics + albedo/3.14159265 * sunIlluminanceH * (1.0 - ballistic) * wrap; // Lambertian, like the direct term
}
