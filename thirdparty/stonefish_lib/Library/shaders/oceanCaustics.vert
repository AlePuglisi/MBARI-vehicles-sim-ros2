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
    Computation of dynamic underwater caustics (vertex stage).

    A regular grid, with one vertex per texel of the ocean FFT, is laid on one tile
    of a single wave band. Every vertex represents a sun ray that is refracted by the
    local surface normal and intersected with a horizontal receiver plane at a given depth.
    The grid is rasterised at the intersection points, so that each triangle spreads the
    light that entered through its area at the surface over its area on the receiver plane.
    The result is a tileable map of light concentration (1 = flat surface).
*/

#version 330

uniform sampler2DArray texWaveFFT;
uniform int band;          // Wave band used (0-3)
uniform int gridRes;       // Number of grid cells along a tile (equal to the FFT size)
uniform int gridMargin;    // Number of extra cells around the tile (wrapping of displaced rays)
uniform int mapRes;        // Resolution of the caustic map [texels]
uniform float tileSize;    // Size of the wave tile [m]
uniform float planeDepth;  // Depth of the receiver plane [m]
uniform vec3 sunDir;       // Unit vector pointing towards the sun (NED)
uniform vec2 refrShift;    // Lateral travel of the refracted ray over a flat surface per unit depth

out vec2 srcPos;           // Position on the surface [texels of the caustic map]
out float transmission;    // Fresnel transmission relative to a flat surface

const float air2water = 1.0/1.33;
const float F0 = 0.02;     // Reflectance of water at normal incidence

float FresnelTransmission(float cosTheta)
{
    return 1.0 - (F0 + (1.0 - F0) * pow(1.0 - clamp(cosTheta, 0.0, 1.0), 5.0));
}

void main()
{
    int rowLength = gridRes + 2 * gridMargin + 1;
    ivec2 cell = ivec2(gl_VertexID % rowLength, gl_VertexID / rowLength) - ivec2(gridMargin);
    vec2 u = (vec2(cell) + 0.5)/float(gridRes); // FFT texel centres -> exact samples, no interpolation

    // Height and slope of the chosen wave band (height positive up, slope = gradient of height)
    float h = textureLod(texWaveFFT, vec3(u, 0.0), 0.0)[band];
    vec4 slopes = textureLod(texWaveFFT, vec3(u, band < 2 ? 1.0 : 2.0), 0.0);
    vec2 slope = (band % 2 == 0) ? slopes.xy : slopes.zw;

    // Refraction of the sun ray at the perturbed surface
    vec3 N = normalize(vec3(-slope, -1.0)); // Normal pointing out of the water (NED)
    vec3 T = refract(-sunDir, N, air2water);

    // Intersection with the receiver plane, relative to the ray refracted by a flat surface
    vec2 offset = (T.xy/max(T.z, 1e-3) * (planeDepth + h) - refrShift * planeDepth)/tileSize;
    float maxOffset = 0.95 * float(gridMargin)/float(gridRes);
    float offsetLen = length(offset);
    if(offsetLen > maxOffset)
        offset *= maxOffset/offsetLen;

    transmission = FresnelTransmission(dot(sunDir, N))/FresnelTransmission(-sunDir.z);
    srcPos = u * float(mapRes);
    gl_Position = vec4((u + offset) * 2.0 - 1.0, 0.0, 1.0);
}
