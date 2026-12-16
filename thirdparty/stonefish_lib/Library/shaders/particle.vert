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
    Billboards of the suspended particles (marine snow).

    Each aggregate has its own elongation and orientation, and slowly tumbles.
    An aggregate smaller than a pixel is enlarged to MIN_PIXELS and made more transparent
    by the same factor (the light it scatters is unchanged), so that it does not flicker.
*/

#version 430

#define MIN_PIXELS      1.5
#define SHAPE_EXTENT    1.5   // Half-size of the billboard in units of the aggregate radius (irregular outline)
#define MAX_SPIN        0.3   // Maximum tumbling rate [rad/s]

out vec3 normal;
out mat3 TBN; //Not used
out vec2 texCoord; //Coordinates in units of the aggregate radius
out vec4 fragPos;
out vec3 eyeSpaceNormal;
out float logz;
flat out vec4 particleCenter; //Position and radius of the particle (lighting is uniform over a particle)
flat out vec4 particleParams; //Random seed, opacity factor of enlarged particles, albedo factor

uniform mat4 MV;
uniform mat4 iMV;
uniform mat4 P;
uniform float FC;
uniform float pixelScale; //Projected size of 1 m at 1 m distance [pix]
uniform float time;

layout(std140) buffer Positions
{
    vec4 posSize[];
};

layout(std140) buffer Velocities
{
    vec4 velSeed[];
};

uint pcgHash(uint v)
{
    uint state = v * 747796405u + 2891336453u;
    uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}

void main()
{
    //Expand points to quads without using GS
    int particleID = gl_VertexID >> 2; // 4 vertices per particle
    vec4 particlePosSize = posSize[particleID];
    float seed = velSeed[particleID].w;
    float a = particlePosSize.w;

    //Random properties of the aggregate
    uint h = pcgHash(floatBitsToUint(seed) ^ 0x9e3779b9u);
    vec4 rnd = vec4(uvec4(h, h >> 8, h >> 16, h >> 24) & 255u)/255.0;
    float aspect = 1.0 + 0.9 * rnd.x * rnd.x; // Most aggregates are roundish, some are elongated
    float angle = 6.283185307 * rnd.y + (2.0 * rnd.z - 1.0) * MAX_SPIN * time;
    float albedoFactor = 0.55 + 0.9 * rnd.w;

    //Size of a pixel at the particle
    vec4 particlePosEye = MV * vec4(particlePosSize.xyz, 1.0);
    float dist = length(particlePosEye.xyz);
    float pixel = dist/pixelScale;
    float enlarge = max(1.0, MIN_PIXELS * pixel/max(2.0 * a, 1e-6));

    //Map vertex ID to quad vertex
    vec2 quadPos = vec2( ((gl_VertexID - 1) & 2) >> 1, (gl_VertexID & 2) >> 1);
    vec2 q = (quadPos * 2.0 - 1.0) * SHAPE_EXTENT;
    vec2 offset = q * vec2(sqrt(aspect), 1.0/sqrt(aspect)) * a * enlarge;
    float c = cos(angle);
    float s = sin(angle);
    offset = vec2(c * offset.x - s * offset.y, s * offset.x + c * offset.y);
    vec4 vertexPosEye = particlePosEye + vec4(offset, 0.0, 0.0);

    //Fill outputs
    normal = vec3(0.0,0.0,-1.0);
    texCoord = q;
    fragPos = iMV * vertexPosEye;
    eyeSpaceNormal = vec3(0.0,0.0,1.0);
    particleCenter = particlePosSize;
    particleParams = vec4(seed, 1.0/(enlarge * enlarge), albedoFactor, 0.0);

    //Compute projected position
    gl_Position = P * vertexPosEye;
    gl_Position.z = log2(max(1e-6, 1.0 + gl_Position.w)) * 2.0 * FC - 1.0;
    logz = 1.0 + gl_Position.w;
}
