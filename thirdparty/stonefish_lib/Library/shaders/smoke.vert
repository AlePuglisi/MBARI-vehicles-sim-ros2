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
    Billboards of smoke puffs (sorted back to front on the CPU).
*/

#version 430

readonly buffer SourceData
{
    vec4 data[]; // 3 per puff: (center, radius), (plume axis xy, plume radius, extinction), (optical depth, spin, seed, fade)
};

uniform mat4 MV;
uniform mat4 iMV;
uniform mat4 P;
uniform float FC;
uniform int texWidth;
uniform sampler2D texDirect;
uniform sampler2D texAmbient;
uniform sampler2D texLightDir;

out vec2 uv;
out float logz;
flat out vec4 params;     // optical depth, spin, seed, fade
flat out vec3 direct;
flat out vec3 ambient;
flat out vec3 lightDirEye;

const vec2 corners[6] = vec2[](vec2(-1.0,-1.0), vec2(1.0,-1.0), vec2(1.0,1.0), vec2(-1.0,-1.0), vec2(1.0,1.0), vec2(-1.0,1.0));

void main()
{
    int id = gl_VertexID / 6;
    uv = corners[gl_VertexID % 6];
    vec4 d0 = data[3*id];
    params = data[3*id+2];
    ivec2 texel = ivec2(id % texWidth, id / texWidth);
    direct = texelFetch(texDirect, texel, 0).rgb;
    ambient = texelFetch(texAmbient, texel, 0).rgb;
    lightDirEye = mat3(MV) * texelFetch(texLightDir, texel, 0).xyz;

    vec4 centerEye = MV * vec4(d0.xyz, 1.0);
    vec4 vertexEye = centerEye + vec4(uv * d0.w, 0.0, 0.0);
    gl_Position = P * vertexEye;
    gl_Position.z = log2(max(1e-6, 1.0 + gl_Position.w)) * 2.0 * FC - 1.0;
    logz = 1.0 + gl_Position.w;
}
