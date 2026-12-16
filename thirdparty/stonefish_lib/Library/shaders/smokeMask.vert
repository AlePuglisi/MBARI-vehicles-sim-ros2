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
    Billboards of smoke puffs for the thermal and segmentation passes (no lighting).
*/

#version 430

readonly buffer SourceData
{
    vec4 data[]; // 3 per puff: (center, radius), (value, unused), (optical depth, spin, seed, fade)
};

uniform mat4 MV;
uniform mat4 P;
uniform float FC;

out vec2 uv;
out float logz;
flat out vec4 params;     // optical depth, spin, seed, fade
flat out float value;     // e.g. temperature of the puff

const vec2 corners[6] = vec2[](vec2(-1.0,-1.0), vec2(1.0,-1.0), vec2(1.0,1.0), vec2(-1.0,-1.0), vec2(1.0,1.0), vec2(-1.0,1.0));

void main()
{
    int id = gl_VertexID / 6;
    uv = corners[gl_VertexID % 6];
    vec4 d0 = data[3*id];
    value = data[3*id+1].x;
    params = data[3*id+2];

    vec4 centerEye = MV * vec4(d0.xyz, 1.0);
    vec4 vertexEye = centerEye + vec4(uv * d0.w, 0.0, 0.0);
    gl_Position = P * vertexEye;
    gl_Position.z = log2(max(1e-6, 1.0 + gl_Position.w)) * 2.0 * FC - 1.0;
    logz = 1.0 + gl_Position.w;
}
