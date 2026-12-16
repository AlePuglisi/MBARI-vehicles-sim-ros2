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
    Lighting of smoke puffs: one point (texel) per puff.
*/

#version 430

readonly buffer SourceData
{
    vec4 data[]; // 3 per puff: (center, radius), (plume axis xy, plume radius, extinction), (optical depth, spin, seed, fade)
};

uniform ivec2 texSize;

flat out vec4 puff0;
flat out vec4 puff1;

void main()
{
    puff0 = data[3*gl_VertexID];
    puff1 = data[3*gl_VertexID+1];
    ivec2 texel = ivec2(gl_VertexID % texSize.x, gl_VertexID / texSize.x);
    gl_Position = vec4((vec2(texel) + 0.5) / vec2(texSize) * 2.0 - 1.0, 0.0, 1.0);
}
