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
    Billboards bounding the bubbles (oblate spheroids), ray-traced in bubble.frag.
    Bubbles smaller than a pixel are enlarged to MIN_PIXELS and dimmed accordingly (same energy), so that they do not flicker.
*/

#version 430

#define MIN_PIXELS 1.5

readonly buffer SourceData
{
    vec4 data[]; // 2 per bubble: (center, equatorial semi-axis), (symmetry axis, polar semi-axis)
};

uniform mat4 MV;
uniform mat4 iMV;
uniform mat4 P;
uniform float FC;
uniform float pixelScale; // projected size of 1 m at 1 m distance [pix]

out vec3 fragPos;
out float logz;
flat out vec4 bubble;    // center, equatorial semi-axis (enlarged)
flat out vec4 shape;     // symmetry axis, polar semi-axis (enlarged)
flat out vec2 footprint; // size of a pixel at the bubble [m], energy factor

const vec2 corners[6] = vec2[](vec2(-1.0,-1.0), vec2(1.0,-1.0), vec2(1.0,1.0), vec2(-1.0,-1.0), vec2(1.0,1.0), vec2(-1.0,1.0));

void main()
{
    int id = gl_VertexID / 6;
    vec2 corner = corners[gl_VertexID % 6];
    vec4 d0 = data[2*id];
    vec4 d1 = data[2*id+1];
    float a = d0.w;
    float c = d1.w;

    vec4 centerEye = MV * vec4(d0.xyz, 1.0);
    float dist = max(length(centerEye.xyz), 1e-4);
    float pixel = dist / pixelScale;
    float enlarge = max(1.0, MIN_PIXELS * pixel / max(a, 1e-6));
    a *= enlarge;
    c *= enlarge;
    bubble = vec4(d0.xyz, a);
    shape = vec4(d1.xyz, c);
    footprint = vec2(pixel, 1.0/(enlarge * enlarge));

    //Billboard covering the silhouette of the bounding sphere (perspective), plus a pixel for antialiasing
    float halfSize = dist > 1.01 * a ? a * dist / sqrt(dist * dist - a * a) + pixel : 0.0;
    vec4 vertexEye = centerEye + vec4(corner * halfSize, 0.0, 0.0);
    fragPos = (iMV * vertexEye).xyz;
    gl_Position = P * vertexEye;
    gl_Position.z = log2(max(1e-6, 1.0 + gl_Position.w)) * 2.0 * FC - 1.0;
    logz = 1.0 + gl_Position.w;
}
