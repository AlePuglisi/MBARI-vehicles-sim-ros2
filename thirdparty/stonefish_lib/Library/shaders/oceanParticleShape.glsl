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

//Shape of a marine snow aggregate: a porous floc with an irregular, fluffy outline.
//q = position in units of the aggregate radius, seed = random value of the particle.
//Returns the fraction of light intercepted by the aggregate (opacity).
float AggregateCoverage(vec2 q, float seed)
{
    uint s = floatBitsToUint(seed);
    s = s * 747796405u + 2891336453u;
    s = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    s = (s >> 22u) ^ s;
    vec4 h = vec4(uvec4(s, s >> 8, s >> 16, s >> 24) & 255u)/255.0;

    float r = length(q);
    float theta = atan(q.y, q.x);
    float edge = 1.0 + 0.22 * h.x * sin(2.0 * theta + 6.283 * h.y)
                     + 0.15 * h.z * sin(3.0 * theta + 6.283 * h.w)
                     + 0.10 * h.y * sin(5.0 * theta + 6.283 * h.x);
    float body = 1.0 - smoothstep(0.35, 1.0, r/edge);
    float core = exp(-4.0 * r * r);
    return body * (0.6 + 0.2 * h.w + 0.2 * core);
}
