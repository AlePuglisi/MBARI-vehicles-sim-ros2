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
    Computation of dynamic underwater caustics (fragment stage).

    The light concentration is the ratio between the area of a triangle at the surface
    and its area on the receiver plane. Within a triangle the source position is an affine
    function of the window position, so its screen-space derivatives give this ratio exactly.
    Overlapping (folded) triangles are summed with additive blending, which yields the total
    irradiance from all the rays reaching a texel.
*/

#version 330

in vec2 srcPos;
in float transmission;

layout(location = 0) out float fragIntensity;

uniform float maxIntensity;

void main()
{
    vec2 dx = dFdx(srcPos);
    vec2 dy = dFdy(srcPos);
    float areaRatio = abs(dx.x * dy.y - dx.y * dy.x); // Surface area per unit area of the receiver plane
    fragIntensity = min(areaRatio * transmission, maxIntensity);
}
