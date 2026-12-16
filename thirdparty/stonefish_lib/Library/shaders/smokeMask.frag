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
    Coverage of smoke puffs (segmentation cameras):
    - attachment 2: opacity accumulated over all puffs, 1 - prod(1 - alpha) (blending: ONE, ONE_MINUS_SRC_ALPHA),
    - attachment 3: ids of the nearest visible plume (ground truth, predicted), puffs drawn back to front.
*/

#version 330

in vec2 uv;
in float logz;
flat in vec4 params;
flat in float value;

layout(location = 2) out vec4 plumeOpacity;
layout(location = 3) out uvec2 plumeIds;

uniform float FC;
uniform uvec2 ids;

#inject "smokeOpacity.glsl"

void main()
{
    gl_FragDepth = log2(logz) * FC;
    float n;
    float alpha = PuffOpacity(uv, params, n);
    if(alpha < 0.01)
        discard;
    plumeOpacity = vec4(alpha, 0.0, 0.0, alpha);
    plumeIds = ids;
}
