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
    Temperature of smoke puffs (thermal cameras). The puffs are blended back to front over the temperature image
    with the opacity of the smoke (premultiplied alpha), like an absorbing and emitting medium:
    the apparent temperature is the temperature of the puffs weighted by their visibility.
*/

#version 330

in vec2 uv;
in float logz;
flat in vec4 params;
flat in float value; // temperature of the puff [degC]

layout(location = 0) out vec4 fragColor;

uniform float FC;

#inject "smokeOpacity.glsl"

void main()
{
    gl_FragDepth = log2(logz) * FC;
    float n;
    float alpha = PuffOpacity(uv, params, n);
    if(alpha < 1e-3)
        discard;
    fragColor = vec4(value * alpha, 0.0, 0.0, alpha);
}
