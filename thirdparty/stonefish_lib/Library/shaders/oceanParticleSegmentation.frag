/*   
    Copyright (c) 2025 Patryk Cieslak. All rights reserved.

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

#version 330

in vec2 texCoord; // position in units of the aggregate radius
in vec4 fragPos;
in float logz;
flat in vec4 particleCenter; // xyz = position in the world frame, w = radius
flat in vec4 particleParams; // random seed, opacity factor of enlarged particles, albedo factor

layout(location = 0) out uint fragColor;

uniform float FC;
uniform uint objectId;
uniform vec3 eyePos;
uniform float visibleRange;

#inject "oceanParticleShape.glsl"

void main()
{	
	//Logarithmic z-buffer correction
	gl_FragDepth = log2(logz) * FC;
    
    //Same visibility as in the colour image (see oceanParticle.frag)
    float d = distance(eyePos, particleCenter.xyz);
    float coverage = AggregateCoverage(texCoord, particleParams.x) * particleParams.y
                     * (1.0 - smoothstep(0.8 * visibleRange, visibleRange, d)) * smoothstep(0.1, 0.3, d);
    if(particleCenter.z <= 0.0 || coverage < 0.25)
    {
        discard;
    }
    fragColor = objectId;
}
