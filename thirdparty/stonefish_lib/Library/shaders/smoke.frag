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
    Shading of smoke puffs: a soft sphere of smoke with billows (3D value noise, rotating with the eddy and
    evolving in time). The optical depth follows the chord through the sphere, modulated by the billows;
    the side of the billows facing the dominant light is brighter.
*/

#version 330

in vec2 uv;
in float logz;
flat in vec4 params;
flat in vec3 direct;
flat in vec3 ambient;
flat in vec3 lightDirEye;

layout(location = 0) out vec4 fragColor;
layout(location = 1) out vec4 fragNormal;

uniform float FC;
uniform float time;
uniform sampler3D texNoise;

float Billows(vec3 p)
{
    float n = texture(texNoise, p).r * 0.5
            + texture(texNoise, p * 2.03 + vec3(0.31, 0.17, 0.53)).g * 0.3
            + texture(texNoise, p * 4.11 + vec3(0.71, 0.43, 0.13)).b * 0.2;
    return n; // ~[0.2, 0.8]
}

void main()
{
    //Logarithmic z-buffer correction
    gl_FragDepth = log2(logz) * FC;
    fragNormal = vec4(0.0); //Alpha = 0 -> normal buffer not modified by blending

    float r2 = dot(uv, uv);
    if(r2 >= 1.0 || params.w <= 0.0)
        discard;

    //Billows rotating with the puff
    float s = sin(params.y);
    float c = cos(params.y);
    vec2 q = mat2(c, s, -s, c) * uv;
    vec3 p = vec3(q * 0.35, 0.0) + vec3(params.z, params.z * 0.37, time * 0.02 + params.z * 0.11);
    float n = Billows(p);
    float billow = clamp(1.0 + 2.5 * (n - 0.5), 0.1, 2.0); //Mean ~1

    //Optical depth: soft sphere (1 - r^2, mean 1/2 over the disc), params.x = mean over the disc
    float tau = params.x * 2.0 * (1.0 - r2) * billow;
    float alpha = (1.0 - exp(-tau)) * params.w;
    if(alpha < 1e-3)
        discard;

    //Shading of the billows: normal of the sphere perturbed by the noise
    vec3 N = normalize(vec3(uv * (0.8 + 0.6 * n), sqrt(1.0 - r2) + 0.2));
    float facing = 0.35 + 0.9 * max(dot(N, lightDirEye), 0.0);
    vec3 color = direct * facing * (0.75 + 0.5 * n) + ambient;
    fragColor = vec4(color * alpha, alpha);
}
