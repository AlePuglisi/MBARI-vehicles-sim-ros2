/*    
    Copyright (c) 2020 Patryk Cieslak. All rights reserved.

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
    Shading of the suspended particles (marine snow).

    The colour of a particle is computed at its centre, so that it is uniform over the particle:
    1. Light reaching the particle: sunlight and skylight attenuated by the water above it,
       and the artificial lights attenuated along their path. A particle scatters light in all
       directions, so it is lit by every light, whatever the direction of the light.
       Particles are not modulated by caustics: the caustic maps describe the light received by
       surfaces, and sampling them at the position of a tiny moving particle produces flickering.
    2. Light scattered towards the camera, attenuated along the path to the eye.
    3. Compositing: the particle hides a part of the scene behind it (premultiplied alpha blending),
       while the light in-scattered by the water between the camera and the particle is kept.
       Therefore, a badly lit particle is darker than the water behind it, instead of glowing.
*/

#version 330

in vec2 texCoord; // position in units of the aggregate radius
in float logz;
flat in vec4 particleCenter; // xyz = position in the world frame, w = radius
flat in vec4 particleParams; // random seed, opacity factor of enlarged particles, albedo factor

layout(location = 0) out vec4 fragColor;
layout(location = 1) out vec4 fragNormal;

uniform vec3 eyePos;
uniform float FC;
uniform vec3 albedo;            // Mean albedo of the particles
uniform float visibleRange;     // Radius of the particle system around the eye [m]
uniform vec3 bWater;            // Scattering coefficient of water [1/m]

#inject "lightingDef.glsl"
#inject "oceanParticleShape.glsl"

const vec3 waterSurfaceN = vec3(0.0, 0.0, -1.0);

vec3 GetSunAndSkyIlluminance(vec3 p, vec3 normal, vec3 sun_direction, out vec3 sky_irradiance);
vec3 RefractToWater(vec3 I, vec3 N);
vec3 BeerLambert(float d);
vec3 InScatteringSun(vec3 L, vec3 D, vec3 V, float z, float d);
vec3 InScatteringPointLight(vec3 O, vec3 L, vec3 X, vec3 V, vec3 P, float d, float dw);
vec3 InScatteringSpotLight(vec3 O, vec3 D, float w, float fn, vec3 L, vec3 X, vec3 V, vec3 P, float d, float dw);

// Relative amount of light scattered towards the eye (toLight, toEye are unit vectors)
float Phase(vec3 toLight, vec3 toEye)
{
    return 0.5 + 0.5 * abs(dot(toLight, toEye));
}

void main()
{
    //Logarithmic z-buffer correction
    gl_FragDepth = log2(logz) * FC;
    fragNormal = vec4(0.0); //Alpha = 0 -> normal buffer not modified by blending

    vec3 P = particleCenter.xyz;
    float depth = P.z; //Flat surface at z = 0 (NED)
    vec3 toEye = eyePos - P;
    float d = length(toEye);
    vec3 V = toEye/d;

    //Coverage of the pixel: opacity of the aggregate, faded out at the boundary of the particle system (no popping)
    //and very close to the eye, where a real camera would see only a faint, strongly defocused disc
    float coverage = AggregateCoverage(texCoord, particleParams.x) * particleParams.y
                     * (1.0 - smoothstep(0.8 * visibleRange, visibleRange, d)) * smoothstep(0.1, 0.3, d);
    if(depth <= 0.0 || coverage < 1e-3) //Particles exist only under water
        discard;

    //Path of the scattered light to the eye, in water
    float dw = d;
    if(eyePos.z < 0.0)
        dw = -V.z > 0.0 ? depth/(-V.z) : 0.0;

    vec3 rho = albedo * particleParams.z;

    //1. Sun and sky
    vec3 center = vec3(0.0, 0.0, planetRadiusInUnits);
    vec3 posSky = vec3(P.xy/atmLengthUnitInMeters, -0.5/atmLengthUnitInMeters);
    vec3 skyE;
    vec3 sunE = GetSunAndSkyIlluminance(posSky - center, waterSurfaceN, sunDirection, skyE); //Horizontal illuminance
    vec3 S = RefractToWater(-sunDirection, waterSurfaceN);

    vec3 light = rho * skyE * BeerLambert(depth);
    if(S.z > 0.0 && sunDirection.z < 0.0)
    {
        //The beam keeps the horizontal illuminance, so the illuminance normal to the refracted beam is E_H/cos(theta_w).
        //Only its unscattered part keeps the direction of the sun, the rest arrives from all directions.
        vec3 ballistic = exp(-bWater * depth/S.z);
        vec3 E = sunE/max(S.z, 0.05);
        light += rho * E * (ballistic * Phase(-S, V) + (1.0 - ballistic) * 0.75) * BeerLambert(depth/S.z);
    }
    light /= whitePoint;

    //2. Artificial lights
    for(int i=0; i<numPointLights; ++i)
    {
        vec3 toLight = pointLights[i].position - P;
        float dl = length(toLight);
        toLight /= dl;
        vec3 E = pointLights[i].color/max(dl * dl, 1e-4);
        light += rho * E * Phase(toLight, V) * BeerLambert(dl);
    }

    for(int i=0; i<numSpotLights; ++i)
    {
        vec3 toLight = spotLights[i].position - P;
        float dl = length(toLight);
        toLight /= dl;
        float spotEffect = dot(spotLights[i].direction, -toLight);
        if(spotEffect > spotLights[i].cone)
        {
            float edge = smoothstep(1.0, 1.05, spotEffect/spotLights[i].cone);
            vec3 E = spotLights[i].color * edge/max(dl * dl, 1e-4);
            light += rho * E * Phase(toLight, V) * BeerLambert(dl);
        }
    }

    //3. Light in-scattered by the water between the eye and the particle (already present behind the particle)
    vec3 inScattered = vec3(0.0);
    if(S.z > 0.0 && sunDirection.z < 0.0)
        inScattered += InScatteringSun(sunE/whitePoint, S, -V, max(eyePos.z, 0.0), dw);

    for(int i=0; i<numPointLights; ++i)
        if(pointLights[i].position.z > 0.0)
            inScattered += InScatteringPointLight(pointLights[i].position, pointLights[i].color,
                                                  eyePos, -V, P, d, dw);

    for(int i=0; i<numSpotLights; ++i)
        if(spotLights[i].position.z > 0.0)
            inScattered += InScatteringSpotLight(spotLights[i].position, spotLights[i].direction,
                                                 spotLights[i].cone, spotLights[i].frustumNear,
                                                 spotLights[i].color, eyePos, -V, P, d, dw);

    //Premultiplied alpha
    fragColor = vec4((light * BeerLambert(dw) + inScattered) * coverage, coverage);
}
