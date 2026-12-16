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
    Lighting of smoke puffs, computed once per puff at its center (as for the suspended particles).

    The smoke is a participating medium with the extinction coefficient of the plume at the height of the puff.
    The light reaching a puff is attenuated along its path through the plume (self-shadowing), approximated as
    the chord through a vertical cylinder with the radius of the plume, and by the water. Multiple scattering in
    bright smoke is approximated by reducing the extinction by a part of the albedo (diffusion).
    Outputs:
    0. single-scattered light of the directional sources (sun beam, artificial lights), attenuated towards the eye,
    1. diffuse light (sky, scattered sunlight) attenuated towards the eye, plus the light in-scattered by the water
       between the eye and the puff,
    2. direction of the dominant directional light (for the shading of the billows).
*/

#version 330

flat in vec4 puff0; // center, radius
flat in vec4 puff1; // plume axis xy, plume radius, extinction

layout(location = 0) out vec4 outDirect;
layout(location = 1) out vec4 outAmbient;
layout(location = 2) out vec4 outLightDir;

uniform vec3 eyePos;
uniform vec3 albedo;
uniform vec3 cWater;
uniform vec3 bWater;

#inject "lightingDef.glsl"

const vec3 waterSurfaceN = vec3(0.0, 0.0, -1.0);

vec3 GetSunAndSkyIlluminance(vec3 p, vec3 normal, vec3 sun_direction, out vec3 sky_irradiance);
vec3 RefractToWater(vec3 I, vec3 N);
vec3 BeerLambert(float d);
vec3 InScatteringSun(vec3 L, vec3 D, vec3 V, float z, float d);
vec3 InScatteringPointLight(vec3 O, vec3 L, vec3 X, vec3 V, vec3 P, float d, float dw);
vec3 InScatteringSpotLight(vec3 O, vec3 D, float w, float fn, vec3 L, vec3 X, vec3 V, vec3 P, float d, float dw);

float Phase(vec3 toLight, vec3 toEye)
{
    return 0.5 + 0.5 * abs(dot(toLight, toEye));
}

// Path from the puff to the boundary of the plume (vertical cylinder) in the direction L (unit vector)
float PathInPlume(vec3 P, vec3 L)
{
    float b = puff1.z;
    vec2 o = P.xy - puff1.xy;
    vec2 d = L.xy;
    float dd = dot(d, d);
    if(dd < 1e-6)
        return 4.0 * b;
    float B = dot(o, d);
    float C = dot(o, o) - b * b;
    float disc = B * B - dd * C;
    if(disc <= 0.0)
        return 0.0;
    return clamp((-B + sqrt(disc)) / dd, 0.0, 4.0 * b);
}

void main()
{
    vec3 P = puff0.xyz;
    float depth = max(P.z, 0.0);
    vec3 toEye = eyePos - P;
    float d = max(length(toEye), 1e-4);
    vec3 V = toEye / d;
    float dw = d;
    if(eyePos.z < 0.0)
        dw = -V.z > 0.0 ? depth / (-V.z) : 0.0;
    float sigma = puff1.w * (1.0 - 0.7 * dot(albedo, vec3(0.333)));
    float rIn = length(P.xy - puff1.xy);
    float tDiffuse = exp(-sigma * max(puff1.z - rIn, 0.0) * 0.7);

    vec3 direct = vec3(0.0);
    vec3 ambient = vec3(0.0);
    vec3 dirSum = vec3(0.0);

    //1. Sun and sky
    vec3 center = vec3(0.0, 0.0, planetRadiusInUnits);
    vec3 posSky = vec3(P.xy / atmLengthUnitInMeters, -0.5 / atmLengthUnitInMeters);
    vec3 skyE;
    vec3 sunE = GetSunAndSkyIlluminance(posSky - center, waterSurfaceN, sunDirection, skyE);
    vec3 S = RefractToWater(-sunDirection, waterSurfaceN);
    ambient += albedo * skyE * BeerLambert(depth) * tDiffuse / whitePoint;
    if(S.z > 0.0 && sunDirection.z < 0.0)
    {
        vec3 ballistic = exp(-bWater * depth / S.z);
        vec3 E = sunE / max(S.z, 0.05) * BeerLambert(depth / S.z) / whitePoint;
        vec3 beam = albedo * E * ballistic * Phase(-S, V) * exp(-sigma * PathInPlume(P, -S));
        direct += beam;
        dirSum += -S * dot(beam, vec3(0.333));
        ambient += albedo * E * (1.0 - ballistic) * 0.75 * tDiffuse;
    }

    //2. Artificial lights
    for(int i=0; i<numPointLights; ++i)
    {
        vec3 toLight = pointLights[i].position - P;
        float dl = length(toLight);
        toLight /= dl;
        vec3 E = pointLights[i].color / max(dl * dl, 1e-4) * BeerLambert(dl);
        vec3 l = albedo * E * Phase(toLight, V) * exp(-sigma * PathInPlume(P, toLight));
        direct += l;
        dirSum += toLight * dot(l, vec3(0.333));
    }
    for(int i=0; i<numSpotLights; ++i)
    {
        vec3 toLight = spotLights[i].position - P;
        float dl = length(toLight);
        toLight /= dl;
        float spotEffect = dot(spotLights[i].direction, -toLight);
        if(spotEffect > spotLights[i].cone)
        {
            float edge = smoothstep(1.0, 1.05, spotEffect / spotLights[i].cone);
            vec3 E = spotLights[i].color * edge / max(dl * dl, 1e-4) * BeerLambert(dl);
            vec3 l = albedo * E * Phase(toLight, V) * exp(-sigma * PathInPlume(P, toLight));
            direct += l;
            dirSum += toLight * dot(l, vec3(0.333));
        }
    }

    //3. Light in-scattered by the water between the eye and the puff
    vec3 inScattered = vec3(0.0);
    if(S.z > 0.0 && sunDirection.z < 0.0)
        inScattered += InScatteringSun(sunE / whitePoint, S, -V, max(eyePos.z, 0.0), dw);
    for(int i=0; i<numPointLights; ++i)
        if(pointLights[i].position.z > 0.0)
            inScattered += InScatteringPointLight(pointLights[i].position, pointLights[i].color, eyePos, -V, P, d, dw);
    for(int i=0; i<numSpotLights; ++i)
        if(spotLights[i].position.z > 0.0)
            inScattered += InScatteringSpotLight(spotLights[i].position, spotLights[i].direction,
                                                 spotLights[i].cone, spotLights[i].frustumNear,
                                                 spotLights[i].color, eyePos, -V, P, d, dw);

    vec3 Tw = BeerLambert(dw);
    float dirLen = length(dirSum);
    outDirect = vec4(direct * Tw, 1.0);
    outAmbient = vec4(ambient * Tw + inScattered, 1.0);
    outLightDir = vec4(dirLen > 1e-9 ? dirSum / dirLen : vec3(0.0, 0.0, -1.0), 0.0);
}
