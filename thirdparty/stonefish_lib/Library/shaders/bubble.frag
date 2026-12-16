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
    Shading of gas bubbles.

    Every bubble is an oblate spheroid, ray-traced on its billboard. At the water-gas interface the light is
    reflected according to the Fresnel equations for unpolarized light (n = 1.33 -> 1.0); beyond the critical
    angle (48.8 deg) the reflection is total, which gives the silvery rim of bubbles. The light that enters
    the bubble goes on almost unchanged towards the background, which is therefore seen through the bubble
    (premultiplied alpha = reflectance).
    The reflected light is the underwater light field: the water seen in that direction (in-scattered sunlight,
    as the background), the sky seen through Snell's window, glints of the sun and of the artificial lights,
    and the water lit by the artificial lights around the bubble.
*/

#version 330

in vec3 fragPos;
in float logz;
flat in vec4 bubble;
flat in vec4 shape;
flat in vec2 footprint;

layout(location = 0) out vec4 fragColor;
layout(location = 1) out vec4 fragNormal;

uniform vec3 eyePos;
uniform float FC;
uniform vec3 cWater;
uniform vec3 bWater;

#inject "lightingDef.glsl"

const vec3 waterSurfaceN = vec3(0.0, 0.0, -1.0);
const float PI_ = 3.14159265358979;
const float nWater = 1.333;
const float cosSnellWindow = 0.6615; // cos(48.6 deg): directions under water that leave through the surface

vec3 GetSunAndSkyIlluminance(vec3 p, vec3 normal, vec3 sun_direction, out vec3 sky_irradiance);
vec3 RefractToWater(vec3 I, vec3 N);
vec3 BeerLambert(float d);
vec3 InScatteringSun(vec3 L, vec3 D, vec3 V, float z, float d);
vec3 InScatteringPointLight(vec3 O, vec3 L, vec3 X, vec3 V, vec3 P, float d, float dw);
vec3 InScatteringSpotLight(vec3 O, vec3 D, float w, float fn, vec3 L, vec3 X, vec3 V, vec3 P, float d, float dw);

float FresnelWaterToGas(float cosI)
{
    float sinT2 = nWater * nWater * (1.0 - cosI * cosI);
    if(sinT2 >= 1.0)
        return 1.0;
    float cosT = sqrt(1.0 - sinT2);
    float rs = (nWater * cosI - cosT) / (nWater * cosI + cosT);
    float rp = (cosI - nWater * cosT) / (cosI + nWater * cosT);
    return 0.5 * (rs * rs + rp * rp);
}

// Normalized Phong lobe approximating the glint of a small light source on a curved mirror
float Glint(vec3 R, vec3 toLight, float n)
{
    return (n + 2.0) / (2.0 * PI_) * pow(max(dot(R, toLight), 0.0), n);
}

void main()
{
    //Logarithmic z-buffer correction
    gl_FragDepth = log2(logz) * FC;
    fragNormal = vec4(0.0); //Alpha = 0 -> normal buffer not modified by blending

    //Ray-spheroid intersection (space stretched along the symmetry axis, where the spheroid is a sphere)
    vec3 C = bubble.xyz;
    float a = bubble.w;
    vec3 u = shape.xyz;
    float c = max(shape.w, 1e-7);
    float k = a / c;
    vec3 D = normalize(fragPos - eyePos);
    vec3 O = eyePos - C;
    vec3 Os = O + (k - 1.0) * dot(O, u) * u;
    vec3 Ds = D + (k - 1.0) * dot(D, u) * u;
    float A = dot(Ds, Ds);
    float B = dot(Os, Ds);
    float tClosest = -B / A;
    float dMin = sqrt(max(dot(Os, Os) - B * B / A, 0.0)); //Closest approach in stretched space (~ m)
    float pixel = footprint.x;
    float coverage = clamp((a - dMin) / pixel + 0.5, 0.0, 1.0);
    if(coverage <= 0.0 || tClosest <= 0.0)
        discard;
    float disc = a * a - dMin * dMin;
    float t = disc > 0.0 ? tClosest - sqrt(disc / A) : tClosest;
    vec3 H = O + t * D; //Hit point relative to the center
    float hu = dot(H, u);
    vec3 N = normalize((H - hu * u) / (a * a) + (hu / (c * c)) * u);
    float cosI = clamp(dot(N, -D), 0.0, 1.0);
    float R = FresnelWaterToGas(cosI);
    vec3 Rd = reflect(D, N);

    float depth = max(C.z, 0.0);
    vec3 toEye = eyePos - C;
    float d = length(toEye);
    vec3 V = toEye / d;
    float dw = d;
    if(eyePos.z < 0.0)
        dw = -V.z > 0.0 ? depth / (-V.z) : 0.0;

    //1. Sun and sky
    vec3 L = vec3(0.0);
    vec3 S = RefractToWater(-sunDirection, waterSurfaceN);
    vec3 center = vec3(0.0, 0.0, planetRadiusInUnits);
    vec3 posSky = vec3(C.xy / atmLengthUnitInMeters, -0.5 / atmLengthUnitInMeters);
    vec3 skyE;
    vec3 sunE = GetSunAndSkyIlluminance(posSky - center, waterSurfaceN, sunDirection, skyE);
    if(S.z > 0.0 && sunDirection.z < 0.0)
    {
        //Water seen in the reflected direction (as the background), path limited by the surface when looking up
        float path = Rd.z < -1e-3 ? depth / (-Rd.z) : 1e4;
        L += InScatteringSun(sunE / whitePoint, S, Rd, depth, path);
        //Sun glint
        vec3 ballistic = exp(-bWater * depth / S.z);
        L += sunE / whitePoint * BeerLambert(depth / S.z) * ballistic * Glint(Rd, -S, 800.0) * 0.25;
    }
    //Sky through Snell's window (radiance increased by n^2 when entering water)
    if(-Rd.z > 0.0)
    {
        float window = smoothstep(cosSnellWindow - 0.03, cosSnellWindow + 0.03, -Rd.z);
        L += 1.7 * skyE / (PI_ * whitePoint) * BeerLambert(depth / (-Rd.z)) * window;
    }

    //2. Artificial lights: glints and the water lit around the bubble
    vec3 scatterGain = bWater / (4.0 * PI_ * max(cWater, vec3(1e-3)));
    for(int i=0; i<numPointLights; ++i)
    {
        vec3 toLight = pointLights[i].position - C;
        float dl = length(toLight);
        toLight /= dl;
        vec3 E = pointLights[i].color / max(dl * dl, 1e-4) * BeerLambert(dl);
        L += E * (Glint(Rd, toLight, 400.0) + scatterGain);
    }
    for(int i=0; i<numSpotLights; ++i)
    {
        vec3 toLight = spotLights[i].position - C;
        float dl = length(toLight);
        toLight /= dl;
        float spotEffect = dot(spotLights[i].direction, -toLight);
        if(spotEffect > spotLights[i].cone)
        {
            float edge = smoothstep(1.0, 1.05, spotEffect / spotLights[i].cone);
            vec3 E = spotLights[i].color * edge / max(dl * dl, 1e-4) * BeerLambert(dl);
            L += E * (Glint(Rd, toLight, 400.0) + scatterGain);
        }
    }

    //3. Light in-scattered between the eye and the bubble (already present behind the bubble)
    vec3 inScattered = vec3(0.0);
    if(S.z > 0.0 && sunDirection.z < 0.0)
        inScattered += InScatteringSun(sunE / whitePoint, S, -V, max(eyePos.z, 0.0), dw);
    for(int i=0; i<numPointLights; ++i)
        if(pointLights[i].position.z > 0.0)
            inScattered += InScatteringPointLight(pointLights[i].position, pointLights[i].color, eyePos, -V, C, d, dw);
    for(int i=0; i<numSpotLights; ++i)
        if(spotLights[i].position.z > 0.0)
            inScattered += InScatteringSpotLight(spotLights[i].position, spotLights[i].direction,
                                                 spotLights[i].cone, spotLights[i].frustumNear,
                                                 spotLights[i].color, eyePos, -V, C, d, dw);

    //Premultiplied alpha: the reflected part hides the background, the rest passes through the bubble
    float alpha = R * coverage * footprint.y;
    fragColor = vec4((L * BeerLambert(dw) + inScattered) * alpha, alpha);
}
