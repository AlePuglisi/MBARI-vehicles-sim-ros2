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

//
//  OpenGLOceanSources.cpp
//  Stonefish
//

#include "graphics/OpenGLOceanSources.h"

#include <algorithm>
#include "core/SimulationApp.h"
#include "core/GraphicalSimulationApp.h"
#include "graphics/OpenGLState.h"
#include "graphics/GLSLShader.h"
#include "graphics/OpenGLPipeline.h"
#include "graphics/OpenGLView.h"
#include "graphics/OpenGLContent.h"
#include "graphics/OpenGLAtmosphere.h"
#include "graphics/OpenGLOcean.h"
#include "entities/forcefields/Ocean.h"
#include "entities/Entity.h"

#define SRC_GRAVITY             9.81f      //[m/s^2]
#define SRC_ATM_PRESSURE        101325.f   //[Pa]
#define SRC_SURFACE_TENSION     0.073f     //Seawater [N/m]
#define SRC_MAX_SUBSTEP         0.02f      //[s]
#define SRC_MAX_FRAME_DT        0.5f       //[s]
#define BUBBLE_FORMATION_TIME   0.03f      //[s]
#define BUBBLE_MIN_RADIUS       5e-5f      //[m]
#define BUBBLE_TURBULENCE_MODES 8
#define SMOKE_MAX_OVERLAP       10.f       //Maximum number of overlapping puffs along a line of sight
#define SMOKE_FADE_TIME         20.f       //[s] after the plume stopped rising
#define SMOKE_LIGHT_TEX_WIDTH   256
#define SMOKE_NOISE_SIZE        32

namespace sf
{

static unsigned int HashName(std::string_view s)
{
    unsigned int h = 2166136261u;
    for(char c : s)
    {
        h ^= (unsigned char)c;
        h *= 16777619u;
    }
    return h;
}

////////////////////////////////////////////////////////////////////////////// Parameters

BubbleSourceParams::BubbleSourceParams()
{
    rate = Scalar(10);
    radius = Scalar(0.2);
    streams = 5;
    bubbleRadius = Scalar(0.002);
    radiusSpread = Scalar(0.25);
    variability = Scalar(0.3);
    dissolution = Scalar(0);
    turbulence = Scalar(0.01);
    maxBubbles = 20000;
    seed = 0;
}

SmokeSourceParams::SmokeSourceParams(SmokeType t)
{
    type = t;
    radius = Scalar(0.05);
    entrainment = Scalar(0.1);
    stratification = Scalar(0.001);
    puffRate = Scalar(0);
    maxPuffs = 4000;
    seed = 0;
    semanticClass = 0;
    if(t == SmokeType::BLACK)
    {
        velocity = Scalar(1.0);
        temperature = Scalar(350);
        extinction = Scalar(150);
        albedo = glm::vec3(0.04f, 0.04f, 0.045f);
    }
    else
    {
        velocity = Scalar(0.3);
        temperature = Scalar(200);
        extinction = Scalar(40);
        albedo = glm::vec3(0.85f, 0.85f, 0.82f);
    }
}

////////////////////////////////////////////////////////////////////////////// Base

std::unique_ptr<GLSLShader> OpenGLOceanSource::bubbleShader;
std::unique_ptr<GLSLShader> OpenGLOceanSource::smokeShader;
std::unique_ptr<GLSLShader> OpenGLOceanSource::smokeLightShader;
std::unique_ptr<GLSLShader> OpenGLOceanSource::smokeMaskShader;
std::unique_ptr<GLSLShader> OpenGLOceanSource::smokeThermalShader;
GLuint OpenGLOceanSource::noiseTexture = 0;

OpenGLOceanSource::OpenGLOceanSource(std::string_view name, const glm::mat4& origin)
    : name_(name), origin_(origin), time_(0.f), uniform_(0.f, 1.f), normal_(0.f, 1.f), dataSSBO_(0), dataCapacity_(0)
{
    glGenBuffers(1, &dataSSBO_);
}

OpenGLOceanSource::~OpenGLOceanSource()
{
    if(dataSSBO_ != 0)
        glDeleteBuffers(1, &dataSSBO_);
}

std::string OpenGLOceanSource::GetName() const
{
    return name_;
}

unsigned int OpenGLOceanSource::GetInstanceKey() const
{
    return Entity::HashName(name_);
}

unsigned short OpenGLOceanSource::GetSemanticClass() const
{
    return 0;
}

void OpenGLOceanSource::DrawTemperature(OpenGLView* view, GLfloat waterTemperature)
{
    //Sources are at the temperature of the ambient water unless implemented otherwise
}

void OpenGLOceanSource::DrawMask(OpenGLView* view, glm::uvec2 ids)
{
    //Sources are not labelled unless implemented otherwise
}

glm::vec3 OpenGLOceanSource::GetPosition() const
{
    return glm::vec3(origin_[3]);
}

void OpenGLOceanSource::Upload(const std::vector<glm::vec4>& data)
{
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, dataSSBO_);
    if(data.size() > dataCapacity_ || dataCapacity_ == 0)
    {
        dataCapacity_ = std::max(std::max(data.size(), dataCapacity_ * 2), (size_t)256);
        glBufferData(GL_SHADER_STORAGE_BUFFER, sizeof(glm::vec4) * dataCapacity_, NULL, GL_STREAM_DRAW);
    }
    if(!data.empty())
        glBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, sizeof(glm::vec4) * data.size(), data.data());
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
}

void OpenGLOceanSource::SetupView(GLSLShader* shader, OpenGLView* view, OpenGLOcean* glOcn)
{
    glm::mat4 MV = view->GetViewMatrix();
    glm::mat4 P = view->GetProjectionMatrix();
    GLfloat height = (GLfloat)view->GetViewport()[3];
    shader->SetUniform("MV", MV);
    shader->SetUniform("iMV", glm::inverse(MV));
    shader->SetUniform("P", P);
    shader->SetUniform("FC", view->GetLogDepthConstant());
    shader->SetUniform("eyePos", view->GetEyePosition());
    shader->SetUniform("pixelScale", P[1][1] * height * 0.5f);
    shader->SetUniform("cWater", glOcn->GetLightAttenuation());
    shader->SetUniform("bWater", glOcn->GetLightScattering());
}

void OpenGLOceanSource::Init()
{
    std::vector<GLuint> precompiled;
    precompiled.push_back(OpenGLAtmosphere::GetAtmosphereApi());

    //Bubbles: ray-traced spheroids
    std::vector<GLSLSource> sources;
    sources.push_back(GLSLSource(GL_VERTEX_SHADER, "bubble.vert"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanOptics.frag"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "bubble.frag"));
    bubbleShader = std::make_unique<GLSLShader>(sources, precompiled);
    bubbleShader->AddUniform("MV", ParameterType::MAT4);
    bubbleShader->AddUniform("iMV", ParameterType::MAT4);
    bubbleShader->AddUniform("P", ParameterType::MAT4);
    bubbleShader->AddUniform("FC", ParameterType::FLOAT);
    bubbleShader->AddUniform("eyePos", ParameterType::VEC3);
    bubbleShader->AddUniform("pixelScale", ParameterType::FLOAT);
    bubbleShader->AddUniform("cWater", ParameterType::VEC3);
    bubbleShader->AddUniform("bWater", ParameterType::VEC3);
    bubbleShader->AddUniform("transmittance_texture", ParameterType::INT);
    bubbleShader->AddUniform("scattering_texture", ParameterType::INT);
    bubbleShader->AddUniform("irradiance_texture", ParameterType::INT);
    bubbleShader->BindUniformBlock("SunSky", UBO_SUNSKY);
    bubbleShader->BindUniformBlock("Lights", UBO_LIGHTS);
    bubbleShader->BindShaderStorageBlock("SourceData", SSBO_OCEAN_SOURCE);
    bubbleShader->Use();
    bubbleShader->SetUniform("transmittance_texture", TEX_ATM_TRANSMITTANCE);
    bubbleShader->SetUniform("scattering_texture", TEX_ATM_SCATTERING);
    bubbleShader->SetUniform("irradiance_texture", TEX_ATM_IRRADIANCE);
    OpenGLState::UseProgram(0);

    //Smoke: lighting of the puffs (one fragment per puff)
    sources.clear();
    sources.push_back(GLSLSource(GL_VERTEX_SHADER, "smokeLight.vert"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanOptics.frag"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "smokeLight.frag"));
    smokeLightShader = std::make_unique<GLSLShader>(sources, precompiled);
    smokeLightShader->AddUniform("eyePos", ParameterType::VEC3);
    smokeLightShader->AddUniform("cWater", ParameterType::VEC3);
    smokeLightShader->AddUniform("bWater", ParameterType::VEC3);
    smokeLightShader->AddUniform("albedo", ParameterType::VEC3);
    smokeLightShader->AddUniform("texSize", ParameterType::IVEC2);
    smokeLightShader->AddUniform("transmittance_texture", ParameterType::INT);
    smokeLightShader->AddUniform("scattering_texture", ParameterType::INT);
    smokeLightShader->AddUniform("irradiance_texture", ParameterType::INT);
    smokeLightShader->BindUniformBlock("SunSky", UBO_SUNSKY);
    smokeLightShader->BindUniformBlock("Lights", UBO_LIGHTS);
    smokeLightShader->BindShaderStorageBlock("SourceData", SSBO_OCEAN_SOURCE);
    smokeLightShader->Use();
    smokeLightShader->SetUniform("transmittance_texture", TEX_ATM_TRANSMITTANCE);
    smokeLightShader->SetUniform("scattering_texture", TEX_ATM_SCATTERING);
    smokeLightShader->SetUniform("irradiance_texture", TEX_ATM_IRRADIANCE);
    OpenGLState::UseProgram(0);

    //Smoke: billowing puffs
    sources.clear();
    sources.push_back(GLSLSource(GL_VERTEX_SHADER, "smoke.vert"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "smoke.frag"));
    smokeShader = std::make_unique<GLSLShader>(sources);
    smokeShader->AddUniform("MV", ParameterType::MAT4);
    smokeShader->AddUniform("iMV", ParameterType::MAT4);
    smokeShader->AddUniform("P", ParameterType::MAT4);
    smokeShader->AddUniform("FC", ParameterType::FLOAT);
    smokeShader->AddUniform("eyePos", ParameterType::VEC3);
    smokeShader->AddUniform("pixelScale", ParameterType::FLOAT);
    smokeShader->AddUniform("cWater", ParameterType::VEC3);
    smokeShader->AddUniform("bWater", ParameterType::VEC3);
    smokeShader->AddUniform("texDirect", ParameterType::INT);
    smokeShader->AddUniform("texAmbient", ParameterType::INT);
    smokeShader->AddUniform("texLightDir", ParameterType::INT);
    smokeShader->AddUniform("texNoise", ParameterType::INT);
    smokeShader->AddUniform("texWidth", ParameterType::INT);
    smokeShader->AddUniform("time", ParameterType::FLOAT);
    smokeShader->BindShaderStorageBlock("SourceData", SSBO_OCEAN_SOURCE);
    smokeShader->Use();
    smokeShader->SetUniform("texDirect", TEX_POSTPROCESS1);
    smokeShader->SetUniform("texAmbient", TEX_POSTPROCESS3);
    smokeShader->SetUniform("texLightDir", TEX_POSTPROCESS4);
    smokeShader->SetUniform("texNoise", TEX_POSTPROCESS2);
    OpenGLState::UseProgram(0);

    //Smoke: temperature (thermal cameras) and coverage (segmentation cameras)
    for(int i=0; i<2; ++i)
    {
        sources.clear();
        sources.push_back(GLSLSource(GL_VERTEX_SHADER, "smokeMask.vert"));
        sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, i == 0 ? "smokeThermal.frag" : "smokeMask.frag"));
        std::unique_ptr<GLSLShader> shader = std::make_unique<GLSLShader>(sources);
        shader->AddUniform("MV", ParameterType::MAT4);
        shader->AddUniform("P", ParameterType::MAT4);
        shader->AddUniform("FC", ParameterType::FLOAT);
        shader->AddUniform("texNoise", ParameterType::INT);
        shader->AddUniform("time", ParameterType::FLOAT);
        if(i == 1)
            shader->AddUniform("ids", ParameterType::UVEC2);
        shader->BindShaderStorageBlock("SourceData", SSBO_OCEAN_SOURCE);
        shader->Use();
        shader->SetUniform("texNoise", TEX_POSTPROCESS2);
        OpenGLState::UseProgram(0);
        if(i == 0)
            smokeThermalShader = std::move(shader);
        else
            smokeMaskShader = std::move(shader);
    }

    //Tileable value noise for the billows (4 independent channels)
    std::mt19937 generator(0x5EEDu);
    std::uniform_int_distribution<int> dist(0, 255);
    std::vector<GLubyte> noiseData(SMOKE_NOISE_SIZE * SMOKE_NOISE_SIZE * SMOKE_NOISE_SIZE * 4);
    for(size_t i=0; i<noiseData.size(); ++i)
        noiseData[i] = (GLubyte)dist(generator);
    noiseTexture = OpenGLContent::GenerateTexture(GL_TEXTURE_3D, glm::uvec3(SMOKE_NOISE_SIZE, SMOKE_NOISE_SIZE, SMOKE_NOISE_SIZE),
                                                  GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, noiseData.data(), FilteringMode::BILINEAR, false);
    OpenGLState::BindTexture(TEX_POSTPROCESS2, GL_TEXTURE_3D, noiseTexture);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_R, GL_REPEAT);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS2);
}

void OpenGLOceanSource::Destroy()
{
    bubbleShader.reset();
    smokeShader.reset();
    smokeLightShader.reset();
    smokeMaskShader.reset();
    smokeThermalShader.reset();
    if(noiseTexture != 0)
    {
        glDeleteTextures(1, &noiseTexture);
        noiseTexture = 0;
    }
}

////////////////////////////////////////////////////////////////////////////// Bubbles

OpenGLBubbleSource::OpenGLBubbleSource(std::string_view name, const glm::mat4& origin, const BubbleSourceParams& params)
    : OpenGLOceanSource(name, origin), params_(params), limitWarned_(false)
{
    params_.streams = std::max(params_.streams, 1u);
    params_.rate = std::max(params_.rate, Scalar(0));
    params_.radius = std::max(params_.radius, Scalar(0));
    params_.bubbleRadius = glm::clamp(params_.bubbleRadius, Scalar(1e-4), Scalar(0.015));
    params_.radiusSpread = glm::clamp(params_.radiusSpread, Scalar(0), Scalar(1));
    params_.variability = glm::clamp(params_.variability, Scalar(0), Scalar(2));
    params_.dissolution = std::max(params_.dissolution, Scalar(0));
    params_.turbulence = std::max(params_.turbulence, Scalar(0));
    generator_.seed(params_.seed != 0 ? params_.seed : HashName(name));

    //Vents distributed in the XY plane of the source (uniformly in a disc, the first one in the center)
    for(unsigned int i=0; i<params_.streams; ++i)
    {
        Stream s;
        GLfloat r = i == 0 ? 0.f : sqrtf(uniform_(generator_)) * (GLfloat)params_.radius;
        GLfloat a = uniform_(generator_) * 2.f * M_PI;
        s.position = glm::vec3(origin_ * glm::vec4(r * cosf(a), r * sinf(a), 0.f, 1.f));
        s.rate = (GLfloat)params_.rate * expf(0.3f * normal_(generator_));
        s.meanRadius = (GLfloat)params_.bubbleRadius * expf(0.15f * normal_(generator_));
        s.phase = uniform_(generator_) * 100.f;
        s.nextRelease = s.rate > 0.f ? uniform_(generator_) / s.rate : 1e30f;
        streams_.push_back(s);
    }

    //Random Fourier modes of a divergence-free turbulent velocity field (wavelengths 0.5-4 m, periods 6-30 s)
    for(unsigned int i=0; i<BUBBLE_TURBULENCE_MODES; ++i)
    {
        glm::vec3 kDir = glm::normalize(glm::vec3(normal_(generator_), normal_(generator_), normal_(generator_)) + glm::vec3(0.f, 0.f, 1e-3f));
        GLfloat lambda = 0.5f * powf(8.f, uniform_(generator_));
        GLfloat omega = 2.f * M_PI / (6.f + 24.f * uniform_(generator_));
        glm::vec3 dir = glm::normalize(glm::cross(kDir, glm::normalize(glm::vec3(normal_(generator_), normal_(generator_), normal_(generator_)))));
        modes_.push_back(glm::vec4(kDir * (2.f * (GLfloat)M_PI / lambda), omega));
        modesDir_.push_back(glm::vec4(dir, uniform_(generator_) * 2.f * M_PI));
    }
}

GLfloat OpenGLBubbleSource::TerminalVelocity(GLfloat r, GLfloat rho, GLfloat mu)
{
    //Fan & Tsuchiya (1990) for contaminated water (natural seawater): n = 0.8, c = 1.4 (electrolyte solution)
    GLfloat d = 2.f * r;
    GLfloat sigma = SRC_SURFACE_TENSION;
    GLfloat Mo = SRC_GRAVITY * powf(mu, 4.f) / (rho * powf(sigma, 3.f));
    GLfloat Kb = std::max(14.7f * powf(Mo, -0.038f), 12.f);
    GLfloat vViscous = rho * SRC_GRAVITY * d * d / (Kb * mu);
    GLfloat vWave = sqrtf(2.f * 1.4f * sigma / (rho * d) + SRC_GRAVITY * d * 0.5f);
    const GLfloat n = 0.8f;
    return powf(powf(vViscous, -n) + powf(vWave, -n), -1.f/n);
}

glm::vec3 OpenGLBubbleSource::TurbulentVelocity(const glm::vec3& p) const
{
    glm::vec3 u(0.f);
    for(size_t i=0; i<modes_.size(); ++i)
        u += glm::vec3(modesDir_[i]) * cosf(glm::dot(glm::vec3(modes_[i]), p) - modes_[i].w * time_ + modesDir_[i].w);
    return u * ((GLfloat)params_.turbulence * sqrtf(2.f / (GLfloat)modes_.size()));
}

void OpenGLBubbleSource::Simulate(GLfloat dt, Ocean* ocean)
{
    if(dt <= 0.f || ocean == nullptr)
        return;
    dt = std::min(dt, SRC_MAX_FRAME_DT);
    unsigned int nSteps = (unsigned int)ceilf(dt / SRC_MAX_SUBSTEP);
    GLfloat h = dt / (GLfloat)nSteps;
    GLfloat rhoW = (GLfloat)ocean->GetLiquid().density;
    GLfloat muW = (GLfloat)ocean->GetLiquid().viscosity;
    if(rhoW <= 0.f) rhoW = 1025.f;
    if(muW <= 0.f) muW = 1.08e-3f;
    const GLfloat jitterSigma = 0.002f; //[m/s]
    const GLfloat jitterTau = 0.5f; //[s]

    //Currents (once per frame)
    std::vector<glm::vec3> currents(bubbles_.size());
    for(size_t i=0; i<bubbles_.size(); ++i)
        currents[i] = ocean->GetFluidVelocity(bubbles_[i].position);

    for(unsigned int step=0; step<nSteps; ++step)
    {
        time_ += h;

        //Release of new bubbles
        for(size_t i=0; i<streams_.size(); ++i)
        {
            Stream& s = streams_[i];
            while(time_ >= s.nextRelease)
            {
                if(bubbles_.size() < params_.maxBubbles)
                {
                    Bubble b;
                    GLfloat spread = (GLfloat)params_.radiusSpread;
                    b.radius = glm::clamp(s.meanRadius * expf(spread * normal_(generator_) - 0.5f * spread * spread), 1e-4f, 0.015f);
                    b.position = s.position - glm::vec3(0.f, 0.f, b.radius);
                    b.gas = (SRC_ATM_PRESSURE + rhoW * SRC_GRAVITY * std::max(b.position.z, 0.f)) * b.radius * b.radius * b.radius;
                    b.age = 0.f;
                    b.jitter = glm::vec2(0.f);
                    b.wobblePhase = uniform_(generator_) * 2.f * M_PI;
                    b.wobbleDir = uniform_(generator_) * 2.f * M_PI;
                    b.spiral = uniform_(generator_) < 0.5f;
                    b.offset = glm::vec3(0.f);
                    b.axis = glm::vec3(0.f, 0.f, -1.f);
                    bubbles_.push_back(b);
                    currents.push_back(ocean->GetFluidVelocity(b.position));
                }
                else if(!limitWarned_)
                {
                    cWarning("Bubble source '%s' reached the limit of %u bubbles!", name_.c_str(), params_.maxBubbles);
                    limitWarned_ = true;
                }

                //Release interval: periodic with jitter, slowly modulated flow rate
                GLfloat mod = expf((GLfloat)params_.variability * 0.7f * (sinf(0.31f * time_ + s.phase) + sinf(0.73f * time_ + 2.1f * s.phase)));
                GLfloat interval = 1.f / (s.rate * mod) * std::max(1.f + 0.15f * normal_(generator_), 0.2f);
                s.nextRelease += interval;
            }
        }

        //Motion of bubbles
        for(size_t i=0; i<bubbles_.size(); ++i)
        {
            Bubble& b = bubbles_[i];
            b.age += h;

            //Expansion with decreasing pressure (isothermal) and dissolution
            GLfloat p = SRC_ATM_PRESSURE + rhoW * SRC_GRAVITY * std::max(b.position.z, 0.f);
            b.radius = cbrtf(b.gas / p);
            if(params_.dissolution > Scalar(0))
            {
                b.radius -= (GLfloat)params_.dissolution * h;
                if(b.radius < BUBBLE_MIN_RADIUS)
                {
                    b.radius = 0.f;
                    continue;
                }
                b.gas = p * b.radius * b.radius * b.radius;
            }

            //Rise at terminal velocity (reached within a few millimetres), advection by currents and turbulence
            GLfloat vt = TerminalVelocity(b.radius, rhoW, muW);
            b.jitter += -b.jitter * (h/jitterTau) + jitterSigma * sqrtf(2.f * h/jitterTau) * glm::vec2(normal_(generator_), normal_(generator_));
            glm::vec3 v = currents[i] + TurbulentVelocity(b.position) + glm::vec3(b.jitter, -vt);
            b.position += v * h;

            //Path instability of bubbles larger than ~1.5 mm: zigzag or spiral with St = f d / v ~ 0.07
            GLfloat d = 2.f * b.radius;
            GLfloat A = 0.9f * b.radius * glm::smoothstep(0.7e-3f, 1.0e-3f, b.radius);
            GLfloat f = std::min(0.07f * vt / d, 12.f);
            b.wobblePhase += 2.f * M_PI * f * h;
            glm::vec2 e1(cosf(b.wobbleDir), sinf(b.wobbleDir));
            glm::vec2 e2(-e1.y, e1.x);
            glm::vec2 lateralVel;
            if(b.spiral)
            {
                b.offset = glm::vec3(A * (cosf(b.wobblePhase) * e1 + sinf(b.wobblePhase) * e2), 0.f);
                lateralVel = A * 2.f * M_PI * f * (-sinf(b.wobblePhase) * e1 + cosf(b.wobblePhase) * e2);
            }
            else
            {
                b.offset = glm::vec3(A * sinf(b.wobblePhase) * e1, 0.f);
                lateralVel = A * 2.f * M_PI * f * cosf(b.wobblePhase) * e1;
            }
            //The minor axis of the oblate bubble is aligned with its velocity relative to water
            b.axis = glm::normalize(glm::vec3(lateralVel, -vt));
        }

        //Bubbles burst at the surface or are fully dissolved
        size_t n = 0;
        for(size_t i=0; i<bubbles_.size(); ++i)
            if(bubbles_[i].radius > 0.f && bubbles_[i].position.z + bubbles_[i].offset.z > bubbles_[i].radius)
            {
                bubbles_[n] = bubbles_[i];
                currents[n] = currents[i];
                ++n;
            }
        bubbles_.resize(n);
        currents.resize(n);
    }

    //Rendering data: (center, equatorial semi-axis), (symmetry axis, polar semi-axis)
    std::vector<glm::vec4> data(bubbles_.size() * 2);
    for(size_t i=0; i<bubbles_.size(); ++i)
    {
        const Bubble& b = bubbles_[i];
        GLfloat d = 2.f * b.radius;
        GLfloat Eo = rhoW * SRC_GRAVITY * d * d / SRC_SURFACE_TENSION;
        GLfloat chi = std::min(1.f + 0.163f * powf(Eo, 0.757f), 3.f); //Wellek et al. (1966), aspect ratio (width/height)
        GLfloat growth = glm::smoothstep(0.f, BUBBLE_FORMATION_TIME, b.age);
        GLfloat a = b.radius * cbrtf(chi) * growth;
        GLfloat c = b.radius / cbrtf(chi * chi) * growth;
        data[2*i] = glm::vec4(b.position + b.offset, a);
        data[2*i+1] = glm::vec4(b.axis, c);
    }
    Upload(data);
}

void OpenGLBubbleSource::Draw(OpenGLView* view, OpenGLOcean* glOcn)
{
    if(bubbles_.empty())
        return;
    bubbleShader->Use();
    SetupView(bubbleShader.get(), view, glOcn);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_OCEAN_SOURCE, dataSSBO_);
    OpenGLState::EnableBlend();
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA); //Premultiplied alpha: the reflected light hides the background
    static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetGlPipeline()->GetContent()->BindBaseVertexArray();
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)(bubbles_.size() * 6));
    OpenGLState::BindVertexArray(0);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    OpenGLState::DisableBlend();
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_OCEAN_SOURCE, 0);
    OpenGLState::UseProgram(0);
}

size_t OpenGLBubbleSource::GetElementsCount() const
{
    return bubbles_.size();
}

////////////////////////////////////////////////////////////////////////////// Smoke

OpenGLSmokeSource::OpenGLSmokeSource(std::string_view name, const glm::mat4& origin, const SmokeSourceParams& params)
    : OpenGLOceanSource(name, origin), params_(params), profileStep_(0.f), riseHeight_(0.f), nextPuff_(0.f),
      profileReady_(false), limitWarned_(false), lightFBO_(0)
{
    params_.radius = std::max(params_.radius, Scalar(0.005));
    params_.velocity = std::max(params_.velocity, Scalar(0.01));
    params_.extinction = std::max(params_.extinction, Scalar(0));
    params_.stratification = std::max(params_.stratification, Scalar(0));
    params_.entrainment = glm::clamp(params_.entrainment, Scalar(0.01), Scalar(0.5));
    params_.maxPuffs = std::max(params_.maxPuffs, 16u);
    params_.albedo = glm::clamp(params_.albedo, glm::vec3(0.f), glm::vec3(1.f));
    generator_.seed(params_.seed != 0 ? params_.seed : HashName(name));

    //Puffs released with a spacing of about a quarter of their initial radius
    puffRate_ = params_.puffRate > Scalar(0) ? (GLfloat)params_.puffRate
                : glm::clamp(6.f * (GLfloat)params_.velocity / (GLfloat)params_.radius, 15.f, 150.f);

    //Lighting of puffs: one texel per puff
    GLuint texHeight = (params_.maxPuffs + SMOKE_LIGHT_TEX_WIDTH - 1) / SMOKE_LIGHT_TEX_WIDTH;
    std::vector<FBOTexture> fboTextures;
    for(unsigned int i=0; i<3; ++i)
    {
        lightTex_[i] = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, glm::uvec3(SMOKE_LIGHT_TEX_WIDTH, texHeight, 0),
                                                      GL_RGBA16F, GL_RGBA, GL_FLOAT, NULL, FilteringMode::NEAREST, false);
        fboTextures.push_back(FBOTexture(GL_COLOR_ATTACHMENT0 + i, GL_TEXTURE_2D, lightTex_[i]));
    }
    lightFBO_ = OpenGLContent::GenerateFramebuffer(fboTextures);
    lightTexHeight_ = texHeight;
}

OpenGLSmokeSource::~OpenGLSmokeSource()
{
    glDeleteTextures(3, lightTex_);
    if(lightFBO_ != 0)
        glDeleteFramebuffers(1, &lightFBO_);
}

GLfloat OpenGLSmokeSource::VentFluidDensity(GLfloat T)
{
    //Density of water at 25 MPa (~2500 m depth) [kg/m^3], from the IAPWS-95 tables
    static const GLfloat temp[] = {   0.f,   50.f,  100.f,  150.f,  200.f,  250.f,  300.f,  350.f,  375.f,  400.f};
    static const GLfloat dens[] = {1012.f, 999.f,  969.f,  930.f,  878.f,  815.f,  735.f,  625.f,  525.f,  166.f};
    const size_t n = sizeof(temp)/sizeof(GLfloat);
    if(T <= temp[0]) return dens[0];
    if(T >= temp[n-1]) return dens[n-1];
    size_t i = 1;
    while(temp[i] < T) ++i;
    GLfloat s = (T - temp[i-1])/(temp[i] - temp[i-1]);
    return dens[i-1] + s * (dens[i] - dens[i-1]);
}

GLfloat OpenGLSmokeSource::GetRiseHeight() const
{
    return riseHeight_;
}

void OpenGLSmokeSource::ComputeProfile(GLfloat depth, GLfloat rhoWater)
{
    //Integral model of a forced plume (Morton, Taylor & Turner 1956), top-hat profiles (fluxes divided by pi):
    //Q = b^2 w, M = b^2 w^2, F = b^2 w g'
    //dQ/dh = 2 alpha b w, dM/dh = b^2 g' = F Q / M, dF/dh = -N^2 Q
    GLfloat b0 = (GLfloat)params_.radius;
    GLfloat w0 = (GLfloat)params_.velocity;
    GLfloat gp0 = SRC_GRAVITY * std::max(rhoWater - VentFluidDensity((GLfloat)params_.temperature), 0.f) / rhoWater;
    double alpha = params_.entrainment;
    double N2 = params_.stratification * params_.stratification;
    double y[3] = {b0 * b0 * w0, b0 * b0 * w0 * w0, b0 * b0 * w0 * gp0};
    double Q0 = y[0];
    GLfloat hLimit = std::max(depth - 0.05f, 0.f); //The plume spreads below the surface

    auto deriv = [&](const double* s, double* ds)
    {
        double M = std::max(s[1], 1e-12);
        ds[0] = 2.0 * alpha * sqrt(M);
        ds[1] = s[2] * s[0] / M;
        ds[2] = -N2 * s[0];
    };

    profileStep_ = std::max(0.5f * b0, hLimit / 20000.f);
    profile_.clear();
    profile_.push_back(glm::vec4(b0, w0, 1.f, 0.f));
    riseHeight_ = hLimit;
    GLfloat h = 0.f;
    bool stopped = false;
    while(h < hLimit && !stopped)
    {
        //RK4 with steps of at most 10% of the plume radius
        GLfloat b = (GLfloat)(y[0]/sqrt(std::max(y[1], 1e-12)));
        unsigned int nSub = std::max(1u, (unsigned int)ceilf(profileStep_ / (0.1f * b)));
        double dh = profileStep_ / (double)nSub;
        for(unsigned int i=0; i<nSub; ++i)
        {
            double k1[3], k2[3], k3[3], k4[3], t[3];
            deriv(y, k1);
            for(int j=0; j<3; ++j) t[j] = y[j] + 0.5 * dh * k1[j];
            deriv(t, k2);
            for(int j=0; j<3; ++j) t[j] = y[j] + 0.5 * dh * k2[j];
            deriv(t, k3);
            for(int j=0; j<3; ++j) t[j] = y[j] + dh * k3[j];
            deriv(t, k4);
            for(int j=0; j<3; ++j) y[j] += dh/6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
            if(y[1] <= 1e-8 || y[1]/y[0] < 0.005) //Momentum exhausted: neutral buoyancy height
            {
                stopped = true;
                break;
            }
        }
        h += profileStep_;
        if(stopped)
        {
            riseHeight_ = h;
            break;
        }
        GLfloat bh = (GLfloat)(y[0]/sqrt(y[1]));
        GLfloat wh = (GLfloat)(y[1]/y[0]);
        profile_.push_back(glm::vec4(bh, wh, (GLfloat)(Q0/y[0]), 0.f));
    }
    riseHeight_ = std::min(riseHeight_, (GLfloat)(profile_.size() - 1) * profileStep_);

    cInfo("Smoke source '%s': plume rises %1.1lf m (buoyancy flux %1.2e m^4/s^3, radius at the top %1.2lf m).",
          name_.c_str(), riseHeight_, b0 * b0 * w0 * gp0, profile_.back().x);
    profileReady_ = true;
}

void OpenGLSmokeSource::Profile(GLfloat h, GLfloat& b, GLfloat& w, GLfloat& dilution) const
{
    GLfloat s = std::max(h, 0.f) / profileStep_;
    size_t i = (size_t)s;
    if(i + 1 >= profile_.size())
    {
        b = profile_.back().x;
        w = 0.f;
        dilution = profile_.back().z;
        return;
    }
    s -= (GLfloat)i;
    glm::vec4 p = glm::mix(profile_[i], profile_[i+1], s);
    b = p.x;
    w = p.y;
    dilution = p.z;
}

void OpenGLSmokeSource::Simulate(GLfloat dt, Ocean* ocean)
{
    if(dt <= 0.f || ocean == nullptr)
        return;
    GLfloat rhoW = (GLfloat)ocean->GetLiquid().density;
    if(rhoW <= 0.f) rhoW = 1025.f;
    glm::vec3 vent = GetPosition();
    if(!profileReady_)
        ComputeProfile(vent.z, rhoW);

    dt = std::min(dt, SRC_MAX_FRAME_DT);
    unsigned int nSteps = (unsigned int)ceilf(dt / SRC_MAX_SUBSTEP);
    GLfloat h = dt / (GLfloat)nSteps;
    GLfloat alpha = (GLfloat)params_.entrainment;
    GLfloat sigma0 = (GLfloat)params_.extinction;

    std::vector<glm::vec2> currents(puffs_.size());
    for(size_t i=0; i<puffs_.size(); ++i)
        currents[i] = glm::vec2(ocean->GetFluidVelocity(puffs_[i].position));

    for(unsigned int step=0; step<nSteps; ++step)
    {
        time_ += h;

        //Release of puffs at the orifice
        while(time_ >= nextPuff_)
        {
            if(puffs_.size() < params_.maxPuffs)
            {
                Puff p;
                p.h = 0.f;
                p.disp = glm::vec2(0.f);
                p.vel = glm::vec2(0.f);
                GLfloat r = 0.8f * sqrtf(uniform_(generator_));
                GLfloat a = uniform_(generator_) * 2.f * M_PI;
                p.offset = glm::vec2(r * cosf(a), r * sinf(a));
                p.omega = (uniform_(generator_) < 0.5f ? -1.f : 1.f) * (0.15f + 0.25f * uniform_(generator_));
                p.wFactor = 1.f;
                p.size = 0.8f + 0.4f * uniform_(generator_);
                p.keep = 0.9f * uniform_(generator_);
                p.spin = uniform_(generator_) * 2.f * M_PI;
                p.spinRate = (uniform_(generator_) - 0.5f) * 0.6f;
                p.seed = uniform_(generator_) * 64.f;
                p.stopped = 0.f;
                p.position = vent;
                p.radius = (GLfloat)params_.radius;
                p.tau = 0.f;
                p.sigma = sigma0;
                p.concentration = 1.f;
                p.b = (GLfloat)params_.radius;
                p.fade = 0.f;
                puffs_.push_back(p);
                currents.push_back(glm::vec2(ocean->GetFluidVelocity(vent)));
            }
            else if(!limitWarned_)
            {
                cWarning("Smoke source '%s' reached the limit of %u puffs!", name_.c_str(), params_.maxPuffs);
                limitWarned_ = true;
            }
            nextPuff_ += 1.f / puffRate_ * (0.7f + 0.6f * uniform_(generator_));
        }

        for(size_t i=0; i<puffs_.size(); ++i)
        {
            Puff& p = puffs_[i];
            GLfloat b, w, dil;
            Profile(p.h, b, w, dil);
            bool rising = p.h < riseHeight_;
            if(!rising)
                p.stopped += h;

            //Velocity in the plume: faster in the core, with slow fluctuations
            GLfloat rho2 = glm::dot(p.offset, p.offset);
            p.wFactor += (1.25f - 0.5f * rho2 - p.wFactor) * std::min(h * w / std::max(b, 1e-3f), 1.f)
                         + 0.25f * sqrtf(h * w / std::max(b, 1e-3f)) * normal_(generator_);
            p.wFactor = glm::clamp(p.wFactor, 0.3f, 1.8f);
            if(rising)
                p.h = std::min(p.h + w * p.wFactor * h, riseHeight_);

            //The plume entrains the momentum of the ambient water (bent-over plume in a current)
            GLfloat rate = rising ? 2.f * alpha * w / std::max(b, 1e-3f) : 1.f;
            p.vel += (currents[i] - p.vel) * (1.f - expf(-rate * h));
            p.disp += p.vel * h;

            //Eddies: rotation and mixing over the cross-section (random walk reflected at the edge: uniform over the area)
            GLfloat turnover = rising ? w / std::max(b, 1e-3f) : 0.2f;
            GLfloat da = p.omega * turnover * h;
            p.offset = glm::vec2(cosf(da) * p.offset.x - sinf(da) * p.offset.y, sinf(da) * p.offset.x + cosf(da) * p.offset.y)
                       + 0.3f * sqrtf(turnover * h) * glm::vec2(normal_(generator_), normal_(generator_));
            GLfloat rho = glm::length(p.offset);
            if(rho > 1.f)
                p.offset *= std::max(2.f - rho, 0.f) / rho;
            p.spin += p.spinRate * std::min(turnover, 3.f) * h;

            //Spreading after the plume stopped rising (the same amount of vent fluid in a larger cross-section)
            GLfloat spread = 1.f + 0.05f * p.stopped;
            b *= spread;
            dil /= spread * spread;

            //Merging of puffs: the number of puffs overlapping along a line of sight grows with b/w,
            //only a part of them is kept, each carrying a larger part of the optical depth
            GLfloat overlap = 0.92f * puffRate_ * b / std::max(w, 0.02f);
            GLfloat keepRatio = std::min(SMOKE_MAX_OVERLAP / std::max(overlap, 1e-3f), 1.f);
            if(!rising && p.stopped > 0.f)
                keepRatio = std::max(keepRatio, p.keep + 1e-3f); //Puffs that stopped are faded out instead
            p.fade = glm::clamp((keepRatio - p.keep) / 0.1f, 0.f, 1.f) * expf(-p.stopped / SMOKE_FADE_TIME);
            p.sigma = sigma0 * dil;
            p.concentration = dil;
            p.b = b;
            //Optical depth of a puff averaged over its disc: the optical depth through the plume shared by the overlapping puffs
            p.tau = p.sigma * 2.f * b / std::min(std::max(overlap, 1.f), SMOKE_MAX_OVERLAP);
            p.radius = std::max(0.7f * b * p.size, (GLfloat)params_.radius);
            p.position = vent + glm::vec3(p.disp, -p.h) + glm::vec3(0.8f * b * p.offset, 0.f);
        }

        //Remove merged and faded puffs
        size_t n = 0;
        for(size_t i=0; i<puffs_.size(); ++i)
            if(puffs_[i].fade > 0.005f || puffs_[i].h < 1e-6f)
            {
                puffs_[n] = puffs_[i];
                currents[n] = currents[i];
                ++n;
            }
        puffs_.resize(n);
        currents.resize(n);
    }
}

void OpenGLSmokeSource::Draw(OpenGLView* view, OpenGLOcean* glOcn)
{
    if(puffs_.empty())
        return;

    //Sort back to front
    glm::vec3 eye = view->GetEyePosition();
    SortPuffs(eye);

    //Rendering data: (center, radius), (plume axis xy, plume radius, extinction), (optical depth, spin, seed, fade)
    drawData_.resize(puffs_.size() * 3);
    glm::vec3 vent = GetPosition();
    for(size_t i=0; i<order_.size(); ++i)
    {
        const Puff& p = puffs_[order_[i]];
        drawData_[3*i] = glm::vec4(p.position, p.radius);
        drawData_[3*i+1] = glm::vec4(glm::vec2(vent) + p.disp, p.b, p.sigma);
        drawData_[3*i+2] = glm::vec4(p.tau, p.spin, p.seed, p.fade);
    }
    Upload(drawData_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_OCEAN_SOURCE, dataSSBO_);
    OpenGLContent* content = static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetGlPipeline()->GetContent();

    //1. Lighting of puffs (one fragment per puff), rendered to textures
    GLint prevFBO;
    GLint prevViewport[4];
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prevFBO);
    glGetIntegerv(GL_VIEWPORT, prevViewport);
    OpenGLState::BindFramebuffer(lightFBO_);
    OpenGLState::Viewport(0, 0, SMOKE_LIGHT_TEX_WIDTH, lightTexHeight_);
    GLenum buffers[3] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1, GL_COLOR_ATTACHMENT2};
    glDrawBuffers(3, buffers);
    OpenGLState::DisableBlend();
    OpenGLState::DisableDepthTest();
    smokeLightShader->Use();
    smokeLightShader->SetUniform("eyePos", eye);
    smokeLightShader->SetUniform("cWater", glOcn->GetLightAttenuation());
    smokeLightShader->SetUniform("bWater", glOcn->GetLightScattering());
    smokeLightShader->SetUniform("albedo", params_.albedo);
    smokeLightShader->SetUniform("texSize", glm::ivec2(SMOKE_LIGHT_TEX_WIDTH, lightTexHeight_));
    content->BindBaseVertexArray();
    glDrawArrays(GL_POINTS, 0, (GLsizei)puffs_.size());
    OpenGLState::EnableDepthTest();
    OpenGLState::BindFramebuffer(prevFBO);
    OpenGLState::Viewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);

    //2. Puffs blended over the scene (premultiplied alpha)
    smokeShader->Use();
    SetupView(smokeShader.get(), view, glOcn);
    smokeShader->SetUniform("texWidth", (GLint)SMOKE_LIGHT_TEX_WIDTH);
    smokeShader->SetUniform("time", time_);
    OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, lightTex_[0]);
    OpenGLState::BindTexture(TEX_POSTPROCESS3, GL_TEXTURE_2D, lightTex_[1]);
    OpenGLState::BindTexture(TEX_POSTPROCESS4, GL_TEXTURE_2D, lightTex_[2]);
    OpenGLState::BindTexture(TEX_POSTPROCESS2, GL_TEXTURE_3D, noiseTexture);
    OpenGLState::EnableBlend();
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    content->BindBaseVertexArray();
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)(puffs_.size() * 6));
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    OpenGLState::DisableBlend();
    OpenGLState::BindVertexArray(0);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS4);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS3);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS2);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS1);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_OCEAN_SOURCE, 0);
    OpenGLState::UseProgram(0);
}

void OpenGLSmokeSource::SortPuffs(const glm::vec3& eye)
{
    order_.resize(puffs_.size());
    std::vector<GLfloat> dist(puffs_.size());
    for(size_t i=0; i<puffs_.size(); ++i)
    {
        order_[i] = i;
        glm::vec3 d = puffs_[i].position - eye;
        dist[i] = glm::dot(d, d);
    }
    std::sort(order_.begin(), order_.end(), [&dist](size_t a, size_t b) { return dist[a] > dist[b]; });
}

void OpenGLSmokeSource::DrawPlain(OpenGLView* view, GLSLShader* shader, GLfloat waterTemperature)
{
    //Puffs sorted back to front, with their temperature: mixture of vent fluid and ambient water
    SortPuffs(view->GetEyePosition());
    GLfloat Tvent = (GLfloat)params_.temperature;
    drawData_.resize(puffs_.size() * 3);
    for(size_t i=0; i<order_.size(); ++i)
    {
        const Puff& p = puffs_[order_[i]];
        drawData_[3*i] = glm::vec4(p.position, p.radius);
        drawData_[3*i+1] = glm::vec4(waterTemperature + (Tvent - waterTemperature) * p.concentration, 0.f, 0.f, 0.f);
        drawData_[3*i+2] = glm::vec4(p.tau, p.spin, p.seed, p.fade);
    }
    Upload(drawData_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_OCEAN_SOURCE, dataSSBO_);

    shader->SetUniform("MV", view->GetViewMatrix());
    shader->SetUniform("P", view->GetProjectionMatrix());
    shader->SetUniform("FC", view->GetLogDepthConstant());
    shader->SetUniform("time", time_);
    OpenGLState::BindTexture(TEX_POSTPROCESS2, GL_TEXTURE_3D, noiseTexture);
    OpenGLState::EnableBlend();
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetGlPipeline()->GetContent()->BindBaseVertexArray();
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)(puffs_.size() * 6));
    glDepthMask(GL_TRUE);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    OpenGLState::DisableBlend();
    OpenGLState::BindVertexArray(0);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS2);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_OCEAN_SOURCE, 0);
    OpenGLState::UseProgram(0);
}

void OpenGLSmokeSource::DrawTemperature(OpenGLView* view, GLfloat waterTemperature)
{
    if(puffs_.empty())
        return;
    smokeThermalShader->Use();
    DrawPlain(view, smokeThermalShader.get(), waterTemperature);
}

void OpenGLSmokeSource::DrawMask(OpenGLView* view, glm::uvec2 ids)
{
    if(puffs_.empty())
        return;
    smokeMaskShader->Use();
    smokeMaskShader->SetUniform("ids", ids);
    DrawPlain(view, smokeMaskShader.get(), 0.f);
}

unsigned short OpenGLSmokeSource::GetSemanticClass() const
{
    return params_.semanticClass;
}

size_t OpenGLSmokeSource::GetElementsCount() const
{
    return puffs_.size();
}

}
