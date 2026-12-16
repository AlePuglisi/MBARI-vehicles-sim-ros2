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
//  OpenGLOceanParticles.h
//  Stonefish
//
//  Created by Patryk Cieslak on 04/08/19.
//  Copyright (c) 2019-2026 Patryk Cieslak. All rights reserved.
//

#include "graphics/OpenGLOceanParticles.h"

#include "core/GraphicalSimulationApp.h"
#include "core/SimulationManager.h"
#include "graphics/OpenGLState.h"
#include "graphics/GLSLShader.h"
#include "graphics/OpenGLPipeline.h"
#include "graphics/OpenGLView.h"
#include "graphics/OpenGLContent.h"
#include "graphics/OpenGLAtmosphere.h"
#include "graphics/OpenGLOcean.h"
#include "entities/forcefields/Ocean.h"

namespace sf
{

#define TURBULENCE_MODES        32          //Number of Fourier modes of the turbulent velocity field (must match oceanParticle.comp)
#define TURBULENCE_MIN_SCALE    0.08f       //Smallest eddies [m]
#define TURBULENCE_MAX_SCALE    8.f         //Largest eddies [m]
#define TURBULENCE_TIME_SCALE   0.5f        //Eddy turnover frequency of a mode = TURBULENCE_TIME_SCALE * k * u(k)
#define PARTICLE_MIN_DIAMETER   0.0015f     //Smallest simulated aggregates (smaller ones are hardly visible beyond a few decimetres) [m]
#define PARTICLE_MAX_DIAMETER   0.012f      //Largest aggregates [m]
#define PARTICLE_SIZE_SLOPE     2.f         //Slope of the number size distribution, n(d) ~ d^-slope (power law)

std::unique_ptr<GLSLShader> OpenGLOceanParticles::renderShader;
std::unique_ptr<GLSLShader> OpenGLOceanParticles::renderIdShader;
std::unique_ptr<GLSLShader> OpenGLOceanParticles::updateShader;

OpenGLOceanParticles::OpenGLOceanParticles(size_t numOfParticles, GLfloat visibleRange) : OpenGLParticles(numOfParticles), uniformd_(0, 1.f), normald_(0, 1.f)
{
    initialised_ = false;
    range_ = fabsf(visibleRange);
    lastEyePos_ = glm::vec3(0);
    time_ = 0.f;
    frame_ = 0;
}
    
OpenGLOceanParticles::~OpenGLOceanParticles()
{
}

void OpenGLOceanParticles::Create(glm::vec3 eyePos)
{
    lastEyePos_ = eyePos;
    //Create particles randomly (uniformly) distributed inside a sphere.
    //The sizes of the aggregates follow a power law (Junge distribution): small particles are much more numerous than large ones.
    const GLfloat e = 1.f - PARTICLE_SIZE_SLOPE;
    const GLfloat dMin = powf(PARTICLE_MIN_DIAMETER, e);
    const GLfloat dMax = powf(PARTICLE_MAX_DIAMETER, e);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, particlePosSSBO_);
    glm::vec4* positions = (glm::vec4*)glMapBufferRange(GL_SHADER_STORAGE_BUFFER, 0, sizeof(glm::vec4) * nParticles_, GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
    for(GLuint i=0; i<nParticles_; ++i) 
    {
        GLfloat r = cbrtf(uniformd_(generator_)) * range_; //cbrtf for uniform distribution in sphere volume
        GLfloat d = powf(dMin + uniformd_(generator_) * (dMax - dMin), 1.f/e); //Inverse of the cumulative distribution
        glm::vec3 dir(normald_(generator_), normald_(generator_), normald_(generator_));
        *(positions++) = glm::vec4(r * glm::normalize(dir) + eyePos, 0.5f * d);
    }
    glUnmapBuffer(GL_SHADER_STORAGE_BUFFER);

    //Velocities start at zero and quickly relax to the velocity of the water. The last component is a random seed
    //that gives each aggregate its shape and colour.
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, particleVelSSBO_);
    glm::vec4* velocities = (glm::vec4*)glMapBufferRange(GL_SHADER_STORAGE_BUFFER, 0, sizeof(glm::vec4) * nParticles_, GL_MAP_WRITE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT);
    for(GLuint i=0; i<nParticles_; ++i) 
        *(velocities++) = glm::vec4(0.f, 0.f, 0.f, uniformd_(generator_));
    glUnmapBuffer(GL_SHADER_STORAGE_BUFFER);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    initialised_ = true;
}
    
void OpenGLOceanParticles::Update(OpenGLView* view, GLfloat dt, GLfloat turbulence)
{
    glm::vec3 eyePos = view->GetEyePosition();
    lastEyePos_ = eyePos;

    //Check if ever updated
    if(!initialised_)
    {
        Create(eyePos);
        return;
    }
    time_ += dt;
    ++frame_;

    //Move particles
    updateShader->Use();
    updateShader->SetUniform("dt", dt);
    updateShader->SetUniform("time", time_);
    updateShader->SetUniform("numParticles", nParticles_);
    updateShader->SetUniform("frame", frame_);
    updateShader->SetUniform("eyePos", eyePos);
    updateShader->SetUniform("R", range_);
    updateShader->SetUniform("turbulence", turbulence);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_PARTICLE_POS, particlePosSSBO_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_PARTICLE_VEL, particleVelSSBO_);
    glDispatchCompute((GLuint)ceil(nParticles_/256.0), 1, 1);
    OpenGLState::UseProgram(0);
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
}

void OpenGLOceanParticles::SetupView(GLSLShader* shader, OpenGLView* view)
{
    glm::mat4 MV = view->GetViewMatrix();
    glm::mat4 P = view->GetProjectionMatrix();
    shader->SetUniform("MV", MV);
    shader->SetUniform("iMV", glm::inverse(MV));
    shader->SetUniform("P", P);
    shader->SetUniform("FC", view->GetLogDepthConstant());
    shader->SetUniform("eyePos", view->GetEyePosition());
    shader->SetUniform("visibleRange", range_);
    shader->SetUniform("pixelScale", P[1][1] * (GLfloat)view->GetViewport()[3] * 0.5f);
    shader->SetUniform("time", time_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_PARTICLE_POS, particlePosSSBO_);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_PARTICLE_VEL, particleVelSSBO_);
}
    
void OpenGLOceanParticles::Draw(OpenGLView* view, OpenGLOcean* glOcn)
{
    renderShader->Use();
    SetupView(renderShader.get(), view);
    renderShader->SetUniform("cWater", glOcn->GetLightAttenuation());
    renderShader->SetUniform("bWater", glOcn->GetLightScattering());
    OpenGLState::EnableBlend();
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA); //Premultiplied alpha: particles partially hide the scene behind them
    OpenGLState::BindVertexArray(particleVAO_);
    glDrawElements(GL_TRIANGLES, nParticles_ * 6, GL_UNSIGNED_INT, 0);
    OpenGLState::BindVertexArray(0);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    OpenGLState::DisableBlend();
    OpenGLState::UseProgram(0);
}

void OpenGLOceanParticles::DrawId(OpenGLView* view, GLushort id)
{
    renderIdShader->Use();
    SetupView(renderIdShader.get(), view);
    renderIdShader->SetUniform("objectId", (GLuint)id);
    OpenGLState::BindVertexArray(particleVAO_);
    glDrawElements(GL_TRIANGLES, nParticles_ * 6, GL_UNSIGNED_INT, 0);
    OpenGLState::BindVertexArray(0);
    OpenGLState::UseProgram(0);
}
    
void OpenGLOceanParticles::Init()
{
    //Load shaders
	std::vector<GLuint> precompiled;
    precompiled.push_back(OpenGLAtmosphere::GetAtmosphereApi());
    
	std::vector<GLSLSource> sources;
    sources.push_back(GLSLSource(GL_COMPUTE_SHADER, "oceanParticle.comp"));
    updateShader = std::make_unique<GLSLShader>(sources);
    updateShader->AddUniform("dt", ParameterType::FLOAT);
    updateShader->AddUniform("time", ParameterType::FLOAT);
    updateShader->AddUniform("numParticles", ParameterType::UINT);
    updateShader->AddUniform("frame", ParameterType::UINT);
    updateShader->AddUniform("eyePos", ParameterType::VEC3);
    updateShader->AddUniform("R", ParameterType::FLOAT);
    updateShader->AddUniform("turbulence", ParameterType::FLOAT);
    updateShader->BindUniformBlock("OceanCurrents", UBO_OCEAN_CURRENTS);
    updateShader->BindShaderStorageBlock("Positions", SSBO_PARTICLE_POS);
    updateShader->BindShaderStorageBlock("Velocities", SSBO_PARTICLE_VEL);

    //Turbulence (kinematic simulation): random Fourier modes with wave numbers spaced logarithmically
    //between the largest and the smallest eddies, and energies following the Kolmogorov spectrum E(k) ~ k^-5/3.
    //The amplitudes are perpendicular to the wave vectors, so the velocity field is divergence-free.
    //The modes are the same for all particle systems (fixed seed), so that all cameras see the same flow.
    //The amplitudes are normalised to a unit RMS velocity per component, scaled by the turbulence intensity in the shader.
    {
        std::mt19937 generator(1234567u);
        std::uniform_real_distribution<GLfloat> uniform(0.f, 1.f);
        const GLfloat kMin = 2.f * M_PI/TURBULENCE_MAX_SCALE;
        const GLfloat kMax = 2.f * M_PI/TURBULENCE_MIN_SCALE;
        GLfloat k[TURBULENCE_MODES];
        GLfloat w[TURBULENCE_MODES];
        GLfloat wSum = 0.f;
        for(unsigned int n=0; n<TURBULENCE_MODES; ++n)
        {
            k[n] = kMin * powf(kMax/kMin, (GLfloat)n/(GLfloat)(TURBULENCE_MODES-1));
            w[n] = powf(k[n]/kMin, -2.f/3.f); //E(k) * dk, with dk ~ k
            wSum += w[n];
        }

        glm::vec4 modeK[TURBULENCE_MODES];
        glm::vec4 modeA[TURBULENCE_MODES];
        glm::vec4 modeB[TURBULENCE_MODES];
        for(unsigned int n=0; n<TURBULENCE_MODES; ++n)
        {
            GLfloat cosTheta = 2.f * uniform(generator) - 1.f;
            GLfloat sinTheta = sqrtf(1.f - cosTheta * cosTheta);
            GLfloat phi = 2.f * M_PI * uniform(generator);
            glm::vec3 kDir(sinTheta * cosf(phi), sinTheta * sinf(phi), cosTheta);
            glm::vec3 e1 = glm::normalize(glm::cross(kDir, fabsf(kDir.z) < 0.9f ? glm::vec3(0.f, 0.f, 1.f) : glm::vec3(1.f, 0.f, 0.f)));
            glm::vec3 e2 = glm::cross(kDir, e1);
            GLfloat alpha = 2.f * M_PI * uniform(generator);
            GLfloat beta = 2.f * M_PI * uniform(generator);
            GLfloat amp = sqrtf(3.f * w[n]/wSum); //<|u|^2> = sum(amp^2) = 3
            GLfloat uk = powf(k[n]/kMin, -1.f/3.f); //Velocity of the eddies of size 1/k (relative)
            modeK[n] = glm::vec4(k[n] * kDir, TURBULENCE_TIME_SCALE * k[n] * uk);
            modeA[n] = glm::vec4(amp * (cosf(alpha) * e1 + sinf(alpha) * e2), 2.f * M_PI * uniform(generator));
            modeB[n] = glm::vec4(amp * (cosf(beta) * e1 + sinf(beta) * e2), 0.f);
        }

        GLuint program = updateShader->GetProgramHandle();
        updateShader->Use();
        glUniform4fv(glGetUniformLocation(program, "modeK"), TURBULENCE_MODES, &modeK[0].x);
        glUniform4fv(glGetUniformLocation(program, "modeA"), TURBULENCE_MODES, &modeA[0].x);
        glUniform4fv(glGetUniformLocation(program, "modeB"), TURBULENCE_MODES, &modeB[0].x);
        OpenGLState::UseProgram(0);
    }

    sources.clear();
    sources.push_back(GLSLSource(GL_VERTEX_SHADER, "particle.vert"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanOptics.frag"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanParticle.frag"));
    
    renderShader = std::make_unique<GLSLShader>(sources, precompiled);
    renderShader->AddUniform("MV", ParameterType::MAT4);
    renderShader->AddUniform("iMV", ParameterType::MAT4);
    renderShader->AddUniform("P", ParameterType::MAT4);
    renderShader->AddUniform("FC", ParameterType::FLOAT);
    renderShader->AddUniform("pixelScale", ParameterType::FLOAT);
    renderShader->AddUniform("time", ParameterType::FLOAT);
    renderShader->AddUniform("eyePos", ParameterType::VEC3);
    renderShader->AddUniform("albedo", ParameterType::VEC3);
    renderShader->AddUniform("visibleRange", ParameterType::FLOAT);
    renderShader->AddUniform("cWater", ParameterType::VEC3);
    renderShader->AddUniform("bWater", ParameterType::VEC3);
    renderShader->AddUniform("transmittance_texture", ParameterType::INT);
    renderShader->AddUniform("scattering_texture", ParameterType::INT);
    renderShader->AddUniform("irradiance_texture", ParameterType::INT);
    renderShader->BindUniformBlock("SunSky", UBO_SUNSKY);
    renderShader->BindUniformBlock("Lights", UBO_LIGHTS);
    renderShader->BindShaderStorageBlock("Positions", SSBO_PARTICLE_POS);
    renderShader->BindShaderStorageBlock("Velocities", SSBO_PARTICLE_VEL);

    renderShader->Use();
    renderShader->SetUniform("albedo", glm::vec3(0.3f)); //Organic aggregates, greyish white
    renderShader->SetUniform("transmittance_texture", TEX_ATM_TRANSMITTANCE);
    renderShader->SetUniform("scattering_texture", TEX_ATM_SCATTERING);
    renderShader->SetUniform("irradiance_texture", TEX_ATM_IRRADIANCE);
    OpenGLState::UseProgram(0);

    sources.clear();
    sources.push_back(GLSLSource(GL_VERTEX_SHADER, "particle.vert"));
    sources.push_back(GLSLSource(GL_FRAGMENT_SHADER, "oceanParticleSegmentation.frag"));
    
    renderIdShader = std::make_unique<GLSLShader>(sources);
    renderIdShader->AddUniform("MV", ParameterType::MAT4);
    renderIdShader->AddUniform("iMV", ParameterType::MAT4);
    renderIdShader->AddUniform("P", ParameterType::MAT4);
    renderIdShader->AddUniform("FC", ParameterType::FLOAT);
    renderIdShader->AddUniform("pixelScale", ParameterType::FLOAT);
    renderIdShader->AddUniform("time", ParameterType::FLOAT);
    renderIdShader->AddUniform("objectId", ParameterType::UINT);
    renderIdShader->AddUniform("eyePos", ParameterType::VEC3);
    renderIdShader->AddUniform("visibleRange", ParameterType::FLOAT);
    renderIdShader->BindShaderStorageBlock("Positions", SSBO_PARTICLE_POS);
    renderIdShader->BindShaderStorageBlock("Velocities", SSBO_PARTICLE_VEL);
}

void OpenGLOceanParticles::Destroy()
{
    updateShader.reset();
    renderShader.reset();
    renderIdShader.reset();
}
    
}
