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
//  OpenGLSemanticCamera.cpp
//  Stonefish
//

#include "graphics/OpenGLSemanticCamera.h"

#include <set>
#include "core/GraphicalSimulationApp.h"
#include "core/SimulationManager.h"
#include "sensors/vision/Camera.h"
#include "graphics/OpenGLState.h"
#include "graphics/GLSLShader.h"
#include "graphics/OpenGLPipeline.h"
#include "graphics/OpenGLContent.h"
#include "graphics/OpenGLOcean.h"
#include "graphics/OpenGLOceanSources.h"
#include "entities/forcefields/Ocean.h"

namespace sf
{

GLuint OpenGLSemanticCamera::instances = 0;
std::unique_ptr<GLSLShader> OpenGLSemanticCamera::semanticOutputShader;
std::unique_ptr<GLSLShader> OpenGLSemanticCamera::semanticIdShader;

OpenGLSemanticCamera::OpenGLSemanticCamera(glm::vec3 eyePosition, glm::vec3 direction, glm::vec3 cameraUp,
                                           GLint originX, GLint originY, GLint width, GLint height,
                                           GLfloat horizontalFOVDeg, glm::vec2 range, bool continuousUpdate)
 : OpenGLSegmentationCamera(eyePosition, direction, cameraUp, originX, originY, width, height, horizontalFOVDeg, range, continuousUpdate)
{
    classesDefined_ = false;
    classDataOutdated_ = true;
    uncertainty_ = 0.f;
    noiseScale_ = 32.f;
    boundary_ = 16.f;
    noiseRate_ = 1.f;
    seed_ = 0x2545F491u + 0x9E3779B9u * instances++; //Different noise for every camera, the same in every run
    confusion_ = true;
    channelTex_ = 0;
    classesTex_ = 0;
    paletteTex_ = 0;
    confSSBO_ = 0;
    confPBO_ = 0;
    predPBO_ = 0;
    predColorPBO_ = 0;
    confSize_ = 0;

    glm::uvec3 size(viewportWidth_, viewportHeight_, 0);
    gtTex_ = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, size, GL_R16UI, GL_RED_INTEGER, GL_UNSIGNED_SHORT, NULL, FilteringMode::NEAREST, false);
    predTex_ = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, size, GL_R16UI, GL_RED_INTEGER, GL_UNSIGNED_SHORT, NULL, FilteringMode::NEAREST, false);
    gtColorTex_ = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, size, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, NULL, FilteringMode::NEAREST, false);
    predColorTex_ = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, size, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, NULL, FilteringMode::NEAREST, false);
}

OpenGLSemanticCamera::~OpenGLSemanticCamera()
{
    glDeleteTextures(1, &gtTex_);
    glDeleteTextures(1, &predTex_);
    glDeleteTextures(1, &gtColorTex_);
    glDeleteTextures(1, &predColorTex_);
    if(channelTex_ != 0) glDeleteTextures(1, &channelTex_);
    if(classesTex_ != 0) glDeleteTextures(1, &classesTex_);
    if(paletteTex_ != 0) glDeleteTextures(1, &paletteTex_);
    if(confSSBO_ != 0) glDeleteBuffers(1, &confSSBO_);
    if(confPBO_ != 0) glDeleteBuffers(1, &confPBO_);
    if(predPBO_ != 0) glDeleteBuffers(1, &predPBO_);
    if(predColorPBO_ != 0) glDeleteBuffers(1, &predColorPBO_);
}

ViewType OpenGLSemanticCamera::GetType() const
{
    return ViewType::SEMANTIC_CAMERA;
}

void OpenGLSemanticCamera::SetCamera(Camera* cam, unsigned int index)
{
    OpenGLSegmentationCamera::SetCamera(cam, index); //Ground truth ids and colors

    glGenBuffers(1, &predPBO_);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, predPBO_);
    glBufferData(GL_PIXEL_PACK_BUFFER, viewportWidth_ * viewportHeight_ * sizeof(GLushort), 0, GL_STREAM_READ);

    glGenBuffers(1, &predColorPBO_);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, predColorPBO_);
    glBufferData(GL_PIXEL_PACK_BUFFER, viewportWidth_ * viewportHeight_ * 3 * sizeof(GLubyte), 0, GL_STREAM_READ);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
}

void OpenGLSemanticCamera::SetClasses(const std::vector<unsigned short>& classes)
{
    classes_ = classes;
    if(classes_.size() > SEMANTIC_MAX_CLASSES)
    {
        cWarning("Semantic camera: %d classes requested, only the first %d are used!", (int)classes_.size(), SEMANTIC_MAX_CLASSES);
        classes_.resize(SEMANTIC_MAX_CLASSES);
    }
    classesDefined_ = !classes_.empty();
    classDataOutdated_ = true;
}

const std::vector<unsigned short>& OpenGLSemanticCamera::GetClasses() const
{
    return classes_;
}

void OpenGLSemanticCamera::SetConfusion(bool enabled)
{
    confusion_ = enabled;
}

bool OpenGLSemanticCamera::GetConfusion() const
{
    return confusion_;
}

unsigned short OpenGLSemanticCamera::PredictedClass(unsigned short classId, unsigned int instanceKey, GLfloat time) const
{
    if(!confusion_)
        return classId;
    const auto& conf = SimulationApp::GetApp()->GetSimulationManager()->GetSemanticConfusion(classId);
    if(conf.empty())
        return classId;

    //The draw is redone at the noise rate (with a phase different for every object), fixed if the rate is zero
    auto hash = [](GLuint h) { h ^= h >> 16; h *= 0x7feb352du; h ^= h >> 15; h *= 0x846ca68bu; h ^= h >> 16; return h; };
    GLuint h = hash(instanceKey ^ seed_);
    GLfloat phase = (GLfloat)(h & 0xFFFFu) / 65536.f;
    GLuint slot = noiseRate_ > 0.f ? (GLuint)floorf(time * noiseRate_ + phase) : 0u;
    GLfloat u = (GLfloat)(hash(h + 0x9E3779B9u * (slot + 1u) + classId) >> 8) / 16777216.f; //[0,1)
    for(const auto& c : conf)
    {
        if(u < c.second)
            return c.first;
        u -= c.second;
    }
    return classId;
}

void OpenGLSemanticCamera::SetNoise(GLfloat uncertainty, GLfloat scale, GLfloat boundary, GLfloat rate)
{
    uncertainty_ = glm::clamp(uncertainty, 0.f, 1.f);
    noiseScale_ = glm::max(scale, 1.f);
    boundary_ = glm::max(boundary, 0.f);
    noiseRate_ = glm::max(rate, 0.f);
}

void OpenGLSemanticCamera::UpdateClassData()
{
    SimulationManager* sm = SimulationApp::GetApp()->GetSimulationManager();

    //Lookup tables indexed by the class id (256x256 = all 16-bit ids)
    std::vector<GLushort> channelLUT(65536, 0);
    for(size_t c=0; c<classes_.size(); ++c)
        channelLUT[classes_[c]] = (GLushort)(c + 1);

    std::vector<GLubyte> palette(65536 * 4);
    for(size_t id=0; id<65536; ++id)
    {
        glm::vec3 color = glm::clamp(sm->GetSemanticClassColor((unsigned short)id), 0.f, 1.f);
        palette[id*4]   = (GLubyte)roundf(color.r * 255.f);
        palette[id*4+1] = (GLubyte)roundf(color.g * 255.f);
        palette[id*4+2] = (GLubyte)roundf(color.b * 255.f);
        palette[id*4+3] = 255;
    }

    std::vector<GLushort> classList(SEMANTIC_MAX_CLASSES, 0);
    for(size_t c=0; c<classes_.size(); ++c)
        classList[c] = classes_[c];

    if(channelTex_ == 0)
    {
        channelTex_ = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, glm::uvec3(256, 256, 0), GL_R16UI, GL_RED_INTEGER, GL_UNSIGNED_SHORT,
                                                     channelLUT.data(), FilteringMode::NEAREST, false);
        paletteTex_ = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, glm::uvec3(256, 256, 0), GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE,
                                                     palette.data(), FilteringMode::NEAREST, false);
        classesTex_ = OpenGLContent::GenerateTexture(GL_TEXTURE_2D, glm::uvec3(SEMANTIC_MAX_CLASSES, 1, 0), GL_R16UI, GL_RED_INTEGER, GL_UNSIGNED_SHORT,
                                                     classList.data(), FilteringMode::NEAREST, false);
    }
    else
    {
        OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, channelTex_);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 256, 256, GL_RED_INTEGER, GL_UNSIGNED_SHORT, channelLUT.data());
        OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, paletteTex_);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 256, 256, GL_RGBA, GL_UNSIGNED_BYTE, palette.data());
        OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, classesTex_);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, SEMANTIC_MAX_CLASSES, 1, GL_RED_INTEGER, GL_UNSIGNED_SHORT, classList.data());
        OpenGLState::UnbindTexture(TEX_POSTPROCESS1);
    }

    //Confidences: [row][column][channel] floats
    GLsizeiptr size = (GLsizeiptr)viewportWidth_ * viewportHeight_ * glm::max((GLsizeiptr)classes_.size(), (GLsizeiptr)1) * sizeof(GLfloat);
    if(size != confSize_)
    {
        if(confSSBO_ == 0)
            glGenBuffers(1, &confSSBO_);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, confSSBO_);
        glBufferData(GL_SHADER_STORAGE_BUFFER, size, NULL, GL_DYNAMIC_COPY);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
        if(camera_ != nullptr)
        {
            if(confPBO_ == 0)
                glGenBuffers(1, &confPBO_);
            glBindBuffer(GL_PIXEL_PACK_BUFFER, confPBO_);
            glBufferData(GL_PIXEL_PACK_BUFFER, size, NULL, GL_STREAM_READ);
            glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        }
        confSize_ = size;
    }
    classDataOutdated_ = false;
}

void OpenGLSemanticCamera::UpdateTransform()
{
    eye_ = tempEye_;
    dir_ = tempDir_;
    up_ = tempUp_;
    SetupCamera();

    //Deliver the data computed in the previous frame: all buffers are mapped at once, the camera gets all outputs in one callback
    if(newData_ && camera_ != nullptr)
    {
        GLuint pbos[5] = {displayPBO_, outputPBO_, predPBO_, predColorPBO_, confPBO_};
        void* ptrs[5] = {nullptr};
        bool ok = true;
        for(unsigned int i=0; i<5; ++i)
        {
            glBindBuffer(GL_PIXEL_PACK_BUFFER, pbos[i]);
            ptrs[i] = glMapBuffer(GL_PIXEL_PACK_BUFFER, GL_READ_ONLY);
            ok &= ptrs[i] != nullptr;
        }
        if(ok)
            for(unsigned int i=0; i<5; ++i)
                camera_->NewDataReady(ptrs[i], i); //Index 4 (last) triggers the callback
        for(unsigned int i=0; i<5; ++i)
        {
            if(ptrs[i] == nullptr)
                continue;
            glBindBuffer(GL_PIXEL_PACK_BUFFER, pbos[i]);
            glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
        }
        glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        newData_ = false;
    }
}

bool OpenGLSemanticCamera::PlumeIds(const OpenGLOceanSource* source, size_t index, glm::uvec2& ids)
{
    unsigned short classId = source->GetSemanticClass();
    if(classId == 0)
        return false;
    GLfloat time = (GLfloat)SimulationApp::GetApp()->GetSimulationManager()->GetSimulationTime();
    ids = glm::uvec2(classId, PredictedClass(classId, source->GetInstanceKey(), time));
    return true;
}

void OpenGLSemanticCamera::ComputeOutput(std::vector<Renderable>& objects, Ocean* ocean)
{
    //Classes of the confidence channels: background, all classes present in the scene (objects and plumes)
    //and the classes they can be confused with, unless defined
    if(!classesDefined_)
    {
        SimulationManager* sm = SimulationApp::GetApp()->GetSimulationManager();
        std::vector<unsigned short> present;
        for(size_t i=0; i<objects.size(); ++i)
            if(objects[i].type == RenderableType::SOLID && objects[i].objectId >= 0)
                present.push_back(objects[i].classId);
        if(ocean != nullptr && ocean->GetOpenGlOcean() != nullptr)
            for(const auto& src : ocean->GetOpenGlOcean()->GetSources())
                if(src->GetSemanticClass() > 0)
                    present.push_back(src->GetSemanticClass());
        std::set<unsigned short> ids;
        ids.insert(0);
        for(unsigned short id : present)
        {
            ids.insert(id);
            if(confusion_)
                for(const auto& c : sm->GetSemanticConfusion(id))
                    ids.insert(c.first);
        }
        SetClasses(std::vector<unsigned short>(ids.begin(), ids.end()));
    }
    if(classDataOutdated_)
        UpdateClassData();

    OpenGLContent* content = static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetGlPipeline()->GetContent();
    content->SetCurrentView(this);
    content->SetDrawingMode(DrawingMode::RAW);

    //Class id output: ground truth (attachment 0) and class predicted for each object after confusion (attachment 1)
    //Particles are not drawn: they are not labelled, the objects behind them are.
    //Smoke plumes with a semantic class: accumulated opacity (attachment 2) and classes of the nearest plume (attachment 3)
    SimulationManager* sm = SimulationApp::GetApp()->GetSimulationManager();
    GLfloat time = (GLfloat)sm->GetSimulationTime();
    OpenGLState::BindFramebuffer(renderFBO_);
    OpenGLState::Viewport(0, 0, viewportWidth_, viewportHeight_);
    GLenum drawBuffers[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
    glDrawBuffers(2, drawBuffers);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glm::mat4 VP = GetProjectionMatrix() * GetViewMatrix();

    semanticIdShader->Use();
    semanticIdShader->SetUniform("FC", GetLogDepthConstant());
    for(size_t i=0; i<objects.size(); ++i)
    {
        if(objects[i].type != RenderableType::SOLID || objects[i].objectId < 0)
            continue;
        semanticIdShader->SetUniform("MVP", VP * objects[i].model);
        semanticIdShader->SetUniform("M", objects[i].model);
        semanticIdShader->SetUniform("classId", (GLuint)objects[i].classId);
        semanticIdShader->SetUniform("predictedId", (GLuint)PredictedClass(objects[i].classId, objects[i].instanceKey, time));
        content->DrawObject(objects[i].objectId, -1, objects[i].model);
    }
    DrawPlumes(ocean);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    OpenGLState::BindFramebuffer(0);

    //Simulated network output: confidences, argmax and color masks (images flipped: row 0 = top of the image)
    OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, renderSegTex_[0]);
    OpenGLState::BindTexture(TEX_POSTPROCESS5, GL_TEXTURE_2D, renderSegTex_[1]);
    OpenGLState::BindTexture(TEX_POSTPROCESS2, GL_TEXTURE_2D, channelTex_);
    OpenGLState::BindTexture(TEX_POSTPROCESS3, GL_TEXTURE_2D, classesTex_);
    OpenGLState::BindTexture(TEX_POSTPROCESS4, GL_TEXTURE_2D, paletteTex_);
    OpenGLState::BindTexture(TEX_MAT_ALBEDO, GL_TEXTURE_2D, renderPlumeTex_[0]);
    OpenGLState::BindTexture(TEX_MAT_NORMAL, GL_TEXTURE_2D, renderPlumeTex_[1]);
    semanticOutputShader->Use();
    semanticOutputShader->SetUniform("texGT", TEX_POSTPROCESS1);
    semanticOutputShader->SetUniform("texPlume", TEX_MAT_ALBEDO);
    semanticOutputShader->SetUniform("texPlumeId", TEX_MAT_NORMAL);
    semanticOutputShader->SetUniform("texPredBase", TEX_POSTPROCESS5);
    semanticOutputShader->SetUniform("texChannel", TEX_POSTPROCESS2);
    semanticOutputShader->SetUniform("texClasses", TEX_POSTPROCESS3);
    semanticOutputShader->SetUniform("texPalette", TEX_POSTPROCESS4);
    semanticOutputShader->SetUniform("nClasses", (GLuint)classes_.size());
    semanticOutputShader->SetUniform("uncertainty", uncertainty_);
    semanticOutputShader->SetUniform("noiseScale", noiseScale_);
    semanticOutputShader->SetUniform("boundary", boundary_);
    semanticOutputShader->SetUniform("noiseTime", time * noiseRate_);
    semanticOutputShader->SetUniform("seed", seed_);
    glBindImageTexture(0, predTex_, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_R16UI);
    glBindImageTexture(1, gtColorTex_, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA8);
    glBindImageTexture(2, predColorTex_, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_RGBA8);
    glBindImageTexture(3, gtTex_, 0, GL_FALSE, 0, GL_WRITE_ONLY, GL_R16UI);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_SEMANTIC_CONF, confSSBO_);
    glDispatchCompute((viewportWidth_ + 15)/16, (viewportHeight_ + 15)/16, 1);
    glMemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT | GL_TEXTURE_UPDATE_BARRIER_BIT | GL_PIXEL_BUFFER_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);
    glBindBufferBase(GL_SHADER_STORAGE_BUFFER, SSBO_SEMANTIC_CONF, 0);
    OpenGLState::UseProgram(0);
    OpenGLState::UnbindTexture(TEX_MAT_NORMAL);
    OpenGLState::UnbindTexture(TEX_MAT_ALBEDO);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS5);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS4);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS3);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS2);
    OpenGLState::UnbindTexture(TEX_POSTPROCESS1);
}

void OpenGLSemanticCamera::DrawLDR(GLuint destinationFBO, bool updated)
{
    //Display the predicted mask (equal to the ground truth without uncertainty)
    bool display = true;
    unsigned int dispX, dispY;
    GLfloat dispScale;
    if(camera_ != nullptr)
        display = camera_->GetDisplayOnScreen(dispX, dispY, dispScale);

    if(display)
    {
        OpenGLContent* content = static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetGlPipeline()->GetContent();
        int windowHeight = static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetWindowHeight();
        int windowWidth = static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetWindowWidth();
        OpenGLState::BindFramebuffer(destinationFBO);
        OpenGLState::Viewport(0, 0, windowWidth, windowHeight);
        OpenGLState::DisableCullFace();
        content->DrawTexturedQuad(dispX, dispY+viewportHeight_*dispScale, viewportWidth_*dispScale, -viewportHeight_*dispScale, predColorTex_);
        OpenGLState::EnableCullFace();
        OpenGLState::BindFramebuffer(0);
    }

    //Copy outputs to the camera buffers (read in the next frame)
    if(camera_ != nullptr && updated && confPBO_ != 0)
    {
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, gtTex_);
        glBindBuffer(GL_PIXEL_PACK_BUFFER, outputPBO_);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RED_INTEGER, GL_UNSIGNED_SHORT, NULL);
        OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, gtColorTex_);
        glBindBuffer(GL_PIXEL_PACK_BUFFER, displayPBO_);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGB, GL_UNSIGNED_BYTE, NULL);
        OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, predTex_);
        glBindBuffer(GL_PIXEL_PACK_BUFFER, predPBO_);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RED_INTEGER, GL_UNSIGNED_SHORT, NULL);
        OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, predColorTex_);
        glBindBuffer(GL_PIXEL_PACK_BUFFER, predColorPBO_);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGB, GL_UNSIGNED_BYTE, NULL);
        glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        OpenGLState::UnbindTexture(TEX_POSTPROCESS1);
        glPixelStorei(GL_PACK_ALIGNMENT, 4);

        glBindBuffer(GL_COPY_READ_BUFFER, confSSBO_);
        glBindBuffer(GL_COPY_WRITE_BUFFER, confPBO_);
        glCopyBufferSubData(GL_COPY_READ_BUFFER, GL_COPY_WRITE_BUFFER, 0, 0, confSize_);
        glBindBuffer(GL_COPY_READ_BUFFER, 0);
        glBindBuffer(GL_COPY_WRITE_BUFFER, 0);
        newData_ = true;
    }
}

///////////////////////// Static /////////////////////////////
void OpenGLSemanticCamera::Init()
{
    std::vector<GLSLSource> sources;
    sources.push_back(GLSLSource(GL_COMPUTE_SHADER, "semanticConfidence.comp"));
    semanticOutputShader = std::make_unique<GLSLShader>(sources);
    semanticOutputShader->AddUniform("texGT", ParameterType::INT);
    semanticOutputShader->AddUniform("texPredBase", ParameterType::INT);
    semanticOutputShader->AddUniform("texChannel", ParameterType::INT);
    semanticOutputShader->AddUniform("texClasses", ParameterType::INT);
    semanticOutputShader->AddUniform("texPalette", ParameterType::INT);
    semanticOutputShader->AddUniform("texPlume", ParameterType::INT);
    semanticOutputShader->AddUniform("texPlumeId", ParameterType::INT);
    semanticOutputShader->AddUniform("nClasses", ParameterType::UINT);
    semanticOutputShader->AddUniform("uncertainty", ParameterType::FLOAT);
    semanticOutputShader->AddUniform("noiseScale", ParameterType::FLOAT);
    semanticOutputShader->AddUniform("boundary", ParameterType::FLOAT);
    semanticOutputShader->AddUniform("noiseTime", ParameterType::FLOAT);
    semanticOutputShader->AddUniform("seed", ParameterType::UINT);
    semanticOutputShader->BindShaderStorageBlock("Confidence", SSBO_SEMANTIC_CONF);

    semanticIdShader = std::make_unique<GLSLShader>("semantic.frag", "segmentation.vert");
    semanticIdShader->AddUniform("MVP", ParameterType::MAT4);
    semanticIdShader->AddUniform("M", ParameterType::MAT4);
    semanticIdShader->AddUniform("FC", ParameterType::FLOAT);
    semanticIdShader->AddUniform("classId", ParameterType::UINT);
    semanticIdShader->AddUniform("predictedId", ParameterType::UINT);
}

void OpenGLSemanticCamera::Destroy()
{
    semanticOutputShader.reset();
    semanticIdShader.reset();
}

}
