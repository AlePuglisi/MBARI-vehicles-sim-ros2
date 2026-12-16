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
//  SemanticCamera.cpp
//  Stonefish
//

#include "sensors/vision/SemanticCamera.h"

#include <sstream>
#include <algorithm>
#include "core/GraphicalSimulationApp.h"
#include "core/SimulationManager.h"
#include "core/DeviceFactory.h"
#include "graphics/OpenGLPipeline.h"
#include "graphics/OpenGLContent.h"
#include "graphics/OpenGLSemanticCamera.h"

namespace sf
{

SemanticCamera::SemanticCamera(std::string_view uniqueName, unsigned int resolutionX, unsigned int resolutionY, Scalar hFOVDeg, Scalar frequency,
    Scalar near, Scalar far) : Camera(uniqueName, resolutionX, resolutionY, hFOVDeg, frequency)
{
    depthRange_ = glm::vec2((GLfloat)near, (GLfloat)far);
    newDataCallback_ = nullptr;
    glCamera_ = nullptr;
    for(unsigned int i=0; i<5; ++i)
        data_[i] = nullptr;
    uncertainty_ = 0.f;
    noiseScale_ = glm::max((GLfloat)resolutionX/16.f, 4.f);
    boundary_ = glm::max((GLfloat)resolutionX/40.f, 2.f);
    noiseRate_ = 1.f;
    confusion_ = true;
}

void* SemanticCamera::GetImageDataPointer(unsigned int index)
{
    switch(index)
    {
        case SEMANTIC_GT:
            return data_[1];
        case SEMANTIC_PREDICTION:
            return data_[2];
        case SEMANTIC_CONFIDENCE:
            return data_[4];
        default:
            return nullptr;
    }
}

GLubyte* SemanticCamera::GetDisplayDataPointer(unsigned int index)
{
    return (GLubyte*)(index == SEMANTIC_PREDICTION ? data_[3] : data_[0]);
}

void SemanticCamera::SetClasses(const std::vector<unsigned short>& classes)
{
    classes_ = classes;
    if(glCamera_ != nullptr)
        glCamera_->SetClasses(classes_);
}

std::vector<unsigned short> SemanticCamera::GetClasses() const
{
    return glCamera_ != nullptr ? glCamera_->GetClasses() : classes_;
}

void SemanticCamera::SetUncertainty(Scalar uncertainty)
{
    uncertainty_ = glm::clamp((GLfloat)uncertainty, 0.f, 1.f);
    UpdateNoise();
}

Scalar SemanticCamera::GetUncertainty() const
{
    return Scalar(uncertainty_);
}

void SemanticCamera::SetNoiseParameters(Scalar scale, Scalar boundary, Scalar rate)
{
    noiseScale_ = glm::max((GLfloat)scale, 1.f);
    boundary_ = glm::max((GLfloat)boundary, 0.f);
    noiseRate_ = glm::max((GLfloat)rate, 0.f);
    UpdateNoise();
}

void SemanticCamera::SetConfusion(bool enabled)
{
    confusion_ = enabled;
    UpdateNoise();
}

bool SemanticCamera::GetConfusion() const
{
    return confusion_;
}

void SemanticCamera::UpdateNoise()
{
    if(glCamera_ != nullptr)
    {
        glCamera_->SetNoise(uncertainty_, noiseScale_, boundary_, noiseRate_);
        glCamera_->SetConfusion(confusion_);
    }
}

VisionSensorType SemanticCamera::GetVisionSensorType() const
{
    return VisionSensorType::SEMANTIC_CAMERA;
}

OpenGLView* SemanticCamera::GetOpenGlView() const
{
    return glCamera_;
}

void SemanticCamera::InitGraphics(bool& seesParticles)
{
    seesParticles = false; //Suspended particles are not labelled

    std::unique_ptr<OpenGLSemanticCamera> glCamera = std::make_unique<OpenGLSemanticCamera>(
        glm::vec3(0,0,0), glm::vec3(0,0,1.f), glm::vec3(0,-1.f,0), 0, 0, resX_, resY_, (GLfloat)fovH_, depthRange_, freq_ < Scalar(0)
    );

    glCamera_ = glCamera.get();
    glCamera_->SetCamera(this);
    if(!classes_.empty())
        glCamera_->SetClasses(classes_);
    UpdateNoise();
    UpdateTransform();
    glCamera_->UpdateTransform();
    InternalUpdate(0);

    static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetGlPipeline()->GetContent()->AddView(std::move(glCamera));
}

void SemanticCamera::SetupCamera(const Vector3& eye, const Vector3& dir, const Vector3& up)
{
    glm::vec3 eye_ = glm::vec3((GLfloat)eye.x(), (GLfloat)eye.y(), (GLfloat)eye.z());
    glm::vec3 dir_ = glm::vec3((GLfloat)dir.x(), (GLfloat)dir.y(), (GLfloat)dir.z());
    glm::vec3 up_ = glm::vec3((GLfloat)up.x(), (GLfloat)up.y(), (GLfloat)up.z());
    glCamera_->SetupCamera(eye_, dir_, up_);
}

void SemanticCamera::InstallNewDataHandler(std::function<void(SemanticCamera*)> callback)
{
    newDataCallback_ = callback;
}

void SemanticCamera::NewDataReady(void* data, unsigned int index)
{
    if(index >= 5)
        return;
    data_[index] = data;
    if(index == 4) //All outputs delivered
    {
        if(newDataCallback_ != nullptr)
            newDataCallback_(this);
        for(unsigned int i=0; i<5; ++i)
            data_[i] = nullptr;
    }
}

void SemanticCamera::InternalUpdate(Scalar dt)
{
    glCamera_->Update();
}

// Statics

ConstructInfo SemanticCamera::GetConstructInfo()
{
    ConstructInfo info;
    ConstructInfoNode node;

    // Specs
    node.optional = false;
    node.attributes.insert({"resolution_x", {ConstructInfoValueType::INT, false}});
    node.attributes.insert({"resolution_y", {ConstructInfoValueType::INT, false}});
    node.attributes.insert({"horizontal_fov", {ConstructInfoValueType::SCALAR, false}});
    info.nodes.insert({"specs", node});

    // Rendering
    node.attributes.clear();
    node.optional = true;
    node.attributes.insert({"near", {ConstructInfoValueType::SCALAR, true}});
    node.attributes.insert({"far", {ConstructInfoValueType::SCALAR, true}});
    info.nodes.insert({"rendering", node});

    // Simulated segmentation errors
    node.attributes.clear();
    node.optional = true;
    node.attributes.insert({"uncertainty", {ConstructInfoValueType::SCALAR, true}});
    node.attributes.insert({"scale", {ConstructInfoValueType::SCALAR, true}});
    node.attributes.insert({"boundary", {ConstructInfoValueType::SCALAR, true}});
    node.attributes.insert({"rate", {ConstructInfoValueType::SCALAR, true}});
    node.attributes.insert({"confusion", {ConstructInfoValueType::BOOL, true}});
    info.nodes.insert({"noise", node});

    // Classes of the confidence channels (ids or names, separated by spaces or commas)
    node.attributes.clear();
    node.optional = true;
    node.attributes.insert({"ids", {ConstructInfoValueType::STRING, true}});
    info.nodes.insert({"classes", node});

    return info;
}

std::unique_ptr<SemanticCamera> SemanticCamera::Construct(std::string_view uniqueName, Scalar frequency, ConstructInfo& info)
{
    // Specs
    int resolutionX = std::get<int>(info.nodes.at("specs").attributes.at("resolution_x").value);
    int resolutionY = std::get<int>(info.nodes.at("specs").attributes.at("resolution_y").value);
    Scalar hFov = std::get<Scalar>(info.nodes.at("specs").attributes.at("horizontal_fov").value);

    // Rendering (optional)
    Scalar near {STD_NEAR_PLANE_DISTANCE};
    Scalar far {STD_FAR_PLANE_DISTANCE};
    const ConstructInfoValue& nearValue = info.nodes.at("rendering").attributes.at("near");
    if(nearValue.valid)
        near = std::get<Scalar>(nearValue.value);
    const ConstructInfoValue& farValue = info.nodes.at("rendering").attributes.at("far");
    if(farValue.valid)
        far = std::get<Scalar>(farValue.value);

    std::unique_ptr<SemanticCamera> cam = std::make_unique<SemanticCamera>(uniqueName, resolutionX, resolutionY, hFov, frequency, near, far);

    // Noise (optional)
    const auto& noise = info.nodes.at("noise").attributes;
    if(noise.at("uncertainty").valid)
        cam->SetUncertainty(std::get<Scalar>(noise.at("uncertainty").value));
    Scalar scale = noise.at("scale").valid ? std::get<Scalar>(noise.at("scale").value) : Scalar(cam->noiseScale_);
    Scalar boundary = noise.at("boundary").valid ? std::get<Scalar>(noise.at("boundary").value) : Scalar(cam->boundary_);
    Scalar rate = noise.at("rate").valid ? std::get<Scalar>(noise.at("rate").value) : Scalar(cam->noiseRate_);
    cam->SetNoiseParameters(scale, boundary, rate);
    if(noise.at("confusion").valid)
        cam->SetConfusion(std::get<bool>(noise.at("confusion").value));

    // Classes (optional)
    const ConstructInfoValue& ids = info.nodes.at("classes").attributes.at("ids");
    if(ids.valid)
    {
        std::string list = std::get<std::string>(ids.value);
        std::replace(list.begin(), list.end(), ',', ' ');
        std::istringstream iss(list);
        std::string token;
        std::vector<unsigned short> classes;
        SimulationManager* sm = SimulationApp::GetApp()->GetSimulationManager();
        while(iss >> token)
        {
            char* end = nullptr;
            long id = strtol(token.c_str(), &end, 10);
            unsigned short classId;
            if(*end == '\0' && id >= 0 && id <= 65535)
                classId = (unsigned short)id;
            else if(!sm->FindSemanticClass(token, classId))
            {
                cWarning("Semantic camera '%s': class '%s' not defined - skipped!", std::string(uniqueName).c_str(), token.c_str());
                continue;
            }
            classes.push_back(classId);
        }
        cam->SetClasses(classes);
    }

    return cam;
}

REGISTER_SENSOR("semantic", SemanticCamera)

}
