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
//  Entity.cpp
//  Stonefish
//
//  Created by Patryk Cieslak on 11/28/12.
//  Copyright (c) 2012-2026 Patryk Cieslak. All rights reserved.
//

#include "entities/Entity.h"

#include "core/SimulationApp.h"
#include "core/GraphicalSimulationApp.h"
#include "core/SimulationManager.h"
#include "graphics/OpenGLPipeline.h"
#include "graphics/OpenGLContent.h"

namespace sf
{

Entity::Entity(std::string_view uniqueName)
{
    name_ = SimulationApp::GetApp()->GetSimulationManager()->GetNameManager()->AddName(uniqueName);
    renderable_ = true;
    semanticClass_ = 0;
    instanceKey_ = HashName(name_);
}

Entity::~Entity()
{
    if(SimulationApp::GetApp() != nullptr)
        SimulationApp::GetApp()->GetSimulationManager()->GetNameManager()->RemoveName(name_);
}

void Entity::SetRenderable(bool render)
{
    renderable_ = render;
}

bool Entity::IsRenderable() const
{
    return renderable_;
}

void Entity::SetSemanticClass(unsigned short classId)
{
    semanticClass_ = classId;
}

unsigned short Entity::GetSemanticClass() const
{
    return semanticClass_;
}

void Entity::SetInstanceKey(unsigned int key)
{
    instanceKey_ = key;
}

unsigned int Entity::GetInstanceKey() const
{
    return instanceKey_;
}

bool Entity::AddVisualPart(std::string_view meshFilename, Scalar scale, const Transform& T, std::string_view look)
{
    if(!SimulationApp::GetApp()->HasGraphics())
        return false;

    std::unique_ptr<Mesh> mesh = OpenGLContent::LoadMesh(meshFilename, (GLfloat)scale, false);
    if(mesh == nullptr || mesh->GetNumOfVertices() == 0)
    {
        cError("Visual part '%s' of '%s' could not be loaded!", std::string(meshFilename).c_str(), name_.c_str());
        return false;
    }
    OpenGLContent::TransformMesh(mesh.get(), T);

    OpenGLContent* content = static_cast<GraphicalSimulationApp*>(SimulationApp::GetApp())->GetGlPipeline()->GetContent();
    int objectId = (int)content->BuildObject(mesh.get());
    int lookId = content->GetLookId(look);
    if(lookId < 0)
        cWarning("Look '%s' of a visual part of '%s' not found!", std::string(look).c_str(), name_.c_str());
    visualParts_.push_back(std::make_pair(objectId, lookId));
    return true;
}

size_t Entity::GetVisualPartsCount() const
{
    return visualParts_.size();
}

void Entity::AppendVisualParts(const Renderable& main, std::vector<Renderable>& items) const
{
    for(const auto& [objectId, lookId] : visualParts_)
    {
        Renderable item = main;
        item.objectId = objectId;
        item.lookId = lookId;
        items.push_back(item);
    }
}

unsigned int Entity::HashName(std::string_view name)
{
    unsigned int h = 2166136261u;
    for(char c : name)
    {
        h ^= (unsigned char)c;
        h *= 16777619u;
    }
    return h;
}

const std::string& Entity::GetName() const
{
    return name_;
}
        
}
