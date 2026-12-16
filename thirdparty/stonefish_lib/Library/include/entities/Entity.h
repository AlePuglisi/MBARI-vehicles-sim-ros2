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
//  Entity.h
//  Stonefish
//
//  Created by Patryk Cieslak on 11/28/12.
//  Copyright (c) 2012-2026 Patryk Cieslak. All rights reserved.
//

#pragma once

#define BIT(x) (1<<(x))

#include "StonefishCommon.h"

namespace sf
{
    //! An enum specifying the type of entity.
    enum class EntityType {STATIC, SOLID, ANIMATED, FEATHERSTONE, CABLE, FORCEFIELD};
    
    //! An enum used for collision filtering.
    typedef enum
    {
        MASK_NONCOLLIDING = 0,
        MASK_GHOST = BIT(0),
        MASK_STATIC = BIT(1),
        MASK_DYNAMIC = BIT(2),
        MASK_ANIMATED_NONCOLLIDING = BIT(3),
        MASK_ANIMATED_COLLIDING = BIT(4)
    }
    CollisionMask;

    //! An enum defining what is the medium in which the entity moves (affects which forces are computed, needed because it is not possible to change mass during simulation).
    /*!
     DISABLED -> no computation of physics, zero mass and inertia
     SURFACE -> no aerodynamics or hydrodynamics
     FLOATING -> hydrodynamics with buoyancy
     SUBMERGED -> hydrodynamics with buoyancy and added mass
     AERODYNAMIC -> aerodynamics
    */
    enum class PhysicsMode {DISABLED, SURFACE, FLOATING, SUBMERGED, AERODYNAMIC};
    
    //! A structure defining the physics computation settings for the body.
    struct PhysicsSettings
    {
        PhysicsMode mode;
        bool collisions;
        bool buoyancy;

        PhysicsSettings() : mode(PhysicsMode::SUBMERGED), collisions(true), buoyancy(true)
        {
        }
    };

    //! An enum defining how the body is displayed.
    enum class DisplayMode {GRAPHICAL, PHYSICAL};
    
    struct Renderable;
    class SimulationManager;
    
    //! An abstract class representing a simulation entity.
    class Entity
    {
    public:
        //! A constructor.
        /*!
         \param uniqueName a name for the entity
         */
        Entity(std::string_view uniqueName);
        
        //! A destructor.
        virtual ~Entity();
        
        //! A method used to set if the entity should be renderable.
        /*!
         \param render a flag informing if the entity should be rendered
         */
        void SetRenderable(bool render);
        
        //! A method informing if the entity is renderable.
        bool IsRenderable() const;
        
        //! A method returning the name of the entity.
        const std::string& GetName() const;

        //! A method to set the semantic class of the entity, rendered by the semantic segmentation cameras.
        /*!
         Different entities can share a class (e.g. all rocks). For a compound body or a robot link the class applies to all its parts.
         \param classId the id of the class (0 = background/unlabelled)
         */
        void SetSemanticClass(unsigned short classId);

        //! A method returning the semantic class of the entity (0 = background/unlabelled).
        unsigned short GetSemanticClass() const;

        //! A method to set the key identifying the object in semantic cameras (e.g. to treat all links of a robot as one object).
        /*!
         \param key the key (by default a hash of the entity name)
         */
        void SetInstanceKey(unsigned int key);

        //! A method returning the key identifying the object in semantic cameras.
        unsigned int GetInstanceKey() const;

        //! A static method computing a key from a name (FNV-1a hash).
        static unsigned int HashName(std::string_view name);

        //! A method adding a visual part to the entity: a mesh with its own look, drawn together with the main visual.
        /*!
         Used to give parts of one body different looks (e.g. a transparent bell and opaque organs of an animal).
         The part shares the transform, the semantic class and the instance key of the main visual,
         while segmentation cameras label it with an id of its own, like the parts of a compound body.
         \param meshFilename a path to the mesh file
         \param scale a scale factor applied to the mesh
         \param T a transform applied to the mesh, giving its pose in the frame in which the main visual is drawn
         \param look the name of the look of the part
         \return true if the part was added (false without graphics or if the mesh could not be loaded)
         */
        bool AddVisualPart(std::string_view meshFilename, Scalar scale, const Transform& T, std::string_view look);

        //! A method returning the number of extra visual parts of the entity.
        size_t GetVisualPartsCount() const;

        //! A method appending the renderables of the extra visual parts, made from the renderable of the main visual.
        /*!
         \param main the renderable of the main visual
         \param items a list of renderables to append to
         */
        void AppendVisualParts(const Renderable& main, std::vector<Renderable>& items) const;
        
        //! A method returning the type of the entity.
        virtual EntityType GetType() const = 0;
        
        //! A method implementing rendering of the entity.
        virtual std::vector<Renderable> Render() = 0;
        
        //! A method used to add the entity to the simulation.
        /*!
         \param sm a pointer to a simulation manager
         */
        virtual void AddToSimulation(SimulationManager* sm) = 0;
        
        //! A method returning the extents of the entity axis alligned bounding box.
        /*!
         \param min a point located at the minimum coordinate corner
         \param max a point located at the maximum coordinate corner
         */
        virtual void GetAabb(Vector3& min, Vector3& max) = 0;
        
    private:
        bool renderable_;
        std::string name_;
        unsigned short semanticClass_;
        unsigned int instanceKey_;
        std::vector<std::pair<int, int>> visualParts_; //Extra visual parts (graphical object id, look id)
    };
}
