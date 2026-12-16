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
//  OpenGLSemanticCamera.h
//  Stonefish
//

#pragma once

#include "graphics/OpenGLSegmentationCamera.h"

#define SEMANTIC_MAX_CLASSES 64 //Must match MAX_CLASSES in semanticConfidence.comp

namespace sf
{
    //! A class representing a semantic segmentation camera.
    /*!
     Renders the semantic class of the objects (instead of their instance) and simulates the output of a segmentation network:
     per-class confidences corrupted by spatially correlated noise and boundary uncertainty, and their argmax.
     */
    class OpenGLSemanticCamera : public OpenGLSegmentationCamera
    {
    public:
        //! A constructor.
        /*!
         \param eyePosition the position of the camera eye in world space [m]
         \param direction a unit vector parallel to the camera optical axis
         \param cameraUp a unit vector pointing to the top edge of the image
         \param originX the x coordinate of the view origin in the program window
         \param originY the y coordinate of the view origin in the program window
         \param width the width of the view
         \param height the height of the view
         \param horizontalFovDeg the horizontal field of view of the camera [deg]
         \param range the minimum and maximum rendering distance of the camera [m]
         \param continuousUpdate a flag indicating if the camera has to be always updated
         */
        OpenGLSemanticCamera(glm::vec3 eyePosition, glm::vec3 direction, glm::vec3 cameraUp,
                             GLint originX, GLint originY, GLint width, GLint height,
                             GLfloat horizontalFOVDeg, glm::vec2 range, bool continuousUpdate);

        //! A destructor.
        ~OpenGLSemanticCamera();

        //! A method that computes the semantic masks and the simulated network output.
        /*!
         \param objects a reference to a vector of renderable objects
         \param ocean a pointer to the ocean (smoke plumes), can be nullptr
         */
        void ComputeOutput(std::vector<Renderable>& objects, Ocean* ocean = nullptr);

        //! A method to render the low dynamic range (final) image to the screen.
        /*!
         \param destinationFBO the id of the framebuffer used as the destination for rendering
         \param updated a flag indicating if view content was updated
         */
        void DrawLDR(GLuint destinationFBO, bool updated) override;

        //! A method that updates camera world transform (and delivers the data computed in the previous frame).
        void UpdateTransform() override;

        //! A method to set a pointer to a camera sensor.
        /*!
         \param cam a pointer to a camera sensor
         \param index the id of the OpenGL camera
         */
        void SetCamera(Camera* cam, unsigned int index = 0);

        //! A method to set the classes of the confidence channels (otherwise taken from the scene at the first frame).
        /*!
         \param classes the ids of the classes, in the order of the channels
         */
        void SetClasses(const std::vector<unsigned short>& classes);

        //! A method returning the classes of the confidence channels (empty until known).
        const std::vector<unsigned short>& GetClasses() const;

        //! A method to set the parameters of the simulated network errors.
        /*!
         \param uncertainty the level of errors, 0 (prediction equal to the ground truth) to 1
         \param scale the spatial scale of the noise [pix]
         \param boundary the width of the uncertain region around class boundaries at full uncertainty [pix]
         \param rate the rate at which the noise changes in time [Hz]
         */
        void SetNoise(GLfloat uncertainty, GLfloat scale, GLfloat boundary, GLfloat rate);

        //! A method to enable the confusion of whole objects between classes (defined with SimulationManager::DefineSemanticConfusion).
        /*!
         \param enabled a flag indicating if the confusion is simulated
         */
        void SetConfusion(bool enabled);

        //! A method informing if the confusion of whole objects between classes is simulated.
        bool GetConfusion() const;

        //! A method returning the type of the view.
        ViewType GetType() const override;

        //! A static method to load shaders.
        static void Init();

        //! A static method to destroy shaders.
        static void Destroy();

    protected:
        bool PlumeIds(const OpenGLOceanSource* source, size_t index, glm::uvec2& ids) override;

    private:
        void UpdateClassData();
        unsigned short PredictedClass(unsigned short classId, unsigned int instanceKey, GLfloat time) const;

        std::vector<unsigned short> classes_;
        bool classesDefined_;
        bool classDataOutdated_;
        GLfloat uncertainty_;
        GLfloat noiseScale_;
        GLfloat boundary_;
        GLfloat noiseRate_;
        GLuint seed_;
        bool confusion_;
        GLuint gtTex_;
        GLuint predTex_;
        GLuint gtColorTex_;
        GLuint predColorTex_;
        GLuint channelTex_;
        GLuint classesTex_;
        GLuint paletteTex_;
        GLuint confSSBO_;
        GLuint confPBO_;
        GLuint predPBO_;
        GLuint predColorPBO_;
        GLsizeiptr confSize_;
        static GLuint instances;
        static std::unique_ptr<GLSLShader> semanticOutputShader;
        static std::unique_ptr<GLSLShader> semanticIdShader;
    };
}
