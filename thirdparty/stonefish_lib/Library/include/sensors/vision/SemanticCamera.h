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
//  SemanticCamera.h
//  Stonefish
//

#pragma once

#include <functional>
#include "sensors/vision/Camera.h"
#include "graphics/OpenGLDataStructs.h"

namespace sf
{
    class OpenGLSemanticCamera;

    //! An enum designating the outputs of the semantic camera (index of GetImageDataPointer / GetDisplayDataPointer).
    enum SemanticCameraOutput : unsigned int
    {
        SEMANTIC_GT = 0,         //!< Ground truth class ids (uint16, one per pixel)
        SEMANTIC_PREDICTION = 1, //!< Predicted class ids: argmax of the confidences (uint16, one per pixel)
        SEMANTIC_CONFIDENCE = 2  //!< Confidences of the classes (float, [row][column][channel], channels in the order of GetClasses())
    };

    //! A class representing a semantic segmentation camera.
    /*!
     The camera renders the semantic class of the objects (SetSemanticClass, <semantic class="..."/>) and simulates the output
     of a segmentation network: the confidences of the classes for every pixel, corrupted by an adjustable uncertainty, and their argmax.
     The image rows start at the top of the image.
     */
    class SemanticCamera : public Camera
    {
    public:
        //! A constructor.
        /*!
         \param uniqueName a name for the sensor
         \param resolutionX the horizontal resolution [pix]
         \param resolutionY the vertical resolution[pix]
         \param hFOVDeg the horizontal field of view [deg]
         \param frequency the sampling frequency of the sensor [Hz] (-1 if updated every simulation step)
         \param near the minimum drawing distance [m]
         \param far the maximum drawing distance [m]
         */
        SemanticCamera(std::string_view uniqueName, unsigned int resolutionX, unsigned int resolutionY, Scalar hFOVDeg, Scalar frequency = Scalar(-1),
            Scalar near = Scalar(STD_NEAR_PLANE_DISTANCE), Scalar far = Scalar(STD_FAR_PLANE_DISTANCE));

        //! A method performing internal sensor state update.
        /*!
         \param dt the step time of the simulation [s]
         */
        void InternalUpdate(Scalar dt) override;

        //! A method used to setup the OpenGL camera transformation.
        /*!
         \param eye the position of the camera eye [m]
         \param dir a unit vector parallel to the optical axis of the camera
         \param up a unit vector pointing up (from center of image to the top edge of the image)
         */
        void SetupCamera(const Vector3& eye, const Vector3& dir, const Vector3& up) override;

        //! A method used to inform about new data.
        /*!
         \param data a pointer to the data
         \param index the id of the output (0: ground truth colors, 1: ground truth ids, 2: predicted ids, 3: predicted colors, 4: confidences)
         */
        void NewDataReady(void* data, unsigned int index = 0) override;

        //! A method used to set a callback function called when new data is available.
        /*!
         \param callback a function to be called
         */
        void InstallNewDataHandler(std::function<void(SemanticCamera*)> callback);

        //! A method returning the pointer to the image data (valid only inside the callback).
        /*!
         \param index the output (SemanticCameraOutput)
         \return pointer to the data buffer
         */
        void* GetImageDataPointer(unsigned int index = 0) override;

        //! A method returning a pointer to the color mask (RGB, valid only inside the callback).
        /*!
         \param index the output (SEMANTIC_GT or SEMANTIC_PREDICTION)
         \return pointer to the data buffer
         */
        GLubyte* GetDisplayDataPointer(unsigned int index = 0);

        //! A method to set the classes of the confidence channels.
        /*!
         By default the channels are the background (0) and all classes present in the scene (taken at the first frame), in ascending order.
         Pixels of a class not listed contribute to no channel.
         \param classes the ids of the classes, in the order of the channels (at most 64)
         */
        void SetClasses(const std::vector<unsigned short>& classes);

        //! A method returning the classes of the confidence channels, in their order (empty until known).
        std::vector<unsigned short> GetClasses() const;

        //! A method to set the level of errors of the simulated segmentation.
        /*!
         \param uncertainty 0 (prediction equal to the ground truth) to 1 (very noisy)
         */
        void SetUncertainty(Scalar uncertainty);

        //! A method returning the level of errors of the simulated segmentation.
        Scalar GetUncertainty() const;

        //! A method to set the shape of the simulated errors.
        /*!
         \param scale the spatial scale of the noise [pix]
         \param boundary the width of the uncertain region around class boundaries, at full uncertainty [pix]
         \param rate the rate at which the errors change in time [Hz] (0 = fixed in the image)
         */
        void SetNoiseParameters(Scalar scale, Scalar boundary, Scalar rate);

        //! A method to enable the confusion of whole objects between classes (defined with SimulationManager::DefineSemanticConfusion).
        /*!
         \param enabled a flag indicating if objects can be predicted as another class (default: true)
         */
        void SetConfusion(bool enabled);

        //! A method informing if objects can be predicted as another class.
        bool GetConfusion() const;

        //! A method returning the type of the vision sensor.
        VisionSensorType GetVisionSensorType() const override;

        //! A method returning a pointer to the underlaying OpenGLView object.
        OpenGLView* GetOpenGlView() const override;

        //! A method returning the construction info for the sensor.
        static ConstructInfo GetConstructInfo();

        //! A method constructing the sensor based on info structure.
        /*!
         \param uniqueName a name for the sensor
         \param frequency the sampling frequency of the sensor [Hz]
         \param info a construction info structure
        */
        static std::unique_ptr<SemanticCamera> Construct(std::string_view uniqueName, Scalar frequency, ConstructInfo& info);

    private:
        void InitGraphics(bool& seesParticles) override;
        void UpdateNoise();

        OpenGLSemanticCamera* glCamera_;
        void* data_[5];
        glm::vec2 depthRange_;
        std::vector<unsigned short> classes_;
        GLfloat uncertainty_;
        GLfloat noiseScale_;
        GLfloat boundary_;
        GLfloat noiseRate_;
        bool confusion_;
        std::function<void(SemanticCamera*)> newDataCallback_;
    };
}
