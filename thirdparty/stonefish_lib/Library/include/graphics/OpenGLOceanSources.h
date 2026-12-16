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
//  OpenGLOceanSources.h
//  Stonefish
//
//  Sources of fluid in the ocean: gas seeps (bubble streams) and hydrothermal vents (smoker plumes).
//

#pragma once

#include <random>
#include <string>
#include <vector>
#include "StonefishCommon.h"
#include "graphics/OpenGLDataStructs.h"

namespace sf
{
    class GLSLShader;
    class OpenGLView;
    class OpenGLOcean;
    class Ocean;

    //! A structure holding the parameters of a gas seep (a field of bubble streams).
    struct BubbleSourceParams
    {
        Scalar rate;            //!< Mean bubble release frequency of one stream [Hz]
        Scalar radius;          //!< Radius of the area in which the streams are distributed [m]
        unsigned int streams;   //!< Number of bubble streams (vents)
        Scalar bubbleRadius;    //!< Mean equivalent (volume) radius of the bubbles when released [m]
        Scalar radiusSpread;    //!< Relative standard deviation of the bubble radius (log-normal)
        Scalar variability;     //!< Relative variability of the release rate of the streams in time
        Scalar dissolution;     //!< Shrinking rate of the bubbles due to the dissolution of gas [m/s]
        Scalar turbulence;      //!< Standard deviation of the turbulent water velocity that makes the streams meander [m/s]
        unsigned int maxBubbles;//!< Maximum number of simulated bubbles
        unsigned int seed;      //!< Seed of the random generator (0 = derived from the name)

        //! A constructor setting the defaults: a shallow CO2 seep with a few streams of 4 mm bubbles.
        BubbleSourceParams();
    };

    //! An enum defining the types of hydrothermal vents.
    enum class SmokeType {BLACK, WHITE};

    //! A structure holding the parameters of a hydrothermal vent (a buoyant plume of precipitated minerals).
    struct SmokeSourceParams
    {
        SmokeType type;          //!< Black smoker (metal sulfides) or white smoker (barite, anhydrite, silica)
        Scalar radius;           //!< Radius of the orifice [m]
        Scalar velocity;         //!< Exit velocity of the fluid [m/s]
        Scalar temperature;      //!< Temperature of the vent fluid [degC]
        Scalar extinction;       //!< Optical extinction coefficient of the smoke at the orifice [1/m]
        Scalar stratification;   //!< Buoyancy frequency of the ambient water [1/s] (limits the rise height)
        Scalar entrainment;      //!< Top-hat entrainment coefficient of the plume
        Scalar puffRate;         //!< Number of smoke puffs released per second (0 = automatic)
        glm::vec3 albedo;        //!< Single-scattering albedo of the smoke particles (RGB)
        unsigned int maxPuffs;   //!< Maximum number of simulated puffs
        unsigned int seed;       //!< Seed of the random generator (0 = derived from the name)
        unsigned short semanticClass; //!< Semantic class of the plume (0 = not labelled by semantic cameras)

        //! A constructor setting the defaults of a type of smoker.
        /*!
         \param t the type of the smoker
         */
        SmokeSourceParams(SmokeType t = SmokeType::BLACK);
    };

    //! An abstract class implementing a source of fluid in the ocean, rendered as a part of the underwater scene.
    class OpenGLOceanSource
    {
    public:
        //! A constructor.
        /*!
         \param name the name of the source
         \param origin the transformation of the source in the world frame (z axis pointing down, into the floor)
         */
        OpenGLOceanSource(std::string_view name, const glm::mat4& origin);

        //! A destructor.
        virtual ~OpenGLOceanSource();

        //! A method advancing the simulation of the source.
        /*!
         \param dt time step [s]
         \param ocean a pointer to the ocean (currents and fluid properties)
         */
        virtual void Simulate(GLfloat dt, Ocean* ocean) = 0;

        //! A method drawing the source.
        /*!
         \param view a pointer to the active view
         \param glOcn a pointer to the OpenGL ocean
         */
        virtual void Draw(OpenGLView* view, OpenGLOcean* glOcn) = 0;

        //! A method drawing the temperature of the source (thermal cameras).
        /*!
         \param view a pointer to the active view
         \param waterTemperature the temperature of the ambient water [degC]
         */
        virtual void DrawTemperature(OpenGLView* view, GLfloat waterTemperature);

        //! A method drawing the coverage of the source (segmentation cameras).
        /*!
         Accumulates the opacity in the colour attachment 2 of the current framebuffer (blending)
         and writes the ids to its attachment 3 (two unsigned integers), where the source is visible.
         \param view a pointer to the active view
         \param ids the ids written where the source is visible (ground truth and prediction)
         */
        virtual void DrawMask(OpenGLView* view, glm::uvec2 ids);

        //! A method returning the number of simulated elements (bubbles or puffs).
        virtual size_t GetElementsCount() const = 0;

        //! A method returning the semantic class of the source (0 = not labelled).
        virtual unsigned short GetSemanticClass() const;

        //! A method returning a key identifying the source (draws of semantic confusions).
        unsigned int GetInstanceKey() const;

        //! A method returning the name of the source.
        std::string GetName() const;

        //! A method returning the position of the source in the world frame.
        glm::vec3 GetPosition() const;

        //! A method used to load the shaders.
        static void Init();

        //! A method used to delete the shaders.
        static void Destroy();

    protected:
        void Upload(const std::vector<glm::vec4>& data);
        void SetupView(GLSLShader* shader, OpenGLView* view, OpenGLOcean* glOcn);

        std::string name_;
        glm::mat4 origin_;
        GLfloat time_;
        std::mt19937 generator_;
        std::uniform_real_distribution<GLfloat> uniform_;
        std::normal_distribution<GLfloat> normal_;
        GLuint dataSSBO_;
        size_t dataCapacity_;

        static std::unique_ptr<GLSLShader> bubbleShader;
        static std::unique_ptr<GLSLShader> smokeShader;
        static std::unique_ptr<GLSLShader> smokeLightShader;
        static std::unique_ptr<GLSLShader> smokeMaskShader;
        static std::unique_ptr<GLSLShader> smokeThermalShader;
        static GLuint noiseTexture;
    };

    //! A class implementing a gas seep: streams of bubbles rising from the floor to the surface.
    /*!
     The bubbles rise at their terminal velocity (Jamialahmadi et al. 1994: Stokes/Hadamard regime for small bubbles,
     Mendelson's wave analogy for large ones), expand when the pressure decreases (Boyle's law), optionally shrink
     due to dissolution, wobble along zigzag or spiral paths when larger than ~1.5 mm (path instability), are oblate
     (Wellek et al. 1966) and drift with the currents and with a weak turbulent velocity field that makes the streams meander.
     They are rendered as ray-traced spheroids: Fresnel reflection of the underwater light field at the gas-water interface,
     with total internal reflection near the rim.
     */
    class OpenGLBubbleSource : public OpenGLOceanSource
    {
    public:
        //! A constructor.
        /*!
         \param name the name of the source
         \param origin the transformation of the source in the world frame (streams in its XY plane)
         \param params the parameters of the seep
         */
        OpenGLBubbleSource(std::string_view name, const glm::mat4& origin, const BubbleSourceParams& params);

        void Simulate(GLfloat dt, Ocean* ocean) override;
        void Draw(OpenGLView* view, OpenGLOcean* glOcn) override;
        size_t GetElementsCount() const override;

        //! A method returning the terminal rise velocity of a bubble in water.
        /*!
         \param r the equivalent radius of the bubble [m]
         \param rho the density of water [kg/m^3]
         \param mu the dynamic viscosity of water [Pa s]
         \return the rise velocity [m/s]
         */
        static GLfloat TerminalVelocity(GLfloat r, GLfloat rho, GLfloat mu);

    private:
        struct Stream
        {
            glm::vec3 position;
            GLfloat rate;
            GLfloat meanRadius;
            GLfloat nextRelease;
            GLfloat phase;
        };

        struct Bubble
        {
            glm::vec3 position;  //Position of the center of the path (without wobble)
            GLfloat gas;         //Amount of gas: p * r^3 [Pa m^3]
            GLfloat radius;      //Equivalent radius [m]
            GLfloat age;         //[s]
            glm::vec2 jitter;    //Small individual velocity fluctuation [m/s]
            GLfloat wobblePhase; //[rad]
            GLfloat wobbleDir;   //Plane of zigzag / handedness of spiral
            bool spiral;
            glm::vec3 offset;    //Wobble offset [m]
            glm::vec3 axis;      //Symmetry axis (minor axis) of the bubble
        };

        glm::vec3 TurbulentVelocity(const glm::vec3& p) const;

        BubbleSourceParams params_;
        std::vector<Stream> streams_;
        std::vector<Bubble> bubbles_;
        std::vector<glm::vec4> modes_; //Random Fourier modes of turbulence: (wave vector, frequency)
        std::vector<glm::vec4> modesDir_; //(direction, phase)
        bool limitWarned_;
    };

    //! A class implementing a hydrothermal vent: a turbulent buoyant plume of smoke (black or white smoker).
    /*!
     The plume follows the integral model of Morton, Taylor & Turner (1956), with a forced (jet-like) start:
     volume, momentum and buoyancy fluxes are integrated along the height, giving the radius, velocity and dilution
     of the plume, which rises until it reaches neutral buoyancy (in stratified water) or the surface.
     The smoke is rendered as sorted, billowing puffs moving with the plume, entraining the momentum of the currents
     (bent-over plume), with an optical depth following the dilution and an approximate self-shadowing.
     */
    class OpenGLSmokeSource : public OpenGLOceanSource
    {
    public:
        //! A constructor.
        /*!
         \param name the name of the source
         \param origin the transformation of the source in the world frame (orifice at its origin)
         \param params the parameters of the vent
         */
        OpenGLSmokeSource(std::string_view name, const glm::mat4& origin, const SmokeSourceParams& params);

        //! A destructor.
        ~OpenGLSmokeSource();

        void Simulate(GLfloat dt, Ocean* ocean) override;
        void Draw(OpenGLView* view, OpenGLOcean* glOcn) override;
        void DrawTemperature(OpenGLView* view, GLfloat waterTemperature) override;
        void DrawMask(OpenGLView* view, glm::uvec2 ids) override;
        size_t GetElementsCount() const override;
        unsigned short GetSemanticClass() const override;

        //! A method returning the maximum rise height of the plume [m].
        GLfloat GetRiseHeight() const;

        //! A method returning the density of pure water at high pressure (25 MPa) [kg/m^3].
        /*!
         \param T temperature [degC]
         */
        static GLfloat VentFluidDensity(GLfloat T);

    private:
        struct Puff
        {
            GLfloat h;          //Height above the orifice [m]
            glm::vec2 disp;     //Horizontal displacement of the plume axis [m]
            glm::vec2 vel;      //Horizontal velocity of the plume element [m/s]
            glm::vec2 offset;   //Position in the cross-section of the plume (unit disc)
            GLfloat omega;      //Rotation rate of the eddy [rad/s]
            GLfloat wFactor;    //Velocity relative to the mean
            GLfloat size;       //Relative size
            GLfloat keep;       //Random threshold deciding the survival when the puffs merge
            GLfloat spin;       //Rotation of the texture [rad]
            GLfloat spinRate;   //[rad/s]
            GLfloat seed;
            GLfloat stopped;    //Time since the plume stopped rising [s]
            glm::vec3 position; //Cached world position
            GLfloat radius;     //Cached radius
            GLfloat tau;        //Cached optical depth through the center
            GLfloat sigma;      //Cached extinction coefficient of the plume
            GLfloat b;          //Cached plume radius
            GLfloat fade;       //Cached visibility (0-1)
            GLfloat concentration; //Cached fraction of vent fluid in the plume
        };

        void ComputeProfile(GLfloat depth, GLfloat rhoWater);
        void Profile(GLfloat h, GLfloat& b, GLfloat& w, GLfloat& dilution) const;
        void SortPuffs(const glm::vec3& eye);
        void DrawPlain(OpenGLView* view, GLSLShader* shader, GLfloat waterTemperature);

        SmokeSourceParams params_;
        std::vector<Puff> puffs_;
        std::vector<glm::vec4> profile_; //(b, w, dilution, unused) at uniform steps of height
        GLfloat profileStep_;
        GLfloat riseHeight_;
        GLfloat puffRate_;
        GLfloat nextPuff_;
        bool profileReady_;
        bool limitWarned_;
        std::vector<size_t> order_;
        std::vector<glm::vec4> drawData_;
        GLuint lightTex_[3]; //Per puff: direct light, ambient light + in-scattering, direction of the dominant light
        GLuint lightFBO_;
        GLuint lightTexHeight_;
    };
}
