.. _environment:

===========
Environment
===========

The description of a simulation world starts with the definition of the environment to be simulated. The *Stonefish* library is prepared to be used as a general robot simulator, which implements crucial elements for marine robotics. The standard simulation medium is air, which can be used for the ground and flying robots (preliminary support). If the user is interested in simulating marine robots, a virtual ocean has to be enabled. Next, the world can be filled with static rigid bodies, which may include terrain and structures fixed to the world frame. If some parts of the environment are considered dynamic, they have to be created as dynamic bodies or robots, described in the subsequent parts of the documentation.

The parameters of the environment are specified between ``<environment> ... </environment>``, inside the root node of the XML file, and they include position of the world frame origin (NED origin), the ocean definitions and the atmosphere definitions, explained in the following sections. If no ocean definitions are present the ocean simulation is disabled.

The basic structure of the XML tags used to define the environment is:

.. code-block:: xml

    <environment>
        <ned latitude="40.0" longitude="3.0"/> <!-- geographic coordinates of the NED origin -->
        <!-- ocean definitions -->
        <!-- atmosphere definitions -->
    </environment>

The same can be achieved in code by the following line:

.. code-block:: cpp

    GetNed()->Init(40.0, 20.0, 0.0);

Ocean
=====

The ocean simulation is one of crucial parts of the *Stonefish* library. Obviously, marine robots can not be simulated well without reallistic hydrodynamics, interactions with the ocean surface and underwater currents. Moreover, ocean optics-based visuals are an important feature when trying to reproduce images from submerged cameras.

Waves
-----

The library implements an ocean surface simulation utilising the fast Fourier transform (FFT), following the ideas of Tessendorf. Multiple FFT layers are computed using a GPU-based algoritm, to simulate the spectrum of the ocean waves and transform it into the 3D space and time domain. Later, the GPU generated data can be used to simulate the interaction between the ocean water and the dynamic bodies. This interaction is still under development and should be disable if not needed. Therefore, there is two ways the ocean can be simulated: with geometrical waves or as a flat surface. The flat surface option is also better in terms of performance.

Even the flat surface is rendered with the ripples of the simulated waves, which also produce the caustics. The motion of the surface can be chosen with the ``motion`` attribute of the waves:

-  ``propagating`` (default) a wind-driven sea: all waves travel downwind (along the X axis), so the pattern of the surface and the caustics drift
-  ``standing`` the waves travel in both directions along the wind axis: the surface and the caustics move in place, without drifting
-  ``static`` the surface keeps its shape: the crests and troughs of the ripples (or geometrical waves) stay where they are and only rise and fall slightly in place, so the caustics flicker gently without moving across the scene

The amplitude of the in-place oscillation of a static surface is set with the ``oscillation`` attribute (relative to the wave height, 0 to 1, default 0.25). With ``oscillation="0"`` the surface and the caustics are completely frozen, which gives reproducible images.
The options apply to both kinds of surface and can also be changed at runtime, in the code or with the standard GUI (*Static surface*).

Currents
--------

Water currents have a significant impact on the operation of underwater robots. Therefore, the *Stonefish* library implements some basic forms of water currents, treated as water velocity fields. Currently implemented types of water currents include:

-  ``Uniform`` the same velocity in the whole ocean
-  ``Jet`` a velocity distribution coming from an circular underwater outlet
-  ``Pipe`` a velocity distrubution resambling a virtual pipe submerged in the ocean

Ocean optics
------------

As mentioned before, underwater rendering plays an important role in realistic simulation of optical sensors. The *Stonefish* library implements optical effects encountered in ocean waters like light absorption, out-scattering, and in-scattering, also called the airlight.
The absorption and scattering coefficeints are computed for three wavelengths, corresponding to the red, green and blue channels of the rendering pipeline, based on the Jerlov measurements covering wide spectrum of the coastal water types. The water quality is defined with a single parameter ranging from 0.0 to 1.0, where the lower limit corresponds to the Jerlov type I water and the upper limit represents the Jerlov type 9C water.

Suspended particles
-------------------

An additional visual effect included in the ocean rendering is suspended particles, sometimes referred to as underwater snow. It is enabled by default but can easily be disabled from the scenario file or the standard GUI.

The particles are spread around each camera and carried by the water, like the aggregates of organic matter (marine snow) they represent:

-  their velocity relaxes to the velocity of the water (the sum of the currents, including the wakes of the thrusters, and of a turbulent velocity field), with the response time of a small sphere, so that only the largest aggregates lag behind in a thruster wake,
-  the turbulence is a kinematic simulation: a sum of random Fourier modes with eddies from 8 cm to 8 m and a Kolmogorov spectrum, each evolving at the turnover rate of its eddies, drifting with the mean current. This velocity field is divergence-free, like the flow of water, so the particles move around randomly but never gather in lines or clusters, and their density stays uniform. Its intensity is the root-mean-square velocity of one component, ``turbulence`` (default 0.01 m/s; 0 = particles carried only by the currents),
-  they sink slowly, at the rate measured for marine snow, 50 m/day × d[mm]^0.26 (Alldredge & Gotschalk, 1988),
-  their sizes follow a power law, from 1.5 mm to 12 mm (many small particles, a few large ones), and each aggregate has its own irregular, porous outline, elongation, orientation, slow tumbling and albedo. A particle smaller than a pixel is drawn over 1.5 pixels and made more transparent in proportion (the light it scatters is unchanged), so that distant particles do not flicker.

Each particle is lit by the sunlight and skylight reaching its depth and by all artificial lights, whatever their direction, which reproduces the backscatter in front of the lights of a vehicle. The particles are not modulated by caustics, which would make them flicker. They partially hide the scene behind them, so a particle in the shade looks darker than the water. Particles are not rendered above the water surface, and they fade out close to the camera (where a real camera sees only a faint, defocused disc) and at the boundary of the particle system.

Caustics
--------

The ocean waves focus the sunlight entering the water, producing bright, moving patterns on the submerged surfaces, called caustics. The *Stonefish* library computes them on the GPU from the simulated waves, instead of projecting a static texture. Therefore, the caustics follow the motion of the waves, the sea state and the position of the Sun. The sunlight refracted by the wave surface is traced down to several depths, which reproduces the formation of the caustics. Short waves focus the light a few metres below the surface, where the caustics are the sharpest, while longer waves produce wider patterns visible deeper.

When the caustics are enabled, the scattering of the sunlight by the water is also taken into account. Only the part of the sunlight that has not been scattered keeps its direction, so the shadows and the caustics fade out with depth and in turbid water, while the scattered part lights the scene as diffuse light. The average brightness of the scene does not change.

The shortest waves, not resolved by the computation, are filtered out, so that the caustics form continuous lines instead of blocks; their contribution would be averaged out by the angular size of the Sun anyway. With a frozen surface (static, no oscillation) the caustics are computed only once (and again when the Sun moves).

The caustics are disabled by default. They can be enabled from the scenario file, in the code or with the standard GUI. The ``intensity`` attribute scales the strength of the effect (``1.0`` corresponds to the physically based value). The caustics are computed once per frame, independently of the number of cameras, which costs about 1 ms on a low-power laptop GPU.

Definitions
-----------

The ocean definitions have to be placed inside the environment node of the scenario file, between ``<ocean> ... </ocean>``. An example covering all of the implemented features is presented below:

.. code-block:: xml

    <ocean>
        <water density="1031.0" jerlov="0.2" temperature="15.0"/>
        <waves height="0.0" motion="static" oscillation="0.25"/>
        <particles enabled="true" turbulence="0.01"/>
        <caustics enabled="true" intensity="1.0"/>
        <current type="uniform">
            <velocity xyz="1.0 0.0 0.0"/>
        </current>
        <current type="jet">
            <center xyz="0.0 0.0 3.0"/>
            <outlet radius="0.2"/>
            <velocity xyz="0.0 2.0 0.0"/>
        </current>
    </ocean>

The following lines of code can be used to achieve the same:

.. code-block:: cpp

    #include <Stonefish/entities/forcefields/Uniform.h>
    #include <Stonefish/entities/forcefields/Jet.h>

    GetMaterialManager()->CreateFluid("OceanWater", 1031.0, 0.002, 1.33);
    EnableOcean(0.0, GetMaterialManager()->GetFluid("OceanWater"));
    GetOcean()->SetWaterType(0.2);
    GetOcean()->SetConditions(15.0);
    GetOcean()->SetWaveMotion(sf::WaveMotion::STATIC);
    GetOcean()->SetStaticOscillation(0.25);
    GetOcean()->SetParticleTurbulence(0.01);
    GetOcean()->SetCaustics(true);
    GetOcean()->SetCausticsIntensity(1.0);
    GetOcean()->AddVelocityField(std::make_unique<sf::Uniform>(sf::Vector3(1.0, 0.0, 0.0)));
    GetOcean()->AddVelocityField(std::make_unique<sf::Jet>(sf::Vector3(0.0, 0.0, 3.0), sf::Vector3(0.0, 1.0, 0.0), 0.2, 2.0));

Gas seeps and hydrothermal vents
--------------------------------

The ocean can contain sources of fluid escaping from the seafloor: gas seeps, releasing streams of bubbles, and hydrothermal vents (black and white smokers), releasing buoyant plumes of mineral smoke. They are visual effects of the environment: they are simulated in simulation time (they stop when the simulation is paused), are advected by the water currents and are rendered by all color cameras under water, but they do not exert forces on the bodies, and they are not seen by the depth cameras nor by the sonars. The plumes of the smokers are also seen by the thermal cameras (warm water) and by the segmentation and semantic cameras (see below); the bubbles are not. The sources are defined as separate elements of the scenario (not inside ``<environment>``), so that they can be placed in included files together with other objects, e.g., a chimney. They require the ocean to be enabled.

**Gas seeps** (``<bubble_source>``). The gas escapes from a number of vents (``streams``) distributed randomly in a disc of radius ``radius`` in the XY plane of the source, each one releasing about ``rate`` bubbles per second (each vent has its own rate and bubble size, varying around the given means). The bubbles are simulated individually:

-  they rise at their terminal velocity, given by the correlation of Fan & Tsuchiya (1990) for contaminated water (natural seawater), which covers the viscous regime of small bubbles and the surface-tension regime of large ones (e.g., 0.13 m/s for 1 mm, 0.22 m/s for 5 mm in diameter),
-  they expand while rising, as the pressure decreases (isothermal, Boyle's law), and shrink due to the dissolution of the gas (``dissolution``, important for CO\ :sub:`2`, which dissolves quickly: about 2·10\ :sup:`-5` m/s; negligible for methane or air),
-  bubbles larger than about 1.5 mm in diameter follow zigzag or spiral paths (path instability, Strouhal number 0.07) and are oblate, with the aspect ratio of Wellek et al. (1966),
-  they are advected by the currents and by a weak, smooth turbulent velocity field (``turbulence``, standard deviation in m/s), which makes the streams meander like in calm water,
-  they disappear at the surface or when dissolved.

The release of each vent is periodic, with a random jitter and a slow modulation of the flow rate (``variability``). The bubbles are ray-traced as spheroids: the reflection at the water-gas interface follows the Fresnel equations, with total internal reflection beyond the critical angle, which produces the silvery rim of real bubbles, while their center is transparent. They reflect the underwater light field (the water, the sky through Snell's window, glints of the Sun and of the artificial lights). Bubbles smaller than a pixel are drawn with the same energy over a minimum size, so that distant streams fade out smoothly.

-  ``rate``: mean number of bubbles released per second by one vent [Hz], default 10
-  ``radius``: radius of the area of the vents [m], default 0.2
-  ``streams``: number of vents, default 5
-  ``bubble_radius``: mean equivalent (volume) radius of the released bubbles [m], 0.1-15 mm, default 0.002
-  ``radius_spread``: relative standard deviation of the bubble radius (log-normal), default 0.25
-  ``variability``: relative variability of the flow rate of the vents in time, default 0.3
-  ``dissolution``: shrinking rate of the bubbles due to dissolution [m/s], default 0
-  ``turbulence``: standard deviation of the turbulent water velocity [m/s], default 0.01
-  ``max_bubbles``: maximum number of bubbles of the source, default 20000
-  ``seed``: seed of the random generator, default 0 (derived from the name)

**Hydrothermal vents** (``<smoke_source>``). A smoker releases hot fluid from an orifice of radius ``radius`` at the velocity ``velocity``. The fluid is lighter than the cold seawater (its density follows the temperature, at the pressure of deep vents), so it forms a turbulent buoyant plume, computed with the integral model of Morton, Taylor & Turner (1956) from a forced (jet-like) start: the fluxes of volume, momentum and buoyancy are integrated along the height, with an entrainment coefficient (``entrainment``) and the stratification of the ambient water (buoyancy frequency ``stratification``). The plume widens and slows down while it entrains water, and it rises until it reaches neutral buoyancy or the surface, where it spreads and fades out. The height of the plume is reported in the log. The smoke is rendered as billowing puffs moving with the plume, mixing over its cross-section and rotating with the eddies. The horizontal motion of the plume relaxes to the current at the rate of entrainment, so the plume bends over in a current. The extinction of the smoke follows the dilution of the vent fluid, from ``extinction`` at the orifice, and the puffs are lit by the Sun, the sky and the artificial lights, with the light attenuated through the plume (self-shadowing) and the scattering of the water. To limit the cost, the number of puffs overlapping along a line of sight is limited by merging them where the plume is wide.

The plume is also rendered by the other cameras under water:

-  thermal cameras see it as warm water: the temperature of each puff is the mixture of vent fluid (fraction given by the dilution) and ambient water, ``T_water + (temperature - T_water) × dilution``, and the puffs are blended with the opacity of the smoke (like an absorbing and emitting medium), so the plume is hot at the orifice and fades to the water temperature where it is diluted,
-  segmentation cameras label the plume where the accumulated opacity of the smoke along the line of sight exceeds 0.5, with an id of its own: 65533 minus the index of the source in the order of definition (gas seeps included, although they are not labelled), below the id 65534 of the particles,
-  semantic cameras label it with the class given by a ``<semantic class="..."/>`` element of the source (unlabelled without it): the ground truth is the plume where the opacity exceeds 0.5, and the simulated network output weights the class of the plume by its opacity and the class of the object seen through it by the transmittance, so the confidence drops in the thin smoke at the edges. Plumes can be confused with other classes like objects (the whole plume of a source changes class).

The ``type`` selects the defaults of the two kinds of smokers:

-  ``black`` (default): metal sulfides precipitating from fluid at 350 °C, fast (1 m/s), very dark smoke (albedo 0.04, extinction 150 1/m),
-  ``white``: barite, anhydrite and silica precipitating from cooler fluid (200 °C), slow (0.3 m/s), bright smoke (albedo 0.85, extinction 40 1/m).

The parameters are:

-  ``type``: ``black`` or ``white``
-  ``radius``: radius of the orifice [m], default 0.05
-  ``velocity``: exit velocity of the fluid [m/s]
-  ``temperature``: temperature of the fluid [°C] (0-400)
-  ``extinction``: extinction coefficient of the smoke at the orifice [1/m]
-  ``albedo``: single-scattering albedo of the smoke particles (``r g b``, 0-1)
-  ``stratification``: buoyancy frequency of the ambient water [1/s], default 0.001 (typical of the deep ocean)
-  ``entrainment``: top-hat entrainment coefficient, default 0.1
-  ``puff_rate``: number of puffs released per second, default 0 (automatic, from the velocity and the radius)
-  ``max_puffs``: maximum number of puffs of the source, default 4000
-  ``seed``: seed of the random generator, default 0 (derived from the name)
-  ``<semantic class="..."/>`` (child element, optional): semantic class of the plume (id or name)

The plume always rises vertically from the origin of the source (its orientation is ignored), while the vents of a gas seep lie in the XY plane of the source, so that it can follow an inclined seafloor.

.. code-block:: xml

    <bubble_source name="Seep" rate="12.0" radius="0.5" streams="14" bubble_radius="0.0025" radius_spread="0.3" variability="0.4" dissolution="0.00002" turbulence="0.01">
        <world_transform xyz="0.0 0.0 8.0" rpy="0.0 0.0 0.0"/>
    </bubble_source>

    <smoke_source name="BlackSmoker" type="black" radius="0.06" velocity="1.0" temperature="350">
        <world_transform xyz="3.0 -1.5 5.9" rpy="0.0 0.0 0.0"/>
        <semantic class="hydrothermal_plume"/>
    </smoke_source>

    <smoke_source name="WhiteSmoker" type="white" radius="0.08" velocity="0.3" temperature="200" albedo="0.9 0.9 0.85">
        <world_transform xyz="-2.5 2.0 7.9" rpy="0.0 0.0 0.0"/>
    </smoke_source>

.. code-block:: cpp

    sf::BubbleSourceParams seep;
    seep.rate = 12.0;
    seep.radius = 0.5;
    seep.streams = 14;
    seep.bubbleRadius = 0.0025;
    seep.dissolution = 2e-5;
    GetOcean()->AddBubbleSource("Seep", sf::Transform(sf::IQ(), sf::Vector3(0.0, 0.0, 8.0)), seep);

    sf::SmokeSourceParams smoker(sf::SmokeType::BLACK);
    smoker.radius = 0.06;
    smoker.semanticClass = 15; //An id defined with DefineSemanticClass()
    GetOcean()->AddSmokeSource("BlackSmoker", sf::Transform(sf::IQ(), sf::Vector3(3.0, -1.5, 5.9)), smoker);

Atmosphere
==========

The atmosphere simulation is another component of the virtual environment. It enables realistic motion of aerodynamic bodies, taking into account winds. In the current state only air drag is simulated. An important feature of the atmosphere simulation is the photo-realistic rendering of sky and Sun.  

Winds
-----

Winds have a significant impact on the motion of flying robots. Therefore, the *Stonefish* library implements some basic forms of wind, treated as air velocity fields. Currently implemented types of wind include:

-  ``Uniform`` the same velocity in the whole atmosphere
-  ``Jet`` a velocity distribution coming from an circular outlet
-  ``Pipe`` a velocity distrubution resambling a virtual pipe submerged in the atmosphere

Sky and Sun
-----------

The sky and Sun rendering is based on precomputed atmospheric scattering algorithm. It takes into account multiple layers of Earth's atmosphere, including the ozone layer, to generate photo-realistic image of the sky. Sun's position on the sky can be changed dynamically during the simulation.  

Definitions
-----------

The atmosphere definitions have to be placed inside the environment node of the scenario file, between ``<atmosphere> ... </atmosphere>``. An example covering all of the implemented features is presented below:

.. code-block:: xml

    <atmosphere>
        <sun azimuth="20.0" elevation="50.0"/>
        <conditions temperature="20.0" pressure="101300.0" humidity="0.5">
        <wind type="uniform">
            <velocity xyz="1.0 0.0 0.0"/>
        </wind>
        <wind type="jet">
            <center xyz="0.0 0.0 3.0"/>
            <outlet radius="0.2"/>
            <velocity xyz="0.0 2.0 0.0"/>
        </wind>
    </atmosphere>

The following lines of code can be used to achieve the same:

.. code-block:: cpp

    #include <Stonefish/entities/forcefields/Uniform.h>
    #include <Stonefish/entities/forcefields/Jet.h>

    GetAtmosphere()->SetupSunPosition(20.0, 50.0);
    GetAtmosphere()->SetConditions(20.0, 101300.0, 0.5);
    GetAtmosphere()->AddVelocityField(std::make_unique<sf::Uniform>(sf::Vector3(1.0, 0.0, 0.0)));
    GetAtmosphere()->AddVelocityField(std::make_unique<sf::Jet>(sf::Vector3(0.0, 0.0, 3.0), sf::Vector3(0.0, 1.0, 0.0), 0.2, 2.0));

Static bodies
=============

The static bodies are all elements of the simulation scenario that remain fixed to the world origin, for the whole duration of the simulation. These kind of objects are used only for collision and sensor simulation. Due to their fixed position in the world, they do not require computation of dynamics and can deliver optimised collision detection algoritms. An important feature is that static bodies can have arbitrary collision geometry, not requiring convexity. Static bodies include a simple plane, basic solids, meshes and terrain. They are defined in the XML syntax using the ``<static> ... </static>`` tags, in a following way:

.. code-block:: xml

    <static name="{1}" type="{2}">
        <!-- specific definitions here -->
        <material name="{3}"/>
        <look name="{4}"/>
        <world_transform xyz="{5a}" rpy="{5b}"/>
    </static>

where

1) **Name**: unique string

2) **Type**: type of the static body

3) **Material name**: the name of the physical material

4) **Look name**: the name of the graphical material

5) **World transform**: position and orientation of the body with respect to the world frame.

Depending on the type of the static body the specific definitions change.

.. note:: 

    In the following examples it is assumed that physical materials called "Steel" and "Rock", as well as looks called "Yellow" and "Gray", were defined.

Plane
-----

A plane is the simplest static body, that is usually used as the ground plane or the sea bottom, if no complex terrain is needed.

In the XML syntax the plane does not have any additional parameters. It is only needed to define the type of the static body as "plane". An exemplary plane can be defined as follows:

.. code-block:: xml

    <static name="Floor" type="plane">
        <material name="Steel"/>
        <look name="Yellow"/>
        <world_transform xyz="0.0 0.0 1.0" rpy="0.0 0.0 0.0"/>
    </static>

The same can be achieved in code:

.. code-block:: cpp

    #include <Stonefish/entities/statics/Plane.h>

    AddStaticEntity(std::make_unique<sf::Plane>("Floor", 1000.f, "Steel", "Yellow"),
        sf::Transform(sf::Quaternion(0.0, 0.0, 0.0), sf::Vector3(0.0, 0.0, 1.0));

.. note::

    Plane definition has one special functionality. It is possible to scale the automatically generated texture coordinates, to tile the textures associated with the look. In the XML syntax the ``<look>`` tag has to be augmented to include attribute ``uv_scale="#.#"`` and in the C++ code the scale can be passed as the last argument in the object constructor.

Obstacles
---------

The obstacles are static solids, created using parameteric definitions: spheres, cylinders and boxes, or loaded from geometry files. 

In case of the **parameteric solids** the specific definitions are reduced to their dimensions. Both the physical and the graphical mesh have the same complexity. Depending on the shape a different set of dimensions has to be specified:

- **Sphere** ``type="sphere"`` - ball with a specified radius {1}:
 
.. code-block:: xml
  
    <dimensions radius="{1}"/>

- **Cylinder** ``type="cylinder"`` - cylinder along Z axis, with a specified radius {1} and height {2}:

.. code-block:: xml

    <dimensions radius="{1}" height="{2}"/>

- **Box** ``type="box"`` - box with specified width {1}, length {2} and height {3}: 

.. code-block:: xml
    
    <dimensions xyz="{1} {2} {3}"/>

.. note::

    Box definition has one special functionality. It is possible to choose from 3 automatically generated texture coordinate schemes: scheme 0 (default) assumes that the texture is in a cubemap format and applies it to the box faces accordingly, scheme 1 applies the whole texture to each face of the box, and scheme 2 tiles the whole texture along each of the box faces, based on face dimensions. In the XML syntax the ``<look>`` tag has to be augmented to include attribute ``uv_mode="#"`` and in the C++ code the mode can be passed as the last argument in the object constructor.
   
Definition of arbitrary **triangle meshes** ``type="model"``, loaded from geometry files, is more complex. Their geometry can be specified separately for the physics computations ``<physical> .. </physical>`` and the rendering ``<visual> ... </visual>``. If no visual geometry is specified, the physical geometry is used for rendering. Moreover, the physical mesh is used when simulating operation of the :ref:`link sensors <link-sensors>` while the visual mesh is used by the :ref:`vision sensors <vision-sensors>`. Finally, the collision response, which depends on the physical mesh, can be significantly improved, by enabling the convex hull approximation ``<mesh ... convex="true"/>``. Without this option, the collision mesh is treated as a concave triangle mesh, which severly impacts collision performance and in most cases can be avoided, by partitioning the concave body into multiple convex bodies. For more details on preparing mesh data check :ref:`preparing-geometry`.

An example of creating obstacles, including triangle meshes, is presented below:

.. code-block:: xml

    <static name="Ball" type="sphere">
        <dimensions radius="0.5"/>
        <material name="Steel"/>
        <look name="Yellow"/>
        <world_transform xyz="2.0 0.0 5.0" rpy="0.0 0.0 0.0"/>
    </static>
    
    <static name="Wall" type="box">
        <dimensions xyz="10.0 0.2 5.0"/>
        <material name="Steel"/>
        <look name="Gray"/>
        <world_transform xyz="0.0 5.0 2.0" rpy="0.0 0.0 0.0"/>
    </static>

    <static name="Canyon" type="model">
        <physical>
            <mesh filename="canyon_phy.obj" scale="1.0" convex="true"/>
            <origin xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/> 
        </physical>
        <visual>
            <mesh filename="canyon_vis.obj" scale="1.0"/>
            <origin xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/>
        </visual>
        <material name="Rock"/>
        <look name="Gray"/>
        <world_transform xyz="0.0 0.0 10.0" rpy="0.0 0.0 0.0"/>
    </static>

The ``<origin>`` tag is used to apply local transformation to the geometry, i.e., to change the position of the mesh origin and rotate the mesh, before placing it in the world. It is especially useful in case of geometry exported from 3D software in a wrong frame.

The same can be achieved using the following code:

.. code-block:: cpp

    #include <Stonefish/entities/statics/Obstacle.h>

    AddStaticEntity(std::make_unique<sf::Obstacle>("Ball", 0.5, "Steel", "Yellow"), 
        sf::Transform(sf::Quaternion(0.0, 0.0, 0.0), sf::Vector3(2.0, 0.0, 5.0)));
    AddStaticEntity(std::make_unique<sf::Obstacle>("Wall", sf::Vector3(10.0, 0.2, 5.0), "Steel", "Gray"), 
        sf::Transform(sf::Quaternion(0.0, 0.0, 0.0), sf::Vector3(0.0, 5.0, 2.0)));
    AddStaticEntity(std::make_unique<sf::Obstacle>("Canyon", sf::GetDataPath() + "canyon_vis.obj", 1.0, sf::I4(), 
        sf::GetDataPath() + "canyon_phy.obj", 1.0, sf::I4(), true, "Rock", "Gray"), 
        sf::Transform(sf::Quaternion(0.0, 0.0, 0.0), sf::Vector3(0.0, 0.0, 10.0)));

.. note::

    Function ``std::string sf::GetDataPath()`` returns a path to the directory storing simulation data, specified during the construction of the ``sf::SimulationApp`` object. Function ``sf::Transform sf::I4()`` creates an identity transformation matrix.

Terrain
-------

Currently the *Stonefish* library implements one type of easily defined terrain mesh which is a heightmap based terrain ``type="terrain"``. This kind of terrain mesh is generated from a planar grid displaced in the Z direction, based on the values of the heightmap pixels. Scale of the terrain is defined in meters per pixel and the height is defined by providing value correspondinng to a fully saturated pixel.
The heightmap has to be a single channel (grayscale) image, with an 8 bit or 16 bit precision. The latter allows for much higher height resolution.

The following example presents the definition of a heightmap based terrain:

.. code-block:: xml

    <static name="Bottom" type="terrain">
        <height_map filename="terrain.png"/>
        <dimensions scalex="0.1" scaley="0.2" height="10.0"/>
        <material name="Rock"/>
        <look name="Gray"/>
        <world_transform xyz="0.0 0.0 15.0" rpy="0.0 0.0 0.0"/>
    </static>

.. code-block:: cpp

    #include <Stonefish/entities/statics/Terrain.h>

    AddStaticEntity(std::make_unique<sf::Terrain>("Bottom", sf::GetDataPath() + "terrain.png", 0.1, 0.2, "Rock", "Gray"), 
        sf::Transform(sf::Quaternion(0.0, 0.0, 0.0), sf::Vector3(0.0, 0.0, 15.0)));

.. note::

    Terrain definition has one special functionality. It is possible to scale the automatically generated texture coordinates, to tile the textures associated with the look. In the XML syntax the ``<look>`` tag has to be augmented to include attribute ``uv_scale="#.#"`` and in the C++ code the scale can be passed as the last argument in the object constructor.
