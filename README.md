# MBARI Vehicles Simulation with Stonefish + ROS2

**[UNOFFICIAL] MBARI's ROV Simulation Project** <br/>
To test control, perception and planning algorithms in underwater scenarios. <br/>

I started this project because of my interest in underwater robotics and fascination with the [MBARI](https://www.mbari.org/) Oceanographic Institute and its cutting edge robotics fleet. <br/>

<image width=215 src=assets/images/MOLA_sim.png> <image width=230 src=assets/images/Ricketts_sim.png> <image width=220 src=assets/images/LRAUV_sim.png> <br/>
<em>Figure 1: Screenshot from stonefish simulation of MOLA AUV (left), ROV Doc Ricketts (mddle), and LRAUV (right). Some of the vehicles from the MBARI's fleet of robots exploring the ocean column.</em>

## Implemented Simulations

- [Stonefish Simulation + ROS2](#stonefish-simulation-ros2) [Under development]
    - [MOLA AUV](#mola-auv)
    - [ROV Doc Ricketts](#rov-doc-ricketts)  
    - [LRAUV](#lrauv)
- [Gazebo Simulation + ROS2 - ROV Doc Ricketts](https://github.com/AlePuglisi/MBARI-vehicles-sim-ros2/tree/gazebo_sim) [Archived in `/gazebo_sim` branch]
    
 

## Stonefish Simulation ros2

**UNDER DEVELOPMENT** <br/>
Underwater World Simulation | ROV | ROS2 Jazzy | Stonefish | <br/>

**Stonefish** is a C++ library tailored for marine robotics simulations, with a lightweight rendering pipeline and realistic hydrodynamics.<br/>
It provides ready to use underwater sensors and a realistic light simulation for the underwater environment (absorption, scattering, marine snow). Read more about stonefish in the [official documentation](https://stonefish.readthedocs.io/en/latest/). <br/>
Moreover, wrapper for ROS1 and [ROS2](https://github.com/patrykcieslak/stonefish_ros2) are open source and easy to use!

> [!IMPORTANT]
> This project uses an extended version of stonefish, included here in [`stonefish_lib`](./thirdparty/stonefish_lib/), as well as an adapted ROS 2 API, here in [`stonefish_ros2`](./stonefish_ws/src/thirdparty/stonefish_ros2/). The installation process is the same as the original stonefish library and ROS 2 wrapper. 

<details closed>
<summary> How to build this workspace </summary>

[stonefish_ws](https://github.com/AlePuglisi/MBARI-vehicles-sim-ros2/tree/main/stonefish_ws/src) depends on both **stonefish_ros2** and the **stonefish** library itself. 

**Stonefish**: <br/>
Differently from other realistic simulator developed for underwater robotics (such as [HoloOcean](https://robots.et.byu.edu/holoocean/) and [OceanSim](https://umfieldrobotics.github.io/OceanSim/)) it doesn't rely on any external gaming engine and the requirements are not prohibitive. <br/>
Follow the instructions on the [official repo](https://github.com/patrykcieslak/stonefish?tab=readme-ov-file#installation) to install it. <br/>
For a step-by-step installation of stonefish with some additional comments take a look at this [readme](https://github.com/AlePuglisi/MBARI-vehicles-sim-ros2/blob/main/INSTALLATION_TROUBLESHOOTING.md). 

**stonefish_ros2**: <br/>
Once the Stonefish library has been installed, installing the ROS2 wrapper consist in the usual workspace build ! <br/>
(More about stonefish_ros2 in the [official repo](https://github.com/patrykcieslak/stonefish_ros2)) <br/>

In this repository, stonefish_ros2 is already in the workspace. By building the `stonefish_ws` you are building also the wrapper. 


> [!IMPORTANT]
> Make sure you have both the stonefish library and stonefish_ros2 with the same version.
> Both are active project and continue to evolve, possible compatibility issues may arise in case of different versions. 

For any issue don't hesitate to write me or open an Issue. <br/>
Since this project will be a learning and experimenting repo, I may include external ROS2 packages or other library that may broke the build process. 
I will take care of reporting those. <br/>
For a basic implementation without additional thirdparty packages and libraries (e.g. orbslam3), refer to the [`basic` branch](https://github.com/AlePuglisi/MBARI-vehicles-sim-ros2/tree/basic)

</details>

### Workspace structure: shared worlds, per-robot models

Underwater environments are shared by every vehicle, so they live in their own package, [`ocean_sim`](stonefish_ws/src/ocean_sim), while each `<robot>_sim` package only contains its robot:

```
stonefish_ws/src/
├── ocean_sim/                       # shared by all robots
│   ├── launch/ocean_sim.launch.py   # starts Stonefish with any world + any robot
│   ├── scenarios/
│   │   ├── simulation.scn           # entry point: world + robot, chosen at launch time
│   │   ├── common/                  # the single materials table + base looks
│   │   ├── worlds/                  # ocean, coral_reef, hydrothermal, midwater, midwater_calm, open_water, tank
│   │   └── objects/                 # reusable pieces: sand_floor, corals, test_tank, docking_station, jelly, ...
│   └── data/                        # meshes/textures of environment objects and creatures
└── MOLA_AUV/mola_auv_sim/           # same layout for LRAUV/lrauv_sim and RICKETTS/ricketts_sim
    ├── model/                       # robot meshes/textures (Stonefish + RViz)
    ├── scenarios/mola_auv.scn       # the robot only, no world
    └── launch/ urdf/ cfg/
```

Any robot can be launched in any world with the `world` launch argument, and its spawn pose set with `robot_position` / `robot_orientation`:

```
ros2 launch mola_auv_sim mola_auv_sim_teleop.launch.py world:=tank robot_position:="0.0 0.0 3.0"
ros2 launch ocean_sim ocean_sim.launch.py world:=coral_reef    # preview a world without robots
```

Assets are always referenced with package paths, e.g. `$(find ocean_sim)/data/corals/mesh/brain.obj` or `$(find mola_auv_sim)/model/mesh/base.obj`, so a scenario file works whichever package launches it.
To add a world, combine objects in a new `ocean_sim/scenarios/worlds/<name>.scn`; to add an object, put its assets in `ocean_sim/data/<name>/` and a `.scn` (with its own looks) in `ocean_sim/scenarios/objects/`.
Looks can be transparent with `alpha` (opacity, 1 = opaque by default), e.g. `<look name="MOLA_dome" rgb="0.92 0.95 1.0" roughness="0.05" alpha="0.08"/>`: the surface keeps its specular highlights and the scene behind it shows through (used by the MOLA camera dome and the dinner plate jellies, alpha 0.31). Since looks are assigned per body, compound part or robot link, a single component can be transparent; to give parts of one mesh different looks (e.g. a transparent bell with opaque tentacles), split the mesh and add one `<visual>` per part, each with its own `<look name="..."/>` (static, animated and dynamic bodies, compound parts and links). Transparent objects are still seen as opaque by depth, sonar, thermal, segmentation and semantic cameras, and those with alpha below 0.5 cast no shadows. Requires the `stonefish_lib` of this repository.
Stonefish reads a single `<materials>` table per simulation, so robot-tuned materials (buoyancy) are defined in [`ocean_sim/scenarios/common/materials.scn`](stonefish_ws/src/ocean_sim/scenarios/common/materials.scn), prefixed with the robot name (e.g. `mola_auv_Foam`).
The motion of the ocean surface (its ripples and the caustics they cast) is set per world with `<waves height="0.0" motion="..."/>`: `propagating` (wind-driven, drifts along +X), `standing` (moves in place, no drift) or `static` (the waves keep their place and only rise and fall slightly; `oscillation="0..1"` sets how much, default 0.25, and `0` freezes the surface for reproducible images). This option comes from the `stonefish_lib` version in this repository, which must be installed (`sudo make install`).
The suspended particles (marine snow) are carried by the currents (and the thruster wakes) and by a divergence-free turbulence that changes in time, so they drift and swirl without gathering in lines; they sink slowly, have many sizes (1.5–12 mm) and irregular shapes. The turbulence intensity is set per world with `<particles enabled="true" turbulence="0.01"/>` (RMS velocity in m/s, 0 = currents only). Note that most worlds use a 10 m/s uniform current (unrealistic, real currents rarely exceed 1–2 m/s), which sweeps the particles past the camera.

#### Semantic segmentation camera
Objects carry a semantic class (`<semantic class="coral"/>` in a `<static>`/`<dynamic>`/`<animated>` body, a link or a whole `<robot>`), and a `type="semantic"` camera renders class masks instead of the instance masks of the `segmentation` camera, together with a simulated segmentation network output. The classes (id, name and mask color) are defined once in [`ocean_sim/scenarios/common/semantic_classes.scn`](stonefish_ws/src/ocean_sim/scenarios/common/semantic_classes.scn), included by every world; the `ocean_sim` objects and the robots are already labelled (e.g. `coral`, `seafloor`, `fiducial_marker`, `auv`). MOLA carries one, aligned with the front camera at 1/4 resolution:

```xml
<sensor name="semantic_camera" rate="10.0" type="semantic">
    <specs resolution_x="612" resolution_y="512" horizontal_fov="90.0"/>
    <noise uncertainty="0.3"/>             <!-- 0 = prediction equal to ground truth ... 1 = very noisy; optional scale/boundary [px], rate [Hz] -->
    <!-- <classes ids="0 seafloor coral"/>    optional channel list; default: background + all classes in the scene -->
    <origin xyz="0.45 0 0.0" rpy="1.57 0 1.57"/>
    <link name="base_link"/>
    <ros_publisher topic="/mola_auv/front_semantic"/>
</sensor>
```
It publishes `<topic>/gt/image_raw` (ground truth class ids, `16UC1`) and `gt/image_color`, `<topic>/confidence` (per-class confidences after a softmax, `32FC<n>`, one channel per class), `<topic>/pred/image_raw` and `pred/image_color` (argmax of the noisy confidences), `<topic>/classes` (`stonefish_ros2/msg/SemanticClasses`: ids, names and colors in channel order, plus the confusion matrix, latched) and `camera_info`. The noise blurs class boundaries and adds smooth blobs of wrong classes, so errors look like those of a real network.

Networks also mislabel whole objects. The same file holds an ordered confusion table, written like the friction table of the materials: `<confusion class="sponge" as="coral" probability="0.3"/>` means that a sponge is predicted as a coral 30% of the time (coral as sponge is a separate entry). The class of each object is drawn again at the camera's noise `rate` (`<noise rate="0"/>` draws it once), and the whole mask changes class, not just some pixels. `as="background"` simulates missed objects, and `<noise confusion="false"/>` disables confusion for one camera. The ground truth is never affected.

#### Bubbles and hydrothermal plumes
Gas seeps and hydrothermal vents can be added to a world as `<bubble_source>` and `<smoke_source type="black|white">` elements (visual effects that exert no forces). Bubbles rise at their physical terminal velocity, expand as the pressure drops, dissolve (CO<sub>2</sub>), wobble and drift with the currents, and they are ray-traced with a Fresnel reflection that gives their silvery rim. Smoker plumes follow the Morton–Taylor–Turner buoyant-plume model (they widen, slow down, bend over in a current and stop at neutral buoyancy or at the surface). The world `hydrothermal` puts a Milos-like seep (14 streams of CO<sub>2</sub> bubbles from the sand), a black smoker chimney and a white smoker mound on a sand floor:
```bash
ros2 launch ocean_sim ocean_sim.launch.py world:=hydrothermal                       # world only
ros2 launch mola_auv_sim mola_auv_sim_teleop.launch.py world:=hydrothermal robot_position:="-2.5 -1.5 5.8"
```
The plumes are also seen by the other cameras: thermal cameras see them as warm water (hot at the orifice, fading to the water temperature as the vent fluid is diluted), segmentation cameras give each plume an id where the smoke is dense (opacity > 0.5), and semantic cameras label it `hydrothermal_plume` (the `<semantic>` element of the `<smoke_source>`), with confidences weighted by the opacity of the smoke. MOLA carries a forward thermal camera (`/mola_auv/front_thermal/image_raw` in °C, `32FC1`, and `image_color`). Real thermal infrared does not propagate in water, so the underwater thermal image is idealised: the water is transparent and at its own temperature (`<water temperature="..."/>`, 20 °C in `hydrothermal`), objects have the temperature of their looks (`<look ... temperature="35.0"/>`, default 20 °C) and the chimneys are warm.

The reusable objects [`gas_seep.scn`](stonefish_ws/src/ocean_sim/scenarios/objects/gas_seep.scn), [`black_smoker.scn`](stonefish_ws/src/ocean_sim/scenarios/objects/black_smoker.scn) and [`white_smoker.scn`](stonefish_ws/src/ocean_sim/scenarios/objects/white_smoker.scn) take their position as include arguments. All parameters (rate, radius of the seep, number of streams, bubble size, dissolution, orifice radius, exit velocity, temperature, opacity, ...) are documented in the Stonefish docs ([`thirdparty/stonefish_lib/docs/environment.rst`](thirdparty/stonefish_lib/docs/environment.rst), "Gas seeps and hydrothermal vents").


### MOLA AUV: 
[MOLA AUV = multimodality, observing, low-cost, agile autonomous underwater vehicle]

<image width=350 src=assets/images/MOLA_sim.png> <image width=330 src=assets/images/MOLA.jpg><br/>
<em>Figure 2: Screenshot from stonefish simulation of MOLA AUV (left) and the Real robot diving in the Maldives (right) </em>

Attempt to create a stonefish based ROS2 simulation of MOLA AUV, a novel underwater vehicle from MABRI's [CoMPAS Lab](https://www.mbari.org/team/compas-lab-control-modeling-and-perception-of-autonomous-systems-laboratory/). The purpose of this simulation is to experiment with a 6DOFs agile and hydrobathic AUV, integrating its actuation and sensing technologies.
I try to respect as much as possible the real system, based on available vehicle informations such as the official descriptions and papers in which it is used. However, some paramters of the vehicle are not fully accurate and based on realistic assumptions (geometry, density distribution, thruster motors, and sensors configuration)


### Running MOLA simulations

To launch the full simulation with the joystick based teleoperation and additional ROS2 nodes responsible for rviz visualization and ground truth publishing 

```
ros2 launch mola_auv_sim mola_auv_sim_teleop.launch.py
```

The loaded underwater world is selected with the ``world`` launch argument (default ``coral_reef``), e.g. ``ros2 launch mola_auv_sim mola_auv_sim_teleop.launch.py world:=tank``.

I'm actively defining new underwater worlds. They are shared by all the vehicles and you can find them in [``ocean_sim/scenarios/worlds``](stonefish_ws/src/ocean_sim/scenarios/worlds) (see [Workspace structure](#workspace-structure-shared-worlds-per-robot-models)). The ones designed around MOLA are: 
- ``coral_reef.scn``: defines a small coral reef with some coral reef restoration frames. The restoration frames contain apriltag markers to support robust localization and navigation. 
- ``hydrothermal.scn``: a sand floor at 8 m with a shallow gas seep (like Milos), a black smoker and a white smoker (see [Bubbles and hydrothermal plumes](#bubbles-and-hydrothermal-plumes)).
- ``tank.scn``: defines an approximated digital twing of the salt water test tank of MBARI. A prototype docking station with fiducial apriltag markers is integrated in the simulation and can be easily removed. Adittionally, lights on the side of the tanks are integrated and can be switched on/off (pressing share+options if properly configured in the teleop node). 

Note that unfortunately the 3D model is currently not optimal for interacting with object with complex collision shapes (like the docking station). Now I'm focusing on the perception aspects, but I may soon investigate on how to optimize that aspect.


Additional ROS2 nodes are available and can be easily integrated in the launch file or excecuted opening another terminal while the simulation is running.

**Plotting Sensors Reading** (Protptype) <br>

To open a window with the readings from the IMU (accelerometer + gyroscope), DVL (linear velocity + altitude from seafloor), depth, run the following node:

```
ros2 run mola_auv_estimation mola_auv_plot
```

**Localizing and Classifing AprilTag Markers** <br>

To localize apriltag markers, the python apriltag library is used. 
While for Aruco markers it existis some ROS2 packages, here I just tried to integrate the features using the basic python library.

Since it is not recommended to install additional python packages in the basic environment, I'm handling additional libraries with a conda enviornment. <br> 
**Discaimer**: The way how I run externally installed python packages in my python nodes is probably not the best practice. 

Create the conda environment, activate the env and install the apriltag library.

Force ROS to use the conda packages, for example with a python3.12  environment 

```
export PYTHONPATH=$CONDA_PREFIX/lib/python3.12/site-packages:$PYTHONPATH
```
Now you should be able to run the node without getting the error of the library not found. 

```
ros2 run mola_auv_estimation mola_auv_apriltag
```

There is definitely a better way to handle external python packages in ros2 python nodes... I'm planning to document better on this, since I'm planning to integrate many other external libraries (such as ultarlytics for YOLO models).

**Running Monocular ORB-SLAM3** <br>
 
I have tested an open source [ORB-SLAM3 ROS2 wrapper](https://github.com/zang09/ORB_SLAM3_ROS2), which may require some time to be properly installed. That package is currently in the [/thridparty](stonefish_ws/src/thirdparty) directory, and by default the build is skipped thanks to the [``COLCON_IGNORE``](stonefish_ws/src/thirdparty/ORB_SLAM3_ROS2/COLCON_IGNORE) file. <br>
After properly setting up the wrapper and unzipping the ORBvoc.txt.tar.gz, you can easily use it with the MOLA AUV. For now I've tested only the monocular VSLAM. I'm looking for another ORB-SLAM3 ROS2 wrapper, since this one doesn't integrate well in the ROS2 echosystem. 

To start the monocular node, from the [ORB_SLAM3_ROS2](stonefish_ws/src/thirdparty/ORB_SLAM3_ROS2/) directory:
- vocabulary/ORBvoc.txt = <path_to_vocabulary> <br>
- config/monocular/stonefishMOLA.yaml= <path_to_yaml_config> <br>
<br>

```
ros2 run orbslam3_mbari mono vocabulary/ORBvoc.txt config/monocular/stonefishMOLA.yaml
```


### The (current) ROS2 Components behind the simulation

The simulation is based on the C++ stonefish library, wrapped by stonefish_ros2. Once the scenario files for the world and the robot are defined, they are combined and launched by [``ocean_sim.launch.py``](stonefish_ws/src/ocean_sim/launch/ocean_sim.launch.py), which starts the ``stonefish_simulator`` node of stonefish_ros2.



### Implementation details 
Details on how the simulation model has been implemented. 
Documenting this process could guide anyone that wants to define his custom model. Additionally, the implementation details on this model is helpful to understand and customize the current simulation.

#### Step 0: Define the 3D Geometric Model
I start by analyzing the geometric structure and dimensions of the MOLA AUV from the [official MBARI's post](https://www.mbari.org/news/mbaris-newest-underwater-robot-seeks-to-make-ocean-exploration-more-accessible/) presenting the new platform and the extensive [vehicle description](https://www.mbari.org/technology/mola-auv/). Being a custom [Boxfish AUV](https://www.boxfishrobotics.com/products/boxfish-auv/boxfish-auv-features/) platform, I get additional information and search online for any useful related information. 

Finally, I model the structure and painted the simple textures in blender, using simple geometries. This first model is used just for visualization purpose (left image below).
In parallel, I model a simplified physical structure (right image below), that will allow to make hydrodynamics faster and more realistic in stonefish. <br>
(You can find it on my [sketchfab](https://sketchfab.com/3d-models/unofficial-mbari-mola-auv-8414b1b7e94c4212a5e7fcd667551858). I also uplad simple 3d models for simulation on my [profile](https://sketchfab.com/AlessandroPuglisi))

<image width=350 src=assets/images/MOLA_blender.png> <image width=350 src=assets/images/MOLA_blender_phy.png><br/>
<em>Figure 3: Screenshot of the Blender model of the MOLA AUV.</em>

#### Step 1.a: Define the Robot description for stonefish (.scn)

The basic stonefish scenario file of a robot require the materials, looks and base link (refer to the official [documentation](https://stonefish.readthedocs.io/en/latest/index.html))

Stonefish use the NED reference system, simple to respect by using the [guidelines from the documentation](https://stonefish.readthedocs.io/en/latest/scenario.html#preparing-geometry-files).

Right now, the physical behavior is realistic and the system is neutrally buoyant, thanks to a fine tuning of the links' properties. 
Despite this, I don't think that the current model captures the real dynamics of the system. 
Therefore, better tuning may be required if you want to use this simulation to test model-based control algorithms or anything else that requires an accurate dynamic model.  


#### Step 1.b: Define the Robot description for rviz (.xacro.urdf)

Differently from the scenario file, the urdf in this case is just used to have a robot model for visualization in ROS2. 
Remember that Stonefish is supposed to be the real system, and you would like to have some online visualization tool such as rviz. <br>

To define the 3d model for rviz, the propellers are considered fixed, while the joint state of the light servo are revolute joints.
The state of those servos is published by [``mola_auv_joint_states_simple``](stonefish_ws/src/MOLA_AUV/mola_auv_control/mola_auv_control/mola_auv_joint_states_simple.py), a node that broadcast useful joint states for ROS visualization and control.

#### Step 2: Integrating and Arranging MOLA thrusters

#### Step 3: Integarting Additional Actuators (e.g. Lights, Servo)

#### Step 4: Integrating Sensors

#### Step 5: Defining a Custom World

#### Step 6: Implementing additonal ROS2 Nodes for Stonefish-ROS mapping

#### Step 7: Implementing Teleoperation ROS2 Node 


#### Step 8: Launching the Simulation ! 




### ROV Doc Ricketts

<image width=350 src=assets/images/Ricketts_sim.png> <image width=310 src=assets/images/Ricketts.jpg><br/>
<em>Figure 4: Screenshot from stonefish simulation of the ROV Doc Ricketts (left) and the Real robot (right) </em>

Code and Documentation under development ...

### LRAUV

<image width=350 src=assets/images/LRAUV_sim.png> <image width=335 src=assets/images/LRAUV.jpeg><br/>
<em>Figure 5: Screenshot from stonefish simulation of the LRAUV (left) and the Real robot (right) </em>

Code and Documentation under development ...


## References

- M. Grimaldi, P. Cieslak, E. Ochoa, V. Bharti, H. Rajani, I. Carlucho, M. Koskinopoulou, Y. R. Petillot, N. Gracias, "Stonefish: Supporting Machine Learning Research in Marine Robotics", arXiv, feb. 2025, url: [https://arxiv.org/abs/2502.11887](https://arxiv.org/abs/2502.11887)

- P. Cieslak, "Stonefish: An Advanced Open-Source Simulation Tool Designed for Marine Robotics, With a ROS Interface", Proceedings of MTS/IEEE OCEANS jun. 2019, doi: [10.1109/OCEANSE.2019.8867434](10.1109/OCEANSE.2019.8867434)

- ...
