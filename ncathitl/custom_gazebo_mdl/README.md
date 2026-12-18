# Adding a custom vehicle model to PX4-SITL-GAZEBO

Following ([discuss PX4](https://discuss.px4.io/t/create-custom-model-for-sitl/6700)), I was able to add a model in SITL. I simply added 4 more rotors. I present X9 Rafael Nadal edition in the GIF below.

<img src="thumbnails/X9_Rafa.gif" width="700">


Files to relevant to adding the custom model are saved in custom_gazebo_mdl folder. For summary of the See the Staged Changes in the following. The most relevant file is "rraaa.sdf" from the template that is "standard_vtol.sdf."

<img src="thumbnails/StagedChanges.png" width="700">


I was able to use .dae file exported from Blender. This model is downloaded from https://www.turbosquid.com/3d-models/military-obj/1135482.
As we make more progress, we can buy a model linked below.
https://www.turbosquid.com/3d-models/flying-taxi-evtol-pbr-12-yellow-3d-model-1915962

<img src="thumbnails/blender_mesh.gif" width="700">

It looks that the texture (or skin) from Blender can be employed to GAZEBO. In the screenshot below, the color of window is same as the one from Blender. But it is worth to take a look at the link below.
https://answers.gazebosim.org//question/23398/exporting-model-and-textures-from-blender/

<img src="thumbnails/using_texture_from_blender.png" width="700">


We will also need to make a vehicle in CALRA that matches with the GAZEBO model (i.e. same apearance). See the link below.
https://carla.readthedocs.io/en/latest/tuto_A_add_vehicle/

Now, the sensor configuration also needs to be updated according to the info from SNC.

<img src="thumbnails/SensorConfigurationSNC.png" width="700">

