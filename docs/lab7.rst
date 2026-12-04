Lab 7: Go! Turtlebot!
=====================

Overview
--------

In this lab, we will put everything together and apply what we have learned so far in ROS on the real Turtlebot. 
The task is to use Turtlebot and perform left-wall following in a real-world environment without colliding with obstacles or walls.

The implemented ROS node of `Lab 5 <https://ucr-ee106.readthedocs.io/en/latest/lab5.html#>`_ will be used with proper modifications,
to run onboard the Turtlebot to complete the navigation scenario.
Please use the structure from the sample code given below.
In the end, a demonstration of the complete wall-following behavior will be performed for the system's evaluation.
Each team will have one Turtlebot to work with and do the demonstration.

**A successful demo on Gazebo is required before any implementation on the real robot.**

Submission
----------
.. image:: ./pics/wall_world_2026.jpg
    :align: center

#. In the lab report include explanations and screenshots from the robot's navigation scenario.

#. Due time: 11th Dec. 11:59 PM

#. Grading rubric:
      -  \+10% Communicate successfully with the real robot
      -  \+40% Demo the task on the real robot
      -  \+10% Avoid collision with wall.
      -  \+10% Reach the goal area and kick the balls.
      -  \+30% Lab report with included ROS Node code and remarks and lessons learned from the lab.

Simulation
----------

The goal in simulation is to build a world that looks like the one shown in the picture and run the `left_wall_following`.

In VMWare or the container, open up Gazebo using:

  .. code-block:: bash

    gz sim
  
In an empty world, start adding cubes to the empty by selecting the cube object and placing them in the empty world.
Save the world file in the ``ee106_ws/src/ee106f26/worlds`` folder. Make sure to use the `.sdf` extension when saving the world file.
After that open the `<world file name>.sdf` in a text editor and change the world name tag from `<world name='empty'>` to the world file name you set.
For instance, if you save the world file as `myworld.sdf`, then change the name tag in the sdf file to `<world name='myworld'>`.
Run your wall following approach from lab 5 on the world you just created.

**Demonstrate to the TA your left wall following approach from Lab 5 in this world you just created**

Connection with the robot and roslaunch
----------

As we saw in the first labs, one of the ways to connect to the robot is via Secure SHell (SSH).
Thus, in this case, you need first to connect to the local Wi-Fi router (for further information please ask the Teaching Assistant) and then to the robot.
To connect to the robot, you can open an SSH connection terminal, 

  .. code-block:: bash

    ssh ubuntu@192.168.0.X

where `X` is the final digits of the robot's IP.
Since you are connected to the remote shell of the robot, you can navigate in the `~/ee106_ws` folder of its ROS workspace. 

.. First we need to enable the robot `bringup` ROS node. Thus, execute in the above terminal, 

..   .. code-block:: bash

..     roslaunch turtlebot3_bringup turtlebot3_robot.launch

To execute your locally saved ROS node, you need first to secure copy (`scp`) it in the robot's directory and then execute it.
So, open a terminal in your VMware and execute,

  .. code-block:: bash

    scp `path_to_your_script` ubuntu@192.168.0.X:/home/ubuntu/ee106_ws/src/ee106f26/scripts/left_wall_following.py

Then, on the same terminal follow the above instructions of performing SSH, and obtain access on the TurtleBot4 by a new terminal.

As the file is copied on the Burger, you can navigate to the `ee106w26` ROS package, and provide permission on the copied ROS node with the command `chmod +x left_wall_following.py`.
To execute your ROS node on the Turtlebot4, perform the following command on the SSH terminal,

  .. code-block:: bash

    ros2 run ee106f26 left_wall_following.py

To interrupt the behavior, you can cancel the execution of the ROS node in the same way as the Gazebo.
In case you want to perform changes on your code, you can do this locally on your computer, and then copy back the new updated code on the robot. 

.. Additionally, you can use the keyboard as a controller to provide velocity commands directly on the robot and also to stop it. To enable this node please execute,

..   .. code-block:: bash
    
..     roslaunch X keyboard_teleop.launch


ROS Node template for the Left Wall-Following
----------

.. literalinclude:: ../scripts/left_wall_following.py
   :language: python


ROS Bag Recording and Data Logging (Optional)
----------

One of the ways to record the data being produced during a ROS scenario you can use the ROS bag command. Specifically, this command enables the ROS data logging feature to capture information that is being published via the ROS Topics and save it locally. The information is saved in ROS Bag file format (`.bag`), which can be accessed at a later time and be replayed back to replay the captured data of the scenario. 

In our scenario, the ROS Bag recording can be used to save the implemented scenario of the TurtleBot4 and then can be replayed to visualize the data captured during the real scenario.
To save the ROS Bag you can execute while the robot is running,

  .. code-block:: bash

    ros2 bag record -a

The locally saved ROS Bag can be replayed back, by doing,

  .. code-block:: bash

    ros2 bag play <name_of_the_rosbag>
  
.. By using the `Space` button you can pause the replay.
Additionally, by using the `ros2 topic list` command you can see that the captured ROS Topics are being replayed back. 

.. In our scenario, you will be asked to record a ROS Bag, to use after the lab to access and visualize the captured data from the real scenario in the Lab. `Please ask your TA about how to save the captured ROS Bag on your computer.`

Lab Rules
---------

#. Safety is always the top priority.

   - No food or beverage allowed in the lab.
   - Report any suspicious cables, wires, etc.

#. Organize your station before you leave.

   - Organize wires, cables, etc.

#. Do not leave your personal information on the robot.

   - Create your own folder when you work, and delete code when you leave.
   - The robot is shared by two lab sections.

#. Do NOT make any changes to the wiring on the robot.

#. Please save the battery (recharging takes time), 
   and charge the robot if you do not have it running.
  
