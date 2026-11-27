# robot4ws_kinematics
A ROS2 package for the kinematics of a four wheel steering rover. This package uses the [*rover4ws_kinematics*](https://github.com/unitsSpaceLab/rover4ws-kinematics) python package, so you will need to install it. Please follow the instructions reported below.


## Dependencies
### Python dependecies
(Also listed in *pkgs_python_requirements.txt* of the [*archimede_rover*](https://github.com/unitsSpaceLab/archimede_rover/tree/ros2_lyrical) repo)

* numpy-quaternion
* rospkg
* [*rover4ws_kinematics*](https://github.com/unitsSpaceLab/rover4ws-kinematics)  - see below for installation and related dependencies


## Installation
change <ros2_ws> with the name of your ROS2 workspace
```
cd ~/<ros2_ws>/src
git clone -b ros2_lyrical https://github.com/unitsSpaceLab/ros-rover4ws-kinematics.git
cd ..
colcon build --symlink-install
# or: colcon build --symlink-install --packages-select robot4ws_msgs
```


## Main changes from ROS1
The kinematic node now can also publish the joint commands with message type *actuator_msgs/msg/Actuators* instead of *robot4ws_msgs/msg/DynamixelParameters1* (and does this by default). This is easier to use with gazebo plugins, because already exist corresponding gazebo message.


## Python virtual environment creation
This is recommended for installation of all Archimede rover python dependencies, including the [*rover4ws_kinematics*](https://github.com/unitsSpaceLab/rover4ws-kinematics.git) kinematic package.

To install the virtual environment follow the instructions below. There are some changes with respect to those given [here](https://github.com/unitsSpaceLab/rover4ws-kinematics.git) (that repo will be updated in the future).

The launch files within Archimede ROS2 packages already refer, by default, to this python virtual environment when launching nodes that require it. This way is not needed to activate it every time but, if it is not used or if its name is changed those launch file will need to be updated.

### Environment creation
```
sudo apt-get update
sudo apt-get install -y --no-install-recommends python3.14-venv

python3.14 -m venv --system-site-packages ~/p314Venv # Create the virtual environment

source ~/p314Venv/bin/activate  # Test now if the environment has been successfully created

deactivate
```

### Installation of the requirements in the virtual environment
```
source ~/p314Venv/bin/activate

mkdir -p /path/to/installation # example ~/repositories/python or ~/workspace/src/kynematics_python_pkg
cd /path/to/installation
git clone https://github.com/unitsSpaceLab/rover4ws-kinematics.git
cd rover4ws-kinematics
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python -m pip install -e .
deactivate
```

### Installation of the Archimede ROS2 packages dependencies
```
source ~/p314Venv/bin/activate

cd /path/to/archimede_rover     # Change with your path
python -m pip install --upgrade pip
python -m pip install -r pkgs_python_requirements.txt
deactivate
```
