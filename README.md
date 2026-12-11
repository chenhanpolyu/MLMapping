# MLMapping(Multilayer Mapping Kit)-Embedded version

## UAPE 融合版

ROS 包名为 `mlmapping`。可以由规划器在同一进程调用库，也可以用 `mlmapping/MlMapNodeletClass` 单独启动。首先在 ROS Noetic 工作区编译本包，依赖见 [package.xml](package.xml)。当前仿真配置见 [config_sim.yaml](launch/config/config_sim.yaml)。融合入口以 `mapping_config` 选择配置文件，并将路径写入 `/mlmapping_configfile`。

| 默认话题 | 用途 |
| --- | --- |
| `/mlmapping/depth` | 深度图，支持 `16UC1` 毫米和 `32FC1` 米 |
| `/mlmapping/pcl` | 备选输入，已配准到 `world_frame_id` 的 `sensor_msgs/PointCloud2`，要求 FLOAT32 类型的 x/y/z 字段 |
| `/mlmapping/odom`、`/mlmapping/imu` | 与深度图或点云做近似时间同步的里程计和 IMU |
| `/global_map`、`/inflated_map` | RViz 用的原始占据和膨胀占据点云，类型均为 `sensor_msgs/PointCloud2` |

- 相机内参由 `mlmapping_cam_fx/fy/cx/cy` 指定，`T_B_S` 为光学传感器系到机体系的变换。`camera2odom_latency` 配置传感器到里程计的时间补偿，`OdometryTwistInWorldFrame` 配置里程计线速度是否已在世界系。输入坐标系需与配置和 launch 的规划世界系一致。
- `mlmapping_max_depth` 是沿光轴的深度上限，仿真默认为 8 m。深度值须为有限数且严格大于 0、小于上限。`16UC1` 的最大整数哨兵值也会过滤。感知层径向范围由 `mlmapping_am_d_Rho * mlmapping_am_n_Rho` 配置，世界地图可以保留此前观测。
- `mlmapping_inflate_n` 以体素为单位指定膨胀范围，`mlmapping_inflate_global_n` 以分块为单位指定局部重建窗口。膨胀更新周期为 0.2 s，更新时先重置窗口内的膨胀层，再跨分块写入新标记。
- `/inflated_map` 有订阅者时才生成和发布可视化点云。只想关闭 RViz 显示时，取消订阅即可，地图内部仍更新膨胀层。用 `getOccupancy` 查询原始占据，用 `getInflateOccupancy` 查询膨胀占据。
- 仿真默认关闭 `mlmapping_print_time_cost`。需要诊断时可在地图配置中打开。

```bash
catkin_make tests
(cd build && ctest -R mlmapping_depth_test --output-on-failure)
```

### Use it with a planner
You can acquire the information of one global position in the world from the map data structure directly with this **Embedded version**. Just build this package first in your workspace, include the header file ````#include <mlmap.h>```` in your project, and use the interface functions. The initialization only need the ros nodehandle, and it receives the ros messages automatically to build the map. Check nodelet_map.cpp for reference.

Here is a brief example for initialization:

````
#include <mlmap.h>
#include <ros/ros.h>
#include <Eigen/Eigen>
int main(int argc, char **argv)
{
  ros::init(argc, argv, "traj_planner");
  ros::NodeHandle nh("~");

  mlmap::Ptr mapPtr;
  mapPtr.reset(new mlmap);
  mapPtr->init_map(nh);
  while (!mapPtr->has_data)  //check if the map is build with data input
  {
    ros::spinOnce();
    ros::Duration(0.1).sleep();
  }

//write your code here to use the pointer of mlmap, say mapPtr.

mapPtr->getOccupancy(Eigen::Vector3d(1.0, 2.0, 3.0));

}
````
Don't forget to set the parameter of "/mlmapping_configfile", for example, include the code like this in your planner launch file:

````
<param name="/mlmapping_configfile" type="string" value="$(find mlmapping)/launch/config/config_sim.yaml"/>
````
**Interface functions** 

Set the status of one piece of the entire map into free (input the min and max corner coordinate of the region):

````

mlmap::setFree_map_in_bound(Eigen::Vector3d box_min, Eigen::Vector3d box_max);
````
Get the status of the queried position (return -1 for unknown, 1 for free, 0 for occupied):
````
int mlmap::getOccupancy(Eigen::Vector3d pos_w);
````
Or query if a position is occupied in inflated occupancy map (return -1 for unknown, 0 for occupied):
````
int mlmap::getInflateOccupancy(Eigen::Vector3d pos_w);
````

You can also check the occupancy with a safety radius Sr, if any cell within Sr to the queried position is occupied it returns 0.

````
int mlmap::getInflateOccupancy(Eigen::Vector3d pos_w, float Sr);

int mlmap::getOccupancy(Eigen::Vector3d pos_w, float Sr);
````

Get the odds of 'occupied' of the queried position:
````
float mlmap::getOdd(Eigen::Vector3d pos_w);
````

Get the gradient of the odds of the queried position (the gradient is a vector heading to the neighboring cell of the lowest odds of occupancy):
````
Eigen::Vector3d mlmap::getOddGrad(Eigen::Vector3d pos_w);

````

The latest demo (red dots are the frontiers of the un-explored space, write for exploration task):

<img src="others/mapping_new.gif" width="800">

The odds map (red for low odds and blue for high odds) and the odds-gradient of those occupied cell (odds > 0.8), represented by the white lines:

<img src="others/oddsgrad.gif" width="800">


### Introduction
**MLMapping** is a multilayer mapping framework designed for autonomous UAV navigation applications. In this framework, we divided the map into three layers: awareness, local, and global. The awareness map is constructed on the cylindrical coordinate, which enables fast raycasting. The local map is a probability-based volumetric map. The global map adopts dynamic memory management, allocating memory for the active mapping area, and recycling the memory from the inactive mapping area. The framework supports different kinds of map outputs for the global or local path planners. 
**This version** adopts a hybrid data structure to achieve dynamic memory management and merge the local and global layers into one layer. In this new mapping toolkit, we can query the occupancy of any given global position quickly and the mapping area is not limited by the pre-allocated RAM (that is what happened in the original local map layer). Also, the occupancy odds are consistent in the whole mapping ragion and can be queried quickly, too. **Please note that ESDF function is not needed anymore** since we hope odds gradient can replace the distance gradient in trajectory optimization.

### Videos (original MLmapping):
<a href="https://www.youtube.com/embed/kBLQzIB_kWo" target="_blank"><img src="http://img.youtube.com/vi/kBLQzIB_kWo/0.jpg" 
alt="cla" width="480" height="300" border="1" /></a>

| Fast Raycasting    | Large Scale Mapping   | Autonomous UAV Navigation  |
| ---------------------- | ---------------------- |---------------------- |
| <img src="others/exp1.gif" width="250">  | <img src="others/exp2.gif" width="250">  | <img src="others/exp3.gif" width="250">  |

### Publications
[Chen, S., Chen, H., Chang, C. W., & Wen, C. Y. (2021). Multilayer Mapping Kit for Autonomous UAV Navigation. IEEE Access.](https://ieeexplore.ieee.org/abstract/document/9336584)
### Compile
Clone this repository to catkin src folder say: ~/catkin_ws/src
````
cd ~/catkin_ws/src
git clone https://github.com/PAIR-Lab/MLMapping.git
````
Install 3rd Part library
````
cd catkin_ws/src/MLMapping/3rdPartLib/
./install3rdPartLib.sh
````
Compile
````
cd ~/catkin_ws/
catkin_make
````

### Verify Using Provided Dataset
Download the [Large Scale Mapping Dataset](https://connectpolyu-my.sharepoint.com/:u:/g/personal/17903070r_connect_polyu_hk/EYGhc0ijYl9Muq33mUSCgxABZgNBJrTQPp34SY65gWoXRA?e=8lkjxb) into the bag folder <br />
decompress the rosbag
````
rosbag decompress corridor.bag
````
run (modify the path of the ROS bag first in the launch file)
````
roslaunch mlmapping mlmapping_bag_sim2.launch
````

### Maintainer
Han Chen(Dept.AAE,PolyU): stark.chen@connect.polyu.hk 

### MLmapping's author
Shengyang Chen(Huawei Technologies Co., Ltd): shengyang.chen@connect.polyu.hk

<br />

