#include "mlmap.h"
#include "depth_sample.h"
#include "registered_cloud.h"

#include <stdexcept>

void mlmap::init_map(ros::NodeHandle &node_handle)
{
    // awareness_map initialize
    cout << "awareness map initialize" << endl;
    nh = node_handle;
    string configFilePath;
    if (!nh.getParam("/mlmapping_configfile", configFilePath))
        nh.getParam("mlmapping_configfile", configFilePath);
    const YAML::Node config = YAML::LoadFile(configFilePath);
    world_id = config["world_frame_id"].as<std::string>();
    nh.getParam("ExpectedDynamicFrame", expected_odom_frame);
    nh.param("OdometryTwistInWorldFrame", odom_twist_in_world_frame, false);
    if (!expected_odom_frame.empty() && world_id != expected_odom_frame)
        throw std::invalid_argument("MLMapping world_frame_id must match the fused planner world_frame");

    print_time_cost = config["mlmapping_print_time_cost"].as<bool>(false);
    virtual_ground_ = config["mlmapping_virtual_ground"].as<double>(virtual_ground_);
    virtual_ceil_ = config["mlmapping_virtual_ceil"].as<double>(virtual_ceil_);
    if (!(virtual_ground_ <= virtual_ceil_))
        throw std::invalid_argument("MLMapping virtual ground must be at or below the virtual ceiling");
    if (const auto depth_limit = config["mlmapping_max_depth"])
    {
        max_depth_m = depth_limit.as<double>();
        if (!std::isfinite(max_depth_m) || max_depth_m <= 0.0)
            throw std::invalid_argument("mlmapping_max_depth must be a finite positive distance in meters");
    }
    const bool fuse_awareness_odds = config["apply_odds_fusion_awareness"].as<bool>();
    inflate_global_n = getIntVariableFromYaml(configFilePath, "mlmapping_inflate_global_n");
    cout << "config file path: " << configFilePath << endl;
    camera2odom_latency = getDoubleVariableFromYaml(configFilePath, "camera2odom_latency");
    // init map
    pc_sample_cnt = getIntVariableFromYaml(configFilePath, "mlmapping_sample_cnt");
    cx_ = getDoubleVariableFromYaml(configFilePath, "mlmapping_cam_cx");
    cy_ = getDoubleVariableFromYaml(configFilePath, "mlmapping_cam_cy");
    fx_ = getDoubleVariableFromYaml(configFilePath, "mlmapping_cam_fx");
    fy_ = getDoubleVariableFromYaml(configFilePath, "mlmapping_cam_fy");
    if_visualize_odds = getBoolVariableFromYaml(configFilePath, "visualize_odds");
    awareness_map = new awareness_map_cylindrical();

    Mat4x4 T_bs_mat = Mat44FromYaml(configFilePath, "T_B_S");
    SE3 T_bs = SE3(T_bs_mat.topLeftCorner(3, 3),
                   T_bs_mat.topRightCorner(3, 1));
    awareness_map->setTbs(T_bs);
    awareness_map->init_map(getDoubleVariableFromYaml(configFilePath, "mlmapping_am_d_Rho"),
                            getDoubleVariableFromYaml(configFilePath, "mlmapping_am_d_Phi_deg"),
                            getDoubleVariableFromYaml(configFilePath, "mlmapping_am_d_Z"),
                            getIntVariableFromYaml(configFilePath, "mlmapping_am_n_Rho"),
                            getIntVariableFromYaml(configFilePath, "mlmapping_am_n_Z_below"),
                            getIntVariableFromYaml(configFilePath, "mlmapping_am_n_Z_over"),
                            getBoolVariableFromYaml(configFilePath, "mlmapping_use_raycasting"),
                            getDoubleVariableFromYaml(configFilePath, "mlmapping_depth_noise_coe"),
                            fuse_awareness_odds,
                            config["mlmapping_deduplicate_ray_misses"].as<bool>(false));

    // init transform
    // transformStamped_T_wb
    publish_T_wb = getBoolVariableFromYaml(configFilePath, "publish_T_wb");
    transformStamped_T_wb.header.frame_id = getStringFromYaml(configFilePath, "world_frame_id");
    transformStamped_T_wb.child_frame_id = getStringFromYaml(configFilePath, "body_frame_id");
    transformStamped_T_wb.transform.translation.x = 0;
    transformStamped_T_wb.transform.translation.y = 0;
    transformStamped_T_wb.transform.translation.z = 0;
    transformStamped_T_wb.transform.rotation.x = 0;
    transformStamped_T_wb.transform.rotation.y = 0;
    transformStamped_T_wb.transform.rotation.z = 0;
    transformStamped_T_wb.transform.rotation.w = 1;
    // transformStamped_T_wa
    transformStamped_T_wa = transformStamped_T_wb;
    transformStamped_T_wa.child_frame_id = getStringFromYaml(configFilePath, "awareness_frame_id");
    // transformStamped_T_bs
    publish_T_bs = getBoolVariableFromYaml(configFilePath, "publish_T_bs");
    transformStamped_T_bs.header.frame_id = getStringFromYaml(configFilePath, "body_frame_id");
    transformStamped_T_bs.child_frame_id = getStringFromYaml(configFilePath, "sensor_frame_id");
    transformStamped_T_bs.transform.translation.x = T_bs.translation().x();
    transformStamped_T_bs.transform.translation.y = T_bs.translation().y();
    transformStamped_T_bs.transform.translation.z = T_bs.translation().z();
    transformStamped_T_bs.transform.rotation.x = T_bs.so3().unit_quaternion().x();
    transformStamped_T_bs.transform.rotation.y = T_bs.so3().unit_quaternion().y();
    transformStamped_T_bs.transform.rotation.z = T_bs.so3().unit_quaternion().z();
    transformStamped_T_bs.transform.rotation.w = T_bs.so3().unit_quaternion().w();

    // init publisher
    // awarenessmap_pub = new msg_awareness(nh, "/mlmapping_awareness");
    // a2w_pub = new msg_awareness2local(nh, "/awareness2local", 2);
    // bool use_exactsync = getBoolVariableFromYaml(configFilePath, "use_exactsync");
    // bool use_odom = getBoolVariableFromYaml(configFilePath, "use_odom");

    depth_sub.subscribe(nh, "/mlmapping/depth", 100);
    pcl_sub.subscribe(nh, "/mlmapping/pcl", 100);
    odom_sub.subscribe(nh, "/mlmapping/odom", 100);
    imu_sub.subscribe(nh, "/mlmapping/imu", 100);

    // local_map initialize
    cout << "local map initialize" << endl;
    local_map = new local_map_cartesian();
    local_map->init_map(getDoubleVariableFromYaml(configFilePath, "mlmapping_subbox_d_xyz"),
                        static_cast<unsigned int>(getIntVariableFromYaml(configFilePath, "mlmapping_subbox_n")),
                        static_cast<float>(getDoubleVariableFromYaml(configFilePath, "mlmapping_lm_log_odds_min")),
                        static_cast<float>(getDoubleVariableFromYaml(configFilePath, "mlmapping_lm_log_odds_max")),
                        static_cast<float>(getDoubleVariableFromYaml(configFilePath, "mlmapping_lm_measurement_hit")),
                        static_cast<float>(getDoubleVariableFromYaml(configFilePath, "mlmapping_lm_measurement_miss")),
                        static_cast<float>(getDoubleVariableFromYaml(configFilePath, "mlmapping_lm_occupied_sh")),
                        getBoolVariableFromYaml(configFilePath, "use_exploration_frontiers"));
    // local_map->allocate_memory_for_local_map();
    local_map->inflate_n = getIntVariableFromYaml(configFilePath, "mlmapping_inflate_n");
    local_map->apply_inflate = getBoolVariableFromYaml(configFilePath, "mlmapping_apply_inflate");
    local_map->print_time_cost = print_time_cost;
    cout<< "local map initialize finish!" << endl;
    // cout << "frame id: " << getStringFromYaml(configFilePath, "world_frame_id") << endl;
    transformStamped_T_wl.header.frame_id = getStringFromYaml(configFilePath, "world_frame_id");
    transformStamped_T_wl.child_frame_id = getStringFromYaml(configFilePath, "local_frame_id");
    transformStamped_T_wl.header.stamp = ros::Time::now();
    transformStamped_T_wl.transform.translation.x = 0;
    transformStamped_T_wl.transform.translation.y = 0;
    transformStamped_T_wl.transform.translation.z = 0;
    transformStamped_T_wl.transform.rotation.x = 0;
    transformStamped_T_wl.transform.rotation.y = 0;
    transformStamped_T_wl.transform.rotation.z = 0;
    transformStamped_T_wl.transform.rotation.w = 1;

    visulize_raycasting = getBoolVariableFromYaml(configFilePath, "visulize_raycasting");
    local_map->apply_odds_fusion_awareness = fuse_awareness_odds;

    // publisher
    // localmap_pub = new msg_localmap();
    // localmap_pub = new msg_localmap(nh, "/mlmapping_local");

    globalmap_publisher = new rviz_vis();
    globalmap_publisher->set_as_global_map_publisher(nh, "/global_map",
                                                     getStringFromYaml(configFilePath, "world_frame_id"),
                                                     5);
    if (local_map->apply_inflate)
        inflatedmap_publisher.set_as_global_map_publisher(nh, "/inflated_map", world_id, 1);
    frontier_publisher = new rviz_vis();
    frontier_publisher->set_as_frontier_publisher(nh, "/frontier",
                                                  getStringFromYaml(configFilePath, "world_frame_id"),
                                                  5);
    odds_publisher = new rviz_vis();
    odds_publisher->set_as_odds_publisher(nh, "/odds",
                                          getStringFromYaml(configFilePath, "world_frame_id"),
                                          5);
    unknownpts_publisher = new rviz_vis();
    unknownpts_publisher->set_as_unknownpts_publisher(nh, "/unknown_space",
                                                      getStringFromYaml(configFilePath, "world_frame_id"),
                                                      5);

    map_pub = nh.advertise<visualization_msgs::Marker>("/raycasting", 3);
    odds_pub = nh.advertise<visualization_msgs::MarkerArray>("/odds", 3);
    odds_min = logit_inv(local_map->log_odds_min);
    odds_max = logit_inv(local_map->log_odds_max);

    OdomDepthapproxSync_ = std::make_unique<message_filters::Synchronizer<ApproxSyncPolicyOdomDepth>>(
        ApproxSyncPolicyOdomDepth(100), depth_sub, odom_sub, imu_sub);
    OdomDepthapproxSync_->registerCallback(boost::bind(&mlmap::depth_odom_input_callback, this, _1, _2, _3));

    OdomPclapproxSync_ = std::make_unique<message_filters::Synchronizer<ApproxSyncPolicyOdomPcl>>(
        ApproxSyncPolicyOdomPcl(100), pcl_sub, odom_sub, imu_sub);
    OdomPclapproxSync_->registerCallback(boost::bind(&mlmap::pcl_odom_input_callback, this, _1, _2, _3));
    this->tf_timer_ = nh.createTimer(ros::Duration(0.1), std::bind(&mlmap::tf_timerCb, this));
    if (local_map->apply_inflate)
        this->inflate_timer_ = nh.createTimer(ros::Duration(0.2), std::bind(&mlmap::inflate_timerCb, this));

    this->vis_map_timer_ = nh.createTimer(ros::Duration(0.2), std::bind(&mlmap::visualize_map_timerCb, this));
    cout << "ApproxSyncPolicy message filter settled!" << endl;
}

void mlmap::visualize_map_timerCb()
{
    if (!has_data)
        return;
    visualize_map();
    if (local_map->apply_explored_area)
        visualize_frontier();
    if (if_visualize_odds)
        visualize_odds(0.9);
}

void mlmap::inflate_timerCb()
{
    if (!has_data)
        return;
    inflate_map();
    if (inflatedmap_publisher.map_pub.getNumSubscribers() > 0)
        inflatedmap_publisher.pub_global_local_map(local_map, ros::Time::now(), /*inflated=*/true);
}

Vec3 mlmap::getcolor(double ratio)
{
    // we want to normalize ratio so that it fits in to 6 regions
    // where each region is 256 units long
    int normalized = int(ratio * 256 * 3);
    // find the distance to the start of the closest region
    int x = normalized % 256;
    int red = 0, grn = 0, blu = 0;
    switch (normalized / 256)
    {
    case 0:
        red = 255;
        grn = x;
        blu = 0;
        break; // red->yellow
    case 1:
        red = 255 - x;
        grn = 255;
        blu = 0;
        break; // yellow->green
    case 2:
        red = 0;
        grn = 255;
        blu = x;
        break; // green->cyan
    case 3:
        red = 0;
        grn = 255 - x;
        blu = 255;
        break; // cyan->blue
    default:
        cout << "ratio: " << ratio << " case: " << normalized / 256 << endl;
        // case 4: red = x;        grn = 0;        blu = 255;     break;//blue
    }

    return Vec3(red / 260.0, grn / 260.0, blu / 260.0);
}

Vec3 mlmap::getcolor_gray(double ratio)
{
    return Vec3(ratio, ratio, ratio);
}

void mlmap::visualize_odds(float height = 0.7)
{
    visualization_msgs::MarkerArray mks;
    visualization_msgs::Marker spheres, lines;
    spheres.header.frame_id = world_id;
    spheres.header.stamp = stamp;
    spheres.ns = "points";
    spheres.type = visualization_msgs::Marker::CUBE_LIST;
    spheres.action = visualization_msgs::Marker::ADD;
    spheres.pose.orientation.w = 1.0;
    spheres.scale.x = spheres.scale.y = 0.2;
    spheres.scale.z = 0.01;
    spheres.id = 0;

    lines.header.frame_id = world_id;
    lines.header.stamp = stamp;
    lines.ns = "lines";
    lines.type = visualization_msgs::Marker::LINE_LIST;
    lines.action = visualization_msgs::Marker::ADD;
    lines.pose.orientation.w = 1.0;
    lines.scale.x = 0.1;
    lines.id = 0;
    lines.color.r = lines.color.g = lines.color.b = 1.0;
    lines.color.a = 1.0;
    double time_total_getgrad = 0;
    size_t cnt_getgrad = 0;
    for (auto iter = local_map->observed_group_map.begin(); iter != local_map->observed_group_map.end(); iter++)
    {
        int subbox_id = 0;
        // cout<<"global box id: "<<iter->first.transpose()<<" number: "<<cnt++<<endl;
        for (auto it = iter->second.log_odds.begin(); it != iter->second.log_odds.end(); it++)
        {
            // PointP p1 = localmap->subbox_id2xyz_glb(pt,2);
            Vec3 pt = local_map->subbox_id2xyz_glb_vec(iter->first, subbox_id);
            if (pt[2] < height + 1e-3 && pt[2] > height - 1e-3)
            {
                geometry_msgs::Point point;
                point.x = pt[0];
                point.y = pt[1];
                point.z = pt[2];

                spheres.points.push_back(point);
                std_msgs::ColorRGBA color;

                double ratio = logit_inv(*it);
                if (!(0 < ratio && ratio < 1))
                    cout << "this odds: " << *it << endl;
                Vec3 rgb = this->getcolor(ratio);
                color.r = static_cast<float>(rgb(0));
                color.g = static_cast<float>(rgb(1));
                color.b = static_cast<float>(rgb(2));
                color.a = static_cast<float>(0.9);
                spheres.colors.push_back(color);

                if (ratio > 0.8)
                {
                    geometry_msgs::Point point1;
                    auto t1 = std::chrono::system_clock::now();

                    Vec3 grad = getOddGrad(pt);
                    auto t2 = std::chrono::system_clock::now();
                    std::chrono::duration<double> diff = t2 - t1;
                    cnt_getgrad++;
                    time_total_getgrad += diff.count() * 1000;
                    point1.x = point.x + grad[0];
                    point1.y = point.y + grad[1];
                    point1.z = point.z + grad[2];
                    lines.points.emplace_back(point);
                    lines.points.emplace_back(point1);
                }

                // cout<<"point: "<<pc->points.back()<<"glb id: "<<iter->first<<"subbox id: "<<*it<<endl;
                // subbox_id++;
            }
            subbox_id++;
        }
    }
    mks.markers.push_back(spheres);
    mks.markers.push_back(lines);
    cout << "size: " << spheres.points.size() << " average getGrad() time cost(ms): " << time_total_getgrad / cnt_getgrad << endl;
    if (spheres.points.size() != 0)
    {
        this->odds_pub.publish(mks);
    }
}

void mlmap::inflate_map()
{
    Vec3I ct_glb;
    size_t subbox_id;
    local_map->get_global_idx(ct_pos, ct_glb, subbox_id);
    local_map->rebuild_inflation(ct_glb, inflate_global_n);
}

void mlmap::project_depth()
{
    const int cols = depth_image_.cols;
    const int rows = depth_image_.rows;
    const size_t max_samples = 2 * pc_sample_cnt;
    for (size_t sample = 0; sample < max_samples && pc_eigen.size() < pc_sample_cnt; ++sample)
    {
        const int row = rand() % rows;
        const int col = rand() % cols;
        double depth;
        if (!mlmapping::readValidDepth(depth_image_, row, col, max_depth_m, depth))
            continue;

        pc_eigen.emplace_back((col - cx_) * depth / fx_, (row - cy_) * depth / fy_, depth);
    }
}

void mlmap::visualize_raycast()
{

    visualization_msgs::Marker spheres;
    spheres.header.frame_id = "awareness_frame";
    spheres.header.stamp = stamp;
    spheres.ns = "points";
    spheres.type = visualization_msgs::Marker::SPHERE_LIST;
    spheres.action = visualization_msgs::Marker::ADD;
    spheres.pose.orientation.w = 1.0;
    spheres.scale.x = spheres.scale.y = spheres.scale.z = 0.1;
    spheres.id = 0;
    for (const auto& idx : awareness_map->miss_idx_set)
    {
        geometry_msgs::Point point;
        point.x = awareness_map->map->at(idx).center_pt[0];
        point.y = awareness_map->map->at(idx).center_pt[1];
        point.z = awareness_map->map->at(idx).center_pt[2];
        spheres.points.push_back(point);
        std_msgs::ColorRGBA color;
        color.r = static_cast<float>(1.0);
        color.g = static_cast<float>(0.0);
        color.b = static_cast<float>(0.0);
        color.a = static_cast<float>(1.0);
        spheres.colors.push_back(color);
    }
    if (spheres.points.size() != 0)
    {
        this->map_pub.publish(spheres);
    }
}
void mlmap::update_map(const std::string& update_type)
{
    using Clock = std::chrono::steady_clock;
    const auto started = Clock::now();
    if (update_type == "depth")
        awareness_map->input_pc_pose(pc_eigen, T_wb);
    else if (update_type == "pcl_world")
    {
        awareness_map->pcl_w.swap(pc_reg_eigen);
        awareness_map->input_pc_reg(T_wb);
    }
    else
        throw std::invalid_argument("Unsupported MLMapping update type: " + update_type);

    const auto awareness_done = Clock::now();
    local_map->input_pc_pose_direct(awareness_map);
    if (print_time_cost)
    {
        const auto map_done = Clock::now();
        using Milliseconds = std::chrono::duration<double, std::milli>;
        ROS_INFO("[mlmapping] awareness (%s): %.3f ms, local map: %.3f ms", update_type.c_str(),
                 Milliseconds(awareness_done - started).count(),
                 Milliseconds(map_done - awareness_done).count());
        const double elapsed = Milliseconds(map_done - started).count();
        ++count;
        mean_time_cost += (elapsed - mean_time_cost) / count;
        if (count % 10 == 0)
            ROS_INFO("[mlmapping] map update: %.3f ms, average: %.3f ms", elapsed, mean_time_cost);
    }
}

void mlmap::setFree_map_in_bound(Vec3 box_min, Vec3 box_max)
{
    Vec3I glb_id;
    size_t subbox_id;
    for (double x = box_min[0]; x <= box_max[0]; x += local_map->map_dxyz_obv_sub)
    {
        for (double y = box_min[1]; y <= box_max[1]; y += local_map->map_dxyz_obv_sub)
        {
            for (double z = box_min[2]; z <= box_max[2]; z += local_map->map_dxyz_obv_sub)
            {
                local_map->get_global_idx(Vec3(x, y, z), glb_id, subbox_id);
                if (local_map->observed_group_map.find(glb_id) != local_map->observed_group_map.end() && local_map->observed_group_map[glb_id].occupancy.size() > 1)
                {
                    local_map->observed_group_map[glb_id].occupancy[subbox_id] = 'f';
                    local_map->observed_group_map[glb_id].log_odds[subbox_id] = 0;
                }
                if (local_map->observed_group_map.find(glb_id) != local_map->observed_group_map.end() && local_map->observed_group_map[glb_id].inflate_occupancy.size() > 1)
                {
                    local_map->observed_group_map[glb_id].inflate_occupancy[subbox_id] = 'u';
                }
            }
        }
    }
}

void mlmap::visualize_map()
{
    globalmap_publisher->pub_global_local_map(local_map, stamp);
    unknownpts_publisher->pub_unkown_pts(local_map, stamp, ct_pos);
}

void mlmap::visualize_frontier()
{
    frontier_publisher->pub_frontier(local_map, stamp);
}

void mlmap::tf_timerCb()
{
    if (!has_data)
        return;
    SE3 T_wl = local_map->T_wl;
    transformStamped_T_wl.transform.translation.x = T_wl.translation().x();
    transformStamped_T_wl.transform.translation.y = T_wl.translation().y();
    transformStamped_T_wl.transform.translation.z = T_wl.translation().z();
    transformStamped_T_wl.header.stamp = stamp;
    br.sendTransform(transformStamped_T_wl);

    if (publish_T_wb)
    {
        transformStamped_T_wb.header.stamp = stamp;
        transformStamped_T_wb.transform.translation.x = T_wb.translation().x();
        transformStamped_T_wb.transform.translation.y = T_wb.translation().y();
        transformStamped_T_wb.transform.translation.z = T_wb.translation().z();
        transformStamped_T_wb.transform.rotation.x = T_wb.so3().unit_quaternion().x();
        transformStamped_T_wb.transform.rotation.y = T_wb.so3().unit_quaternion().y();
        transformStamped_T_wb.transform.rotation.z = T_wb.so3().unit_quaternion().z();
        transformStamped_T_wb.transform.rotation.w = T_wb.so3().unit_quaternion().w();
        br.sendTransform(transformStamped_T_wb);
        transformStamped_T_wa.header.stamp = stamp;
        transformStamped_T_wa.transform.translation = transformStamped_T_wb.transform.translation;
        br.sendTransform(transformStamped_T_wa);
    }
    if (publish_T_bs)
    {
        transformStamped_T_bs.header.stamp = stamp;
        br.sendTransform(transformStamped_T_bs);
    }
}

bool mlmap::update_sensor_pose(const ros::Time& sensor_stamp, const nav_msgs::Odometry& odom,
                               const sensor_msgs::Imu& imu)
{
    const auto& position = odom.pose.pose.position;
    const auto& orientation = odom.pose.pose.orientation;
    const auto& velocity = odom.twist.twist.linear;
    const Vec3 pose(position.x, position.y, position.z);
    const Quaterniond rotation(orientation.w, orientation.x, orientation.y, orientation.z);
    Vec3 linear_velocity(velocity.x, velocity.y, velocity.z);
    const Vec3 angular_velocity(imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z);

    if ((!expected_odom_frame.empty() && odom.header.frame_id != expected_odom_frame) ||
        !pose.allFinite() || !linear_velocity.allFinite() || !angular_velocity.allFinite() ||
        !rotation.coeffs().allFinite() || !std::isfinite(rotation.squaredNorm()) ||
        rotation.squaredNorm() < 1e-9)
    {
        ROS_WARN_THROTTLE(5.0, "MLMapping ignored an invalid odometry frame, pose or velocity.");
        return false;
    }

    const SO3 rot(rotation.normalized());
    if (!odom_twist_in_world_frame && !expected_odom_frame.empty() &&
        !odom.child_frame_id.empty() && odom.child_frame_id != odom.header.frame_id)
    {
        linear_velocity = rot.matrix() * linear_velocity;
    }

    const double odom_dt = (sensor_stamp - odom.header.stamp).toSec() - camera2odom_latency;
    const double imu_dt = (sensor_stamp - imu.header.stamp).toSec() - camera2odom_latency;
    T_wb = SE3(SO3::exp(rot.log() + imu_dt * (rot.matrix() * angular_velocity)),
               pose + odom_dt * linear_velocity);
    ct_pos = pose;
    stamp = sensor_stamp;
    return true;
}

void mlmap::depth_odom_input_callback(const sensor_msgs::Image::ConstPtr& image,
                                      const nav_msgs::Odometry::ConstPtr& odom,
                                      const sensor_msgs::Imu::ConstPtr& imu)
{
    namespace encodings = sensor_msgs::image_encodings;
    const auto& encoding = image->encoding;
    if (encoding != encodings::TYPE_16UC1 && encoding != encodings::MONO16 &&
        encoding != encodings::TYPE_32FC1)
    {
        ROS_WARN_STREAM_THROTTLE(5.0, "MLMapping ignored depth image with encoding " << encoding);
        return;
    }
    try
    {
        depth_image_ = cv_bridge::toCvCopy(image, encoding)->image;
    }
    catch (const cv_bridge::Exception& error)
    {
        ROS_WARN_STREAM_THROTTLE(5.0, "MLMapping ignored malformed depth image: " << error.what());
        return;
    }
    if (depth_image_.empty() || !update_sensor_pose(image->header.stamp, *odom, *imu))
        return;

    pc_eigen.clear();
    project_depth();
    update_map("depth");
    last_sensor_time = ros::Time::now();
    has_data = true;
    map_updated = true;
}

void mlmap::pcl_odom_input_callback(const sensor_msgs::PointCloud2::ConstPtr& cloud,
                                    const nav_msgs::Odometry::ConstPtr& odom,
                                    const sensor_msgs::Imu::ConstPtr& imu)
{
    if (cloud->header.frame_id != world_id)
    {
        ROS_WARN_STREAM_THROTTLE(5.0, "MLMapping expected a registered cloud in " << world_id
                                 << ", received " << cloud->header.frame_id);
        return;
    }
    if (cloud->width == 0 || cloud->height == 0)
        return;
    if (!mlmapping::sampleRegisteredCloud(*cloud, pc_sample_cnt, cloud_sampler, pc_reg_eigen))
    {
        ROS_WARN_THROTTLE(5.0, "MLMapping ignored malformed PointCloud2 or missing FLOAT32 x/y/z fields.");
        return;
    }
    if (pc_reg_eigen.empty() || !update_sensor_pose(cloud->header.stamp, *odom, *imu))
        return;

    update_map("pcl_world");
    last_sensor_time = ros::Time::now();
    has_data = true;
    map_updated = true;
}
