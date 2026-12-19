/*
 * SPDX-FileCopyrightText: 2023 Istituto Italiano di Tecnologia (IIT)
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef YARP_DEV_IMU_NWC_ROS2_H
#define YARP_DEV_IMU_NWC_ROS2_H

#include "GenericSensor_nwc_ros2.h"
#include <sensor_msgs/msg/imu.hpp>
#include <yarp/conf/version.h>

/**
 * @ingroup dev_impl_nwc_ros2
 *
 * \brief `IMU_nwc_ros2`: This wrapper connects to a device and publishes a ROS topic of type sensor_msgs::Imu.
 *
 * | YARP device name |
 * |:-----------------:|
 * | `Imu_nwc_ros2` |
 *
 * The parameters accepted by this device are shown in class: GenericSensor_nwc_ros2_ParamsParser
 *
 */
class Imu_nwc_ros2 : public GenericSensor_nwc_ros2<sensor_msgs::msg::Imu>,
                     public yarp::dev::IThreeAxisLinearAccelerometers,
                     public yarp::dev::IThreeAxisGyroscopes,
                     public yarp::dev::IOrientationSensors
{
private:
    sensor_msgs::msg::Imu m_currentData;

public:
    using GenericSensor_nwc_ros2<sensor_msgs::msg::Imu>::GenericSensor_nwc_ros2;

    using GenericSensor_nwc_ros2<sensor_msgs::msg::Imu>::open;
    using GenericSensor_nwc_ros2<sensor_msgs::msg::Imu>::close;

protected:
    void subscription_callback(const std::shared_ptr<sensor_msgs::msg::Imu> msg) override;
public:
    /* IThreeAxisLinearAccelerometers methods */
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfThreeAxisLinearAccelerometers(std::size_t & num) const override;
    yarp::dev::MAS_status getThreeAxisLinearAccelerometerStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getThreeAxisLinearAccelerometerName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getThreeAxisLinearAccelerometerFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getThreeAxisLinearAccelerometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    size_t getNrOfThreeAxisLinearAccelerometers() const override;
    yarp::dev::MAS_status getThreeAxisLinearAccelerometerStatus(size_t sens_index) const override;
    bool getThreeAxisLinearAccelerometerName(size_t sens_index, std::string &name) const override;
    bool getThreeAxisLinearAccelerometerFrameName(size_t sens_index, std::string &frameName) const override;
    bool getThreeAxisLinearAccelerometerMeasure(size_t sens_index, yarp::sig::Vector& out, double& timestamp) const override;
#endif

    /* IThreeAxisGyroscopes methods */
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfThreeAxisGyroscopes(std::size_t & num) const override;
    yarp::dev::MAS_status getThreeAxisGyroscopeStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getThreeAxisGyroscopeName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getThreeAxisGyroscopeFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getThreeAxisGyroscopeMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const override;
#else
    size_t getNrOfThreeAxisGyroscopes() const override;
    yarp::dev::MAS_status getThreeAxisGyroscopeStatus(size_t sens_index) const override;
    bool getThreeAxisGyroscopeName(size_t sens_index, std::string &name) const override;
    bool getThreeAxisGyroscopeFrameName(size_t sens_index, std::string &frameName) const override;
    bool getThreeAxisGyroscopeMeasure(size_t sens_index, yarp::sig::Vector& out, double& timestamp) const override;
#endif

    /* IOrientationSensors methods */
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    yarp::dev::ReturnValue getNrOfOrientationSensors(std::size_t & num) const override;
    yarp::dev::MAS_status getOrientationSensorStatus(std::size_t sens_index) const override;
    yarp::dev::ReturnValue getOrientationSensorName(std::size_t sens_index, std::string & name) const override;
    yarp::dev::ReturnValue getOrientationSensorFrameName(std::size_t sens_index, std::string & frameName) const override;
    yarp::dev::ReturnValue getOrientationSensorMeasureAsRollPitchYaw(std::size_t sens_index, yarp::sig::Vector & rpy, double & timestamp) const override;
#else
    size_t getNrOfOrientationSensors() const override;
    yarp::dev::MAS_status getOrientationSensorStatus(size_t sens_index) const override;
    bool getOrientationSensorName(size_t sens_index, std::string &name) const override;
    bool getOrientationSensorFrameName(size_t sens_index, std::string &frameName) const override;
    bool getOrientationSensorMeasureAsRollPitchYaw(size_t sens_index, yarp::sig::Vector& rpy, double& timestamp) const override;
#endif
};

#endif // YARP_DEV_IMU_NWC_ROS2_H
