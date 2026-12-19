/*
 * SPDX-FileCopyrightText: 2023 Istituto Italiano di Tecnologia (IIT)
 * SPDX-License-Identifier: BSD-3-Clause
 */

// We define and include this first to ensure
// that no transitivetely-included header already
// includes cmath withut defining _USE_MATH_DEFINES
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif

#include <cmath>

#include "Imu_nwc_ros2.h"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

YARP_LOG_COMPONENT(GENERICSENSOR_NWC_ROS2, "yarp.device.imu_nwc_ros2")

void Imu_nwc_ros2::subscription_callback(const std::shared_ptr<sensor_msgs::msg::Imu> msg)
{
    std::lock_guard<std::mutex> dataGuard(m_dataMutex);
    if(m_internalStatus == yarp::dev::MAS_status::MAS_WAITING_FOR_FIRST_READ) { m_internalStatus = yarp::dev::MAS_status::MAS_OK; }
    m_currentData = *msg;
}

// IThreeAxisLinearAccelerometers ------------------------------------------------------------------------------------------------- START //
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getThreeAxisLinearAccelerometerMeasure(std::size_t sens_index, yarp::sig::Vector & out, double & timestamp) const
#else
bool Imu_nwc_ros2::getThreeAxisLinearAccelerometerMeasure(size_t sens_index, yarp::sig::Vector& out, double& timestamp) const
#endif
{
    std::lock_guard<std::mutex> dataGuard(m_dataMutex);

    YARP_UNUSED(sens_index);
    if(m_internalStatus == yarp::dev::MAS_status::MAS_WAITING_FOR_FIRST_READ)
    {
        yCError(GENERICSENSOR_NWC_ROS2) << "No data received yet";
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
        return yarp::dev::ReturnValue_error_not_ready;
#else
        return false;
#endif
    }
    yarp::sig::Vector accelerations(3);
    timestamp = yarpTimeFromRos2(m_currentData.header.stamp);

    accelerations[0] = m_currentData.linear_acceleration.x;
    accelerations[1] = m_currentData.linear_acceleration.y;
    accelerations[2] = m_currentData.linear_acceleration.z;

    out = accelerations;

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getThreeAxisLinearAccelerometerName(std::size_t sens_index, std::string & name) const
#else
bool Imu_nwc_ros2::getThreeAxisLinearAccelerometerName(size_t sens_index, std::string &name) const
#endif
{
    YARP_UNUSED(sens_index);
    name = m_sensor_name;
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getThreeAxisLinearAccelerometerFrameName(std::size_t sens_index, std::string & frameName) const
#else
bool Imu_nwc_ros2::getThreeAxisLinearAccelerometerFrameName(size_t sens_index, std::string &frameName) const
#endif
{
    std::lock_guard<std::mutex> dataGuard(m_dataMutex);

    YARP_UNUSED(sens_index);
    if(m_internalStatus == yarp::dev::MAS_status::MAS_WAITING_FOR_FIRST_READ)
    {
        yCError(GENERICSENSOR_NWC_ROS2) << "No data received yet";
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
        return yarp::dev::ReturnValue_error_not_ready;
#else
        return false;
#endif
    }
    frameName = m_currentData.header.frame_id;

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getNrOfThreeAxisLinearAccelerometers(std::size_t & num) const
{
    num = 1;
    return yarp::dev::ReturnValue_ok;
}
#else
size_t Imu_nwc_ros2::getNrOfThreeAxisLinearAccelerometers() const
{
    return 1;
}
#endif

yarp::dev::MAS_status Imu_nwc_ros2::getThreeAxisLinearAccelerometerStatus(size_t sens_index) const
{
    return m_internalStatus;
}
// IThreeAxisLinearAccelerometers --------------------------------------------------------------------------------------------------- END //

// IThreeAxisGyroscopes ----------------------------------------------------------------------------------------------------------- START //
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getThreeAxisGyroscopeMeasure(size_t sens_index, yarp::sig::Vector& out, double& timestamp) const
#else
bool Imu_nwc_ros2::getThreeAxisGyroscopeMeasure(size_t sens_index, yarp::sig::Vector& out, double& timestamp) const
#endif
{
    std::lock_guard<std::mutex> dataGuard(m_dataMutex);

    YARP_UNUSED(sens_index);
    if(m_internalStatus == yarp::dev::MAS_status::MAS_WAITING_FOR_FIRST_READ)
    {
        yCError(GENERICSENSOR_NWC_ROS2) << "No data received yet";
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
        return yarp::dev::ReturnValue_error_not_ready;
#else
        return false;
#endif
    }
    yarp::sig::Vector angularVelocities(3);
    timestamp = yarpTimeFromRos2(m_currentData.header.stamp);

    angularVelocities[0] = m_currentData.angular_velocity.x * 180.0 / M_PI;
    angularVelocities[1] = m_currentData.angular_velocity.y * 180.0 / M_PI;
    angularVelocities[2] = m_currentData.angular_velocity.z * 180.0 / M_PI;

    out = angularVelocities;

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getThreeAxisGyroscopeName(size_t sens_index, std::string &name) const
#else
bool Imu_nwc_ros2::getThreeAxisGyroscopeName(size_t sens_index, std::string &name) const
#endif
{
    YARP_UNUSED(sens_index);
    name = m_sensor_name;
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getThreeAxisGyroscopeFrameName(size_t sens_index, std::string &frameName) const
#else
bool Imu_nwc_ros2::getThreeAxisGyroscopeFrameName(size_t sens_index, std::string &frameName) const
#endif
{
    std::lock_guard<std::mutex> dataGuard(m_dataMutex);

    YARP_UNUSED(sens_index);
    if(m_internalStatus == yarp::dev::MAS_status::MAS_WAITING_FOR_FIRST_READ)
    {
        yCError(GENERICSENSOR_NWC_ROS2) << "No data received yet";
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
        return yarp::dev::ReturnValue_error_not_ready;
#else
        return false;
#endif
    }
    frameName = m_currentData.header.frame_id;

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getNrOfThreeAxisGyroscopes(size_t &num) const
{
    num = 1;
    return yarp::dev::ReturnValue_ok;
}
#else
size_t Imu_nwc_ros2::getNrOfThreeAxisGyroscopes() const
{
    return 1;
}
#endif

yarp::dev::MAS_status Imu_nwc_ros2::getThreeAxisGyroscopeStatus(size_t sens_index) const
{
    return m_internalStatus;
}
// IThreeAxisGyroscopes ------------------------------------------------------------------------------------------------------------- END //

// IOrientationSensors ------------------------------------------------------------------------------------------------------------ START //
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getOrientationSensorMeasureAsRollPitchYaw(size_t sens_index, yarp::sig::Vector& rpy, double& timestamp) const
#else
bool Imu_nwc_ros2::getOrientationSensorMeasureAsRollPitchYaw(size_t sens_index, yarp::sig::Vector& rpy, double& timestamp) const
#endif
{
    std::lock_guard<std::mutex> dataGuard(m_dataMutex);

    YARP_UNUSED(sens_index);
    if(m_internalStatus == yarp::dev::MAS_status::MAS_WAITING_FOR_FIRST_READ)
    {
        yCError(GENERICSENSOR_NWC_ROS2) << "No data received yet";
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
        return yarp::dev::ReturnValue_error_not_ready;
#else
        return false;
#endif
    }
    yarp::sig::Vector orient(3);
    tf2Scalar roll, pitch, yaw;
    tf2::Quaternion tempQuat;
    tempQuat.setX(m_currentData.orientation.x);
    tempQuat.setY(m_currentData.orientation.y);
    tempQuat.setZ(m_currentData.orientation.z);
    tempQuat.setW(m_currentData.orientation.w);
    tf2::Matrix3x3 tempMat(tempQuat);
    tempMat.getRPY(roll, pitch, yaw);

    timestamp = yarpTimeFromRos2(m_currentData.header.stamp);

    orient[0] = roll * 180.0 / M_PI;
    orient[1] = pitch * 180.0 / M_PI;
    orient[2] = yaw * 180.0 / M_PI;

    rpy = orient;

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getOrientationSensorName(size_t sens_index, std::string &name) const
#else
bool Imu_nwc_ros2::getOrientationSensorName(size_t sens_index, std::string &name) const
#endif
{
    YARP_UNUSED(sens_index);
    name = m_sensor_name;
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getOrientationSensorFrameName(size_t sens_index, std::string &frameName) const
#else
bool Imu_nwc_ros2::getOrientationSensorFrameName(size_t sens_index, std::string &frameName) const
#endif
{
    std::lock_guard<std::mutex> dataGuard(m_dataMutex);

    YARP_UNUSED(sens_index);
    if(m_internalStatus == yarp::dev::MAS_status::MAS_WAITING_FOR_FIRST_READ)
    {
        yCError(GENERICSENSOR_NWC_ROS2) << "No data received yet";
#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
        return yarp::dev::ReturnValue_error_not_ready;
#else
        return false;
#endif
    }
    frameName = m_currentData.header.frame_id;

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
    return yarp::dev::ReturnValue_ok;
#else
    return true;
#endif
}

#if YARP_VERSION_COMPARE(>=, 4, 1, 0)
yarp::dev::ReturnValue Imu_nwc_ros2::getNrOfOrientationSensors(std::size_t &num) const
{
    num = 1;
    return yarp::dev::ReturnValue_ok;
}
#else
size_t Imu_nwc_ros2::getNrOfOrientationSensors() const
{
    return 1;
}
#endif

yarp::dev::MAS_status Imu_nwc_ros2::getOrientationSensorStatus(size_t sens_index) const
{
    return m_internalStatus;
}
// IOrientationSensors -------------------------------------------------------------------------------------------------------------- END //
