/*
 * Copyright (c) Contributors to the Open 3D Engine Project.
 * For complete copyright and license terms please see the LICENSE at the root of this distribution.
 *
 * SPDX-License-Identifier: Apache-2.0 OR MIT
 *
 */
#pragma once

#include <AzCore/Math/Vector3.h>
#include <AzCore/RTTI/RTTI.h>
#include <AzCore/Serialization/SerializeContext.h>
#include <ROS2Sensors/ROS2SensorsTypeIds.h>

namespace ROS2Sensors
{
    //! Constants used in GNSS sensor configuration and ROS2 messages.
    namespace GnssSensorConstants
    {
        inline constexpr char NavSatMessageType[] = "sensor_msgs::msg::NavSatFix";
        // keep original config name for backwards compatibility with existing prefabs
        inline constexpr char NavSatConfigName[] = "sensor_msgs::msg::NavSatFix";
        inline constexpr char GpsFixMessageType[] = "gps_msgs::msg::GPSFix";
        inline constexpr char GpsFixConfigName[] = "gps_msgs::msg::GPSFix";
        inline constexpr char QuaternionMessageType[] = "geometry_msgs::msg::QuaternionStamped";
        inline constexpr char QuaternionConfigName[] = "Orientation";

        inline constexpr char GnssStatus_NO_FIX[] = "STATUS_NO_FIX";
        inline constexpr char GnssStatus_FIX[] = "STATUS_FIX";
        inline constexpr char GnssStatus_SBAS_FIX[] = "STATUS_SBAS_FIX";
        inline constexpr char GnssStatus_GBAS_FIX[] = "STATUS_GBAS_FIX";
        inline constexpr char GnssStatus_DGPS_FIX[] = "STATUS_DGPS_FIX";
        inline constexpr char GnssStatus_RTK_FIX[] = "STATUS_RTK_FIX";
        inline constexpr char GnssStatus_RTK_FLOAT[] = "STATUS_RTK_FLOAT";
    } // namespace GnssSensorConstants

    //! A structure capturing configuration of an GNSS sensor.
    class GnssSensorConfiguration
    {
    public:
        AZ_TYPE_INFO(GnssSensorConfiguration, GnssSensorConfigurationTypeId);
        static void Reflect(AZ::ReflectContext* context);

        bool m_useGpsFix = false; //!< use GNSS with orientation?
        bool m_useNavSat = true; //!< use "normal" GNSS?
        bool m_useQuaternion = false; //!< use orientation retrieved from GNSS?

        AZ::s16 GetDefaultStatus() const;  //! which GNSS status at startup and/or as default?
        void SetDefaultStatus(AZ::s16 defaultStatus); //!< set GNSS status at startup and/or as default, invalid values will be ignored

        static bool IsValidGnssStatus(AZ::s16 gnssStatus); //! return true if passed in GNSS-Status is among known valid status

        //! return scale factor corresponding to the passed in Gnss-Status
        static double GetGnssVarianceScale(AZ::s16 gnssStatus)
        {
            return m_gnssStatusMap[gnssStatus].scale;
        };

        //! return NavSat status corresponding to passed in Gnss-Status
        static AZ::s16 GetGnssToNavsatStatus(AZ::s16 gnssStatus)
        {
            return m_gnssStatusMap[gnssStatus].navStatus;
        };


        AZ::Vector3 m_positionVariance = AZ::Vector3::CreateZero();
    private:
        AZStd::string m_defaultStatusString = GnssSensorConstants::GnssStatus_FIX;  //!< string representing GNSS default mode for display in combo box
        AZStd::vector<AZStd::string> GetAvailableDefaultStatus() const; //! Get string representations of suitable available GNSS modes
        //!<  map field names and attributes for GNSS status
        struct GnssSensorStatusAttributes
        {
            double scale;
            AZStd::string name;
            AZ::s16 navStatus;
        };
        static AZStd::map<AZ::s16, GnssSensorStatusAttributes> m_gnssStatusMap;
    };
} // namespace ROS2Sensors
