/*
 * Copyright (c) Contributors to the Open 3D Engine Project.
 * For complete copyright and license terms please see the LICENSE at the root of this distribution.
 *
 * SPDX-License-Identifier: Apache-2.0 OR MIT
 *
 */

#include <AzCore/Serialization/EditContext.h>
#include <AzCore/Serialization/EditContextConstants.inl>
#include <ROS2Sensors/GNSS/GNSSSensorConfiguration.h>
#include <gps_msgs/msg/gps_fix.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

namespace ROS2Sensors
{
    void GnssSensorConfiguration::Reflect(AZ::ReflectContext* context)
    {
        if (auto serializeContext = azrtti_cast<AZ::SerializeContext*>(context))
        {
            serializeContext->Class<GnssSensorConfiguration>()
                ->Version(2)
                ->Field(GnssSensorConstants::QuaternionConfigName, &GnssSensorConfiguration::m_useQuaternion)
                ->Field(GnssSensorConstants::GpsFixConfigName, &GnssSensorConfiguration::m_useGpsFix)
                ->Field(GnssSensorConstants::NavSatConfigName, &GnssSensorConfiguration::m_useNavSat)
                ->Field("Default GNSS Status", &GnssSensorConfiguration::m_defaultStatusString)
                ->Field("Position Variance", &GnssSensorConfiguration::m_positionVariance);

            if (AZ::EditContext* ec = serializeContext->GetEditContext())
            {
                ec->Class<GnssSensorConfiguration>("GNSS Sensor Configuration", "Configure one or more Topic-Types that contain GNSS positiona and/or orientation")
                    ->DataElement(AZ::Edit::UIHandlers::Default, &GnssSensorConfiguration::m_useQuaternion,
                                                                  "Publish Orientation",
                                                                  GnssSensorConstants::QuaternionMessageType)
                    ->DataElement(AZ::Edit::UIHandlers::Default, &GnssSensorConfiguration::m_useGpsFix,
                                                                  "Publish GPSFix",
                                                                  GnssSensorConstants::GpsFixMessageType)
                    ->DataElement(AZ::Edit::UIHandlers::Default, &GnssSensorConfiguration::m_useNavSat,
                                                                  "Publish NavSatFix",
                                                                  GnssSensorConstants::NavSatMessageType)
                   ->DataElement(AZ::Edit::UIHandlers::ComboBox, &GnssSensorConfiguration::m_defaultStatusString,
                            "Default GNSS Status", "default GNSS status, also set after initialization")
                   ->Attribute(AZ::Edit::Attributes::StringList, &GnssSensorConfiguration::GetAvailableDefaultStatus)
                   ->DataElement(AZ::Edit::UIHandlers::Default, &GnssSensorConfiguration::m_positionVariance,
                                                                 "Position Variance",
                                                                 "Diagonal of Position Variance Matrix.");
            }
        }
        if (AZ::BehaviorContext* behaviorContext = azrtti_cast<AZ::BehaviorContext*>(context))
        {
            behaviorContext
                ->Class<GnssSensorConfiguration>("ROS2GnssSensorConfiguration")
                ->Enum<aznumeric_cast<int>(gps_msgs::msg::GPSStatus::STATUS_NO_FIX)>(GnssSensorConstants::GnssStatus_NO_FIX)
                ->Enum<aznumeric_cast<int>(gps_msgs::msg::GPSStatus::STATUS_FIX)>(GnssSensorConstants::GnssStatus_FIX)
                ->Enum<aznumeric_cast<int>(gps_msgs::msg::GPSStatus::STATUS_SBAS_FIX)>(GnssSensorConstants::GnssStatus_SBAS_FIX)
                ->Enum<aznumeric_cast<int>(gps_msgs::msg::GPSStatus::STATUS_GBAS_FIX)>(GnssSensorConstants::GnssStatus_GBAS_FIX)
                ->Enum<aznumeric_cast<int>(gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX)>(GnssSensorConstants::GnssStatus_DGPS_FIX)
                ->Enum<aznumeric_cast<int>(gps_msgs::msg::GPSStatus::STATUS_RTK_FIX)>(GnssSensorConstants::GnssStatus_RTK_FIX)
                ->Enum<aznumeric_cast<int>(gps_msgs::msg::GPSStatus::STATUS_RTK_FLOAT)>(GnssSensorConstants::GnssStatus_RTK_FLOAT);
        }
    }

    AZ::s16 GnssSensorConfiguration::GetDefaultStatus() const
    {
        AZ::s16 defaultStatus = sensor_msgs::msg::NavSatStatus::STATUS_UNKNOWN;
        for(auto it = m_gnssStatusMap.begin(); it != m_gnssStatusMap.end(); ++it)
        {
            if(it->second.name == m_defaultStatusString)
            {
                defaultStatus = it->first;
                break;
            }
        }
        return defaultStatus;
    }

    void GnssSensorConfiguration::SetDefaultStatus(AZ::s16 defaultStatus)
    {
        auto it = m_gnssStatusMap.find(defaultStatus);
        if(it != m_gnssStatusMap.end())
        {
            m_defaultStatusString = it->second.name;
        }
    }

    bool GnssSensorConfiguration::IsValidGnssStatus(AZ::s16 gnssStatus)
    {
        bool isValid = false;
        for(auto it = m_gnssStatusMap.begin(); it != m_gnssStatusMap.end(); ++it)
        {
            if(it->first == gnssStatus)
            {
                isValid = true;
                break;
            }
        }
        return isValid;
    }

    AZStd::vector<AZStd::string> GnssSensorConfiguration::GetAvailableDefaultStatus() const
    {
        AZStd::vector<AZStd::string> list;
        for(auto it = m_gnssStatusMap.begin(); it != m_gnssStatusMap.end(); ++it)
        {
            list.push_back(it->second.name);
        }
        return list;
    }

    AZStd::map<AZ::s16, GnssSensorConfiguration::GnssSensorStatusAttributes> GnssSensorConfiguration::m_gnssStatusMap =
    {
        {gps_msgs::msg::GPSStatus::STATUS_NO_FIX,
            {1.0,    GnssSensorConstants::GnssStatus_NO_FIX,    sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX}},
        {gps_msgs::msg::GPSStatus::STATUS_FIX,
            {1.0,    GnssSensorConstants::GnssStatus_FIX,       sensor_msgs::msg::NavSatStatus::STATUS_FIX}},
        {gps_msgs::msg::GPSStatus::STATUS_SBAS_FIX,
            {0.29,   GnssSensorConstants::GnssStatus_SBAS_FIX,  sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX}},
        {gps_msgs::msg::GPSStatus::STATUS_GBAS_FIX,
            {0.0588, GnssSensorConstants::GnssStatus_GBAS_FIX,  sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX}},
        {gps_msgs::msg::GPSStatus::STATUS_DGPS_FIX,
            {0.29,   GnssSensorConstants::GnssStatus_DGPS_FIX,  sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX}},
        {gps_msgs::msg::GPSStatus::STATUS_RTK_FIX,
            {0.049,  GnssSensorConstants::GnssStatus_RTK_FIX,   sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX}},
        {gps_msgs::msg::GPSStatus::STATUS_RTK_FLOAT,
            {0.0588, GnssSensorConstants::GnssStatus_RTK_FLOAT, sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX}},
    };
} // namespace ROS2Sensors
