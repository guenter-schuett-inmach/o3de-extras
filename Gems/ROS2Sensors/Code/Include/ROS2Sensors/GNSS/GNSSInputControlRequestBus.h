/*
 * Copyright (c) Contributors to the Open 3D Engine Project.
 * For complete copyright and license terms please see the LICENSE at the root of this distribution.
 *
 * SPDX-License-Identifier: Apache-2.0 OR MIT
 *
 */
#pragma once

#include <AzCore/EBus/EBus.h>
#include <AzCore/Math/Vector3.h>
#include <AzCore/RTTI/RTTI.h>
#include <ROS2Sensors/GNSS/GNSSSensorConfiguration.h>

namespace ROS2Sensors
{
    //! Inputs (signal availability) for GNSS senor system
    class GnssInputControlRequest : public AZ::EBusTraits
    {
    public:
        using BusIdType = AZ::EntityId;
        static constexpr AZ::EBusAddressPolicy AddressPolicy = AZ::EBusAddressPolicy::ById;

        virtual ~GnssInputControlRequest() = default;

        //! get the current measurement status for the GNSS sensor
        virtual int GetGnssStatus() = 0;

        //! set the measurement status for the GNSS sensor
        //! @param status indicator value
        //!     if value >= 0 set GNSS sensor status to available
        //!     if value < 0 set GNSS sensor to NO_FIX not available
        //! return true if status set successfully, false otherwise e. g. unknown status > 0
        virtual bool SetGnssStatus(int status) = 0;

        //! set the measurement status for the GNSS sensor its default value
        virtual void SetGnssStatusDefault() = 0;

        //! set the measurement status for the GNSS sensor to NO_FIX i. e. not available
        virtual void SetGnssStatusNoFix() = 0;
    };

    using GnssInputControlRequestBus = AZ::EBus<GnssInputControlRequest>;
} // namespace ROS2Sensors
