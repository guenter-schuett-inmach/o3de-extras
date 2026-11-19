local T =
{
    Properties =
    {
        GnssShadedEntity =
        {
            default = EntityId(),
            description = "Just an entity with collider and trigger on"
        },
        GnssInAreaStatus =
        {
            default = ROS2GnssSensorConfiguration.STATUS_NO_FIX,
            description = "GNSS target status on entry"
        },
        PrintGNSSDebug =
        {
            default = false,
            description = "if true output additional logging messages to console"
        }
    }
}

function T:OnActivate()
    Debug.Log("T:OnActivate() for '"..tostring(ComponentApplicationBus.Broadcast.GetEntityName(self.entityId)).."' "..tostring(self.entityId))
    if(true == self.Properties.PrintGNSSDebug) then
        local shadedAreaName = ComponentApplicationBus.Broadcast.GetEntityName(self.Properties.GnssShadedEntity)
        Debug:Log("activating GNSS restricted area '"..tostring(shadedAreaName).."' "..tostring(self.Properties.GnssShadedEntity))
    end
    globalPrintDebug = self.Properties.PrintGNSSDebug
    globalGnssInAreaStatus = self.Properties.GnssInAreaStatus
    
    -- -- Expose OnPhysicsEnabled, OnPhysicsDisabled
    self.rigidBodyHandler = RigidBodyNotificationBus.Connect(self, self.Properties.GnssShadedEntity);
end
-- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
function T:OnDeactivate()
    -- -- IMPORTANT NOTE: When you add handlers, disconnect them!

       -- -- physics:
    if (self.rigidBodyHandler ~= nil) then
            self.rigidBodyHandler:Disconnect();
        end

    if (self.triggerHandlerExit ~= nil) then
            self.triggerHandlerExit:Disconnect();
            self.triggerEventExit = nil;
        end
    if (self.triggerHandlerEnter ~= nil) then
            self.triggerHandlerEnter:Disconnect();
            self.triggerEventEnter = nil;
        end

    self.Properties = nil;
end

function T:OnPhysicsEnabled(entityId)
    --- -- register event callbacks "Trigger ON", "Trigger OFF"
    T:TriggerEnter(self, self.Properties.GnssShadedEntity);
    T:TriggerExit(self, self.Properties.GnssShadedEntity);

    Debug.Log("Physics Enabled, registered Trigger ON/OFF callbacks");
end
-- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
-- -- When a colider enters, this activates
function T:TriggerEnter(selfId, triggerSourceId)
    selfId.triggerEventEnter = SimulatedBody.GetOnTriggerEnterEvent(triggerSourceId);
    if selfId.triggerEventEnter ~= nil then
        selfId.triggerHandlerEnter = selfId.triggerEventEnter:Connect(
            function(tuple, event)
                local otherEntityId = TriggerEvent.GetOtherEntityId(event)
                local previousStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
                local newStatusValid = ROS2GnssInputControlRequestBus.Event.SetGnssStatus(otherEntityId, globalGnssInAreaStatus)
                if globalPrintDebug then
                    local triggeredEntityId = TriggerEvent.GetTriggerEntityId(event)
                    local shadedAreaName = ComponentApplicationBus.Broadcast.GetEntityName(triggeredEntityId)
                    local otherEntityName = ComponentApplicationBus.Broadcast.GetEntityName(otherEntityId)
                    Debug:Log("triggerOn with '"..shadedAreaName.."' "..tostring(triggeredEntityId)..": entry of <"..tostring(otherEntityName).."> "..tostring(otherEntityId))
                    if newStatusValid ~= nil then
                        local newStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
                        Debug:Log("GNSS switched status to "..newStatus.." previous status was "..previousStatus)
                    end
                end
            end);
    end
end
-- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
-- -- When a colider exits, this activates
function T:TriggerExit(selfId, triggerSourceId)
    selfId.triggerEventExit = SimulatedBody.GetOnTriggerExitEvent(triggerSourceId);
    if selfId.triggerEventExit ~= nil then
        selfId.triggerHandlerExit = selfId.triggerEventExit:Connect(
            function(tuple, event)
                local otherEntityId = TriggerEvent.GetOtherEntityId(event)
                local previousStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
                ROS2GnssInputControlRequestBus.Event.SetGnssStatusDefault(otherEntityId)
                if globalPrintDebug then
                    local triggeredEntityId = TriggerEvent.GetTriggerEntityId(event)
                    local shadedAreaName = ComponentApplicationBus.Broadcast.GetEntityName(triggeredEntityId)
                    local otherEntityName = ComponentApplicationBus.Broadcast.GetEntityName(otherEntityId)
                    Debug:Log("triggerOff with '"..shadedAreaName.."' "..tostring(triggeredEntityId)..": exit of <"..tostring(otherEntityName).."> "..tostring(otherEntityId))
                    if previousStatus ~= nil then
                       local defaultStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
                       Debug:Log("GNSS switched to default status "..defaultStatus.." previous status was "..previousStatus)
                    end
                end
            end);
    end
end

return T;