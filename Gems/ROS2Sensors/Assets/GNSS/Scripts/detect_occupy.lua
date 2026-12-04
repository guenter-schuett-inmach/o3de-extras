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
            description = "GNSS target status set on entry"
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
    if self.Properties.GnssShadedEntity:IsValid() then
        self.ShadedEntity = self.Properties.GnssShadedEntity
    else
        self.ShadedEntity = self.entityId
    end
    if(true == self.Properties.PrintGNSSDebug) then
        local shadedAreaName = ComponentApplicationBus.Broadcast.GetEntityName(self.ShadedEntity)
        Debug:Log("activating GNSS restricted area '"..tostring(shadedAreaName).."' "..tostring(self.ShadedEntity))
    end
    -- -- Expose OnPhysicsEnabled, OnPhysicsDisabled
    self.rigidBodyHandler = RigidBodyNotificationBus.Connect(self, self.ShadedEntity);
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
    T:TriggerEnter(self)
    T:TriggerExit(self)

    Debug.Log("Physics Enabled, registered Trigger ON/OFF callbacks for entity "..tostring(entityId))
end

-- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
-- -- register callback activated when a colider enters
function T:TriggerEnter(selfId)
    selfId.triggerEventEnter = SimulatedBody.GetOnTriggerEnterEvent(selfId.ShadedEntity);
    if selfId.triggerEventEnter ~= nil then
        selfId.triggerHandlerEnter = selfId.triggerEventEnter:Connect(
            function(tuple, event)
                T:OnEntry(event, selfId.Properties.PrintGNSSDebug, selfId.Properties.GnssInAreaStatus)
            end);
    end
end
-- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
-- -- register callback activated when a colider exits
function T:TriggerExit(selfId)
    selfId.triggerEventExit = SimulatedBody.GetOnTriggerExitEvent(selfId.ShadedEntity);
    if selfId.triggerEventExit ~= nil then
        selfId.triggerHandlerExit = selfId.triggerEventExit:Connect(
            function(tuple, event)
                T:OnExit(event, selfId.Properties.PrintGNSSDebug)
            end);
    end
end

function T:OnEntry(event, enabledLogging, targetGnssStatus)
    local otherEntityId = TriggerEvent.GetOtherEntityId(event)
    local previousStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
    local newStatusValid = ROS2GnssInputControlRequestBus.Event.SetGnssStatus(otherEntityId, targetGnssStatus)
    if enabledLogging then
        local triggeredEntityId = TriggerEvent.GetTriggerEntityId(event)
        local shadedAreaName = ComponentApplicationBus.Broadcast.GetEntityName(triggeredEntityId)
        local otherEntityName = ComponentApplicationBus.Broadcast.GetEntityName(otherEntityId)
        Debug:Log("T:OnEntry('"..shadedAreaName.."' "..tostring(triggeredEntityId).."): entry of <"..tostring(otherEntityName).."> "..tostring(otherEntityId))
        if previousStatus ~= nil then
           local defaultStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
           if newStatusValid ~= nil then
              local newStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
              Debug:Log("GNSS status switched to "..newStatus.." from "..previousStatus)
           end
        end
    end
end

function T:OnExit(event, enabledLogging)
    local otherEntityId = TriggerEvent.GetOtherEntityId(event)
    local previousStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
    ROS2GnssInputControlRequestBus.Event.SetGnssStatusDefault(otherEntityId)
    if enabledLogging then
        local triggeredEntityId = TriggerEvent.GetTriggerEntityId(event)
        local shadedAreaName = ComponentApplicationBus.Broadcast.GetEntityName(triggeredEntityId)
        local otherEntityName = ComponentApplicationBus.Broadcast.GetEntityName(otherEntityId)
        Debug:Log("T:OnExit('"..shadedAreaName.."' "..tostring(triggeredEntityId).."): exit of <"..tostring(otherEntityName).."> "..tostring(otherEntityId))
        if previousStatus ~= nil then
           local defaultStatus = ROS2GnssInputControlRequestBus.Event.GetGnssStatus(otherEntityId)
           Debug:Log("GNSS default status enabled ("..defaultStatus.."), previous status was "..previousStatus)
        end
    end
end

return T;