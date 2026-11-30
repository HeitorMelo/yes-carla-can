package canlab;
simple CosimBridge {
    parameters:
        string endpoint = default("tcp://127.0.0.1:5557");
        @class(canlab::CosimBridge);
    gates:
        output tx;
        output externalCommand;
        input rx;
}
network CosimNetwork {
    parameters:
        bool externalNodeEnabled = default(false);
        string externalNodeName = default("External_ECU");
        string externalNodeType = default("canlab.ExternalCanNode");
        bool externalObserveBits = default(false);
    submodules:
        bridge: CosimBridge;
        bus: CanBusModule {
            parameters:
                receiverNames = "ActuatorGateway";
                ecuNames = default(parent.externalNodeEnabled ?
                    "Powertrain_ECU,Chassis_ECU,ADAS_ECU,Body_ECU,ActuatorGateway," + parent.externalNodeName :
                    "Powertrain_ECU,Chassis_ECU,ADAS_ECU,Body_ECU,ActuatorGateway");
                monitorWireSamples = default(parent.externalNodeEnabled && parent.externalObserveBits);
        }
        observer: PassiveObserver;
        external: <externalNodeType> like IExternalCanNode if externalNodeEnabled {
            parameters:
                ecuName = parent.externalNodeName;
                bitDuration = parent.bus.bitDuration;
        }
    connections allowunconnected:
        bridge.tx --> bus.txIn++;
        bus.rxOut++ --> bridge.rx;
        bus.bitTap --> observer.observe;
        bridge.externalCommand --> external.command if externalNodeEnabled;
        external.busInput --> bus.externalIn++ if externalNodeEnabled;
        bus.externalOut++ --> external.result if externalNodeEnabled;
        bus.monitorOut++ --> external.observe if externalNodeEnabled;
}
