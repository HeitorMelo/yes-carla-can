package stage12;
import canlab.*;

simple Stage12Fixture
{
    parameters:
        bool enabled = default(false);
        double faultAt @unit(s) = default(0.000034001s);
        string ecu = default("Chassis_ECU");
        bool dominant = default(true);
        string sampleSpecs = default(""); // time_ns,ECU,dominant entries separated by semicolons
        @class(Stage12Fixture);
    gates:
        output sample;
}

network Stage12Network
{
    submodules:
        sender: SyntheticEcuApp {
            parameters:
                ecuName = "Powertrain_ECU";
                frameSpecs = default("0x123,1000000,0,1,55");
        }
        other: SyntheticEcuApp {
            parameters:
                ecuName = "Chassis_ECU";
                frameSpecs = default("0x124,0,10000000,1,aa");
        }
        bus: CanBusModule {
            parameters:
                receiverNames = "ActuatorGateway";
                traceFile = "events.jsonl";
        }
        actuator: ActuatorGateway;
        observer: PassiveObserver;
        fixture: Stage12Fixture;
    connections allowunconnected:
        sender.tx --> bus.txIn++;
        other.tx --> bus.txIn++;
        bus.rxOut++ --> actuator.rx;
        bus.bitTap --> observer.observe;
        fixture.sample --> bus.sampleFaultIn;
}
