package canlab;

simple ErrorInjectionNode like IExternalCanNode {
    parameters:
        string ecuName;
        double bitDuration @unit(s);
        int maxObservations = default(16384);
        bool enabled = default(true);
        int targetCanId = default(0x601);
        string targetField = default("crc_delimiter"); // crc_delimiter | ack_delimiter | data
        int targetLogicalBit = default(19);
        int driveBits = default(1);
        int maxInterventions = default(64); // -1 for unlimited
        double startAt @unit(s) = default(2s);
        double stopAt @unit(s) = default(10s);
        @class(canlab::ErrorInjectionNode);
    gates:
        input command;
        output busInput;
        input result;
        input observe;
}
