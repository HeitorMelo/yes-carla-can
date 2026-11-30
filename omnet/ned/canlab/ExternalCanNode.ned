package canlab;

moduleinterface IExternalCanNode {
    parameters:
        string ecuName;
        double bitDuration @unit(s);
        int maxObservations;
    gates:
        input command;
        output busInput;
        input result;
        input observe;
}

simple ExternalCanNode like IExternalCanNode {
    parameters:
        string ecuName;
        double bitDuration @unit(s);
        int maxObservations = default(2048);
        @class(canlab::ExternalCanNode);
    gates:
        input command;
        output busInput;
        input result;
        input observe;
}
